#include <Arduino.h>
#include "can_bus.h"
#include "read_ins.h"
#include "read_ultra.h"
#include "control_logic.h"
#include "send_steps.h"

// ============================================================================
// USER CONFIGURATION
// ============================================================================
// How often to print decoded values to Serial (ms)
static const uint32_t PRINT_INTERVAL_MS = 100; // 10 Hz

static uint32_t lastPrintMs = 0;

// ============================================================================
// TELEMETRY SERIAL PRINT
// ============================================================================
void printTelemetry() {
    const InsData &ins = getInsData();
    const UltraData &ultra = getUltraData();
    const ControlData &ctrl = getControlData();
    const ActuatorData &act = getActuatorData();

    if (ins.rxFrames == 0) {
        int state = 0;
        uint32_t rxErr = 0, txErr = 0;
        getInsCanStatus(state, rxErr, txErr);
        Serial.printf("[WAIT] No CAN frames yet (state=%d, rx_err=%lu, tx_err=%lu)",
                      state, (unsigned long)rxErr, (unsigned long)txErr);
    } else {
        Serial.print("Euler[deg]: ");
        if (ins.hasEuler) {
            Serial.printf("R=%+7.2f P=%+7.2f Y=%+7.2f", ins.rollDeg, ins.pitchDeg, ins.yawDeg);
        } else {
            Serial.print("(--)");
        }

        Serial.print(" | Gyro[rad/s]: ");
        if (ins.hasGyro) {
            Serial.printf("(%+6.3f, %+6.3f, %+6.3f) |w|=%5.3f",
                          ins.gyrX, ins.gyrY, ins.gyrZ, ins.gyrMod);
        } else {
            Serial.print("(--)");
        }

        Serial.print(" | Accel[m/s^2]: ");
        if (ins.hasAccel) {
            Serial.printf("(%+6.3f, %+6.3f, %+6.3f) |a|=%5.2f",
                          ins.accX, ins.accY, ins.accZ, ins.accMod);
        } else {
            Serial.print("(--)");
        }

        Serial.print(" | Vel[m/s]: ");
        if (ins.hasVel) {
            Serial.printf("|v|=%5.2f (SOG=%5.2f)", ins.velMod3D, ins.velSOG2D);
        } else {
            Serial.print("(no 0x076)");
        }

        if (ins.hasStatus) {
            Serial.printf(" | Filter=%d GNSS=%d", ins.filterValid ? 1 : 0, ins.gnssFix ? 1 : 0);
        }
    }

    Serial.print(" | Ultra: ");
    if (ultra.hasSample) {
        Serial.printf("dist=%.3fm heave=%+.3fm (V=%.2fV%s)",
                      ultra.distM,
                      ultra.heaveM,
                      ultra.sensorVoltageV,
                      ultra.overrideActive ? ", OVR" : "");
    } else {
        Serial.print("(--)");
    }

    Serial.printf(" | Foil[deg]: FL=%+.2f FR=%+.2f R=%+.2f | Steps: FL=%ld FR=%ld R=%ld",
                  ctrl.alphaDeg[FOIL_FL], ctrl.alphaDeg[FOIL_FR], ctrl.alphaDeg[FOIL_R],
                  (long)ctrl.steps[FOIL_FL], (long)ctrl.steps[FOIL_FR], (long)ctrl.steps[FOIL_R]);

    if (act.online) {
        Serial.printf(" | Act(FR): sent=%ld pos=%ld SW=%04X",
                      (long)act.lastSentSteps, (long)act.actualPos, act.statusWord);
    } else if (act.stopped) {
        Serial.printf(" | Act(FR): STOPPED");
    } else {
        Serial.printf(" | Act(FR): OFFLINE");
    }

    Serial.println();
}

// ============================================================================
// ARDUINO SETUP & LOOP
// ============================================================================
void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== ESP32 Hydrofoil Control (INS + Ultrasonic + LQR + Actuator) ===");

    if (!initCanBus()) {
        Serial.println("[ERR] CAN initialization failed. Check pins/wiring and reboot.");
        while (true) {
            delay(1000);
        }
    }

    initUltra();
    initControl();
    initINS();
    initActuator();
}

void loop() {
    while (Serial.available()) {
        const char c = (char)Serial.read();
        if (c == 's' || c == 'S') {
            stopActuator("paragem pedida no Serial ('s')");
        }
    }

    pollCanBus();
    updateUltra();
    updateControl();
    updateActuator(getControlData().steps[FOIL_FR]);

    const uint32_t now = millis();
    if (now - lastPrintMs >= PRINT_INTERVAL_MS) {
        lastPrintMs = now;
        printTelemetry();
    }
}
