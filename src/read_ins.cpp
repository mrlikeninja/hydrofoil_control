#include "read_ins.h"

#include <Arduino.h>
#include <math.h>
#include "driver/twai.h"
#include "driver/gpio.h"

// ============================================================================
// INS CAN CONFIGURATION
// ============================================================================
// Match this to your Xsens INS CAN bitrate: 250, 500, or 1000 (kbps)
#define CAN_BITRATE_KBPS 250

// Default pins (safe alternatives: TX=21/RX=22, TX=17/RX=16, TX=26/RX=27)
static gpio_num_t CAN_TX_PIN = GPIO_NUM_5;
static gpio_num_t CAN_RX_PIN = GPIO_NUM_4;

// Set to true to automatically swap TX/RX if INS signal is detected on TX pin
static const bool AUTO_FIX_SWAPPED_PINS = true;

// ============================================================================
// XSENS MTi CAN IDs (11-bit Standard IDs)
// ============================================================================
static const uint32_t ID_STATUS_WORD  = 0x011;
static const uint32_t ID_QUATERNION   = 0x021;
static const uint32_t ID_EULER_ALT    = 0x022;
static const uint32_t ID_RATE_OF_TURN = 0x032;
static const uint32_t ID_ACCELERATION = 0x034;
static const uint32_t ID_VELOCITY_XYZ = 0x076;
static const uint32_t ID_EULER        = 0x422;

static InsData ins;
static uint32_t lastRecoveryCheckMs = 0;

// ============================================================================
// BIG-ENDIAN HELPERS (Xsens XCDI CAN uses Motorola / Big-Endian)
// ============================================================================
static inline int16_t decodeInt16BE(const uint8_t *b, uint8_t offset) {
    return (int16_t)(((uint16_t)b[offset] << 8) | (uint16_t)b[offset + 1]);
}

static inline uint32_t decodeUint32BE(const uint8_t *b, uint8_t offset) {
    return ((uint32_t)b[offset] << 24) |
           ((uint32_t)b[offset + 1] << 16) |
           ((uint32_t)b[offset + 2] << 8) |
           ((uint32_t)b[offset + 3]);
}

static void quaternionToEulerDeg(float q0, float q1, float q2, float q3,
                                 float &roll, float &pitch, float &yaw) {
    const float RAD2DEG = 180.0f / PI;

    float sinrCosp = 2.0f * (q0 * q1 + q2 * q3);
    float cosrCosp = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
    roll = atan2f(sinrCosp, cosrCosp) * RAD2DEG;

    float sinp = 2.0f * (q0 * q2 - q3 * q1);
    if (fabsf(sinp) >= 1.0f) {
        pitch = copysignf(90.0f, sinp);
    } else {
        pitch = asinf(sinp) * RAD2DEG;
    }

    float sinyCosp = 2.0f * (q0 * q3 + q1 * q2);
    float cosyCosp = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
    yaw = atan2f(sinyCosp, cosyCosp) * RAD2DEG;
}

// ============================================================================
// PIN VERIFICATION (CAPABILITY + PASSIVE BUS ACTIVITY / SWAP CHECK)
// ============================================================================
static bool verifyCanPins(gpio_num_t &txPin, gpio_num_t &rxPin) {
    Serial.printf("[PIN-CHECK] Testing TX=GPIO%d, RX=GPIO%d...\n", (int)txPin, (int)rxPin);

    if (txPin == rxPin) {
        Serial.println("[PIN-CHECK] ERROR: TX and RX cannot be the same pin.");
        return false;
    }
    if (!GPIO_IS_VALID_OUTPUT_GPIO(txPin)) {
        Serial.printf("[PIN-CHECK] ERROR: GPIO%d cannot be used as TX (input-only or invalid).\n", (int)txPin);
        return false;
    }
    if (!GPIO_IS_VALID_GPIO(rxPin)) {
        Serial.printf("[PIN-CHECK] ERROR: GPIO%d is not a valid GPIO for RX.\n", (int)rxPin);
        return false;
    }

    // Safely sample both pins as INPUT (no driving) for 300 ms to see where
    // the transceiver's RXD output is toggling from Xsens INS frames.
    pinMode((int)txPin, INPUT);
    pinMode((int)rxPin, INPUT);

    uint32_t txEdges = 0, rxEdges = 0;
    int lastTx = digitalRead((int)txPin);
    int lastRx = digitalRead((int)rxPin);

    uint32_t startUs = micros();
    while ((micros() - startUs) < 300000UL) {
        int curTx = digitalRead((int)txPin);
        int curRx = digitalRead((int)rxPin);
        if (curTx != lastTx) { txEdges++; lastTx = curTx; }
        if (curRx != lastRx) { rxEdges++; lastRx = curRx; }
    }

    Serial.printf("[PIN-CHECK] 300ms edge count -> GPIO%d (TX)=%lu, GPIO%d (RX)=%lu\n",
                  (int)txPin, (unsigned long)txEdges,
                  (int)rxPin, (unsigned long)rxEdges);

    if (rxEdges > 5 && txEdges <= 2) {
        Serial.printf("[PIN-CHECK] OK: Active CAN signal detected on RX=GPIO%d.\n", (int)rxPin);
        return true;
    }

    if (txEdges > 5 && rxEdges <= 2) {
        Serial.printf("[PIN-CHECK] WARNING: CAN signal detected on GPIO%d (currently TX), not GPIO%d (RX)!\n",
                      (int)txPin, (int)rxPin);
        if (AUTO_FIX_SWAPPED_PINS && GPIO_IS_VALID_OUTPUT_GPIO(rxPin)) {
            gpio_num_t tmp = txPin;
            txPin = rxPin;
            rxPin = tmp;
            Serial.printf("[PIN-CHECK] Auto-swapped pins -> now TX=GPIO%d, RX=GPIO%d.\n",
                          (int)txPin, (int)rxPin);
            return true;
        }
        Serial.println("[PIN-CHECK] Swap TX/RX wires or change CAN_TX_PIN / CAN_RX_PIN.");
        return false;
    }

    if (rxEdges == 0 && txEdges == 0) {
        Serial.println("[PIN-CHECK] WARNING: No edges on GPIO4 or GPIO5.");
        Serial.println("            Possible causes: Xsens INS is off, transceiver unpowered, or wired to other pins.");
        Serial.println("            Continuing with TWAI init anyway...");
    }

    return true;
}

// ============================================================================
// CAN (TWAI) INITIALIZATION, VERIFICATION & BUS-OFF RECOVERY
// ============================================================================
static bool initCAN() {
    if (!verifyCanPins(CAN_TX_PIN, CAN_RX_PIN)) {
        return false;
    }

    twai_general_config_t g_config =
        TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
    g_config.rx_queue_len = 64;
    g_config.tx_queue_len = 8;

#if CAN_BITRATE_KBPS == 250
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_250KBITS();
#elif CAN_BITRATE_KBPS == 500
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
#elif CAN_BITRATE_KBPS == 1000
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_1MBITS();
#else
    #error "Unsupported CAN_BITRATE_KBPS. Use 250, 500, or 1000."
#endif

    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    esp_err_t err = twai_driver_install(&g_config, &t_config, &f_config);
    if (err != ESP_OK) {
        Serial.printf("[CAN] twai_driver_install failed: %s\n", esp_err_to_name(err));
        return false;
    }

    err = twai_start();
    if (err != ESP_OK) {
        Serial.printf("[CAN] twai_start failed: %s\n", esp_err_to_name(err));
        return false;
    }

    Serial.printf("[CAN] TWAI started (TX=GPIO%d, RX=GPIO%d, %d kbps, NORMAL mode)\n",
                  (int)CAN_TX_PIN, (int)CAN_RX_PIN, CAN_BITRATE_KBPS);
    return true;
}

static void verifyCanBusTraffic() {
    Serial.println("[CAN] Verifying live CAN frame reception for up to 1.5s...");
    uint32_t start = millis();
    twai_message_t msg;
    while (millis() - start < 1500) {
        if (twai_receive(&msg, pdMS_TO_TICKS(50)) == ESP_OK) {
            Serial.printf("[CAN] Verified! First frame received: ID=0x%03lX, DLC=%u\n",
                          (unsigned long)msg.identifier, msg.data_length_code);
            return;
        }
    }

    twai_status_info_t st;
    twai_get_status_info(&st);
    Serial.printf("[CAN] No valid frames decoded in 1.5s (state=%d, rx_err=%lu, tx_err=%lu).\n",
                  (int)st.state, (unsigned long)st.rx_error_counter, (unsigned long)st.tx_error_counter);
    Serial.println("      Check CAN_BITRATE_KBPS, 120-ohm termination, and CAN_H/CAN_L polarity.");
}

static void checkCANHealth() {
    twai_status_info_t status;
    if (twai_get_status_info(&status) != ESP_OK) return;

    if (status.state == TWAI_STATE_BUS_OFF) {
        Serial.println("[CAN] BUS_OFF detected -> initiating recovery...");
        twai_initiate_recovery();
    } else if (status.state == TWAI_STATE_STOPPED) {
        Serial.println("[CAN] Controller stopped -> restarting TWAI...");
        twai_start();
    }
}

// ============================================================================
// XSENS CAN FRAME DECODER
// ============================================================================
static void handleCANMessage(const twai_message_t &msg) {
    if (msg.flags & TWAI_MSG_FLAG_RTR) return;

    const uint32_t id = msg.identifier;
    const uint8_t len = msg.data_length_code;
    const uint8_t *d  = msg.data;
    ins.rxFrames++;

    switch (id) {
    case ID_STATUS_WORD: {
        if (len >= 4) {
            ins.statusRaw   = decodeUint32BE(d, 0);
            ins.filterValid = (ins.statusRaw & (1UL << 1)) != 0;
            ins.gnssFix     = (ins.statusRaw & (1UL << 2)) != 0;
            ins.hasStatus   = true;
        }
        break;
    }

    case ID_EULER:
    case ID_EULER_ALT: {
        if (len >= 6) {
            const float SCALE_EULER = 1.0f / 128.0f; // 2^-7 deg
            ins.rollDeg        = decodeInt16BE(d, 0) * SCALE_EULER;
            ins.pitchDeg       = decodeInt16BE(d, 2) * SCALE_EULER;
            ins.yawDeg         = decodeInt16BE(d, 4) * SCALE_EULER;
            ins.hasEuler       = true;
            ins.hasDirectEuler = true;
        }
        break;
    }

    case ID_QUATERNION: {
        if (len >= 8 && !ins.hasDirectEuler) {
            const float SCALE_Q = 1.0f / 32767.0f;
            float q0 = decodeInt16BE(d, 0) * SCALE_Q;
            float q1 = decodeInt16BE(d, 2) * SCALE_Q;
            float q2 = decodeInt16BE(d, 4) * SCALE_Q;
            float q3 = decodeInt16BE(d, 6) * SCALE_Q;
            quaternionToEulerDeg(q0, q1, q2, q3, ins.rollDeg, ins.pitchDeg, ins.yawDeg);
            ins.hasEuler = true;
        }
        break;
    }

    case ID_RATE_OF_TURN: {
        if (len >= 6) {
            const float SCALE_GYR = 1.0f / 512.0f; // 2^-9 rad/s
            ins.gyrX    = decodeInt16BE(d, 0) * SCALE_GYR;
            ins.gyrY    = decodeInt16BE(d, 2) * SCALE_GYR;
            ins.gyrZ    = decodeInt16BE(d, 4) * SCALE_GYR;
            ins.gyrMod  = sqrtf(ins.gyrX * ins.gyrX + ins.gyrY * ins.gyrY + ins.gyrZ * ins.gyrZ);
            ins.hasGyro = true;
        }
        break;
    }

    case ID_ACCELERATION: {
        if (len >= 6) {
            const float SCALE_ACC = 1.0f / 256.0f; // 2^-8 m/s^2
            ins.accX     = decodeInt16BE(d, 0) * SCALE_ACC;
            ins.accY     = decodeInt16BE(d, 2) * SCALE_ACC;
            ins.accZ     = decodeInt16BE(d, 4) * SCALE_ACC;
            ins.accMod   = sqrtf(ins.accX * ins.accX + ins.accY * ins.accY + ins.accZ * ins.accZ);
            ins.hasAccel = true;
        }
        break;
    }

    case ID_VELOCITY_XYZ: {
        if (len >= 6) {
            const float SCALE_VEL = 1.0f / 64.0f; // 2^-6 m/s
            ins.velN     = decodeInt16BE(d, 0) * SCALE_VEL;
            ins.velE     = decodeInt16BE(d, 2) * SCALE_VEL;
            ins.velD     = decodeInt16BE(d, 4) * SCALE_VEL;
            ins.velSOG2D = sqrtf(ins.velN * ins.velN + ins.velE * ins.velE);
            ins.velMod3D = sqrtf(ins.velN * ins.velN + ins.velE * ins.velE + ins.velD * ins.velD);
            ins.hasVel   = true;
        }
        break;
    }

    default:
        break;
    }
}

// ============================================================================
// PUBLIC INTERFACE
// ============================================================================
bool initINS() {
    if (!initCAN()) {
        return false;
    }

    verifyCanBusTraffic();
    return true;
}

void updateINS() {
    twai_message_t msg;
    while (twai_receive(&msg, 0) == ESP_OK) {
        handleCANMessage(msg);
    }

    const uint32_t now = millis();
    if (now - lastRecoveryCheckMs >= 1000) {
        lastRecoveryCheckMs = now;
        checkCANHealth();
    }
}

const InsData &getInsData() {
    return ins;
}

bool getInsCanStatus(int &state, uint32_t &rxErr, uint32_t &txErr) {
    twai_status_info_t st;
    if (twai_get_status_info(&st) != ESP_OK) {
        return false;
    }
    state = (int)st.state;
    rxErr = st.rx_error_counter;
    txErr = st.tx_error_counter;
    return true;
}
