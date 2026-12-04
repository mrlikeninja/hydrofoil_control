#include "read_ins.h"

#include <Arduino.h>
#include <math.h>
#include "can_bus.h"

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

static void verifyInsBusTraffic() {
    Serial.println("[INS] Verifying live Xsens CAN reception for up to 1.5s...");
    const uint32_t start = millis();
    while (millis() - start < 1500) {
        pollCanBus();
        if (ins.rxFrames > 0) {
            Serial.printf("[INS] Verified! Receiving Xsens frames (rxFrames=%lu).\n",
                          (unsigned long)ins.rxFrames);
            return;
        }
        delay(10);
    }

    int state = 0;
    uint32_t rxErr = 0, txErr = 0;
    getCanBusStatus(state, rxErr, txErr);
    Serial.printf("[INS] No Xsens frames decoded in 1.5s (state=%d, rx_err=%lu, tx_err=%lu).\n",
                  state, (unsigned long)rxErr, (unsigned long)txErr);
    Serial.println("      Check CAN_BITRATE_KBPS, 120-ohm termination, and CAN_H/CAN_L polarity.");
}

// ============================================================================
// XSENS CAN FRAME DECODER
// ============================================================================
void handleInsCanMessage(const twai_message_t &msg) {
    if (msg.flags & (TWAI_MSG_FLAG_EXTD | TWAI_MSG_FLAG_RTR)) return;

    const uint32_t id = msg.identifier;
    const uint8_t len = msg.data_length_code;
    const uint8_t *d  = msg.data;

    switch (id) {
    case ID_STATUS_WORD: {
        ins.rxFrames++;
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
        ins.rxFrames++;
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
        ins.rxFrames++;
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
        ins.rxFrames++;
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
        ins.rxFrames++;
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
        ins.rxFrames++;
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
    if (!initCanBus()) {
        return false;
    }

    verifyInsBusTraffic();
    return true;
}

void updateINS() {
    pollCanBus();
}

const InsData &getInsData() {
    return ins;
}

bool getInsCanStatus(int &state, uint32_t &rxErr, uint32_t &txErr) {
    return getCanBusStatus(state, rxErr, txErr);
}
