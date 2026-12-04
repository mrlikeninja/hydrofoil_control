#pragma once

#include <stdint.h>

// ============================================================================
// DECODED INS STATE
// ============================================================================
struct InsData {
    uint32_t statusRaw   = 0;
    bool filterValid     = false;
    bool gnssFix         = false;
    bool hasStatus       = false;

    float rollDeg        = 0.0f;
    float pitchDeg       = 0.0f;
    float yawDeg         = 0.0f;
    bool hasEuler        = false;
    bool hasDirectEuler  = false;

    float gyrX           = 0.0f;
    float gyrY           = 0.0f;
    float gyrZ           = 0.0f;
    float gyrMod         = 0.0f;
    bool hasGyro         = false;

    float accX           = 0.0f;
    float accY           = 0.0f;
    float accZ           = 0.0f;
    float accMod         = 0.0f;
    bool hasAccel        = false;

    float velN           = 0.0f;
    float velE           = 0.0f;
    float velD           = 0.0f;
    float velMod3D       = 0.0f;
    float velSOG2D       = 0.0f;
    bool hasVel          = false;

    uint32_t rxFrames    = 0;
};

// Initializes CAN/TWAI for the Xsens INS and verifies initial bus traffic.
bool initINS();

// Polls incoming CAN frames, decodes INS messages, and performs periodic CAN recovery.
void updateINS();

// Returns the latest decoded INS telemetry snapshot.
const InsData &getInsData();

// Queries TWAI controller state and error counters for diagnostics.
bool getInsCanStatus(int &state, uint32_t &rxErr, uint32_t &txErr);
