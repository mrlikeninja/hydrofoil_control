#pragma once

#include <stdint.h>

// ============================================================================
// DECODED ULTRASONIC SENSOR STATE
// ============================================================================
struct UltraData {
    float rawPinVoltageV = 0.0f;
    float sensorVoltageV = 0.0f;
    float distM          = 0.0f;
    float heaveM         = 0.0f;
    bool  overrideActive = false;
    bool  hasSample      = false;
};

// Initializes the ultrasonic sensor ADC pin.
void initUltra();

// Non-blocking periodic ultrasonic update (100 Hz moving average).
void updateUltra();

// Samples the ultrasonic ADC once, updates the moving average, and returns heave (m).
float readHeave();

// Enables or disables manual heave override (e.g. from Serial command).
void setHeaveOverride(bool enable, float manualHeaveM = 0.0f);

// Returns the latest ultrasonic sensor telemetry snapshot.
const UltraData &getUltraData();
