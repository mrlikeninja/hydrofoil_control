#pragma once

#include <stdint.h>

enum FoilIndex {
    FOIL_FL = 0,
    FOIL_FR = 1,
    FOIL_R  = 2
};

// ============================================================================
// HYDROFOIL CONTROL OUTPUT STATE
// ============================================================================
struct ControlData {
    float   alphaDeg[3] = { 0.0f, 0.0f, 0.0f };     // { FL, FR, R } [deg]
    int32_t steps[3]    = { 27521, 27521, 27521 };  // { FL, FR, R } actuator target steps
    float   usedVelMs   = 0.0f;
    float   rampedVelMs = 0.0f;
    bool    updated     = false;
};

// Initializes control state and verifies angle-to-step conversion table.
void initControl();

// Runs one LQR + heave + actuator-step conversion cycle (non-blocking, 100 Hz).
void updateControl();

// Returns the latest computed angles and actuator step targets.
const ControlData &getControlData();
