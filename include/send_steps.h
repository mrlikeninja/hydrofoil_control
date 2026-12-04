#pragma once

#include <stdint.h>
#include "driver/twai.h"

// ============================================================================
// NANOTEC CL4-E ACTUATOR STATE
// ============================================================================
struct ActuatorData {
    bool     online          = false;  // driver responded & passed startup + homing
    bool     stopped         = false;  // latched in quick stop / fault
    uint8_t  nmtState        = 0xFF;   // 0x05 = Operational, 0x7F = Pre-Operational
    uint16_t statusWord      = 0;      // CiA 402 statusword (6041h)
    int32_t  actualPos       = 0;      // actual encoder/motor position (6064h)
    int32_t  lastSentSteps   = 0;      // last target steps sent via RPDO2
    const char *stopReason   = nullptr;
};

// Initializes the Nanotec CL4-E actuator over CANopen (config, enable, homing).
// Returns false if the driver is offline or startup/homing fails (non-fatal to telemetry).
bool initActuator();

// Services CANopen SYNC/heartbeat/bit-4 timing, monitors driver health, and sends
// targetSteps via RPDO2+RPDO1 at 50 Hz when outside the deadband.
void updateActuator(int32_t targetSteps);

// Commands an immediate CiA 402 quick stop and latches the actuator stopped.
void stopActuator(const char *reason);

// Decodes a received CAN frame if it belongs to the Nanotec CL4-E node.
void handleActuatorCanMessage(const twai_message_t &msg);

// Returns the latest actuator status snapshot.
const ActuatorData &getActuatorData();
