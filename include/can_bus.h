#pragma once

#include <stdint.h>
#include "driver/twai.h"

// Initializes the shared ESP32 TWAI (CAN) driver and verifies TX/RX pins.
bool initCanBus();

// Drains received CAN frames, dispatches them to INS and actuator handlers,
// and services TWAI bus-off/stopped recovery.
void pollCanBus();

// Sends a standard 11-bit CAN frame without blocking (timeout = 0).
bool canSendFrame(uint32_t id, const uint8_t *data, uint8_t len);

// Clears any queued outbound CAN frames.
void canClearTxQueue();

// Queries TWAI controller state and error counters.
bool getCanBusStatus(int &state, uint32_t &rxErr, uint32_t &txErr);
