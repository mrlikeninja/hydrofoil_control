#include "can_bus.h"

#include <Arduino.h>
#include "driver/gpio.h"
#include "read_ins.h"
#include "send_steps.h"

// ============================================================================
// SHARED CAN (TWAI) CONFIGURATION
// ============================================================================
// IMPORTANT: Both the Xsens INS and the Nanotec CL4-E actuator driver must be
// configured to the same CAN bitrate: 250, 500, or 1000 (kbps).
#define CAN_BITRATE_KBPS 250

// Default pins (safe alternatives: TX=21/RX=22, TX=17/RX=16, TX=26/RX=27)
static gpio_num_t CAN_TX_PIN = GPIO_NUM_5;
static gpio_num_t CAN_RX_PIN = GPIO_NUM_4;

// Set to true to automatically swap TX/RX if CAN signal is detected on TX pin
static const bool AUTO_FIX_SWAPPED_PINS = true;

static bool canInitialized = false;
static uint32_t lastRecoveryCheckMs = 0;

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
    // the transceiver's RXD output is toggling from CAN bus frames.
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
        Serial.printf("[PIN-CHECK] WARNING: No edges on GPIO%d or GPIO%d.\n", (int)txPin, (int)rxPin);
        Serial.println("            Possible causes: CAN nodes off, transceiver unpowered, or wired to other pins.");
        Serial.println("            Continuing with TWAI init anyway...");
    }

    return true;
}

static void checkCanHealth() {
    uint32_t alerts = 0;
    if (twai_read_alerts(&alerts, 0) == ESP_OK) {
        if (alerts & TWAI_ALERT_BUS_OFF) {
            Serial.println("[CAN] BUS_OFF alert -> initiating recovery...");
            twai_initiate_recovery();
        }
        if (alerts & TWAI_ALERT_BUS_RECOVERED) {
            Serial.println("[CAN] Bus recovered -> restarting TWAI...");
            twai_start();
        }
    }

    const uint32_t now = millis();
    if (now - lastRecoveryCheckMs < 1000) {
        return;
    }
    lastRecoveryCheckMs = now;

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
// PUBLIC INTERFACE
// ============================================================================
bool initCanBus() {
    if (canInitialized) {
        return true;
    }

    if (!verifyCanPins(CAN_TX_PIN, CAN_RX_PIN)) {
        return false;
    }

    twai_general_config_t g_config =
        TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
    g_config.rx_queue_len   = 64;
    g_config.tx_queue_len   = 16;
    g_config.alerts_enabled = TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED;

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

    canInitialized = true;
    Serial.printf("[CAN] TWAI started (TX=GPIO%d, RX=GPIO%d, %d kbps, NORMAL mode)\n",
                  (int)CAN_TX_PIN, (int)CAN_RX_PIN, CAN_BITRATE_KBPS);
    return true;
}

void pollCanBus() {
    if (!canInitialized) {
        return;
    }

    twai_message_t msg;
    while (twai_receive(&msg, 0) == ESP_OK) {
        handleInsCanMessage(msg);
        handleActuatorCanMessage(msg);
    }

    checkCanHealth();
}

bool canSendFrame(uint32_t id, const uint8_t *data, uint8_t len) {
    if (!canInitialized) {
        return false;
    }

    twai_message_t m = {};
    m.identifier       = id;
    m.data_length_code = len;
    for (uint8_t i = 0; i < len && i < 8; i++) {
        m.data[i] = data[i];
    }
    return twai_transmit(&m, 0) == ESP_OK;
}

void canClearTxQueue() {
    if (canInitialized) {
        twai_clear_transmit_queue();
    }
}

bool getCanBusStatus(int &state, uint32_t &rxErr, uint32_t &txErr) {
    if (!canInitialized) {
        return false;
    }

    twai_status_info_t st;
    if (twai_get_status_info(&st) != ESP_OK) {
        return false;
    }
    state = (int)st.state;
    rxErr = st.rx_error_counter;
    txErr = st.tx_error_counter;
    return true;
}
