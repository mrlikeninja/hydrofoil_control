#include "read_ultra.h"

#include <Arduino.h>

// ============================================================================
// ULTRASONIC SENSOR CONFIGURATION (heave / altura a agua)
// ============================================================================
static const float R1_OHM           = 22000.0f;  // Divisor resistivo em Ohm (22 kOhm)
static const float R2_OHM           = 10000.0f;  // Divisor resistivo em Ohm (10 kOhm)
static const float DISTANCIA_MIN_MM = 150.0f;    // Zona morta: 150 mm (0 V)
static const float DISTANCIA_MAX_MM = 1300.0f;   // Alcance maximo: 1300 mm (10 V)
static const int   NUM_AMOSTRAS     = 20;        // Media movel nao-bloqueante (20 ticks @ 100 Hz = 200 ms)

// Altura nominal de voo (m): heave_m = distancia_m - HEAVE_NOMINAL_M
// (ex.: 0.50 m -> heave = 0 quando o casco esta a 50 cm da agua)
static const float HEAVE_NOMINAL_M  = 0.50f;     // TODO: ajustar a altura de voo alvo do barco

static const int      PINO_SENSOR             = 34; // ADC1_CH6 (input-only) para sensor ultrassonico
static const uint32_t ULTRA_SAMPLE_INTERVAL_MS = 10; // 100 Hz

// ============================================================================
// STATE
// ============================================================================
static UltraData ultra;
static float     g_manual_heave_m          = 0.0f;
static bool      g_heave_override          = false;
static float     g_ultra_buf[NUM_AMOSTRAS] = { 0 };
static int       g_ultra_idx               = 0;
static int       g_ultra_count             = 0;
static float     g_ultra_sum               = 0.0f;
static uint32_t  lastSampleMs              = 0;

static inline float clampf(float val, float lo, float hi) {
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

// ============================================================================
// PUBLIC INTERFACE
// ============================================================================
void initUltra() {
    pinMode(PINO_SENSOR, INPUT);
    ultra.distM          = HEAVE_NOMINAL_M;
    ultra.heaveM         = 0.0f;
    ultra.overrideActive = false;
    ultra.hasSample      = false;
}

// Atualiza a media movel do ultrassonico com 1 leitura ADC por ciclo (0 ms delay!)
float readHeave() {
    ultra.overrideActive = g_heave_override;

    if (g_heave_override) {
        ultra.heaveM    = g_manual_heave_m;
        ultra.distM     = HEAVE_NOMINAL_M + g_manual_heave_m;
        ultra.hasSample = true;
        return ultra.heaveM;
    }

    float tensaoPinoESP = analogReadMilliVolts(PINO_SENSOR) / 1000.0f;

    if (g_ultra_count < NUM_AMOSTRAS) {
        g_ultra_buf[g_ultra_idx] = tensaoPinoESP;
        g_ultra_sum += tensaoPinoESP;
        g_ultra_count++;
    } else {
        g_ultra_sum -= g_ultra_buf[g_ultra_idx];
        g_ultra_buf[g_ultra_idx] = tensaoPinoESP;
        g_ultra_sum += tensaoPinoESP;
    }
    g_ultra_idx = (g_ultra_idx + 1) % NUM_AMOSTRAS;

    float tensaoMedia  = g_ultra_sum / (float)g_ultra_count;
    float tensaoSensor = tensaoMedia * ((R1_OHM + R2_OHM) / R2_OHM);
    tensaoSensor       = clampf(tensaoSensor, 0.0f, 10.0f);

    float distanciaMM = DISTANCIA_MIN_MM + (tensaoSensor / 10.0f) * (DISTANCIA_MAX_MM - DISTANCIA_MIN_MM);

    ultra.rawPinVoltageV = tensaoPinoESP;
    ultra.sensorVoltageV = tensaoSensor;
    ultra.distM          = distanciaMM / 1000.0f;
    ultra.heaveM         = ultra.distM - HEAVE_NOMINAL_M;
    ultra.hasSample      = true;

    return ultra.heaveM;
}

void updateUltra() {
    const uint32_t now = millis();
    if (!ultra.hasSample || (now - lastSampleMs >= ULTRA_SAMPLE_INTERVAL_MS)) {
        lastSampleMs = now;
        readHeave();
    }
}

void setHeaveOverride(bool enable, float manualHeaveM) {
    g_heave_override = enable;
    g_manual_heave_m = manualHeaveM;
}

const UltraData &getUltraData() {
    return ultra;
}
