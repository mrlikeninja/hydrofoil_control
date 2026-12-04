#include "send_steps.h"

#include <Arduino.h>
#include <stdlib.h>
#include "can_bus.h"

// =====================================================================
//  PARAMETROS DO ATUADOR NANOTEC CL4-E (CANopen CiA 402)
// =====================================================================
static const uint8_t  NODE      = 1;           // node-ID do CL4-E do foil FR
static const uint8_t  MASTER_ID = 127;         // "node-ID" do ESP32 (heartbeat)

// --- Ritmos ---
static const uint32_t PERIODO_MS = 20;         // envio de alvo ao atuador: 50 Hz

// Limites da posicao enviada (e do driver, 607Dh) e zona morta
static const int32_t POS_LIM_MIN = 1000;
static const int32_t POS_LIM_MAX = 82000;
static const int32_t ZONA_MORTA  = 18;         // so envia alvo novo se mudar >= 1 passo inteiro

// --- Movimento (unidades de fabrica do CL4-E) ---
static const uint32_t VEL_RPM     = 300;       // velocidade de cada movimento (~7,9 mm/s)
static const uint32_t ACCEL_RPMS  = 500;       // aceleracao e desaceleracao [rpm/s]
static const uint32_t QS_DECEL    = 2000;      // desaceleracao do quick stop [rpm/s]
static const int32_t  POS_MIN_INI = -36000;    // limites largos ate o homing acabar
static const int32_t  POS_MAX_INI =  36000;

// --- Homing contra o batente (guia LGA56: maximo 640 mA para o LGA561S20/UQBN) ---
static const uint32_t HOME_MA      = 640;
static const uint32_t RUN_MA       = 1500;     // corrente depois do homing
static const uint32_t HOME_TIMEOUT = 240000;   // ms

// --- Tempos CANopen ---
static const uint32_t SYNC_MS        = 20;     // o driver envia estado + posicao a cada SYNC
static const uint32_t HB_MASTER_MS   = 100;    // heartbeat do ESP32
static const uint16_t HB_DRIVER_MS   = 100;    // heartbeat do driver (1017h)
static const uint16_t HB_CONSUMER_MS = 300;    // o driver reage se o ESP32 se calar 300 ms (1016h)
static const uint32_t DRIVER_MUDO_MS = 400;    // o ESP32 para se o driver se calar
static const uint32_t TPDO_MAX_MS    = 100;    // idade maxima do estado recebido do driver
static const uint32_t SDO_TIMEOUT_MS = 200;

// =====================================================================
//  CANOPEN COB-IDs E CONSTANTES CiA 402
// =====================================================================
static const uint32_t COB_NMT    = 0x000;
static const uint32_t COB_SYNC   = 0x080;
static const uint32_t COB_EMCY   = 0x080 + NODE;
static const uint32_t COB_TPDO1  = 0x180 + NODE;   // driver -> ESP: statusword + posicao real
static const uint32_t COB_RPDO1  = 0x200 + NODE;   // ESP -> driver: controlword
static const uint32_t COB_RPDO2  = 0x300 + NODE;   // ESP -> driver: posicao alvo + velocidade
static const uint32_t COB_SDO_TX = 0x580 + NODE;   // driver -> ESP: resposta SDO
static const uint32_t COB_SDO_RX = 0x600 + NODE;   // ESP -> driver: pedido SDO
static const uint32_t COB_HB     = 0x700 + NODE;   // driver -> ESP: boot-up / heartbeat
static const uint32_t COB_HB_M   = 0x700 + MASTER_ID;

// CiA 402: controlword (6040h) e statusword (6041h)
static const uint16_t CW_SHUTDOWN    = 0x0006;
static const uint16_t CW_SWITCH_ON   = 0x0007;
static const uint16_t CW_ENABLE_OP   = 0x000F;
static const uint16_t CW_MOVE        = 0x003F;   // bit 4 = novo alvo, bit 5 = aplicar ja
static const uint16_t CW_MOVE_BAIXO  = 0x002F;   // o mesmo com o bit 4 a 0 (prepara o flanco seguinte)
static const uint16_t CW_QUICK_STOP  = 0x0002;
static const uint16_t CW_FAULT_RESET = 0x0080;
static const uint16_t SW_MASK        = 0x006F;
static const uint16_t SW_RDY         = 0x0021;
static const uint16_t SW_ON          = 0x0023;
static const uint16_t SW_ENABLED     = 0x0027;
static const uint16_t SW_FAULT       = 0x0008;

// =====================================================================
//  ESTADO INTERNO DO DRIVER
// =====================================================================
static ActuatorData actuator;

static bool     drvBoot = false, drvHbEsperado = false, drvTpdoVisto = false;
static uint8_t  drvNmt = 0xFF;                   // 0x05 = Operational, 0x7F = Pre-Operational
static uint16_t drvSw = 0;
static int32_t  drvPos = 0;
static uint32_t drvHbMs = 0, drvTpdoMs = 0;

// Pedido SDO em curso
static bool     sdoPendente = false, sdoFeito = false, sdoOk = false;
static uint16_t sdoIdx = 0;
static uint8_t  sdoSub = 0;
static uint32_t sdoValor = 0, sdoAbort = 0;

static uint32_t tSync = 0, tHb = 0, tBit4 = 0, tSendMs = 0;
static bool     bit4Pendente = false;
static bool     g_primeiro = true;
static int32_t  g_ultimoEnviado = 0;

static inline void put16(uint8_t *d, uint16_t v) {
    d[0] = (uint8_t)v;
    d[1] = (uint8_t)(v >> 8);
}

static inline void put32(uint8_t *d, uint32_t v) {
    for (int i = 0; i < 4; i++) {
        d[i] = (uint8_t)(v >> (8 * i));
    }
}

static inline uint16_t get16(const uint8_t *d) {
    return (uint16_t)d[0] | ((uint16_t)d[1] << 8);
}

static inline uint32_t get32(const uint8_t *d) {
    return (uint32_t)d[0] |
           ((uint32_t)d[1] << 8) |
           ((uint32_t)d[2] << 16) |
           ((uint32_t)d[3] << 24);
}

static const char *nomeEstado(uint16_t sw) {
    if ((sw & 0x4F) == 0x00) return "Not ready to switch on";
    if ((sw & 0x4F) == 0x40) return "Switch on disabled";
    if ((sw & 0x6F) == 0x21) return "Ready to switch on";
    if ((sw & 0x6F) == 0x23) return "Switched on";
    if ((sw & 0x6F) == 0x27) return "Operation enabled";
    if ((sw & 0x6F) == 0x07) return "Quick stop active";
    if ((sw & 0x4F) == 0x0F) return "Fault reaction active";
    if ((sw & 0x4F) == 0x08) return "Fault";
    return "?";
}

static void nmtSend(uint8_t cmd) {
    const uint8_t d[2] = { cmd, NODE };
    canSendFrame(COB_NMT, d, 2);
}

// Chamar SEMPRE, tambem enquanto se espera: SYNC, heartbeat, rececao.
static void serviceBus() {
    const uint32_t now = millis();
    if (drvBoot && now - tSync >= SYNC_MS) {
        tSync = now;
        canSendFrame(COB_SYNC, nullptr, 0);
    }
    if (drvBoot && now - tHb >= HB_MASTER_MS) {
        tHb = now;
        const uint8_t s = 0x05;
        canSendFrame(COB_HB_M, &s, 1);
    }

    // 5 ms depois de cada alvo, bit 4 de volta a 0 (so com o driver ativo,
    // para nao reativar um driver em quick stop ou fault)
    if (bit4Pendente && now - tBit4 >= 5) {
        bit4Pendente = false;
        if ((drvSw & SW_MASK) == SW_ENABLED) {
            uint8_t d[2];
            put16(d, CW_MOVE_BAIXO);
            canSendFrame(COB_RPDO1, d, 2);
        }
    }

    pollCanBus();
}

static void waitMs(uint32_t ms) {
    const uint32_t t0 = millis();
    while (millis() - t0 < ms) {
        serviceBus();
        delay(1);
    }
}

// --- SDO (ler/escrever um objeto do driver), com espera ---
static bool sdo(uint8_t cs, uint16_t idx, uint8_t sub, uint32_t val, uint32_t *out) {
    sdoIdx = idx;
    sdoSub = sub;
    sdoFeito = false;
    sdoOk = false;
    sdoAbort = 0;
    sdoPendente = true;

    uint8_t d[8] = { cs, (uint8_t)idx, (uint8_t)(idx >> 8), sub, 0, 0, 0, 0 };
    put32(&d[4], val);
    bool enviado = canSendFrame(COB_SDO_RX, d, 8);

    const uint32_t t0 = millis();
    while (enviado && !sdoFeito && millis() - t0 < SDO_TIMEOUT_MS) {
        serviceBus();
        delay(1);
    }
    sdoPendente = false;

    if (!sdoFeito) {
        Serial.printf("  SDO %04X:%02X sem resposta\n", idx, sub);
        return false;
    }
    if (!sdoOk) {
        Serial.printf("  SDO %04X:%02X recusado (abort %08lX)\n", idx, sub, (unsigned long)sdoAbort);
        return false;
    }
    if (out) *out = sdoValor;
    return true;
}

static bool sdoWrite(uint16_t idx, uint8_t sub, uint32_t val, uint8_t len) {
    return sdo(len == 1 ? 0x2F : len == 2 ? 0x2B : 0x23, idx, sub, val, nullptr);
}

static bool sdoRead(uint16_t idx, uint8_t sub, uint32_t &out) {
    return sdo(0x40, idx, sub, 0, &out);
}

// Corrente maxima (2031h) e nominal (6075h), confirmadas por leitura
static bool setCurrentMa(uint32_t ma) {
    uint32_t a = 0, b = 0;
    if (!sdoWrite(0x2031, 0x00, ma, 4) || !sdoWrite(0x6075, 0x00, ma, 4)) return false;
    if (!sdoRead(0x2031, 0x00, a) || !sdoRead(0x203B, 0x01, b)) return false;
    Serial.printf("  [ACT] corrente: %lu mA\n", (unsigned long)a);
    return a == ma && b == ma;
}

// --- Configuracao por SDO (em Pre-Operational; fica em RAM, repete-se a cada arranque) ---
struct SdoItem { uint16_t idx; uint8_t sub; uint32_t val; uint8_t len; };
static const SdoItem CONFIG[] = {
    { 0x1017, 0x00, HB_DRIVER_MS,              2 },   // heartbeat do driver
    { 0x1400, 0x01, 0x80000000u | COB_RPDO1,   4 },   // desligar PDOs antes de os mapear
    { 0x1401, 0x01, 0x80000000u | COB_RPDO2,   4 },
    { 0x1402, 0x01, 0x80000400u + NODE,        4 },   // RPDO3/4 e TPDO2..4 ficam desligados
    { 0x1403, 0x01, 0x80000500u + NODE,        4 },
    { 0x1800, 0x01, 0x80000000u | COB_TPDO1,   4 },
    { 0x1801, 0x01, 0x80000280u + NODE,        4 },
    { 0x1802, 0x01, 0x80000380u + NODE,        4 },
    { 0x1803, 0x01, 0x80000480u + NODE,        4 },
    { 0x1600, 0x00, 0,                         1 },   // RPDO1 = controlword
    { 0x1600, 0x01, 0x60400010,                4 },
    { 0x1600, 0x00, 1,                         1 },
    { 0x1400, 0x02, 0xFF,                      1 },   // aplicado assim que chega
    { 0x1400, 0x01, COB_RPDO1,                 4 },
    { 0x1601, 0x00, 0,                         1 },   // RPDO2 = posicao alvo + velocidade
    { 0x1601, 0x01, 0x607A0020,                4 },
    { 0x1601, 0x02, 0x60810020,                4 },
    { 0x1601, 0x00, 2,                         1 },
    { 0x1401, 0x02, 0xFF,                      1 },
    { 0x1401, 0x01, COB_RPDO2,                 4 },
    { 0x1A00, 0x00, 0,                         1 },   // TPDO1 = statusword + posicao real, a cada SYNC
    { 0x1A00, 0x01, 0x60410010,                4 },
    { 0x1A00, 0x02, 0x60640020,                4 },
    { 0x1A00, 0x00, 2,                         1 },
    { 0x1800, 0x02, 1,                         1 },
    { 0x1800, 0x01, COB_TPDO1,                 4 },
    { 0x6060, 0x00, 1,                         1 },   // modo Profile Position
    { 0x60F2, 0x00, 0x0021,                    2 },   // o driver tambem liberta o bit 4 sozinho
    { 0x607F, 0x00, VEL_RPM,                   4 },   // velocidade maxima
    { 0x6083, 0x00, ACCEL_RPMS,                4 },   // aceleracao
    { 0x6084, 0x00, ACCEL_RPMS,                4 },   // desaceleracao
    { 0x6085, 0x00, QS_DECEL,                  4 },   // desaceleracao do quick stop
    { 0x607D, 0x01, (uint32_t)POS_MIN_INI,     4 },   // limites largos ate ao homing
    { 0x607D, 0x02, (uint32_t)POS_MAX_INI,     4 },
    { 0x1029, 0x01, 0x00,                      1 },   // erro de comunicacao -> Pre-Operational
    { 0x1016, 0x01, ((uint32_t)MASTER_ID << 16) | HB_CONSUMER_MS, 4 },   // vigiar o ESP32
};

static bool esperarEstado(uint16_t want, uint32_t timeoutMs) {
    const uint32_t t0 = millis();
    while (millis() - t0 < timeoutMs) {
        serviceBus();
        if ((drvSw & SW_MASK) == want) return true;
        delay(1);
    }
    return false;
}

// CiA 402: levar o driver a "Operation enabled" (com fault reset se preciso)
static bool ativarDriver() {
    uint32_t v = 0;
    if (!sdoRead(0x6041, 0x00, v)) return false;
    drvSw = (uint16_t)v;
    if (drvSw & SW_FAULT) {                        // fault reset no flanco 0 -> 1 do bit 7
        sdoWrite(0x6040, 0x00, 0x0000, 2);
        waitMs(20);
        sdoWrite(0x6040, 0x00, CW_FAULT_RESET, 2);
        waitMs(100);
    }
    const uint16_t cw[3]   = { CW_SHUTDOWN, CW_SWITCH_ON, CW_ENABLE_OP };
    const uint16_t want[3] = { SW_RDY,      SW_ON,        SW_ENABLED   };
    for (int i = 0; i < 3; i++) {
        if (!sdoWrite(0x6040, 0x00, cw[i], 2) || !esperarEstado(want[i], 1000)) {
            Serial.printf("  [ACT] nao chegou a '%s' (esta em '%s')\n",
                          nomeEstado(want[i]), nomeEstado(drvSw));
            return false;
        }
    }
    return true;
}

// Reset de comunicacao ao driver e espera pelo boot-up (3 s)
static bool esperarDriver() {
    drvBoot = false;
    drvHbEsperado = false;
    drvTpdoVisto = false;
    drvNmt = 0xFF;
    drvSw = 0;

    canClearTxQueue();                             // descartar tramas antigas sem resposta
    nmtSend(0x82);                                 // NMT Reset Communication

    const uint32_t t0 = millis();
    while (!drvBoot && millis() - t0 < 3000) {
        serviceBus();
        delay(1);
    }
    if (drvBoot) waitMs(300);                      // deixar passar um eventual 2.o boot-up
    return drvBoot;
}

// Configurar, NMT Start e ativar
static bool arrancarDriver() {
    for (const SdoItem &c : CONFIG) {
        if (!sdoWrite(c.idx, c.sub, c.val, c.len)) {
            Serial.printf("  [ACT] configuracao falhou em %04X:%02X\n", c.idx, c.sub);
            return false;
        }
        if (c.idx == 0x1017) {
            drvHbEsperado = true;
            drvHbMs = millis();
        }
    }

    nmtSend(0x01);                                 // NMT Start -> Operational
    const uint32_t t0 = millis();
    while ((drvNmt != 0x05 || !drvTpdoVisto) && millis() - t0 < 1000) {
        serviceBus();
        delay(1);
    }
    if (drvNmt != 0x05 || !drvTpdoVisto) {
        Serial.println("  [ACT] o driver nao ficou Operational / sem TPDO");
        return false;
    }
    return ativarDriver();
}

// Homing contra o batente negativo (metodo -17). Exige closed loop (3202h bit 0).
static bool homing() {
    uint32_t v = 0;
    if (!sdoRead(0x3202, 0x00, v)) return false;
    if (!(v & 1)) {
        Serial.println("  [ACT] closed loop desligado (3202h): o homing contra o batente nao pode correr");
        return false;
    }
    if (!setCurrentMa(HOME_MA)) {
        Serial.println("  [ACT] nao consegui limitar a corrente para o homing");
        return false;
    }
    Serial.println("  [ACT] HOMING: o atuador vai encostar ao batente negativo (ate 240 s).");

    bool ok = sdoWrite(0x203A, 0x01, (uint32_t)-70, 4)    // limiar de corrente: 70 % de 2031h
           && sdoWrite(0x203A, 0x02, 200, 4)              // tempo a empurrar o batente [ms]
           && sdoWrite(0x6099, 0x01, 50, 4)               // velocidade de procura
           && sdoWrite(0x6099, 0x02, 10, 4)               // velocidade final
           && sdoWrite(0x609A, 0x00, 500, 4)              // aceleracao
           && sdoWrite(0x6098, 0x00, (uint8_t)(int8_t)-17, 1)   // metodo -17
           && sdoWrite(0x6060, 0x00, 6, 1)                // modo Homing
           && sdoRead(0x6061, 0x00, v) && (uint8_t)v == 6
           && sdoWrite(0x6040, 0x00, CW_ENABLE_OP, 2);

    if (ok) {
        waitMs(50);
        ok = sdoWrite(0x6040, 0x00, 0x001F, 2);           // bit 4 = iniciar
    }

    bool concluido = false;
    const uint32_t t0 = millis();
    while (ok && millis() - t0 < HOME_TIMEOUT) {
        waitMs(100);
        if (!sdoRead(0x6041, 0x00, v)) continue;
        drvSw = (uint16_t)v;
        if (v & (1u << 13)) {
            Serial.println("  [ACT] HOMING: erro (bit 13)");
            break;
        }
        if ((v & (1u << 12)) && (v & (1u << 10))) {
            concluido = true;
            break;
        }
    }

    sdoWrite(0x6040, 0x00, CW_ENABLE_OP, 2);              // largar o bit 4
    sdoWrite(0x6060, 0x00, 1, 1);                         // de volta a Profile Position
    if (!concluido) {
        Serial.println("  [ACT] HOMING nao concluido");
        return false;
    }
    if (sdoRead(0x6064, 0x00, v)) {
        Serial.printf("  [ACT] HOMING concluido, posicao = %ld\n", (long)(int32_t)v);
    }
    sdoWrite(0x607D, 0x01, (uint32_t)POS_LIM_MIN, 4);     // limites de operacao
    sdoWrite(0x607D, 0x02, (uint32_t)POS_LIM_MAX, 4);
    if (!setCurrentMa(RUN_MA)) {
        Serial.println("  [ACT] AVISO: a corrente ficou no valor do homing");
    }
    return true;
}

// Posicao alvo absoluta: RPDO2 (dados) e depois RPDO1 (controlword com o bit 4 a 1)
static bool enviarAlvo(int32_t pos) {
    if (pos < POS_LIM_MIN || pos > POS_LIM_MAX) return false;
    uint8_t d1[2], d2[8];
    if (bit4Pendente) {
        put16(d1, CW_MOVE_BAIXO);
        canSendFrame(COB_RPDO1, d1, 2);
        bit4Pendente = false;
    }
    put32(&d2[0], (uint32_t)pos);
    put32(&d2[4], VEL_RPM);
    put16(d1, CW_MOVE);
    if (!canSendFrame(COB_RPDO2, d2, 8) || !canSendFrame(COB_RPDO1, d1, 2)) {
        return false;
    }
    bit4Pendente = true;
    tBit4 = millis();
    return true;
}

static void quickStop() {
    bit4Pendente = false;
    uint8_t d[2];
    put16(d, CW_QUICK_STOP);
    canSendFrame(COB_RPDO1, d, 2);
}

// O driver esta pronto e a dar sinal de vida? Se nao, *motivo diz porque.
static bool driverOk(const char **motivo) {
    const uint32_t now = millis();
    *motivo = nullptr;
    if (drvNmt != 0x05)                                       *motivo = "driver fora de Operational";
    else if (now - drvTpdoMs > TPDO_MAX_MS)                   *motivo = "sem estado do driver ha mais de 100 ms";
    else if (drvHbEsperado && now - drvHbMs > DRIVER_MUDO_MS) *motivo = "sem heartbeat do driver";
    else if (drvSw & SW_FAULT)                                *motivo = "driver em Fault";
    else if ((drvSw & SW_MASK) != SW_ENABLED)                 *motivo = "driver fora de Operation enabled";
    return *motivo == nullptr;
}

static void syncActuatorSnapshot() {
    actuator.nmtState   = drvNmt;
    actuator.statusWord = drvSw;
    actuator.actualPos  = drvPos;
}

// ============================================================================
// PUBLIC INTERFACE
// ============================================================================
void handleActuatorCanMessage(const twai_message_t &m) {
    if (m.flags & (TWAI_MSG_FLAG_EXTD | TWAI_MSG_FLAG_RTR)) return;

    const uint32_t id = m.identifier;
    const uint8_t *d  = m.data;

    if (id == COB_SDO_TX && m.data_length_code == 8) {            // resposta SDO
        if (!sdoPendente || get16(&d[1]) != sdoIdx || d[3] != sdoSub) return;
        if (d[0] == 0x80)      { sdoOk = false; sdoAbort = get32(&d[4]); }
        else if (d[0] == 0x60) { sdoOk = true; }
        else if ((d[0] & 0xE0) == 0x40 && (d[0] & 0x02)) {
            const uint8_t n = (d[0] & 0x01) ? 4 - ((d[0] >> 2) & 0x03) : 4;
            sdoValor = 0;
            for (uint8_t i = 0; i < n; i++) sdoValor |= (uint32_t)d[4 + i] << (8 * i);
            sdoOk = true;
        }
        else { sdoOk = false; sdoAbort = 0; }
        sdoFeito = true;
    } else if (id == COB_TPDO1 && m.data_length_code >= 6) {      // statusword + posicao real
        drvSw = get16(&d[0]);
        drvPos = (int32_t)get32(&d[2]);
        drvTpdoMs = millis();
        drvTpdoVisto = true;
        syncActuatorSnapshot();
    } else if (id == COB_HB && m.data_length_code >= 1) {         // boot-up / heartbeat
        drvNmt = d[0] & 0x7F;
        drvHbMs = millis();
        if (drvNmt == 0x00) {
            drvBoot = true;
            Serial.println("  [ACT] CAN: boot-up do driver");
        }
        syncActuatorSnapshot();
    } else if (id == COB_EMCY && m.data_length_code >= 3) {       // erro do driver
        Serial.printf("  [ACT] EMCY do driver: codigo %04X%s\n", get16(&d[0]),
                      get16(&d[0]) == 0x8130 ? " (deixou de ouvir o heartbeat do ESP32)" : "");
    }
}

void stopActuator(const char *reason) {
    if (actuator.stopped) return;
    actuator.stopped    = true;
    actuator.online     = false;
    actuator.stopReason = reason;
    quickStop();
    Serial.printf("[%lu ms] [ACT] PARADO: %s. Atuador em quick stop.\n",
                  (unsigned long)millis(), reason ? reason : "motivo desconhecido");
}

bool initActuator() {
    actuator = ActuatorData{};
    g_primeiro = true;
    g_ultimoEnviado = 0;
    tSync = millis();
    tHb = millis();
    tSendMs = millis();

    if (!initCanBus()) {
        actuator.stopReason = "CAN init falhou";
        return false;
    }

    Serial.printf("[ACT] A procurar driver Nanotec CL4-E (NODE=%u)...\n", NODE);
    if (!esperarDriver()) {
        Serial.println("[ACT] Sem resposta do driver (alimentacao / cabo CAN / bitrate?). A continuar sem atuador.");
        actuator.stopReason = "driver sem resposta no arranque";
        return false;
    }
    if (!arrancarDriver()) {
        stopActuator("arranque do driver falhou");
        return false;
    }
    if (!homing()) {
        stopActuator("homing falhou");
        return false;
    }

    actuator.online     = true;
    actuator.stopped    = false;
    actuator.stopReason = nullptr;
    syncActuatorSnapshot();
    tSendMs = millis();

    Serial.println("[ACT] Driver pronto e homologado. 's' + Enter = quick stop.");
    return true;
}

void updateActuator(int32_t targetSteps) {
    if (!actuator.online || actuator.stopped) {
        return;
    }

    serviceBus();

    const char *motivo = nullptr;
    if (!driverOk(&motivo)) {
        stopActuator(motivo);
        return;
    }

    const uint32_t now = millis();
    if (now - tSendMs < PERIODO_MS) {
        return;
    }
    tSendMs = now;

    int32_t clamped = targetSteps;
    if (clamped < POS_LIM_MIN) clamped = POS_LIM_MIN;
    if (clamped > POS_LIM_MAX) clamped = POS_LIM_MAX;

    if (g_primeiro || labs((long)(clamped - g_ultimoEnviado)) >= ZONA_MORTA) {
        if (enviarAlvo(clamped)) {
            g_ultimoEnviado = clamped;
            g_primeiro = false;
            actuator.lastSentSteps = clamped;
        }
    }
}

const ActuatorData &getActuatorData() {
    return actuator;
}
