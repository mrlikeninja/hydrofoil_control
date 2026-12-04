#include "control_logic.h"

#include <Arduino.h>
#include <math.h>
#include "read_ins.h"
#include "read_ultra.h"

// =====================================================================
//  3. CONTROLO LQR — algoritmo do controlo_foil.c, sem alteracoes.
//     Estado x = {phi, phidot, theta, thetadot} (rad, rad/s); u = -K*x.
//     phidot/thetadot vem diretamente dos sensores; a rampa de velocidade
//     e aplicada antes de selectK().
// =====================================================================
static const float DEG2RAD = 3.14159265f / 180.0f;
static const float RAD2DEG = 180.0f / 3.14159265f;

static const float ALPHA_TRIM[3]  = { 0.0f, 0.0f, 0.0f };   // { FL, FR, R } [graus]
static const float ALPHA_MIN_DEG  = -2.0f;                  // saturacao do controlo
static const float ALPHA_MAX_DEG  = 10.0f;
static const float ALPHA_MAX_DIFF =  8.5f;                  // diferenca maxima FL-FR
static const float HEAVE_MIN      = -4.0f;                  // metros (ajustar a unidade real)
static const float HEAVE_MAX      =  6.0f;
static const float K_HEAVE        =  0.3f;                  // graus por metro de desvio
static const float HEAVE_MAX_CORR =  2.0f;                  // graus
static const float V_RAMP_RATE    =  1.5f;                  // m/s por segundo
static const float V_FALLBACK_MS  =  6.5f;                  // fallback quando nao ha 0x076 (velocidade INS)

static const uint32_t CONTROL_INTERVAL_MS = 10;             // 100 Hz

// Parametros da conversao angulo -> posicao (steps) do atuador linear
// Calibrados para reproduzir: alpha -2 -> 22452, 0 -> 27521, 10 -> 52620, 12 -> 57548
// TODO: confirmar constantes mecanicas reais do atuador caso mudem no hardware final
static const float   ALPHA_CONV_MIN = -2.0f;
static const float   ALPHA_CONV_MAX = 12.0f;
static const float   BRACO_MM       = 72.564f;
static const float   OFFSET_MM      = 3.3605f;
static const float   MM_POR_UNIDADE = 0.0005f;
static const int32_t POS_MEIO       = 40000;
static const int32_t SENTIDO        = 1;
static const int32_t POS_LIM_MIN    = 0;
static const int32_t POS_LIM_MAX    = 80000;

// Matrizes K do MATLAB (PLACEHOLDER no original: substituir pelas reais).
// Colunas { K_phi, K_phidot, K_theta, K_thetadot }; linhas { FL, FR, R }.
// K para v =  1 m/s //
static const float K_v1[3][4] = {
    {    0.609576f,    2.688641f,   -0.601291f,   -2.819947f },
    {   -0.785214f,   -3.450598f,   -0.547494f,   -2.554746f },
    {    0.108882f,    0.484812f,   -0.581979f,   -2.724747f }
};

// K para v =  2 m/s //
static const float K_v2[3][4] = {
    {    0.609514f,    2.130102f,   -0.601354f,   -2.438606f },
    {   -0.785271f,   -2.719112f,   -0.547412f,   -2.194302f },
    {    0.108822f,    0.389359f,   -0.581990f,   -2.350907f }
};

// K para v =  3 m/s //
static const float K_v3[3][4] = {
    {    0.609523f,    1.712299f,   -0.601345f,   -2.073695f },
    {   -0.785263f,   -2.177176f,   -0.547425f,   -1.858546f },
    {    0.108831f,    0.316077f,   -0.581989f,   -1.996462f }
};

// K para v =  4 m/s //
static const float K_v4[3][4] = {
    {    0.609518f,    1.419914f,   -0.601350f,   -1.780959f },
    {   -0.785268f,   -1.800875f,   -0.547417f,   -1.592383f },
    {    0.108826f,    0.263734f,   -0.581990f,   -1.713265f }
};

// K para v =  5 m/s //
static const float K_v5[3][4] = {
    {    0.609490f,    1.210041f,   -0.601379f,   -1.554077f },
    {   -0.785293f,   -1.532258f,   -0.547381f,   -1.387364f },
    {    0.108799f,    0.225626f,   -0.581995f,   -1.494231f }
};

// K para v =  6 m/s //
static const float K_v6[3][4] = {
    {    0.609498f,    1.053937f,   -0.601370f,   -1.373505f },
    {   -0.785286f,   -1.333027f,   -0.547391f,   -1.225004f },
    {    0.108806f,    0.197078f,   -0.581993f,   -1.320197f }
};

// K para v =  7 m/s //
static const float K_v7[3][4] = {
    {    0.609502f,    0.933939f,   -0.601366f,   -1.229338f },
    {   -0.785281f,   -1.180304f,   -0.547397f,   -1.095722f },
    {    0.108811f,    0.174980f,   -0.581993f,   -1.181373f }
};

// K para v =  8 m/s //
static const float K_v8[3][4] = {
    {    0.609544f,    0.841694f,   -0.601324f,   -1.112998f },
    {   -0.785244f,   -1.063025f,   -0.547452f,   -0.991710f },
    {    0.108851f,    0.157948f,   -0.581985f,   -1.069459f }
};

// K para v =  9 m/s //
static const float K_v9[3][4] = {
    {    0.609542f,    0.765259f,   -0.601326f,   -1.016778f },
    {   -0.785246f,   -0.966141f,   -0.547449f,   -0.905701f },
    {    0.108849f,    0.143731f,   -0.581985f,   -0.976904f }
};

// K para v = 10 m/s //
static const float K_v10[3][4] = {
    {    0.609540f,    0.702446f,   -0.601327f,   -0.936180f },
    {   -0.785247f,   -0.886635f,   -0.547447f,   -0.833747f },
    {    0.108847f,    0.132007f,   -0.581986f,   -0.899410f }
};

// K para v = 11 m/s //
static const float K_v11[3][4] = {
    {    0.609529f,    0.650044f,   -0.601339f,   -0.868368f },
    {   -0.785258f,   -0.820412f,   -0.547431f,   -0.773248f },
    {    0.108836f,    0.122188f,   -0.581988f,   -0.834222f }
};

// K para v = 12 m/s //
static const float K_v12[3][4] = {
    {    0.609527f,    0.605760f,   -0.601341f,   -0.809784f },
    {   -0.785259f,   -0.764486f,   -0.547430f,   -0.721050f },
    {    0.108835f,    0.113877f,   -0.581988f,   -0.777930f }
};

// Tabela de ponteiros para facilitar selectK()
static const float (*K_TABLE[12])[4] = {
    K_v1,  K_v2,  K_v3,  K_v4,
    K_v5,  K_v6,  K_v7,  K_v8,
    K_v9,  K_v10, K_v11, K_v12
};

// Velocidades correspondentes (m/s)
static const float V_TABLE[12] = {
    1.0f, 2.0f, 3.0f,  4.0f,
    5.0f, 6.0f, 7.0f,  8.0f,
    9.0f, 10.0f, 11.0f, 12.0f
};

// Resultado do ultimo ciclo (tambem usado no log)
static float g_v = 0.0f, g_vRampa = 0.0f;
static float g_phi = 0.0f, g_phidot = 0.0f, g_theta = 0.0f, g_thetadot = 0.0f, g_heave = 0.0f;
static float g_alpha[3] = { 0.0f, 0.0f, 0.0f };             // { FL, FR, R } [graus]
static float g_vFiltrada = 0.0f;

static ControlData controlData;
static uint32_t lastControlMs = 0;
static bool controlInitialized = false;

static float clampf(float v, float lo, float hi) { return (v < lo) ? lo : (v > hi) ? hi : v; }

static float applyVelocityRamp(float v_medida, float dt) {
    const float delta = v_medida - g_vFiltrada, maxDelta = V_RAMP_RATE * dt;
    if      (delta >  maxDelta) g_vFiltrada += maxDelta;
    else if (delta < -maxDelta) g_vFiltrada -= maxDelta;
    else                        g_vFiltrada  = v_medida;
    return g_vFiltrada;
}

// K interpolado linearmente entre as duas velocidades da tabela mais proximas
static void selectK(float v, float K[3][4]) {
    int k = 0;
    float t = 0.0f;
    if (v <= V_TABLE[0])        { k = 0;  t = 0.0f; }
    else if (v >= V_TABLE[11])  { k = 10; t = 1.0f; }
    else {
        while (k < 10 && v >= V_TABLE[k + 1]) k++;
        t = (v - V_TABLE[k]) / (V_TABLE[k + 1] - V_TABLE[k]);
    }
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 4; j++)
            K[i][j] = (1.0f - t) * K_TABLE[k][i][j] + t * K_TABLE[k + 1][i][j];
}

// Um ciclo: sensores -> rampa -> K -> u = -K*x -> heave -> restricao FL/FR
static void controlLoopStep(float dt) {
    const InsData &ins = getInsData();
    const UltraData &ultra = getUltraData();

    // Velocidade 2D do INS quando disponivel (0x076); fallback caso contrario
    g_v        = ins.hasVel ? ins.velSOG2D : V_FALLBACK_MS;
    g_phi      = (ins.hasEuler ? ins.rollDeg  : 0.0f) * DEG2RAD;
    g_phidot   = (ins.hasGyro  ? ins.gyrX     : 0.0f);  // INS ja fornece rad/s
    g_theta    = (ins.hasEuler ? ins.pitchDeg : 0.0f) * DEG2RAD;
    g_thetadot = (ins.hasGyro  ? ins.gyrY     : 0.0f);  // INS ja fornece rad/s
    g_heave    = ultra.hasSample ? ultra.heaveM : 0.0f;
    g_vRampa   = applyVelocityRamp(g_v, dt);

    float K[3][4];
    selectK(g_vRampa, K);

    // u = -K*x, em graus, mais trim, saturado
    const float x[4] = { g_phi, g_phidot, g_theta, g_thetadot };
    for (int i = 0; i < 3; i++) {
        float u = 0.0f;
        for (int j = 0; j < 4; j++) u += K[i][j] * x[j];
        g_alpha[i] = clampf(ALPHA_TRIM[i] - u * RAD2DEG, ALPHA_MIN_DEG, ALPHA_MAX_DEG);
    }

    // Supervisor de heave: offset igual nos 3 foils
    float corr = 0.0f;
    if      (g_heave < HEAVE_MIN) corr = -K_HEAVE * (HEAVE_MIN - g_heave);
    else if (g_heave > HEAVE_MAX) corr =  K_HEAVE * (g_heave - HEAVE_MAX);
    corr = clampf(corr, -HEAVE_MAX_CORR, HEAVE_MAX_CORR);
    for (int i = 0; i < 3; i++) g_alpha[i] = clampf(g_alpha[i] + corr, ALPHA_MIN_DEG, ALPHA_MAX_DEG);

    // Restricao FL/FR: diferenca maxima ALPHA_MAX_DIFF, mantendo a media
    float aL = g_alpha[FOIL_FL], aR = g_alpha[FOIL_FR];
    const float diff = aL - aR, media = 0.5f * (aL + aR);
    if      (diff >  ALPHA_MAX_DIFF) { aL = media + 0.5f * ALPHA_MAX_DIFF; aR = media - 0.5f * ALPHA_MAX_DIFF; }
    else if (diff < -ALPHA_MAX_DIFF) { aL = media - 0.5f * ALPHA_MAX_DIFF; aR = media + 0.5f * ALPHA_MAX_DIFF; }
    g_alpha[FOIL_FL] = clampf(aL, ALPHA_MIN_DEG, ALPHA_MAX_DEG);
    g_alpha[FOIL_FR] = clampf(aR, ALPHA_MIN_DEG, ALPHA_MAX_DEG);
}

// =====================================================================
//  4. CONVERSAO ANGULO -> POSICAO DO ATUADOR
//     pos = POS_MEIO + SENTIDO * (dx(alpha) - dx_meio) / MM_POR_UNIDADE
//     alpha -2 -> 22452   0 -> 27521   10 -> 52620   12 -> 57548
// =====================================================================
static float deslocamentoMm(float alpha_deg) {
    const float a = alpha_deg * DEG2RAD;
    return BRACO_MM * sinf(a) + OFFSET_MM * (cosf(a) - 1.0f);
}

static float posicaoSemLimite(float alpha_deg) {
    const float a    = clampf(alpha_deg, ALPHA_CONV_MIN, ALPHA_CONV_MAX);
    const float meio = 0.5f * (deslocamentoMm(ALPHA_CONV_MIN) + deslocamentoMm(ALPHA_CONV_MAX));
    return (float)POS_MEIO + (float)SENTIDO * (deslocamentoMm(a) - meio) / MM_POR_UNIDADE;
}

static int32_t alphaParaPosicao(float alpha_deg) {
    if (isnan(alpha_deg)) alpha_deg = 0.0f;
    long p = lroundf(posicaoSemLimite(alpha_deg));
    if (p < POS_LIM_MIN) p = POS_LIM_MIN;
    if (p > POS_LIM_MAX) p = POS_LIM_MAX;
    return (int32_t)p;
}

// Imprime a tabela de conversao; false se alguma posicao sair dos limites.
static bool verificarConversao() {
    const float tab[] = { ALPHA_CONV_MIN, 0.0f, 5.0f, 10.0f, ALPHA_CONV_MAX };
    bool ok = true;
    Serial.println("[CTRL] Verificacao da tabela angulo -> steps:");
    for (float a : tab) {
        const float p = posicaoSemLimite(a);
        const bool dentro = p >= (float)POS_LIM_MIN && p <= (float)POS_LIM_MAX;
        ok = ok && dentro;
        Serial.printf("    alpha = %6.2f graus  dx = %7.3f mm  posicao = %6ld%s\n",
                      a, deslocamentoMm(a), (long)alphaParaPosicao(a), dentro ? "" : "  <- FORA DOS LIMITES");
    }
    return ok;
}

// ============================================================================
// PUBLIC INTERFACE
// ============================================================================
void initControl() {
    g_vFiltrada = 0.0f;
    lastControlMs = millis();
    controlInitialized = false;

    for (int i = 0; i < 3; i++) {
        controlData.alphaDeg[i] = ALPHA_TRIM[i];
        controlData.steps[i]    = alphaParaPosicao(ALPHA_TRIM[i]);
    }
    controlData.usedVelMs   = 0.0f;
    controlData.rampedVelMs = 0.0f;
    controlData.updated     = false;

    verificarConversao();
}

void updateControl() {
    const uint32_t now = millis();
    if (controlInitialized && (now - lastControlMs < CONTROL_INTERVAL_MS)) {
        return;
    }

    float dt = (float)CONTROL_INTERVAL_MS / 1000.0f;
    if (controlInitialized) {
        dt = (float)(now - lastControlMs) / 1000.0f;
        if (dt <= 0.0f) {
            dt = (float)CONTROL_INTERVAL_MS / 1000.0f;
        } else if (dt > 0.2f) {
            dt = 0.2f;
        }
    }
    lastControlMs = now;
    controlInitialized = true;

    controlLoopStep(dt);

    for (int i = 0; i < 3; i++) {
        controlData.alphaDeg[i] = g_alpha[i];
        controlData.steps[i]    = alphaParaPosicao(g_alpha[i]);
    }
    controlData.usedVelMs   = g_v;
    controlData.rampedVelMs = g_vRampa;
    controlData.updated     = true;
}

const ControlData &getControlData() {
    return controlData;
}
