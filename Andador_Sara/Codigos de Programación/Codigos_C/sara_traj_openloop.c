#include "sara_motors.h"
#include "sara_traj_lut.h"
#include "tim.h"
#include "usbd_cdc_if.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* =========================================================================
 * MAPEO DE HARDWARE CON TUS ETIQUETAS EXACTAS DE CUBEMX
 * ========================================================================= */

typedef struct {
    const char        *name;
    TIM_HandleTypeDef *htim;
    uint32_t           channel;
    GPIO_TypeDef      *dir_port;
    uint16_t           dir_pin;
    GPIO_TypeDef      *ena_port;
    uint16_t           ena_pin;
    uint8_t            dir_invert;
} MotorHW_t;

typedef enum {
    MODE_VELOCITY = 0, // Control continuo por RPM con rampa en TIM6
    MODE_STEPS    = 1  // Desplazamiento corto exacto en pasos (pruebas seguras)
} PairMode_t;

typedef enum {
    TRAJ_IDLE = 0,       // Modo manual disponible
    TRAJ_IDA,            // Ejecutando Ida (L: 0 -> L_total, Sentado -> De pie)
    TRAJ_HOLD_TOP,       // Pausa arriba con torque antes de iniciar la Vuelta
    TRAJ_VUELTA,         // Ejecutando Vuelta (L: L_total -> 0, De pie -> Sentado)
    TRAJ_BRAKING,        // Frenado gradual sincronizado (Espacio / 0)
    TRAJ_PAUSED          // Detenido a mitad de trayectoria con 0 Hz y ENA activo
} TrajState_t;

/* Eventos enviados desde TIM6 hacia main() para imprimir por USB sin bloquear ISR */
#define EVT_NONE         0U
#define EVT_IDA_DONE     (1U << 0)
#define EVT_VUELTA_DONE  (1U << 1)
#define EVT_CYCLE_DONE   (1U << 2)
#define EVT_BRAKE_DONE   (1U << 3)
#define EVT_TOP_HOLD     (1U << 4)

/* Parametros de perfil trapezoidal suave en longitud de arco (sin zona muerta) */
#define TRAJ_RPM_INIT           40U     // Velocidad inicial de crucero del eje dominante [RPM] (~44 s)
#define TRAJ_RPM_MIN            20U     // Minimo crucero [RPM] (evita zona de resonancia lenta)
#define TRAJ_RPM_STEP           10U     // Incremento/decremento por pulsacion de 'w' / 'q' [RPM]
#define TRAJ_RAMP_TIME_S        0.80f   // Tiempo de aceleracion y frenado gradual [s]
#define TRAJ_ACCEL_MIN_MMS2     4.0f    // Aceleracion minima en espacio de arco [mm/s^2]
#define TRAJ_HOLD_TOP_MS        1500U   // Pausa arriba en ciclo ida y vuelta [ms]
#define TRAJ_SYNC_KP            1.5f    // Correccion suave de cuantizacion de pasos [1/s]
#define TRAJ_SYNC_MAX_MMS       1.2f    // Limite de correccion de cuantizacion [mm/s]
#define TRAJ_START_RPM          1.2f    // Umbral de arranque con histeresis [RPM]
#define TRAJ_STOP_RPM           0.5f    // Umbral de parada con histeresis [RPM]
#define TRAJ_SETTLE_MAX_TICKS   50U     // Max 0.5 s de asentamiento al llegar a extremo
#define TRAJ_SETTLE_TOL_MM      0.12f   // Tolerancia de llegada en extremo [mm]

// Indices: 0..2 Izquierda (TIM4), 3..5 Derecha (TIM1)
static const MotorHW_t hw[6] = {
    { "ML1", &htim4, TIM_CHANNEL_1, DIR_ML1_GPIO_Port, DIR_ML1_Pin, ENA_ML1_GPIO_Port, ENA_ML1_Pin, DIR_INV_ML1 },
    { "ML2", &htim4, TIM_CHANNEL_2, DIR_ML2_GPIO_Port, DIR_ML2_Pin, ENA_ML2_GPIO_Port, ENA_ML2_Pin, DIR_INV_ML2 },
    { "ML3", &htim4, TIM_CHANNEL_3, DIR_ML3_GPIO_Port, DIR_ML3_Pin, ENA_ML3_GPIO_Port, ENA_ML3_Pin, DIR_INV_ML3 },
    { "MR1", &htim1, TIM_CHANNEL_1, DIR_MR1_GPIO_Port, DIR_MR1_Pin, ENA_MR1_GPIO_Port, ENA_MR1_Pin, DIR_INV_MR1 },
    { "MR2", &htim1, TIM_CHANNEL_2, DIR_MR2_GPIO_Port, DIR_MR2_Pin, ENA_MR2_GPIO_Port, ENA_MR2_Pin, DIR_INV_MR2 },
    { "MR3", &htim1, TIM_CHANNEL_3, DIR_MR3_GPIO_Port, DIR_MR3_Pin, ENA_M3R_GPIO_Port, ENA_M3R_Pin, DIR_INV_MR3 }
};

/* Estado global y por eje */
volatile uint8_t g_motor_usb_cmd = 0;
volatile uint8_t g_estop_active  = 0;

static volatile uint8_t    drivers_enabled = 0;
static volatile PairMode_t pair_mode[3]    = { MODE_VELOCITY, MODE_VELOCITY, MODE_VELOCITY };
static volatile float      pair_target_rpm[3]  = { 0.0f, 0.0f, 0.0f };
static volatile float      pair_current_rpm[3] = { 0.0f, 0.0f, 0.0f };
static volatile int8_t     pair_dir_applied[3] = { 0, 0, 0 }; // +1, -1 o 0 sin inicializar
static volatile uint8_t    pair_running[3]     = { 0, 0, 0 };

static volatile uint16_t   half_period_us[6] = { 1250U, 1250U, 1250U, 1250U, 1250U, 1250U };
static volatile uint32_t   toggles_rem[6]    = { 0 };
static volatile uint8_t    edge_phase[6]     = { 0 };
static volatile int32_t    step_pos[6]       = { 0 };

static MotorPair_t active_pair = PAIR_1_HIP;

/* Estado de trayectoria coordinada por longitud de arco (lazo abierto) */
static volatile TrajState_t traj_state        = TRAJ_IDLE;
static volatile uint8_t     traj_round_trip   = 0U;   // 1 = ciclo Ida + Vuelta
static volatile uint16_t    traj_cruise_rpm   = TRAJ_RPM_INIT; // RPM pico eje dominante
static volatile float       traj_L_mm         = 0.0f; // Progreso en arco [0 .. SARA_TRAJ_L_TOTAL_MM]
static volatile float       traj_v_L_mms      = 0.0f; // Velocidad actual dL/dt [mm/s]
static volatile float       traj_brake_accel  = 10.0f;
static volatile uint16_t    traj_hold_ticks   = 0U;
static volatile uint16_t    traj_settle_ticks = 0U;
static volatile uint8_t     traj_event_flags  = EVT_NONE;
static volatile int32_t     traj_origin_steps[3] = { 0, 0, 0 };

/* =========================================================================
 * UTILIDADES INTERNAS
 * ========================================================================= */

static inline uint32_t EnterCritical(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static inline void ExitCritical(uint32_t primask)
{
    if (!primask) {
        __enable_irq();
    }
}

static void USB_Print(const char *str)
{
    uint16_t len = (uint16_t)strlen(str);
    uint32_t t0  = HAL_GetTick();
    while (CDC_Transmit_FS((uint8_t *)str, len) == USBD_BUSY) {
        if ((HAL_GetTick() - t0) > 25U) {
            break;
        }
    }
}

static uint16_t RPM_To_HalfPeriodUs(float rpm_abs)
{
    if (rpm_abs < TRAJ_STOP_RPM) rpm_abs = TRAJ_STOP_RPM;
    if (rpm_abs > MOTOR_MAX_RPM) rpm_abs = MOTOR_MAX_RPM;
    // T_half [us] = 30,000,000 / (RPM * PULSES_PER_REV)
    float us = 30000000.0f / (rpm_abs * MOTOR_PULSES_PER_REV);
    if (us > 60000.0f) us = 60000.0f;
    if (us < 50.0f)    us = 50.0f;
    return (uint16_t)(us + 0.5f);
}

static uint16_t TrajMaxRPMAllowed(void)
{
    uint16_t max_r = (uint16_t)MOTOR_MAX_RPM;
    return (max_r < TRAJ_RPM_MIN) ? TRAJ_RPM_MIN : max_r;
}

static float TrajEstimatedTimeSec(uint16_t cruise_rpm)
{
    float v_mms = (float)cruise_rpm * (SARA_LEAD_SCREW_MM / 60.0f);
    if (v_mms < 0.5f) v_mms = 0.5f;
    return (SARA_TRAJ_L_TOTAL_MM / v_mms) + TRAJ_RAMP_TIME_S;
}

static void ApplyPairDirection(MotorPair_t pair, int8_t dir)
{
    uint8_t idx_l = (uint8_t)pair;
    uint8_t idx_r = idx_l + 3U;
    uint8_t logic = (dir >= 0) ? 1U : 0U;

    GPIO_PinState pin_l = ((logic ^ hw[idx_l].dir_invert) & 1U) ? GPIO_PIN_SET : GPIO_PIN_RESET;
    GPIO_PinState pin_r = ((logic ^ hw[idx_r].dir_invert) & 1U) ? GPIO_PIN_SET : GPIO_PIN_RESET;

    HAL_GPIO_WritePin(hw[idx_l].dir_port, hw[idx_l].dir_pin, pin_l);
    HAL_GPIO_WritePin(hw[idx_r].dir_port, hw[idx_r].dir_pin, pin_r);
    pair_dir_applied[pair] = (dir >= 0) ? 1 : -1;
}

static void StartPairChannelsSync(MotorPair_t pair, uint16_t hperiod, uint32_t toggles)
{
    uint8_t idx_l = (uint8_t)pair;
    uint8_t idx_r = idx_l + 3U;

    uint32_t pm = EnterCritical();
    half_period_us[idx_l] = hperiod;
    half_period_us[idx_r] = hperiod;
    toggles_rem[idx_l]    = toggles;
    toggles_rem[idx_r]    = toggles;
    edge_phase[idx_l]     = 0U;
    edge_phase[idx_r]     = 0U;

    uint16_t cnt_l = (uint16_t)__HAL_TIM_GET_COUNTER(hw[idx_l].htim);
    uint16_t cnt_r = (uint16_t)__HAL_TIM_GET_COUNTER(hw[idx_r].htim);

    __HAL_TIM_SET_COMPARE(hw[idx_l].htim, hw[idx_l].channel, (uint16_t)(cnt_l + hperiod));
    __HAL_TIM_SET_COMPARE(hw[idx_r].htim, hw[idx_r].channel, (uint16_t)(cnt_r + hperiod));

    HAL_TIM_OC_Start_IT(hw[idx_l].htim, hw[idx_l].channel);
    HAL_TIM_OC_Start_IT(hw[idx_r].htim, hw[idx_r].channel);
    pair_running[pair] = 1U;
    ExitCritical(pm);
}

static void StopPairChannelsSync(MotorPair_t pair)
{
    uint8_t idx_l = (uint8_t)pair;
    uint8_t idx_r = idx_l + 3U;

    uint32_t pm = EnterCritical();
    HAL_TIM_OC_Stop_IT(hw[idx_l].htim, hw[idx_l].channel);
    HAL_TIM_OC_Stop_IT(hw[idx_r].htim, hw[idx_r].channel);
    toggles_rem[idx_l]     = 0U;
    toggles_rem[idx_r]     = 0U;
    pair_running[pair]     = 0U;
    pair_current_rpm[pair] = 0.0f;
    ExitCritical(pm);
}

static void StopAllPulsesKeepEnable(void)
{
    for (uint8_t p = 0; p < 3U; p++) {
        pair_target_rpm[p] = 0.0f;
        pair_mode[p]       = MODE_VELOCITY;
        StopPairChannelsSync((MotorPair_t)p);
    }
}

/* Evalua S_rel(L) [mm] y razon geometrica dS/dL en [-1.0, +1.0] */
static void EvalTrajArcLUT(float L_mm, float s_out[3], float dsdl_out[3])
{
    if (L_mm < 0.0f)                 L_mm = 0.0f;
    if (L_mm > SARA_TRAJ_L_TOTAL_MM) L_mm = SARA_TRAJ_L_TOTAL_MM;

    float f = (L_mm / SARA_TRAJ_L_TOTAL_MM) * (float)(SARA_TRAJ_N_POINTS - 1U);
    uint16_t k = (uint16_t)f;
    float frac;

    if (k >= (SARA_TRAJ_N_POINTS - 1U)) {
        k    = SARA_TRAJ_N_POINTS - 2U;
        frac = 1.0f;
    } else {
        frac = f - (float)k;
    }

    const float inv_dl  = 1.0f / SARA_TRAJ_DL_STEP_MM;
    const float inv_2dl = 0.5f * inv_dl;

    for (uint8_t p = 0; p < 3U; p++) {
        float s0 = SARA_TRAJ_S_REL_MM[p][k];
        float s1 = SARA_TRAJ_S_REL_MM[p][k + 1U];
        s_out[p] = s0 + frac * (s1 - s0);

        float v0 = (k == 0U)
                       ? (s1 - s0) * inv_dl
                       : (s1 - SARA_TRAJ_S_REL_MM[p][k - 1U]) * inv_2dl;
        float v1 = ((k + 1U) == (SARA_TRAJ_N_POINTS - 1U))
                       ? (s1 - s0) * inv_dl
                       : (SARA_TRAJ_S_REL_MM[p][k + 2U] - s0) * inv_2dl;
        dsdl_out[p] = v0 + frac * (v1 - v0);
    }
}

/* Aplica RPM a un par en trayectoria con histeresis (elimina chattering) */
static void DrivePairTrajRPM(uint8_t p, float rpm)
{
    if (rpm >  MOTOR_MAX_RPM) rpm =  MOTOR_MAX_RPM;
    if (rpm < -MOTOR_MAX_RPM) rpm = -MOTOR_MAX_RPM;

    float abs_rpm = fabsf(rpm);

    if (!pair_running[p]) {
        if (abs_rpm < TRAJ_START_RPM) {
            return;
        }
    } else {
        if (abs_rpm < TRAJ_STOP_RPM) {
            StopPairChannelsSync((MotorPair_t)p);
            return;
        }
    }

    int8_t want_dir = (rpm > 0.0f) ? 1 : -1;

    if (!pair_running[p]) {
        if (pair_dir_applied[p] != want_dir) {
            // Cambia DIR en reposo y espera 1 ciclo de 10 ms (> 5 us del DM566)
            ApplyPairDirection((MotorPair_t)p, want_dir);
            return;
        }
        pair_current_rpm[p] = rpm;
        StartPairChannelsSync((MotorPair_t)p, RPM_To_HalfPeriodUs(abs_rpm), 0U);
    } else {
        if (pair_dir_applied[p] != want_dir) {
            // Inversion limpia de sentido (Par 1 cerca del 21% del recorrido)
            StopPairChannelsSync((MotorPair_t)p);
            return;
        }
        uint16_t hp = RPM_To_HalfPeriodUs(abs_rpm);
        uint32_t pm = EnterCritical();
        half_period_us[p]      = hp;
        half_period_us[p + 3U] = hp;
        pair_current_rpm[p]    = rpm;
        ExitCritical(pm);
    }
}

static void TrajSetOriginHere(void)
{
    uint32_t pm = EnterCritical();
    traj_origin_steps[0] = step_pos[0];
    traj_origin_steps[1] = step_pos[1];
    traj_origin_steps[2] = step_pos[2];
    traj_L_mm            = 0.0f;
    traj_v_L_mms         = 0.0f;
    traj_state           = TRAJ_IDLE;
    traj_round_trip      = 0U;
    ExitCritical(pm);
}

static uint8_t TrajIsActive(void)
{
    return (traj_state == TRAJ_IDA ||
            traj_state == TRAJ_HOLD_TOP ||
            traj_state == TRAJ_VUELTA ||
            traj_state == TRAJ_BRAKING);
}

static void TrajStart(uint8_t ida, uint8_t round_trip)
{
    if (g_estop_active) {
        USB_Print("[BLOQUEADO] Suelta E-STOP y envia 'x'.\r\n");
        return;
    }

    // Habilita los 6 drivers SIEMPRE para mantener torque de retencion
    SARA_Motors_EnableAll(1U);

    uint32_t pm = EnterCritical();
    if (traj_state == TRAJ_IDLE && traj_L_mm <= 0.05f) {
        traj_origin_steps[0] = step_pos[0];
        traj_origin_steps[1] = step_pos[1];
        traj_origin_steps[2] = step_pos[2];
        traj_L_mm            = 0.0f;
    }

    traj_round_trip   = round_trip;
    traj_hold_ticks   = 0U;
    traj_settle_ticks = 0U;

    if (ida) {
        if (traj_L_mm >= (SARA_TRAJ_L_TOTAL_MM - 0.1f)) {
            traj_state = round_trip ? TRAJ_VUELTA : TRAJ_IDLE;
        } else {
            traj_state = TRAJ_IDA;
        }
    } else {
        if (traj_L_mm <= 0.1f) {
            traj_state = TRAJ_IDLE;
        } else {
            traj_state = TRAJ_VUELTA;
        }
    }
    ExitCritical(pm);
}

static void TrajRequestGradualStop(void)
{
    uint32_t pm = EnterCritical();
    if (traj_state == TRAJ_IDA || traj_state == TRAJ_VUELTA) {
        float dec = fabsf(traj_v_L_mms) / TRAJ_RAMP_TIME_S;
        traj_brake_accel = (dec > TRAJ_ACCEL_MIN_MMS2) ? dec : TRAJ_ACCEL_MIN_MMS2;
        traj_round_trip  = 0U;
        traj_state       = TRAJ_BRAKING;
    } else if (traj_state == TRAJ_HOLD_TOP) {
        traj_round_trip = 0U;
        traj_v_L_mms    = 0.0f;
        traj_state      = TRAJ_PAUSED;
        traj_event_flags |= EVT_BRAKE_DONE;
    }
    ExitCritical(pm);
}

/* =========================================================================
 * API PUBLICA DE CONTROL DE MOTORES
 * ========================================================================= */

void SARA_Motors_Init(void)
{
    // Desactivar memoria Flash SPI onboard para evitar conflictos futuros
    HAL_GPIO_WritePin(flash_CS_off_GPIO_Port, flash_CS_off_Pin, GPIO_PIN_SET);

    // Asegurar velocidad inicial dentro de MOTOR_MAX_RPM
    uint16_t max_r = TrajMaxRPMAllowed();
    if (traj_cruise_rpm > max_r) {
        traj_cruise_rpm = max_r;
    }

    // Iniciar con drivers deshabilitados por seguridad
    SARA_Motors_EnableAll(0U);
    TrajSetOriginHere();

    // Iniciar reloj de control determinista de 10 ms (TIM6)
    HAL_TIM_Base_Start_IT(&htim6);

    HAL_Delay(1500);
    USB_Print("\r\n=== SARA: TRAYECTORIA STS SUAVIZADA POR ARCO + CONTROL MANUAL ===\r\n"
              "TRAYECTORIA (arranque firme en 0.8s, 6 motores ON, frena a 0 Hz con torque):\r\n"
              "  [t] Ciclo IDA y VUELTA | [i] Solo IDA / Reanudar | [v] VUELTA al origen\r\n"
              "  [Espacio] o [0] Frenado GRADUAL sincronizado (mantiene torque)\r\n"
              "  [w] Subir velocidad (+10 RPM) | [q] Bajar velocidad (-10 RPM) | [k] Fijar origen\r\n"
              "MANUAL (ubicar postura inicial antes de [k]):\r\n"
              "  [1][2][3] Elegir par | [e] Hab. solo par | [d] Soltar torque (OFF)\r\n"
              "  [+][-] Paso corto | [a] Avanzar | [r] Retroceder | [p] Estado | [x] Rearmar E-STOP\r\n");
}

void SARA_Motors_EnableAll(uint8_t enable)
{
    if (enable && g_estop_active) {
        return;
    }

    if (!enable) {
        traj_state      = TRAJ_IDLE;
        traj_v_L_mms    = 0.0f;
        traj_round_trip = 0U;
        StopAllPulsesKeepEnable();
    }

    GPIO_PinState st = enable ? DM566_ENABLE_STATE : DM566_DISABLE_STATE;
    for (uint8_t i = 0; i < 6U; i++) {
        HAL_GPIO_WritePin(hw[i].ena_port, hw[i].ena_pin, st);
    }
    drivers_enabled = enable;
}

static void SARA_Motors_EnableOnlyPair(MotorPair_t pair)
{
    if (g_estop_active) {
        return;
    }

    drivers_enabled = 0U;
    StopAllPulsesKeepEnable();

    for (uint8_t p = 0; p < 3U; p++) {
        GPIO_PinState st = (p == (uint8_t)pair) ? DM566_ENABLE_STATE : DM566_DISABLE_STATE;
        HAL_GPIO_WritePin(hw[p].ena_port,      hw[p].ena_pin,      st);
        HAL_GPIO_WritePin(hw[p + 3U].ena_port, hw[p + 3U].ena_pin, st);
    }

    drivers_enabled = 1U;
}

void SARA_Motors_SetPairRPM(MotorPair_t pair, float target_rpm)
{
    if (pair > PAIR_3_ANKLE || g_estop_active || !drivers_enabled) {
        return;
    }

    if (target_rpm >  MOTOR_MAX_RPM) target_rpm =  MOTOR_MAX_RPM;
    if (target_rpm < -MOTOR_MAX_RPM) target_rpm = -MOTOR_MAX_RPM;

    uint32_t pm = EnterCritical();
    pair_mode[pair]       = MODE_VELOCITY;
    pair_target_rpm[pair] = target_rpm;
    ExitCritical(pm);
}

uint8_t SARA_Motors_MovePairSteps(MotorPair_t pair, uint32_t steps, int8_t dir, float rpm)
{
    if (pair > PAIR_3_ANKLE || steps == 0U || g_estop_active || !drivers_enabled) {
        return 0U;
    }

    if (pair_running[pair]) {
        return 0U;
    }

    uint16_t hp = RPM_To_HalfPeriodUs(fabsf(rpm));

    pair_mode[pair]       = MODE_STEPS;
    pair_target_rpm[pair] = 0.0f;
    ApplyPairDirection(pair, dir);

    HAL_Delay(1);

    StartPairChannelsSync(pair, hp, steps * 2U);
    return 1U;
}

void SARA_Motors_StopAllSoft(void)
{
    if (TrajIsActive()) {
        TrajRequestGradualStop();
        return;
    }

    uint32_t pm = EnterCritical();
    for (uint8_t p = 0; p < 3U; p++) {
        pair_target_rpm[p] = 0.0f;
        if (pair_mode[p] == MODE_STEPS) {
            StopPairChannelsSync((MotorPair_t)p);
            pair_mode[p] = MODE_VELOCITY;
        }
    }
    ExitCritical(pm);
}

void SARA_Motors_EmergencyStop(void)
{
    g_estop_active  = 1U;
    traj_state      = TRAJ_IDLE;
    traj_v_L_mms    = 0.0f;
    traj_round_trip = 0U;
    StopAllPulsesKeepEnable();

    for (uint8_t i = 0; i < 6U; i++) {
        HAL_GPIO_WritePin(hw[i].ena_port, hw[i].ena_pin, DM566_DISABLE_STATE);
    }
    drivers_enabled = 0U;
}

int32_t SARA_Motors_GetStepPos(uint8_t motor_idx)
{
    return (motor_idx < 6U) ? step_pos[motor_idx] : 0;
}

/* =========================================================================
 * ACTUALIZACION EN TIM6 (10 ms): PERFIL TRAPEZOIDAL EN ARCO O MODO MANUAL
 * ========================================================================= */

static void SARA_Traj_Update10ms(void)
{
    const float dt           = MOTOR_LOOP_DT_S;
    const float steps_per_mm = MOTOR_PULSES_PER_REV / SARA_LEAD_SCREW_MM;
    const float rpm_per_mms  = 60.0f / SARA_LEAD_SCREW_MM; // 7.5 RPM por (mm/s)

    if (traj_state == TRAJ_HOLD_TOP) {
        StopAllPulsesKeepEnable();
        traj_hold_ticks++;
        if (traj_hold_ticks >= (uint16_t)(TRAJ_HOLD_TOP_MS / 10U)) {
            traj_hold_ticks   = 0U;
            traj_settle_ticks = 0U;
            traj_v_L_mms      = 0.0f;
            traj_state        = TRAJ_VUELTA;
        }
        return;
    }

    if (traj_state == TRAJ_PAUSED) {
        return;
    }

    // 1. Velocidad de crucero y aceleracion del perfil trapezoidal en longitud de arco
    float cruise_rpm = (float)traj_cruise_rpm;
    if (cruise_rpm > MOTOR_MAX_RPM) cruise_rpm = MOTOR_MAX_RPM;
    float v_cruise_mms = cruise_rpm / rpm_per_mms;

    float accel_mms2 = v_cruise_mms / TRAJ_RAMP_TIME_S;
    if (accel_mms2 < TRAJ_ACCEL_MIN_MMS2) {
        accel_mms2 = TRAJ_ACCEL_MIN_MMS2;
    }

    float v_tgt = 0.0f;
    if (traj_state == TRAJ_IDA) {
        float rem = SARA_TRAJ_L_TOTAL_MM - traj_L_mm;
        if (rem < 0.0f) rem = 0.0f;
        float v_stop = sqrtf(2.0f * accel_mms2 * rem);
        v_tgt = (v_cruise_mms < v_stop) ? v_cruise_mms : v_stop;
    } else if (traj_state == TRAJ_VUELTA) {
        float rem = traj_L_mm;
        if (rem < 0.0f) rem = 0.0f;
        float v_stop = sqrtf(2.0f * accel_mms2 * rem);
        float v_mag  = (v_cruise_mms < v_stop) ? v_cruise_mms : v_stop;
        v_tgt = -v_mag;
    } else if (traj_state == TRAJ_BRAKING) {
        v_tgt      = 0.0f;
        accel_mms2 = traj_brake_accel;
    }

    // 2. Rampa gradual de velocidad (aceleracion en arranque, cambio w/q y frenado por Espacio)
    float diff_v = v_tgt - traj_v_L_mms;
    float max_dv = accel_mms2 * dt;
    if (diff_v >  max_dv) diff_v =  max_dv;
    if (diff_v < -max_dv) diff_v = -max_dv;
    traj_v_L_mms += diff_v;

    // 3. Avanzar progreso de arco L en [0, SARA_TRAJ_L_TOTAL_MM]
    float L_next = traj_L_mm + traj_v_L_mms * dt;
    if (traj_state == TRAJ_IDA && L_next >= SARA_TRAJ_L_TOTAL_MM) {
        traj_L_mm    = SARA_TRAJ_L_TOTAL_MM;
        traj_v_L_mms = 0.0f;
    } else if (traj_state == TRAJ_VUELTA && L_next <= 0.0f) {
        traj_L_mm    = 0.0f;
        traj_v_L_mms = 0.0f;
    } else {
        if (L_next < 0.0f)                 { L_next = 0.0f;                 traj_v_L_mms = 0.0f; }
        if (L_next > SARA_TRAJ_L_TOTAL_MM) { L_next = SARA_TRAJ_L_TOTAL_MM; traj_v_L_mms = 0.0f; }
        traj_L_mm = L_next;
    }

    // 4. Fin del frenado gradual por Espacio/0 -> 0 Hz manteniendo torque en los 6 drivers
    if (traj_state == TRAJ_BRAKING && fabsf(traj_v_L_mms) < 0.05f) {
        StopAllPulsesKeepEnable();
        traj_v_L_mms = 0.0f;
        traj_state   = (traj_L_mm <= 0.1f) ? TRAJ_IDLE : TRAJ_PAUSED;
        traj_event_flags |= EVT_BRAKE_DONE;
        return;
    }

    // 5. Evaluar posicion y tangente exacta dS/dL y generar RPM sincronizadas
    float s_ref[3], dsdl[3];
    EvalTrajArcLUT(traj_L_mm, s_ref, dsdl);

    float max_err_mm = 0.0f;
    for (uint8_t p = 0; p < 3U; p++) {
        float v_ff_mms = dsdl[p] * traj_v_L_mms;
        float pos_mm   = (float)(step_pos[p] - traj_origin_steps[p]) / steps_per_mm;
        float err_mm   = s_ref[p] - pos_mm;

        if (fabsf(err_mm) > max_err_mm) {
            max_err_mm = fabsf(err_mm);
        }

        float v_corr_mms = 0.0f;
        if (traj_state != TRAJ_BRAKING) {
            v_corr_mms = TRAJ_SYNC_KP * err_mm;
            if (v_corr_mms >  TRAJ_SYNC_MAX_MMS) v_corr_mms =  TRAJ_SYNC_MAX_MMS;
            if (v_corr_mms < -TRAJ_SYNC_MAX_MMS) v_corr_mms = -TRAJ_SYNC_MAX_MMS;
        }

        float rpm_cmd = (v_ff_mms + v_corr_mms) * rpm_per_mms;
        DrivePairTrajRPM(p, rpm_cmd);
    }

    // 6. Deteccion limpia de llegada a los extremos
    if (traj_state == TRAJ_IDA && traj_L_mm >= SARA_TRAJ_L_TOTAL_MM) {
        traj_settle_ticks++;
        if (max_err_mm <= TRAJ_SETTLE_TOL_MM || traj_settle_ticks >= TRAJ_SETTLE_MAX_TICKS) {
            StopAllPulsesKeepEnable();
            traj_settle_ticks = 0U;
            if (traj_round_trip) {
                traj_hold_ticks = 0U;
                traj_state      = TRAJ_HOLD_TOP;
                traj_event_flags |= EVT_TOP_HOLD;
            } else {
                traj_state = TRAJ_PAUSED;
                traj_event_flags |= EVT_IDA_DONE;
            }
        }
    } else if (traj_state == TRAJ_VUELTA && traj_L_mm <= 0.0f) {
        traj_settle_ticks++;
        if (max_err_mm <= TRAJ_SETTLE_TOL_MM || traj_settle_ticks >= TRAJ_SETTLE_MAX_TICKS) {
            StopAllPulsesKeepEnable();
            traj_settle_ticks = 0U;
            uint8_t was_cycle = traj_round_trip;
            traj_round_trip   = 0U;
            traj_state        = TRAJ_IDLE;
            traj_event_flags |= was_cycle ? EVT_CYCLE_DONE : EVT_VUELTA_DONE;
        }
    }
}

void SARA_Motors_Update10ms(void)
{
    if (g_estop_active || !drivers_enabled) {
        return;
    }

    if (traj_state != TRAJ_IDLE) {
        SARA_Traj_Update10ms();
        return;
    }

    const float max_delta = MOTOR_ACCEL_RPM_S * MOTOR_LOOP_DT_S;

    for (uint8_t p = 0; p < 3U; p++) {
        if (pair_mode[p] == MODE_STEPS) {
            if (pair_running[p] && toggles_rem[p] == 0U && toggles_rem[p + 3U] == 0U) {
                pair_running[p] = 0U;
                pair_mode[p]    = MODE_VELOCITY;
            }
            continue;
        }

        float curr   = pair_current_rpm[p];
        float target = pair_target_rpm[p];

        if (!pair_running[p]) {
            if (fabsf(target) < MOTOR_MIN_RPM) {
                continue;
            }

            int8_t want_dir = (target > 0.0f) ? 1 : -1;

            if (pair_dir_applied[p] != want_dir) {
                ApplyPairDirection((MotorPair_t)p, want_dir);
                continue;
            }

            float start_mag = fabsf(target);
            float step_mag  = (max_delta > MOTOR_MIN_RPM) ? max_delta : MOTOR_MIN_RPM;
            if (start_mag > step_mag) {
                start_mag = step_mag;
            }

            pair_current_rpm[p] = (float)want_dir * start_mag;
            StartPairChannelsSync((MotorPair_t)p, RPM_To_HalfPeriodUs(start_mag), 0U);
        } else {
            float effective_target = ((curr * target) < 0.0f) ? 0.0f : target;
            float diff = effective_target - curr;

            if (diff >  max_delta) diff =  max_delta;
            if (diff < -max_delta) diff = -max_delta;

            float next = curr + diff;

            if (fabsf(next) < MOTOR_MIN_RPM) {
                StopPairChannelsSync((MotorPair_t)p);
            } else {
                uint16_t hp = RPM_To_HalfPeriodUs(fabsf(next));
                uint32_t pm = EnterCritical();
                half_period_us[p]      = hp;
                half_period_us[p + 3U] = hp;
                pair_current_rpm[p]    = next;
                ExitCritical(pm);
            }
        }
    }
}

void SARA_Motors_TIM_OC_Callback(TIM_HandleTypeDef *htim)
{
    uint8_t idx = 0xFF;

    if (htim->Instance == TIM4) {
        if      (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) idx = 0U; // ML1
        else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2) idx = 1U; // ML2
        else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3) idx = 2U; // ML3
    } else if (htim->Instance == TIM1) {
        if      (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) idx = 3U; // MR1
        else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2) idx = 4U; // MR2
        else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3) idx = 5U; // MR3
    }

    if (idx >= 6U) {
        return;
    }

    uint8_t pair = (idx < 3U) ? idx : (idx - 3U);

    // Contabilizar 1 paso completo cada 2 flancos (toggle)
    edge_phase[idx] ^= 1U;
    if (edge_phase[idx] == 0U) {
        step_pos[idx] += (pair_dir_applied[pair] >= 0) ? 1 : -1;
    }

    if (pair_mode[pair] == MODE_STEPS) {
        if (toggles_rem[idx] > 1U) {
            toggles_rem[idx]--;
            uint32_t ccr = __HAL_TIM_GET_COMPARE(htim, hw[idx].channel);
            __HAL_TIM_SET_COMPARE(htim, hw[idx].channel, (uint16_t)(ccr + half_period_us[idx]));
        } else {
            toggles_rem[idx] = 0U;
            HAL_TIM_OC_Stop_IT(htim, hw[idx].channel);
        }
    } else {
        uint32_t ccr = __HAL_TIM_GET_COMPARE(htim, hw[idx].channel);
        __HAL_TIM_SET_COMPARE(htim, hw[idx].channel, (uint16_t)(ccr + half_period_us[idx]));
    }
}

/* =========================================================================
 * INTERFAZ DE COMANDOS POR USB CDC
 * ========================================================================= */

static const char *TrajStateName(TrajState_t st)
{
    switch (st) {
        case TRAJ_IDLE:     return "MANUAL/IDLE";
        case TRAJ_IDA:      return "IDA (0->100%)";
        case TRAJ_HOLD_TOP: return "PAUSA ARRIBA";
        case TRAJ_VUELTA:   return "VUELTA (100->0%)";
        case TRAJ_BRAKING:  return "FRENANDO";
        case TRAJ_PAUSED:   return "PAUSADO (TORQUE ON)";
        default:            return "?";
    }
}

static void PrintStatus(void)
{
    char buf[300];
    int32_t r0   = (int32_t)(pair_current_rpm[0] * 10.0f);
    int32_t r1   = (int32_t)(pair_current_rpm[1] * 10.0f);
    int32_t r2   = (int32_t)(pair_current_rpm[2] * 10.0f);
    int32_t pct  = (int32_t)((traj_L_mm / SARA_TRAJ_L_TOTAL_MM) * 1000.0f);
    int32_t tf_s = (int32_t)(TrajEstimatedTimeSec(traj_cruise_rpm) + 0.5f);

    snprintf(buf, sizeof(buf),
             "Estado: %s | Avance: %ld.%ld%% | Vel: %u RPM (Tf~%lds) | Drivers: %s | E-STOP: %s\r\n"
             "P1(%ld.%ld RPM) ML1=%ld MR1=%ld | P2(%ld.%ld RPM) ML2=%ld MR2=%ld | P3(%ld.%ld RPM) ML3=%ld MR3=%ld\r\n",
             TrajStateName(traj_state),
             (long)(pct / 10), (long)(pct % 10),
             (unsigned)traj_cruise_rpm, (long)tf_s,
             drivers_enabled ? "ON" : "OFF",
             g_estop_active ? "ACTIVO" : "OK",
             (long)(r0 / 10), (long)(r0 < 0 ? -(r0 % 10) : (r0 % 10)), (long)step_pos[0], (long)step_pos[3],
             (long)(r1 / 10), (long)(r1 < 0 ? -(r1 % 10) : (r1 % 10)), (long)step_pos[1], (long)step_pos[4],
             (long)(r2 / 10), (long)(r2 < 0 ? -(r2 % 10) : (r2 % 10)), (long)step_pos[2], (long)step_pos[5]);
    USB_Print(buf);
}

static void ProcessTrajEvents(void)
{
    uint8_t ev = traj_event_flags;
    if (ev == EVT_NONE) {
        return;
    }
    traj_event_flags = EVT_NONE;

    if (ev & EVT_TOP_HOLD) {
        USB_Print("[TRAJ] IDA completada (100%). Pausa con torque antes de VUELTA...\r\n");
    }
    if (ev & EVT_IDA_DONE) {
        USB_Print("[TRAJ] IDA completada (100%, 0 Hz con torque). Envia 'v' para volver.\r\n");
    }
    if (ev & EVT_VUELTA_DONE) {
        USB_Print("[TRAJ] VUELTA completada (0%, 0 Hz con torque).\r\n");
    }
    if (ev & EVT_CYCLE_DONE) {
        USB_Print("[TRAJ] CICLO IDA Y VUELTA completado (0%, 0 Hz con torque).\r\n");
    }
    if (ev & EVT_BRAKE_DONE) {
        char msg[115];
        int32_t pct = (int32_t)((traj_L_mm / SARA_TRAJ_L_TOTAL_MM) * 1000.0f);
        snprintf(msg, sizeof(msg),
                 "[STOP] Frenado gradual completo en %ld.%ld%% (0 Hz, torque ON). [i]=Ida | [v]=Volver\r\n",
                 (long)(pct / 10), (long)(pct % 10));
        USB_Print(msg);
    }
}

void SARA_Motors_ProcessUSB(void)
{
    ProcessTrajEvents();

    uint8_t cmd = g_motor_usb_cmd;
    if (cmd == 0U) {
        return;
    }
    g_motor_usb_cmd = 0U;

    char msg[128];

    /* Comandos globales permitidos en cualquier momento */
    switch (cmd) {
        case ' ': case '0':
            SARA_Motors_StopAllSoft();
            USB_Print("Frenado GRADUAL comandado (0 Hz, manteniendo torque)...\r\n");
            return;
        case 'd': case 'D':
            SARA_Motors_EnableAll(0U);
            USB_Print("Drivers DESHABILITADOS (ejes libres, sin torque).\r\n");
            return;
        case 'p': case 'P':
            PrintStatus();
            return;
        case 'x': case 'X':
            if (HAL_GPIO_ReadPin(E_stop_GPIO_Port, E_stop_Pin) == GPIO_PIN_RESET) {
                g_estop_active = 0U;
                USB_Print("E-STOP rearmado (drivers aun en OFF).\r\n");
            } else {
                USB_Print("Libera fisicamente el boton E-STOP primero.\r\n");
            }
            return;
        case 'w': case 'W': {
            uint16_t max_r = TrajMaxRPMAllowed();
            if ((uint32_t)traj_cruise_rpm + TRAJ_RPM_STEP <= max_r) {
                traj_cruise_rpm += TRAJ_RPM_STEP;
            } else {
                traj_cruise_rpm = max_r;
            }
            snprintf(msg, sizeof(msg), "Velocidad trayectoria: %u RPM eje max (Tf ~ %ld s)\r\n",
                     (unsigned)traj_cruise_rpm,
                     (long)(TrajEstimatedTimeSec(traj_cruise_rpm) + 0.5f));
            USB_Print(msg);
            return;
        }
        case 'q': case 'Q':
            if (traj_cruise_rpm > (TRAJ_RPM_MIN + TRAJ_RPM_STEP)) {
                traj_cruise_rpm -= TRAJ_RPM_STEP;
            } else {
                traj_cruise_rpm = TRAJ_RPM_MIN;
            }
            snprintf(msg, sizeof(msg), "Velocidad trayectoria: %u RPM eje max (Tf ~ %ld s)\r\n",
                     (unsigned)traj_cruise_rpm,
                     (long)(TrajEstimatedTimeSec(traj_cruise_rpm) + 0.5f));
            USB_Print(msg);
            return;
        case 't': case 'T':
            TrajStart(1U, 1U);
            if (TrajIsActive()) {
                snprintf(msg, sizeof(msg), "Iniciando CICLO IDA y VUELTA a %u RPM (Tf ~ %ld s)...\r\n",
                         (unsigned)traj_cruise_rpm,
                         (long)(TrajEstimatedTimeSec(traj_cruise_rpm) + 0.5f));
                USB_Print(msg);
            }
            return;
        case 'i': case 'I':
            TrajStart(1U, 0U);
            if (TrajIsActive()) {
                snprintf(msg, sizeof(msg), "Iniciando/Reanudando IDA a %u RPM (Tf ~ %ld s)...\r\n",
                         (unsigned)traj_cruise_rpm,
                         (long)(TrajEstimatedTimeSec(traj_cruise_rpm) + 0.5f));
                USB_Print(msg);
            }
            return;
        case 'v': case 'V':
            TrajStart(0U, 0U);
            if (TrajIsActive()) {
                snprintf(msg, sizeof(msg), "Iniciando VUELTA al origen a %u RPM...\r\n",
                         (unsigned)traj_cruise_rpm);
                USB_Print(msg);
            }
            return;
        case 'k': case 'K':
            if (TrajIsActive()) {
                USB_Print("Frena primero con [Espacio] antes de fijar origen.\r\n");
            } else {
                TrajSetOriginHere();
                USB_Print("OK -> Posicion actual fijada como ORIGEN (0%, S_ini = [355, 350, 345] mm).\r\n");
            }
            return;
        default:
            break;
    }

    /* Bloquear comandos manuales individuales si hay una trayectoria en marcha */
    if (traj_state != TRAJ_IDLE) {
        USB_Print("Trayectoria activa/pausada. Usa [i], [v], [w]/[q], [Espacio] o [k] para volver a manual.\r\n");
        return;
    }

    /* Comandos manuales por par (para ubicar postura inicial antes de [k]) */
    switch (cmd) {
        case '1':
            active_pair = PAIR_1_HIP;
            if (drivers_enabled) {
                SARA_Motors_EnableOnlyPair(active_pair);
                USB_Print("Par activo: 1 (ML1 + MR1) HABILITADO | Pares 2 y 3 OFF\r\n");
            } else {
                USB_Print("Par activo: 1 (ML1 + MR1) (envia 'e' para habilitar)\r\n");
            }
            break;
        case '2':
            active_pair = PAIR_2_KNEE;
            if (drivers_enabled) {
                SARA_Motors_EnableOnlyPair(active_pair);
                USB_Print("Par activo: 2 (ML2 + MR2) HABILITADO | Pares 1 y 3 OFF\r\n");
            } else {
                USB_Print("Par activo: 2 (ML2 + MR2) (envia 'e' para habilitar)\r\n");
            }
            break;
        case '3':
            active_pair = PAIR_3_ANKLE;
            if (drivers_enabled) {
                SARA_Motors_EnableOnlyPair(active_pair);
                USB_Print("Par activo: 3 (ML3 + MR3) HABILITADO | Pares 1 y 2 OFF\r\n");
            } else {
                USB_Print("Par activo: 3 (ML3 + MR3) (envia 'e' para habilitar)\r\n");
            }
            break;
        case 'e': case 'E':
            if (g_estop_active) {
                USB_Print("[BLOQUEADO] Suelta E-STOP y envia 'x'.\r\n");
            } else {
                SARA_Motors_EnableOnlyPair(active_pair);
                snprintf(msg, sizeof(msg), "Solo Par %u HABILITADO | Otros pares DESHABILITADOS.\r\n",
                         (unsigned)(active_pair + 1U));
                USB_Print(msg);
            }
            break;
        case '+':
            if (SARA_Motors_MovePairSteps(active_pair, JOG_TEST_STEPS, +1, JOG_TEST_RPM)) {
                snprintf(msg, sizeof(msg), "Par %u -> AVANZAR (+%u pasos)\r\n",
                         (unsigned)(active_pair + 1U), (unsigned)JOG_TEST_STEPS);
                USB_Print(msg);
            } else {
                USB_Print("No ejecutado (habilita con 'e' o espera a que termine).\r\n");
            }
            break;
        case '-':
            if (SARA_Motors_MovePairSteps(active_pair, JOG_TEST_STEPS, -1, JOG_TEST_RPM)) {
                snprintf(msg, sizeof(msg), "Par %u -> RETROCEDER (-%u pasos)\r\n",
                         (unsigned)(active_pair + 1U), (unsigned)JOG_TEST_STEPS);
                USB_Print(msg);
            } else {
                USB_Print("No ejecutado (habilita con 'e' o espera a que termine).\r\n");
            }
            break;
        case 'a': case 'A':
            SARA_Motors_SetPairRPM(active_pair, +CONT_TEST_RPM);
            snprintf(msg, sizeof(msg), "Par %u -> AVANZAR (+%d RPM, aleja tuerca)\r\n",
                     (unsigned)(active_pair + 1U), (int)CONT_TEST_RPM);
            USB_Print(msg);
            break;
        case 'r': case 'R':
            SARA_Motors_SetPairRPM(active_pair, -CONT_TEST_RPM);
            snprintf(msg, sizeof(msg), "Par %u -> RETROCEDER (-%d RPM, acerca tuerca)\r\n",
                     (unsigned)(active_pair + 1U), (int)CONT_TEST_RPM);
            USB_Print(msg);
            break;
        default:
            break;
    }
}
