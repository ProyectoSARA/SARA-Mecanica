#include "sara_motors.h"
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
    MODE_VELOCITY = 0, // Control continuo por RPM con rampa en TIM6 (listo para PID)
    MODE_STEPS    = 1  // Desplazamiento corto exacto en pasos (pruebas seguras)
} PairMode_t;

// Índices: 0..2 Izquierda (TIM4), 3..5 Derecha (TIM1)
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
    if (rpm_abs < MOTOR_MIN_RPM) rpm_abs = MOTOR_MIN_RPM;
    if (rpm_abs > MOTOR_MAX_RPM) rpm_abs = MOTOR_MAX_RPM;
    // T_half [us] = 30,000,000 / (RPM * PULSES_PER_REV)
    float us = 30000000.0f / (rpm_abs * MOTOR_PULSES_PER_REV);
    if (us > 60000.0f) us = 60000.0f;
    if (us < 50.0f)    us = 50.0f;
    return (uint16_t)(us + 0.5f);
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

/* =========================================================================
 * API PÚBLICA DE CONTROL DE MOTORES
 * ========================================================================= */

void SARA_Motors_Init(void)
{
    // Desactivar memoria Flash SPI onboard para evitar conflictos futuros
    HAL_GPIO_WritePin(flash_CS_off_GPIO_Port, flash_CS_off_Pin, GPIO_PIN_SET);

    // Iniciar con drivers deshabilitados por seguridad
    SARA_Motors_EnableAll(0U);

    // Iniciar reloj de control determinista de 10 ms (TIM6)
    HAL_TIM_Base_Start_IT(&htim6);

    HAL_Delay(1500);
    USB_Print("\r\n=== SARA: CONTROL SINCRONIZADO DE MOTORES ===\r\n"
                  "[1][2][3] Elegir par | [e] Habilitar | [d] Deshabilitar\r\n"
                  "[+] Avanzar paso corto | [-] Retroceder paso corto\r\n"
                  "[a] Avanzar continuo (aleja tuerca) | [r] Retroceder continuo (acerca tuerca)\r\n"
                  "[0] o [Espacio] Frenar suave | [p] Ver estado | [x] Rearmar E-STOP\r\n");
}

void SARA_Motors_EnableAll(uint8_t enable)
{
    if (enable && g_estop_active) {
        return;
    }

    if (!enable) {
        for (uint8_t p = 0; p < 3U; p++) {
            pair_target_rpm[p] = 0.0f;
            pair_mode[p]       = MODE_VELOCITY;
            StopPairChannelsSync((MotorPair_t)p);
        }
    }

    GPIO_PinState st = enable ? DM566_ENABLE_STATE : DM566_DISABLE_STATE;
    for (uint8_t i = 0; i < 6U; i++) {
        HAL_GPIO_WritePin(hw[i].ena_port, hw[i].ena_pin, st);
    }
    drivers_enabled = enable;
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

    // Solo permite iniciar un jog si ese par está detenido
    if (pair_running[pair]) {
        return 0U;
    }

    uint16_t hp = RPM_To_HalfPeriodUs(fabsf(rpm));

    pair_mode[pair]       = MODE_STEPS;
    pair_target_rpm[pair] = 0.0f;
    ApplyPairDirection(pair, dir);

    // Tiempo de establecimiento DIR -> PUL del DM566 (mínimo 5 us; 1 ms sobra)
    HAL_Delay(1);

    StartPairChannelsSync(pair, hp, steps * 2U);
    return 1U;
}

void SARA_Motors_StopAllSoft(void)
{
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
    g_estop_active = 1U;
    for (uint8_t p = 0; p < 3U; p++) {
        pair_target_rpm[p] = 0.0f;
        pair_mode[p]       = MODE_VELOCITY;
        StopPairChannelsSync((MotorPair_t)p);
    }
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
 * ACTUALIZACIÓN DE RAMPAS EN TIM6 (10 ms) E INTERRUPCIÓN DE PULSOS (TIM1/TIM4)
 * ========================================================================= */

void SARA_Motors_Update10ms(void)
{
    if (g_estop_active || !drivers_enabled) {
        return;
    }

    const float max_delta = MOTOR_ACCEL_RPM_S * MOTOR_LOOP_DT_S;

    for (uint8_t p = 0; p < 3U; p++) {
        if (pair_mode[p] == MODE_STEPS) {
            // Verificar si ambos motores del par terminaron sus pasos exactos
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

            // Si cambió el sentido, actualiza DIR y espera 1 ciclo (10 ms) antes de pulsar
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
            // Si el objetivo apunta al sentido opuesto, frena primero hasta 0 RPM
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
        // Modo velocidad continua
        uint32_t ccr = __HAL_TIM_GET_COMPARE(htim, hw[idx].channel);
        __HAL_TIM_SET_COMPARE(htim, hw[idx].channel, (uint16_t)(ccr + half_period_us[idx]));
    }
}

/* =========================================================================
 * INTERFAZ DE COMANDOS POR USB CDC PARA PRUEBAS EN BANCO
 * ========================================================================= */

static void PrintStatus(void)
{
    char buf[240];
    int32_t r0 = (int32_t)(pair_current_rpm[0] * 10.0f);
    int32_t r1 = (int32_t)(pair_current_rpm[1] * 10.0f);
    int32_t r2 = (int32_t)(pair_current_rpm[2] * 10.0f);

    snprintf(buf, sizeof(buf),
             "Par activo: %u | Drivers: %s | E-STOP: %s\r\n"
             "P1(RPM:%ld.%ld) ML1=%ld MR1=%ld | P2(RPM:%ld.%ld) ML2=%ld MR2=%ld | P3(RPM:%ld.%ld) ML3=%ld MR3=%ld\r\n",
             (unsigned)(active_pair + 1U),
             drivers_enabled ? "ON" : "OFF",
             g_estop_active ? "ACTIVO" : "OK",
             (long)(r0 / 10), (long)(r0 < 0 ? -(r0 % 10) : (r0 % 10)), (long)step_pos[0], (long)step_pos[3],
             (long)(r1 / 10), (long)(r1 < 0 ? -(r1 % 10) : (r1 % 10)), (long)step_pos[1], (long)step_pos[4],
             (long)(r2 / 10), (long)(r2 < 0 ? -(r2 % 10) : (r2 % 10)), (long)step_pos[2], (long)step_pos[5]);
    USB_Print(buf);
}

static void SARA_Motors_EnableOnlyPair(MotorPair_t pair)
{
    if (g_estop_active) {
        return;
    }

    // Pausar rampas de TIM6 durante la conmutacion
    drivers_enabled = 0U;

    // Detener pulsos y limpiar referencias de los 3 pares
    for (uint8_t p = 0; p < 3U; p++) {
        pair_target_rpm[p] = 0.0f;
        pair_mode[p]       = MODE_VELOCITY;
        StopPairChannelsSync((MotorPair_t)p);
    }

    // Habilitar solo el par seleccionado y deshabilitar los otros dos
    for (uint8_t p = 0; p < 3U; p++) {
        GPIO_PinState st = (p == (uint8_t)pair) ? DM566_ENABLE_STATE : DM566_DISABLE_STATE;
        HAL_GPIO_WritePin(hw[p].ena_port,      hw[p].ena_pin,      st); // Izquierdo (ML)
        HAL_GPIO_WritePin(hw[p + 3U].ena_port, hw[p + 3U].ena_pin, st); // Derecho (MR)
    }

    drivers_enabled = 1U;
}

void SARA_Motors_ProcessUSB(void)
{
    uint8_t cmd = g_motor_usb_cmd;
    if (cmd == 0U) {
        return;
    }
    g_motor_usb_cmd = 0U;

    char msg[96];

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
        case 'd': case 'D':
            SARA_Motors_EnableAll(0U);
            USB_Print("Drivers DESHABILITADOS.\r\n");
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
        case '0': case ' ':
            SARA_Motors_StopAllSoft();
            USB_Print("Frenado suave comandado.\r\n");
            break;
        case 'p': case 'P':
            PrintStatus();
            break;
        case 'x': case 'X':
            if (HAL_GPIO_ReadPin(E_stop_GPIO_Port, E_stop_Pin) == GPIO_PIN_RESET) {
                g_estop_active = 0U;
                USB_Print("E-STOP rearmado (drivers aun en OFF).\r\n");
            } else {
                USB_Print("Libera fisicamente el boton E-STOP primero.\r\n");
            }
            break;
        default:
            break;
    }
}

