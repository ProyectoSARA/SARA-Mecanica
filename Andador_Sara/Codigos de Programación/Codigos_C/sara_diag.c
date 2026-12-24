#include "sara_diag.h"
#include "spi.h"
#include "tim.h"
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <string.h>

/* =========================================================================
 * MAPEO DE SENSORES Y MOTORES CON TUS ETIQUETAS EXACTAS DE CUBEMX
 * ========================================================================= */

typedef struct {
    const char      *name;
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef    *cs_port;
    uint16_t         cs_pin;
} EncoderCfg_t;

typedef struct {
    const char      *name;
    TIM_HandleTypeDef *htim;
    uint32_t         channel;
    GPIO_TypeDef    *dir_port;
    uint16_t         dir_pin;
    GPIO_TypeDef    *ena_port;
    uint16_t         ena_pin;
    uint8_t          dir_invert;
} MotorCfg_t;

// Índices: 0=ML1, 1=ML2, 2=ML3, 3=MR1, 4=MR2, 5=MR3
static const EncoderCfg_t encoders[6] = {
    { "ML1", &hspi2, CS_ML1_GPIO_Port, CS_ML1_Pin },
    { "ML2", &hspi2, CS_ML2_GPIO_Port, CS_ML2_Pin },
    { "ML3", &hspi2, CS_ML3_GPIO_Port, CS_ML3_Pin },
    { "MR1", &hspi3, CS_MR1_GPIO_Port, CS_MR1_Pin },
    { "MR2", &hspi3, CS_MR2_GPIO_Port, CS_MR2_Pin },
    { "MR3", &hspi3, CS_MR3_GPIO_Port, CS_MR3_Pin }
};

// Izquierda en TIM4 (CH1..CH3), Derecha en TIM1 (CH1..CH3)
static const MotorCfg_t motors[6] = {
    { "ML1", &htim4, TIM_CHANNEL_1, DIR_ML1_GPIO_Port, DIR_ML1_Pin, ENA_ML1_GPIO_Port, ENA_ML1_Pin, DIR_INV_ML1 },
    { "ML2", &htim4, TIM_CHANNEL_2, DIR_ML2_GPIO_Port, DIR_ML2_Pin, ENA_ML2_GPIO_Port, ENA_ML2_Pin, DIR_INV_ML2 },
    { "ML3", &htim4, TIM_CHANNEL_3, DIR_ML3_GPIO_Port, DIR_ML3_Pin, ENA_ML3_GPIO_Port, ENA_ML3_Pin, DIR_INV_ML3 },
    { "MR1", &htim1, TIM_CHANNEL_1, DIR_MR1_GPIO_Port, DIR_MR1_Pin, ENA_MR1_GPIO_Port, ENA_MR1_Pin, DIR_INV_MR1 },
    { "MR2", &htim1, TIM_CHANNEL_2, DIR_MR2_GPIO_Port, DIR_MR2_Pin, ENA_MR2_GPIO_Port, ENA_MR2_Pin, DIR_INV_MR2 },
    { "MR3", &htim1, TIM_CHANNEL_3, DIR_MR3_GPIO_Port, DIR_MR3_Pin, ENA_M3R_GPIO_Port, ENA_M3R_Pin, DIR_INV_MR3 }
};

/* Variables globales de estado */
volatile uint8_t  g_usb_cmd = 0;
volatile uint8_t  g_estop_triggered = 0;

static volatile uint32_t toggles_rem[6] = {0};
static volatile uint16_t half_period_us[6] = {DIAG_HALF_PERIOD_US, DIAG_HALF_PERIOD_US, DIAG_HALF_PERIOD_US,
                                              DIAG_HALF_PERIOD_US, DIAG_HALF_PERIOD_US, DIAG_HALF_PERIOD_US};
static uint8_t motors_enabled = 0;

/* =========================================================================
 * UTILIDADES INTERNAS: USB CDC, CRC-8 Y LECTURA MT6826S
 * ========================================================================= */

static void USB_Print(const char *str)
{
    uint16_t len = (uint16_t)strlen(str);
    uint32_t t0 = HAL_GetTick();

    while (CDC_Transmit_FS((uint8_t *)str, len) == USBD_BUSY) {
        if ((HAL_GetTick() - t0) > 25U) {
            break; // Evita bloqueo si el terminal no está abierto
        }
    }
}

// CRC-8 polinomio 0x07 (x^8 + x^2 + x + 1) usado por el MT6826S
static uint8_t MT6826_CRC8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0x00;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x07U) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static MT6826_Data_t MT6826_Read(uint8_t idx)
{
    MT6826_Data_t out = {0};
    // Comando Burst Read (0xA) desde el registro 0x003 -> 0xA0, 0x03 + 4 bytes dummy
    uint8_t tx[6] = { 0xA0, 0x03, 0x00, 0x00, 0x00, 0x00 };
    uint8_t rx[6] = { 0 };

    HAL_GPIO_WritePin(encoders[idx].cs_port, encoders[idx].cs_pin, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(encoders[idx].hspi, tx, rx, 6, 5);
    HAL_GPIO_WritePin(encoders[idx].cs_port, encoders[idx].cs_pin, GPIO_PIN_SET);

    // 1. Detectar bus desconectado o en corto (all 0x00 o all 0xFF)
    if ((rx[2] == 0x00 && rx[3] == 0x00 && rx[4] == 0x00 && rx[5] == 0x00) ||
        (rx[2] == 0xFF && rx[3] == 0xFF && rx[4] == 0xFF && rx[5] == 0xFF)) {
        out.state = ENC_ERR_DEAD;
        return out;
    }

    // 2. Verificar CRC-8 sobre los 3 bytes de datos (0x003, 0x004, 0x005)
    uint8_t calc_crc = MT6826_CRC8(&rx[2], 3);
    if (calc_crc != rx[5]) {
        out.state = ENC_ERR_CRC;
        return out;
    }

    // 3. Extraer ángulo de 15 bits y banderas de estado
    out.raw_angle   = (uint16_t)(((uint16_t)rx[2] << 7) | (rx[3] >> 1));
    out.deg_x100    = (uint16_t)(((uint32_t)out.raw_angle * 36000UL) / 32768UL);
    out.status_bits = rx[4] & 0x07U;

    out.state = (out.status_bits != 0U) ? ENC_ERR_MAG : ENC_OK;
    return out;
}

static const char *StatusToStr(EncoderStatus_t st)
{
    switch (st) {
        case ENC_OK:       return "OK  ";
        case ENC_ERR_DEAD: return "DEAD";
        case ENC_ERR_CRC:  return "CRC!";
        case ENC_ERR_MAG:  return "MAG!";
        default:           return "ERR ";
    }
}

/* =========================================================================
 * CONTROL SINCRONIZADO DE PARES DE MOTORES (IZQ + DER)
 * ========================================================================= */

static void SetAllMotorsEnable(uint8_t enable)
{
    GPIO_PinState st = enable ? DM566_ENABLE_STATE : DM566_DISABLE_STATE;
    for (uint8_t i = 0; i < 6; i++) {
        HAL_GPIO_WritePin(motors[i].ena_port, motors[i].ena_pin, st);
    }
    motors_enabled = enable;
}

// pair_idx: 0 -> Par 1 (ML1+MR1), 1 -> Par 2 (ML2+MR2), 2 -> Par 3 (ML3+MR3)
static uint8_t MovePairSync(uint8_t pair_idx, uint32_t pulses, uint8_t dir, uint16_t hperiod_us)
{
    if (g_estop_triggered || pair_idx > 2U || pulses == 0U) {
        return 0;
    }

    uint8_t idx_l = pair_idx;        // 0, 1, 2 -> ML1, ML2, ML3
    uint8_t idx_r = pair_idx + 3U;   // 3, 4, 5 -> MR1, MR2, MR3

    // 1. Configurar sentido respetando la inversión espejo de cada motor
    GPIO_PinState dir_l = ((dir ^ motors[idx_l].dir_invert) & 1U) ? GPIO_PIN_SET : GPIO_PIN_RESET;
    GPIO_PinState dir_r = ((dir ^ motors[idx_r].dir_invert) & 1U) ? GPIO_PIN_SET : GPIO_PIN_RESET;

    HAL_GPIO_WritePin(motors[idx_l].dir_port, motors[idx_l].dir_pin, dir_l);
    HAL_GPIO_WritePin(motors[idx_r].dir_port, motors[idx_r].dir_pin, dir_r);

    // Tiempo mínimo de establecimiento DIR -> PUL del DM566 (>5 us; 1 ms sobra)
    HAL_Delay(1);

    // 2. Cargar parámetros y arrancar ambos canales en sección crítica (sincronía <1 us)
    __disable_irq();
    toggles_rem[idx_l]    = pulses * 2U; // 2 flancos = 1 pulso completo
    toggles_rem[idx_r]    = pulses * 2U;
    half_period_us[idx_l] = hperiod_us;
    half_period_us[idx_r] = hperiod_us;

    uint16_t cnt_l = (uint16_t)__HAL_TIM_GET_COUNTER(motors[idx_l].htim);
    uint16_t cnt_r = (uint16_t)__HAL_TIM_GET_COUNTER(motors[idx_r].htim);

    __HAL_TIM_SET_COMPARE(motors[idx_l].htim, motors[idx_l].channel, (uint16_t)(cnt_l + hperiod_us));
    __HAL_TIM_SET_COMPARE(motors[idx_r].htim, motors[idx_r].channel, (uint16_t)(cnt_r + hperiod_us));

    HAL_TIM_OC_Start_IT(motors[idx_l].htim, motors[idx_l].channel);
    HAL_TIM_OC_Start_IT(motors[idx_r].htim, motors[idx_r].channel);
    __enable_irq();

    // 3. Esperar a que ambos terminen (o abortar si se presiona E_stop)
    while ((toggles_rem[idx_l] > 0U || toggles_rem[idx_r] > 0U) && !g_estop_triggered) {
        __NOP();
    }

    return (g_estop_triggered == 0U);
}

static void TestJointPair(uint8_t pair_idx)
{
    char buf[160];
    uint8_t idx_l = pair_idx;
    uint8_t idx_r = pair_idx + 3U;

    if (g_estop_triggered) {
        USB_Print("[BLOQUEADO] E-STOP activo. Envia 'r' para rearmar.\r\n");
        return;
    }

    if (!motors_enabled) {
        SetAllMotorsEnable(1);
        HAL_Delay(50); // Espera de energización de bobinas
    }

    MT6826_Data_t l0 = MT6826_Read(idx_l);
    MT6826_Data_t r0 = MT6826_Read(idx_r);

    snprintf(buf, sizeof(buf),
             "\r\n--- PROBANDO PAR %u (%s + %s): +%u / -%u pulsos ---\r\n"
             "Inicio : %s=%3u.%02u (%s) | %s=%3u.%02u (%s)\r\n",
             pair_idx + 1U, motors[idx_l].name, motors[idx_r].name,
             DIAG_TEST_PULSES, DIAG_TEST_PULSES,
             encoders[idx_l].name, l0.deg_x100 / 100U, l0.deg_x100 % 100U, StatusToStr(l0.state),
             encoders[idx_r].name, r0.deg_x100 / 100U, r0.deg_x100 % 100U, StatusToStr(r0.state));
    USB_Print(buf);

    // Avance corto simultáneo
    if (!MovePairSync(pair_idx, DIAG_TEST_PULSES, 1U, DIAG_HALF_PERIOD_US)) {
        USB_Print("[ABORTADO] Paro de emergencia durante avance.\r\n");
        return;
    }

    HAL_Delay(400);
    MT6826_Data_t l1 = MT6826_Read(idx_l);
    MT6826_Data_t r1 = MT6826_Read(idx_r);

    snprintf(buf, sizeof(buf),
             "Avance : %s=%3u.%02u (%s) | %s=%3u.%02u (%s)\r\n",
             encoders[idx_l].name, l1.deg_x100 / 100U, l1.deg_x100 % 100U, StatusToStr(l1.state),
             encoders[idx_r].name, r1.deg_x100 / 100U, r1.deg_x100 % 100U, StatusToStr(r1.state));
    USB_Print(buf);

    // Retorno exacto al punto inicial
    if (!MovePairSync(pair_idx, DIAG_TEST_PULSES, 0U, DIAG_HALF_PERIOD_US)) {
        USB_Print("[ABORTADO] Paro de emergencia durante retorno.\r\n");
        return;
    }

    HAL_Delay(200);
    MT6826_Data_t l2 = MT6826_Read(idx_l);
    MT6826_Data_t r2 = MT6826_Read(idx_r);

    snprintf(buf, sizeof(buf),
             "Retorno: %s=%3u.%02u (%s) | %s=%3u.%02u (%s)\r\n",
             encoders[idx_l].name, l2.deg_x100 / 100U, l2.deg_x100 % 100U, StatusToStr(l2.state),
             encoders[idx_r].name, r2.deg_x100 / 100U, r2.deg_x100 % 100U, StatusToStr(r2.state));
    USB_Print(buf);
}

/* =========================================================================
 * FUNCIONES PÚBLICAS Y CALLBACKS DE INTERRUPCIÓN
 * ========================================================================= */

void SARA_Diag_Init(void)
{
    // Desactivar Flash SPI integrada de la placa (PB0 en HIGH)
    HAL_GPIO_WritePin(flash_CS_off_GPIO_Port, flash_CS_off_Pin, GPIO_PIN_SET);

    // Asegurar todos los Chip Select de encoders en reposo (HIGH)
    for (uint8_t i = 0; i < 6; i++) {
        HAL_GPIO_WritePin(encoders[i].cs_port, encoders[i].cs_pin, GPIO_PIN_SET);
    }

    // Iniciar con drivers deshabilitados por seguridad
    SetAllMotorsEnable(0);

    HAL_Delay(1500); // Da tiempo a Windows para enumerar el puerto COM virtual
    USB_Print("\r\n=== SARA: DIAGNOSTICO DE SENSORES Y MOTORES ===\r\n"
              "Comandos: [s] Leer 6 encoders | [1] Par 1 | [2] Par 2 | [3] Par 3\r\n"
              "          [e] Habilitar drivers | [d] Deshabilitar | [r] Rearmar E-STOP\r\n");
}

void SARA_Diag_PrintAllEncoders(void)
{
    char buf[220];
    MT6826_Data_t d[6];

    for (uint8_t i = 0; i < 6; i++) {
        d[i] = MT6826_Read(i);
    }

    snprintf(buf, sizeof(buf),
             "IZQ | ML1:%3u.%02u(%s)  ML2:%3u.%02u(%s)  ML3:%3u.%02u(%s)\r\n"
             "DER | MR1:%3u.%02u(%s)  MR2:%3u.%02u(%s)  MR3:%3u.%02u(%s)\r\n",
             d[0].deg_x100 / 100U, d[0].deg_x100 % 100U, StatusToStr(d[0].state),
             d[1].deg_x100 / 100U, d[1].deg_x100 % 100U, StatusToStr(d[1].state),
             d[2].deg_x100 / 100U, d[2].deg_x100 % 100U, StatusToStr(d[2].state),
             d[3].deg_x100 / 100U, d[3].deg_x100 % 100U, StatusToStr(d[3].state),
             d[4].deg_x100 / 100U, d[4].deg_x100 % 100U, StatusToStr(d[4].state),
             d[5].deg_x100 / 100U, d[5].deg_x100 % 100U, StatusToStr(d[5].state));
    USB_Print(buf);
}

void SARA_Diag_EmergencyStop(void)
{
    g_estop_triggered = 1U;
    for (uint8_t i = 0; i < 6; i++) {
        toggles_rem[i] = 0U;
        HAL_TIM_OC_Stop_IT(motors[i].htim, motors[i].channel);
        HAL_GPIO_WritePin(motors[i].ena_port, motors[i].ena_pin, DM566_DISABLE_STATE);
    }
    motors_enabled = 0U;
}

void SARA_Diag_Process(void)
{
    static uint32_t last_print = 0;
    uint8_t cmd = g_usb_cmd;
    g_usb_cmd = 0;

    // Impresión automática de los 6 sensores cada 1 segundo (para verificar que viven)
    if ((HAL_GetTick() - last_print) >= 1000U) {
        last_print = HAL_GetTick();
        if (g_estop_triggered) {
            USB_Print("[E-STOP ACTIVO] Presiona 'r' tras soltar el hongo.\r\n");
        } else {
            SARA_Diag_PrintAllEncoders();
        }
    }

    switch (cmd) {
        case 's': case 'S':
            SARA_Diag_PrintAllEncoders();
            break;
        case '1':
            TestJointPair(0U);
            break;
        case '2':
            TestJointPair(1U);
            break;
        case '3':
            TestJointPair(2U);
            break;
        case 'e': case 'E':
            if (!g_estop_triggered) {
                SetAllMotorsEnable(1U);
                USB_Print("Drivers HABILITADOS.\r\n");
            }
            break;
        case 'd': case 'D':
            SetAllMotorsEnable(0U);
            USB_Print("Drivers DESHABILITADOS.\r\n");
            break;
        case 'r': case 'R':
            if (HAL_GPIO_ReadPin(E_stop_GPIO_Port, E_stop_Pin) == GPIO_PIN_RESET) {
                g_estop_triggered = 0U;
                USB_Print("E-STOP rearmado. Drivers aun deshabilitados.\r\n");
            } else {
                USB_Print("Suelta fisicamente el boton E-STOP antes de rearmar.\r\n");
            }
            break;
        default:
            break;
    }
}

void SARA_Diag_TIM_OC_Callback(TIM_HandleTypeDef *htim)
{
    uint8_t idx = 0xFF;

    if (htim->Instance == TIM4) {
        if      (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) idx = 0; // ML1
        else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2) idx = 1; // ML2
        else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3) idx = 2; // ML3
    } else if (htim->Instance == TIM1) {
        if      (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) idx = 3; // MR1
        else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2) idx = 4; // MR2
        else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3) idx = 5; // MR3
    }

    if (idx >= 6U) return;

    if (toggles_rem[idx] > 1U) {
        toggles_rem[idx]--;
        uint32_t ccr = __HAL_TIM_GET_COMPARE(htim, motors[idx].channel);
        __HAL_TIM_SET_COMPARE(htim, motors[idx].channel, (uint16_t)(ccr + half_period_us[idx]));
    } else {
        toggles_rem[idx] = 0U;
        HAL_TIM_OC_Stop_IT(htim, motors[idx].channel);
    }
}
