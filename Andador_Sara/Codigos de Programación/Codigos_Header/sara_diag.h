#ifndef INC_SARA_DIAG_H_
#define INC_SARA_DIAG_H_

#include "main.h"
#include <stdint.h>

/* =========================================================================
 * AJUSTES DE SEGURIDAD Y MECÁNICA (REVISAR ANTES DE ENERGIZAR 48V)
 * ========================================================================= */

// Polaridad de ENA del DM566:
// Cableado estándar cátodo común (ENA- a GND): RESET habilita, SET deshabilita.
// Si tus drivers están al revés, intercambia RESET y SET.
#define DM566_ENABLE_STATE      GPIO_PIN_RESET
#define DM566_DISABLE_STATE     GPIO_PIN_SET

// Desplazamiento de prueba (con 800 pulsos/rev -> 80 pulsos = 36° de giro)
#define DIAG_TEST_PULSES        80U
// Semiperiodo del pulso en microsegundos (1250 us -> 400 Hz -> 30 RPM aprox.)
#define DIAG_HALF_PERIOD_US     1250U

// Inversión de sentido por motor (0 = normal, 1 = invertido)
// IMPORTANTE: Como las piernas son simétricas (espejo), normalmente un lado
// requiere invertirse para que ambos husillos suban/bajen en la misma dirección.
#define DIR_INV_ML1             0U
#define DIR_INV_MR1             1U
#define DIR_INV_ML2             0U
#define DIR_INV_MR2             1U
#define DIR_INV_ML3             0U
#define DIR_INV_MR3             1U

/* =========================================================================
 * ESTRUCTURAS Y API PÚBLICA
 * ========================================================================= */

typedef enum {
    ENC_OK = 0,
    ENC_ERR_DEAD,      // Bus en 0x00 o 0xFF (desconectado, sin VCC o corto)
    ENC_ERR_CRC,       // Trama corrupta (ruido SPI o CPOL/CPHA incorrecto)
    ENC_ERR_MAG        // Bandera de estado activa (imán débil/ausente o fallo)
} EncoderStatus_t;

typedef struct {
    uint16_t        raw_angle;      // 15 bits (0..32767)
    uint16_t        deg_x100;       // Ángulo en centésimas de grado (0..35999)
    uint8_t         status_bits;    // Bits [2:0] del registro 0x005
    EncoderStatus_t state;
} MT6826_Data_t;

extern volatile uint8_t g_usb_cmd;
extern volatile uint8_t g_estop_triggered;

void SARA_Diag_Init(void);
void SARA_Diag_Process(void);
void SARA_Diag_PrintAllEncoders(void);
void SARA_Diag_EmergencyStop(void);
void SARA_Diag_TIM_OC_Callback(TIM_HandleTypeDef *htim);

#endif /* INC_SARA_DIAG_H_ */
