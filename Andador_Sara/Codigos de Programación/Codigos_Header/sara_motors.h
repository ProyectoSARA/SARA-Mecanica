#ifndef INC_SARA_MOTORS_H_
#define INC_SARA_MOTORS_H_

#include "main.h"
#include <stdint.h>

/* =========================================================================
 * PARÁMETROS DEL DRIVER DM566 Y CINEMÁTICA (AJUSTAR SEGÚN BANCO)
 * ========================================================================= */

// Polaridad de ENA (cátodo común estándar: RESET habilita, SET deshabilita).
// Si tu placa de elevadores invierte la señal, intercambia RESET y SET.
#define DM566_ENABLE_STATE      GPIO_PIN_RESET
#define DM566_DISABLE_STATE     GPIO_PIN_SET

#define MOTOR_PULSES_PER_REV    800.0f   // DIP switches del DM566 (800 pulsos/rev)
#define MOTOR_MAX_RPM           200.0f   // Límite seguro de alto torque
#define MOTOR_MIN_RPM           3.0f     // Umbral mínimo para 16-bit timer a 1 us
#define MOTOR_ACCEL_RPM_S       200.0f   // Rampa de aceleración (RPM por segundo)
#define MOTOR_LOOP_DT_S         0.01f    // Periodo de TIM6 = 10 ms (100 Hz)

// Pruebas seguras desde terminal USB
#define JOG_TEST_STEPS          80U      // 80 pasos = 36 grados a 800 pulsos/rev
#define JOG_TEST_RPM            30.0f    // Velocidad baja para pruebas cortas
#define CONT_TEST_RPM           30.0f    // Velocidad para giro continuo con rampa

// Sentido espejo entre pierna izquierda y derecha (0 = normal, 1 = invertido)
#define DIR_INV_ML1             0U
#define DIR_INV_MR1             0U
#define DIR_INV_ML2             0U
#define DIR_INV_MR2             0U
#define DIR_INV_ML3             0U
#define DIR_INV_MR3             0U

typedef enum {
    PAIR_1_HIP   = 0,  // ML1 + MR1
    PAIR_2_KNEE  = 1,  // ML2 + MR2
    PAIR_3_ANKLE = 2   // ML3 + MR3
} MotorPair_t;

/* Variables globales compartidas con interrupciones y USB */
extern volatile uint8_t g_motor_usb_cmd;
extern volatile uint8_t g_estop_active;

/* API principal (reutilizable luego desde tu controlador PID) */
void    SARA_Motors_Init(void);
void    SARA_Motors_EnableAll(uint8_t enable);
void    SARA_Motors_SetPairRPM(MotorPair_t pair, float target_rpm);
uint8_t SARA_Motors_MovePairSteps(MotorPair_t pair, uint32_t steps, int8_t dir, float rpm);
void    SARA_Motors_StopAllSoft(void);
void    SARA_Motors_EmergencyStop(void);
int32_t SARA_Motors_GetStepPos(uint8_t motor_idx);

/* Tareas periódicas y callbacks de interrupción */
void    SARA_Motors_ProcessUSB(void);
void    SARA_Motors_Update10ms(void);
void    SARA_Motors_TIM_OC_Callback(TIM_HandleTypeDef *htim);

#endif /* INC_SARA_MOTORS_H_ */
