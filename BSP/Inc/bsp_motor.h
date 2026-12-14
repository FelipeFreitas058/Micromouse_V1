/*
 * bsp_motor.h
 *
 *  Created on: 28 de nov. de 2026
 *      Author: Felipe
 */

#ifndef INC_BSP_MOTOR_H_
#define INC_BSP_MOTOR_H_

#include <stdint.h>

/* Identificação clara dos motores em vez de números mágicos (1 e 2) */
typedef enum {
    MOTOR_LEFT = 0,
    MOTOR_RIGHT = 1
} Motor_ID_t;

/* Escala padronizada de velocidade (-1000 = 100% ré, +1000 = 100% frente) */
#define MOTOR_MAX_SPEED  1000
#define MOTOR_MIN_PWM           150   /* 15% - vence o atrito estático da caixa N20 */
#define MOTOR_ZERO_DEADZONE       5

/* Funções públicas disponíveis para as outras camadas */
void BSP_Motor_Init(void);
void BSP_Motor_SetSpeed(Motor_ID_t motor, int16_t speed);
void BSP_Motor_Brake(Motor_ID_t motor);
void BSP_Motor_Coast(Motor_ID_t motor);

#endif /* INC_BSP_MOTOR_H_ */
