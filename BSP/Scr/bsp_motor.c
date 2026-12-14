/*
 * bsp_motor.c
 *
 *  Created on: 28 de nov. de 2026
 *      Author: Felipe
 */


#include "bsp_motor.h"
#include "main.h" /* Traz as definições da HAL do STM32F4 */

/* Avisa ao compilador que htim3 foi criado lá no main.c */
extern TIM_HandleTypeDef htim3;

/* Função privada (static): só existe dentro deste arquivo para evitar repetição */
static void Apply_PWM(Motor_ID_t motor, uint16_t pwm1, uint16_t pwm2) {
    if (motor == MOTOR_LEFT) {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm2);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pwm1);
    } else if (motor == MOTOR_RIGHT) {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, pwm1);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, pwm2);
    }
}

static int16_t Apply_Deadband_Compensation(int16_t speed) {
    if (speed > MOTOR_MAX_SPEED) {
        speed = MOTOR_MAX_SPEED;
    } else if (speed < -MOTOR_MAX_SPEED) {
        speed = -MOTOR_MAX_SPEED;
    }

    /* Se o comando for praticamente zero, corta o PWM para evitar zumbido/vibração */
    if (speed > -MOTOR_ZERO_DEADZONE && speed < MOTOR_ZERO_DEADZONE) {
        return 0;
    }

    /* Remapeia [1 .. 1000] -> [MOTOR_MIN_PWM .. 1000] mantendo o sinal */
    if (speed > 0) {
        return (int16_t)(MOTOR_MIN_PWM +
               ((int32_t)speed * (MOTOR_MAX_SPEED - MOTOR_MIN_PWM)) / MOTOR_MAX_SPEED);
    } else {
        return (int16_t)(-MOTOR_MIN_PWM +
               ((int32_t)speed * (MOTOR_MAX_SPEED - MOTOR_MIN_PWM)) / MOTOR_MAX_SPEED);
    }
}

void BSP_Motor_Init(void) {
    /* Inicia os 4 canais PWM do TIM3 */
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

    /* Garante que os motores comecem parados */
    BSP_Motor_Coast(MOTOR_LEFT);
    BSP_Motor_Coast(MOTOR_RIGHT);
}

void BSP_Motor_SetSpeed(Motor_ID_t motor, int16_t speed) {
    /* 1. Saturação (protege contra valores fora de -1000 a +1000 vindos do PID) */
    if (speed > MOTOR_MAX_SPEED) {
        speed = MOTOR_MAX_SPEED;
    } else if (speed < -MOTOR_MAX_SPEED) {
        speed = -MOTOR_MAX_SPEED;
    }

    /* 2. Compensação de zona morta (lineariza [1..1000] -> [MOTOR_MIN_PWM..1000]) */
    if (speed > -MOTOR_ZERO_DEADZONE && speed < MOTOR_ZERO_DEADZONE) {
        speed = 0;
    } else if (speed > 0) {
        speed = (int16_t)(MOTOR_MIN_PWM +
                ((int32_t)speed * (MOTOR_MAX_SPEED - MOTOR_MIN_PWM)) / MOTOR_MAX_SPEED);
    } else {
        speed = (int16_t)(-MOTOR_MIN_PWM +
                ((int32_t)speed * (MOTOR_MAX_SPEED - MOTOR_MIN_PWM)) / MOTOR_MAX_SPEED);
    }

    /* 3. Pega o valor máximo do contador (ARR) configurado no CubeMX */
    uint32_t period_steps = __HAL_TIM_GET_AUTORELOAD(&htim3);
    uint16_t pwm1 = 0;
    uint16_t pwm2 = 0;

    /* 4. Converte -1000..+1000 para os degraus reais do Timer */
    if (speed > 0) {
        /* Frente (Slow-Decay) */
        uint16_t ccr_val = (uint16_t)(((uint32_t)speed * period_steps) / MOTOR_MAX_SPEED);
        pwm1 = period_steps;
        pwm2 = period_steps - ccr_val;
    } else if (speed < 0) {
        /* Ré (Slow-Decay) */
        uint16_t abs_speed = (uint16_t)(-speed);
        uint16_t ccr_val = (uint16_t)(((uint32_t)abs_speed * period_steps) / MOTOR_MAX_SPEED);
        pwm1 = period_steps - ccr_val;
        pwm2 = period_steps;
    } else {
        /* Velocidade == 0: freio ativo para segurar o robô na posição */
        pwm1 = period_steps;
        pwm2 = period_steps;
    }

    Apply_PWM(motor, pwm1, pwm2);
}

void BSP_Motor_Brake(Motor_ID_t motor) {
    uint32_t period_steps = __HAL_TIM_GET_AUTORELOAD(&htim3);
    Apply_PWM(motor, period_steps, period_steps);
}

void BSP_Motor_Coast(Motor_ID_t motor) {
    Apply_PWM(motor, 0, 0);
}
