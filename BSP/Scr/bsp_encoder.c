#include "bsp_encoder.h"
#include "main.h"

/* Handles gerados no main.c (ajuste se TIM2 for direita e TIM5 esquerda) */
extern TIM_HandleTypeDef htim2; /* Encoder Esquerdo */
extern TIM_HandleTypeDef htim5; /* Encoder Direito  */

/* Coeficiente do filtro passa-baixa da velocidade (0.0 a 1.0; menor = mais suave) */
#define VEL_FILTER_ALPHA  0.30f

typedef struct {
    int32_t total_ticks;
    int32_t prev_ticks;
    float distance_mm;
    float velocity_mms;
} Encoder_State_t;

static Encoder_State_t enc_state[2];

void BSP_Encoder_Init(void) {
    /* Inicia a interface de encoder em hardware nos dois timers */
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL);

    BSP_Encoder_Reset();
}

void BSP_Encoder_Reset(void) {
    /* Zera diretamente os registradores CNT de 32 bits */
    TIM2->CNT = 0;
    TIM5->CNT = 0;

    for (uint8_t i = 0; i < 2; i++) {
        enc_state[i].total_ticks  = 0;
        enc_state[i].prev_ticks   = 0;
        enc_state[i].distance_mm  = 0.0f;
        enc_state[i].velocity_mms = 0.0f;
    }
}

void BSP_Encoder_Update(float dt_sec) {
    if (dt_sec <= 0.0f) return;

    /* Leitura atômica direta dos registradores de 32 bits */
    int32_t raw_left  = ((int32_t)TIM2->CNT) * ENC_LEFT_POLARITY;
    int32_t raw_right = ((int32_t)TIM5->CNT) * ENC_RIGHT_POLARITY;

    int32_t current[2] = { raw_left, raw_right };

    for (uint8_t i = 0; i < 2; i++) {
        int32_t delta = current[i] - enc_state[i].prev_ticks;
        enc_state[i].prev_ticks  = current[i];
        enc_state[i].total_ticks = current[i];

        /* Posição linear exata acumulada */
        enc_state[i].distance_mm = (float)current[i] * MM_PER_TICK;

        /* Velocidade instantânea + filtro exponencial para estabilidade do PID */
        float raw_vel = ((float)delta * MM_PER_TICK) / dt_sec;
        enc_state[i].velocity_mms = (VEL_FILTER_ALPHA * raw_vel) +
                                    ((1.0f - VEL_FILTER_ALPHA) * enc_state[i].velocity_mms);
    }
}

int32_t BSP_Encoder_GetTicks(Motor_ID_t motor) {
    return enc_state[motor].total_ticks;
}

float BSP_Encoder_GetDistanceMM(Motor_ID_t motor) {
    return enc_state[motor].distance_mm;
}

float BSP_Encoder_GetVelocityMMS(Motor_ID_t motor) {
    return enc_state[motor].velocity_mms;
}

bool BSP_Encoder_IsCountingDown(Motor_ID_t motor) {
    if (motor == MOTOR_LEFT) {
        return (TIM2->CR1 & TIM_CR1_DIR) != 0;
    } else {
        return (TIM5->CR1 & TIM_CR1_DIR) != 0;
    }
}
