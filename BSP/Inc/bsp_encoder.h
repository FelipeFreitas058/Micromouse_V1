#ifndef BSP_ENCODER_H_
#define BSP_ENCODER_H_

#include <stdint.h>
#include <stdbool.h>
#include "bsp_motor.h" /* Reaproveita Motor_ID_t (MOTOR_LEFT / MOTOR_RIGHT) */

/* Parâmetros físicos do conjunto motor + roda */
#define ENC_COUNTS_PER_DISK_REV   28.0f
#define ENC_GEAR_RATIO            20.0f
#define ENC_COUNTS_PER_WHEEL_REV  (ENC_COUNTS_PER_DISK_REV * ENC_GEAR_RATIO) /* 574.0 */
#define WHEEL_DIAMETER_MM         26.0f
#define WHEEL_CIRCUMFERENCE_MM    (3.14159265f * WHEEL_DIAMETER_MM)
#define MM_PER_TICK               (WHEEL_CIRCUMFERENCE_MM / ENC_COUNTS_PER_WHEEL_REV)

/* Ajuste de polaridade (+1 ou -1) caso uma roda conte negativo ao andar para frente */
#define ENC_LEFT_POLARITY         (1)
#define ENC_RIGHT_POLARITY        (1)

void BSP_Encoder_Init(void);
void BSP_Encoder_Update(float dt_sec);
void BSP_Encoder_Reset(void);

int32_t BSP_Encoder_GetTicks(Motor_ID_t motor);
float BSP_Encoder_GetDistanceMM(Motor_ID_t motor);
float BSP_Encoder_GetVelocityMMS(Motor_ID_t motor);
bool BSP_Encoder_IsCountingDown(Motor_ID_t motor);

#endif /* BSP_ENCODER_H_ */
