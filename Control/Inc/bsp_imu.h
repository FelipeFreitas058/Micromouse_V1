#ifndef BSP_IMU_H
#define BSP_IMU_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>

bool  BSP_IMU_Init(I2C_HandleTypeDef *hi2c);
void  BSP_IMU_CalibrateGyroZ(uint16_t samples);

/* Funções não-bloqueantes para uso na ISR de 1 kHz */
void  BSP_IMU_TriggerRead_IT(void);
void  BSP_IMU_OnI2CCompleteISR(void);
float BSP_IMU_GetLastGyroZ_DegS(bool wheels_stopped);
void BSP_IMU_OnI2CErrorISR(void);

#endif
