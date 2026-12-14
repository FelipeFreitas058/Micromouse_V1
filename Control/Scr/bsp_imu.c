#include "bsp_imu.h"
#include <math.h>

#define MPU6050_ADDR        (0x68 << 1)
#define REG_SMPLRT_DIV      0x19
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_GYRO_ZOUT_H     0x47
#define REG_PWR_MGMT_1      0x6B
#define REG_WHO_AM_I        0x75

/* Escala +-2000 deg/s -> sensibilidade = 16.4 LSB / (deg/s) */
#define GYRO_SENSITIVITY    16.4f

static I2C_HandleTypeDef *imu_i2c = NULL;
static float gyro_z_bias = 0.0f;

static uint8_t dma_rx_buf[2];
static volatile int16_t latest_raw_z = 0;
static uint8_t i2c_busy_ticks = 0;

static bool WriteReg(uint8_t reg, uint8_t val) {
    return (HAL_I2C_Mem_Write(imu_i2c, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 5) == HAL_OK);
}

bool BSP_IMU_Init(I2C_HandleTypeDef *hi2c) {
    imu_i2c = hi2c;
    HAL_Delay(50);

    uint8_t who_am_i = 0;
    if (HAL_I2C_Mem_Read(imu_i2c, MPU6050_ADDR, REG_WHO_AM_I, I2C_MEMADD_SIZE_8BIT, &who_am_i, 1, 10) != HAL_OK) {
        return false;
    }
    if (who_am_i != 0x68) {
        return false;
    }

    if (!WriteReg(REG_PWR_MGMT_1, 0x01)) return false;
    HAL_Delay(50); /* Garante estabilização térmica/mecânica do oscilador antes de calibrar */
    if (!WriteReg(REG_SMPLRT_DIV, 0x00)) return false;
    if (!WriteReg(REG_CONFIG, 0x03)) return false;
    if (!WriteReg(REG_GYRO_CONFIG, 0x18)) return false;

    return true;
}

/* Mantém leitura bloqueante apenas no boot/botão (quando TIM1 está parado) */
float BSP_IMU_GetLastGyroZ_DegS(bool wheels_stopped) {
    int16_t raw_z = latest_raw_z;
    float omega_z = ((float)raw_z - gyro_z_bias) / GYRO_SENSITIVITY;

    /* Janela de 3.0 deg/s garante que o drift térmico nunca escape do rastreamento do ZUPT */
    if (wheels_stopped && fabsf(omega_z) < 3.0f) {
        gyro_z_bias = (0.99f * gyro_z_bias) + (0.01f * (float)raw_z);
        return 0.0f;
    }

    return omega_z;
}

void BSP_IMU_OnI2CErrorISR(void) {
    /* Zera a velocidade angular em caso de falha no barramento para evitar giro fantasma */
    latest_raw_z = (int16_t)gyro_z_bias;
}

void BSP_IMU_TriggerRead_IT(void) {
    if (imu_i2c == NULL) {
        return;
    }

    if (HAL_I2C_GetState(imu_i2c) == HAL_I2C_STATE_READY) {
        i2c_busy_ticks = 0;
        HAL_I2C_Mem_Read_IT(imu_i2c, MPU6050_ADDR, REG_GYRO_ZOUT_H,
                            I2C_MEMADD_SIZE_8BIT, dma_rx_buf, 2);
    } else {
        i2c_busy_ticks++;
        if (i2c_busy_ticks > 5) {
            /* Aborta a transação travada sem bloquear a ISR de 1 kHz */
            HAL_I2C_Master_Abort_IT(imu_i2c, MPU6050_ADDR);
            latest_raw_z = (int16_t)gyro_z_bias;
            i2c_busy_ticks = 0;
        }
    }
}

void BSP_IMU_CalibrateGyroZ(uint16_t samples) {
    int32_t sum = 0;
    uint16_t valid = 0;
    uint8_t buf[2];

    for (uint16_t i = 0; i < samples; i++) {
        if (HAL_I2C_Mem_Read(imu_i2c, MPU6050_ADDR, REG_GYRO_ZOUT_H, I2C_MEMADD_SIZE_8BIT, buf, 2, 5) == HAL_OK) {
            int16_t raw_z = (int16_t)((buf[0] << 8) | buf[1]);
            sum += raw_z;
            valid++;
        }
        HAL_Delay(1);
    }

    if (valid > 0) {
        gyro_z_bias = (float)sum / (float)valid;
        latest_raw_z = (int16_t)gyro_z_bias;
    }
}

void BSP_IMU_OnI2CCompleteISR(void) {
    latest_raw_z = (int16_t)((dma_rx_buf[0] << 8) | dma_rx_buf[1]);
}

