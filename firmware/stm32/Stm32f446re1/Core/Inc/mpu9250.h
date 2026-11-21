#ifndef MPU9250_H
#define MPU9250_H

#include "main.h"

#define MPU9250_ADDR       (0x68 << 1)

#define WHO_AM_I_REG       0x75
#define PWR_MGMT_1         0x6B
#define ACCEL_CONFIG       0x1C
#define GYRO_CONFIG        0x1B

#define ACCEL_XOUT_H       0x3B
#define GYRO_XOUT_H        0x43

HAL_StatusTypeDef MPU9250_ReadRegister(uint8_t reg, uint8_t *data);
HAL_StatusTypeDef MPU9250_Init(void);
HAL_StatusTypeDef MPU9250_ReadAccel(int16_t *accel_x, int16_t *accel_y, int16_t *accel_z);
HAL_StatusTypeDef MPU9250_ReadGyro(int16_t *gyro_x, int16_t *gyro_y, int16_t *gyro_z);

#endif
