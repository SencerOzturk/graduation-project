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

#include <stdio.h>

extern float gyro_bias_x;
extern float gyro_bias_y;
extern float gyro_bias_z;

void MPU9250_CalibrateGyro(void);

#define GYRO_BIAS_X -375.087341f
#define GYRO_BIAS_Y   74.036664f
#define GYRO_BIAS_Z  -67.764669f

HAL_StatusTypeDef MPU9250_ReadGyroDPS(float *gyro_x_dps, float *gyro_y_dps, float *gyro_z_dps);


#include <math.h>

#define ACCEL_SENS   16384.0f      // ±2g
#define RAD_TO_DEG   57.2957795f


#define ALPHA            0.98f

void Accel_Calibrate6(void);


#define ACC_X_OFFSET  0.01968f
#define ACC_X_SCALE   0.99739f
#define ACC_Y_OFFSET  0.00891f
#define ACC_Y_SCALE   1.00120f
#define ACC_Z_OFFSET -0.05528f
#define ACC_Z_SCALE   1.01690f


#endif
