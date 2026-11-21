#include "mpu9250.h"

extern I2C_HandleTypeDef hi2c1;
uint8_t id = 0;

static HAL_StatusTypeDef MPU9250_WriteRegister(uint8_t reg, uint8_t data)
{
    return HAL_I2C_Mem_Write(
        &hi2c1,
        MPU9250_ADDR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        &data,
        1,
        100
    );
}

HAL_StatusTypeDef MPU9250_ReadRegister(uint8_t reg, uint8_t *data)
{
    return HAL_I2C_Mem_Read(
        &hi2c1,
        MPU9250_ADDR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        1,
        100
    );
}

HAL_StatusTypeDef MPU9250_Init(void)
{
    if (MPU9250_ReadRegister(WHO_AM_I_REG, &id) != HAL_OK)
        return HAL_ERROR;

    // Senin modulun 0x75 dondurdugu icin hem 0x71 hem 0x75 kabul ediliyor
    if (id != 0x71 && id != 0x75)
        return HAL_ERROR;

    // Sensoru uyandir
    if (MPU9250_WriteRegister(PWR_MGMT_1, 0x00) != HAL_OK)
        return HAL_ERROR;

    HAL_Delay(100);

    // Accelerometer: +-2g
    if (MPU9250_WriteRegister(ACCEL_CONFIG, 0x00) != HAL_OK)
        return HAL_ERROR;

    // Gyroscope: +-250 derece/saniye
    if (MPU9250_WriteRegister(GYRO_CONFIG, 0x00) != HAL_OK)
        return HAL_ERROR;

    return HAL_OK;
}

HAL_StatusTypeDef MPU9250_ReadAccel(int16_t *accel_x, int16_t *accel_y, int16_t *accel_z)
{
    uint8_t data[6];

    if (HAL_I2C_Mem_Read(
        &hi2c1,
        MPU9250_ADDR,
        ACCEL_XOUT_H,
        I2C_MEMADD_SIZE_8BIT,
        data,
        6,
        100) != HAL_OK)
    {
        return HAL_ERROR;
    }

    *accel_x = (int16_t)((data[0] << 8) | data[1]);
    *accel_y = (int16_t)((data[2] << 8) | data[3]);
    *accel_z = (int16_t)((data[4] << 8) | data[5]);

    return HAL_OK;
}

HAL_StatusTypeDef MPU9250_ReadGyro(int16_t *gyro_x, int16_t *gyro_y, int16_t *gyro_z)
{
    uint8_t data[6];

    if (HAL_I2C_Mem_Read(
        &hi2c1,
        MPU9250_ADDR,
        GYRO_XOUT_H,
        I2C_MEMADD_SIZE_8BIT,
        data,
        6,
        100) != HAL_OK)
    {
        return HAL_ERROR;
    }

    *gyro_x = (int16_t)((data[0] << 8) | data[1]);
    *gyro_y = (int16_t)((data[2] << 8) | data[3]);
    *gyro_z = (int16_t)((data[4] << 8) | data[5]);

    return HAL_OK;
}
