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

#define SAMPLE_COUNT 1000

float gyro_bias_x = 0.0f;
float gyro_bias_y = 0.0f;
float gyro_bias_z = 0.0f;

void MPU9250_CalibrateGyro(void)
{
    int32_t gyro_sum_x = 0;
    int32_t gyro_sum_y = 0;
    int32_t gyro_sum_z = 0;

    int16_t gyro_x, gyro_y, gyro_z;

    printf("===== GYROSCOPE CALIBRATION =====\r\n");

    // Sensorun mekanik olarak sabitlenmesini bekle
    HAL_Delay(2000);

    for (int i = 0; i < SAMPLE_COUNT; i++)
    {
        if (MPU9250_ReadGyro(&gyro_x, &gyro_y, &gyro_z) != HAL_OK)
        {
            printf("ERROR: Gyroscope read failed!\r\n");
            return;
        }

        gyro_sum_x += gyro_x;
        gyro_sum_y += gyro_y;
        gyro_sum_z += gyro_z;

        HAL_Delay(10);
    }

    gyro_bias_x = (float)gyro_sum_x / SAMPLE_COUNT;
    gyro_bias_y = (float)gyro_sum_y / SAMPLE_COUNT;
    gyro_bias_z = (float)gyro_sum_z / SAMPLE_COUNT;

    printf("\r\n===== CALIBRATION RESULTS =====\r\n");

    printf("Raw Bias X: %.2f\r\n", gyro_bias_x);
    printf("Raw Bias Y: %.2f\r\n", gyro_bias_y);
    printf("Raw Bias Z: %.2f\r\n", gyro_bias_z);

    printf("\r\n===== BIAS IN DEG/SEC =====\r\n");

    printf("X: %.4f\r\n", gyro_bias_x / 131.0f);
    printf("Y: %.4f\r\n", gyro_bias_y / 131.0f);
    printf("Z: %.4f\r\n", gyro_bias_z / 131.0f);

    printf("\r\nCalibration completed!\r\n");
}

HAL_StatusTypeDef MPU9250_ReadGyroDPS(float *gyro_x_dps, float *gyro_y_dps, float *gyro_z_dps)
{
    int16_t gyro_x_raw = 0;
    int16_t gyro_y_raw = 0;
    int16_t gyro_z_raw = 0;

    // 1. Ham verileri oku
    if (MPU9250_ReadGyro(&gyro_x_raw, &gyro_y_raw, &gyro_z_raw) != HAL_OK)
    {
        return HAL_ERROR;
    }

    // 2. Ham verilerden bias değerlerini çıkar
    float gyro_x_corrected = (float)gyro_x_raw - GYRO_BIAS_X;
    float gyro_y_corrected = (float)gyro_y_raw - GYRO_BIAS_Y;
    float gyro_z_corrected = (float)gyro_z_raw - GYRO_BIAS_Z;

    // 3. Fiziksel birime (derece/saniye - dps) dönüştür
    *gyro_x_dps = gyro_x_corrected / 131.0f;
    *gyro_y_dps = gyro_y_corrected / 131.0f;
    *gyro_z_dps = gyro_z_corrected / 131.0f;

    return HAL_OK;
}


