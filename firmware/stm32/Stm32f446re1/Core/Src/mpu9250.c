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


#include <string.h>

extern UART_HandleTypeDef huart2;

static void UART_SendText(const char *str)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)str, strlen(str), 200);
}

static void UART_WaitKey(void)
{
    uint8_t c;
    // Tamponda önceden kalmış karakter varsa temizle
    __HAL_UART_FLUSH_DRREGISTER(&huart2);
    while (HAL_UART_Receive(&huart2, &c, 1, HAL_MAX_DELAY) != HAL_OK);
}

static void MPU_ReadAccel_g(float a[3])
{
    int16_t raw_x = 0, raw_y = 0, raw_z = 0;
    if (MPU9250_ReadAccel(&raw_x, &raw_y, &raw_z) == HAL_OK)
    {
        a[0] = raw_x / ACCEL_SENS;
        a[1] = raw_y / ACCEL_SENS;
        a[2] = raw_z / ACCEL_SENS;
    }
}

static float Accel_AxisAverage(uint8_t axis, uint16_t n)
{
    float sum = 0.0f, a[3] = {0};
    for (uint16_t i = 0; i < n; i++)
    {
        MPU_ReadAccel_g(a);
        sum += a[axis];
        HAL_Delay(5);
    }
    return sum / n;
}

void Accel_Calibrate6(void)
{
    const char *ad[3] = {"X", "Y", "Z"};
    float up[3], dn[3];
    char msg[128];

    UART_SendText("\r\n===== 6 KONUMLU IVMEOLCER KALIBRASYONU =====\r\n");

    for (int k = 0; k < 3; k++)
    {
        snprintf(msg, sizeof(msg), "\r\n%s ekseni YUKARI bakacak sekilde koy, sabitle ve PuTTY'de bir tusa bas...\r\n", ad[k]);
        UART_SendText(msg);
        UART_WaitKey();
        UART_SendText("  Olculuyor, kipirdatma...\r\n");
        HAL_Delay(500);
        up[k] = Accel_AxisAverage(k, 200);
        snprintf(msg, sizeof(msg), "  %s_up = %.4f\r\n", ad[k], up[k]);
        UART_SendText(msg);

        snprintf(msg, sizeof(msg), "%s ekseni ASAGI bakacak sekilde koy, sabitle ve PuTTY'de bir tusa bas...\r\n", ad[k]);
        UART_SendText(msg);
        UART_WaitKey();
        UART_SendText("  Olculuyor, kipirdatma...\r\n");
        HAL_Delay(500);
        dn[k] = Accel_AxisAverage(k, 200);
        snprintf(msg, sizeof(msg), "  %s_down = %.4f\r\n", ad[k], dn[k]);
        UART_SendText(msg);
    }

    UART_SendText("\r\n--- Koda kopyala ---\r\n");
    for (int k = 0; k < 3; k++)
    {
        snprintf(msg, sizeof(msg), "#define ACC_%s_OFFSET %.5ff\r\n", ad[k], (up[k] + dn[k]) / 2.0f);
        UART_SendText(msg);
        snprintf(msg, sizeof(msg), "#define ACC_%s_SCALE  %.5ff\r\n", ad[k], (up[k] - dn[k]) / 2.0f);
        UART_SendText(msg);
    }
    UART_SendText("---------------------\r\n\r\n");
}




