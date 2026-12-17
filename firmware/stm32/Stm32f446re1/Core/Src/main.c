/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mpu9250.h"
#include <stdio.h>
#include <string.h>
#include "servo.h"
#include "pid.h"
#include <math.h>



/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SERVO_CAL_MODE 0
#define ACTIVE_TEST_SERVO   1

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
Servo_t servo_roll = {
    .htim          = &htim2,
    .channel       = TIM_CHANNEL_1,     /* PA0 */
    .us_0          = 500,
    .us_90         = 1500,
    .us_180        = 2500,
    .min_deg       = 60.0f,
    .max_deg       = 120.0f,
    .max_speed_dps = 120.0f,
};
PID_t pid_roll;
PID_t pid_pitch;

float target_roll  = 0.0f;
float target_pitch = 0.0f;

Servo_t servo_pitch = {
    .htim          = &htim2,
    .channel       = TIM_CHANNEL_2,     /* PA1 */
    .us_0          = 500,
    .us_90         = 1500,
    .us_180        = 2500,
    .min_deg       = 60.0f,
    .max_deg       = 120.0f,
    .max_speed_dps = 120.0f,
};

#if SERVO_CAL_MODE
volatile uint16_t g_cal_us = 1500;
#endif


uint8_t sensor_status;
int16_t ax, ay, az;
int16_t gx, gy, gz;

float accel_x_g, accel_y_g, accel_z_g;
float a_norm, roll_acc, pitch_acc;
float gyro_x_dps, gyro_y_dps, gyro_z_dps;
char uart_buf[128];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_TIM2_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
    Servo_Init(&servo_roll,  90.0f);
    Servo_Init(&servo_pitch, 90.0f);
    HAL_Delay(1000);

    if (MPU9250_Init() == HAL_OK)
    {
        sensor_status = 1;


    }
    else
    {
        sensor_status = 0;
        char *msg = "HATA: MPU9250 bulunamadi (sensor_status = 0)!\r\n";
        HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 100);
    }

    /* Out sınırları -30..+30 derece -> 90 +- 30 = 60..120 derece servo sınırına tam oturur */
    PID_Init(&pid_roll,  1.0f, 0.0f, 0.0f, -30.0f, 30.0f);
    PID_Init(&pid_pitch, 1.0f, 0.0f, 0.0f, -30.0f, 30.0f);

  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED2);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

#if SERVO_CAL_MODE
  while (1)
  {
    Servo_WriteUs(&servo_roll,  g_cal_us);
    Servo_WriteUs(&servo_pitch, g_cal_us);
    HAL_Delay(20);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
#else
  /* 1. DWT hassas zaman sayacını başlat */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
    const uint32_t PERIOD = SystemCoreClock / 100; /* Tam 10 ms (100 Hz) */

    /* 2. Başlangıç açısını ivmeölçerden al */
    if (sensor_status == 1 && MPU9250_ReadAccel(&ax, &ay, &az) == HAL_OK)
    {
        accel_x_g = ((ax / ACCEL_SENS) - ACC_X_OFFSET) / ACC_X_SCALE;
        accel_y_g = ((ay / ACCEL_SENS) - ACC_Y_OFFSET) / ACC_Y_SCALE;
        accel_z_g = ((az / ACCEL_SENS) - ACC_Z_OFFSET) / ACC_Z_SCALE;

        roll_acc  = atan2f(accel_y_g, accel_z_g) * RAD_TO_DEG;
        pitch_acc = atan2f(-accel_x_g, sqrtf(accel_y_g * accel_y_g + accel_z_g * accel_z_g)) * RAD_TO_DEG;
    }

    float roll      = roll_acc;
    float pitch     = pitch_acc;
    float roll_trim = 0.0f;
    float pitch_trim = 0.0f;

    uint32_t last = DWT->CYCCNT;
    uint8_t print_cnt = 0;

    while (1)
    {
        uint32_t now = DWT->CYCCNT;
        float dt = (now - last) / (float)SystemCoreClock;
        last = now;

        if (sensor_status == 1 &&
            MPU9250_ReadAccel(&ax, &ay, &az) == HAL_OK &&
            MPU9250_ReadGyroDPS(&gyro_x_dps, &gyro_y_dps, &gyro_z_dps) == HAL_OK)
        {
            /* 1. Kalibrasyonlu ivmeölçer verisi */
            accel_x_g = ((ax / ACCEL_SENS) - ACC_X_OFFSET) / ACC_X_SCALE;
            accel_y_g = ((ay / ACCEL_SENS) - ACC_Y_OFFSET) / ACC_Y_SCALE;
            accel_z_g = ((az / ACCEL_SENS) - ACC_Z_OFFSET) / ACC_Z_SCALE;

            roll_acc  = atan2f(accel_y_g, accel_z_g) * RAD_TO_DEG;
            pitch_acc = atan2f(-accel_x_g, sqrtf(accel_y_g * accel_y_g + accel_z_g * accel_z_g)) * RAD_TO_DEG;

            /* 2. Complementary Filter */
            roll  = ALPHA * (roll  + gyro_x_dps * dt) + (1.0f - ALPHA) * roll_acc;
            pitch = ALPHA * (pitch + gyro_y_dps * dt) + (1.0f - ALPHA) * pitch_acc;

            /* UART üzerinden 't' ile sıfırlama (trim) desteği */
            uint8_t key;
            if (HAL_UART_Receive(&huart2, &key, 1, 0) == HAL_OK) {
                if (key == 't' || key == 'T') {
                    roll_trim  = roll;
                    pitch_trim = pitch;
                    PID_Reset(&pid_roll);
                    PID_Reset(&pid_pitch);
                }
            }

            float actual_roll  = roll  - roll_trim;
            float actual_pitch = pitch - pitch_trim;

            /* 3. PID Hesaplama */
            float out_roll  = PID_Update(&pid_roll,  target_roll,  actual_roll,  dt);
            float out_pitch = PID_Update(&pid_pitch, target_pitch, actual_pitch, dt);

            /* 4. Servoları 90° merkez etrafında sür */
            Servo_SetTarget(&servo_roll,  90.0f + out_roll);
            Servo_SetTarget(&servo_pitch, 90.0f + out_pitch);

            /* 10 Hz telemetri çıktısı (her 10 döngüde 1) */
            if (++print_cnt >= 10) {
                print_cnt = 0;
                snprintf(uart_buf, sizeof(uart_buf),
                         "R:%6.2f OutR:%6.2f | P:%6.2f OutP:%6.2f\r\n",
                         actual_roll, out_roll, actual_pitch, out_pitch);
                HAL_UART_Transmit(&huart2, (uint8_t *)uart_buf, strlen(uart_buf), 20);
            }
        }
        else
        {
            /* Sensör okunamazsa servoları güvenli merkeze (90°) çek */
            Servo_SetTarget(&servo_roll,  90.0f);
            Servo_SetTarget(&servo_pitch, 90.0f);
        }

        /* Servo PWM güncellemesi (kendi içinde 20 ms kontrolü yapar) */
        Servo_Update(&servo_roll);
        Servo_Update(&servo_pitch);

        /* Döngüyü tam 10 ms (100 Hz) sabit tut */
        while ((DWT->CYCCNT - now) < PERIOD);
    }
#endif
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 89;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
