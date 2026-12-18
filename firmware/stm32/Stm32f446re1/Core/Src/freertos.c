/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications (9. & 10. Hafta RTOS)
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* USER CODE BEGIN Includes */
#include "mpu9250.h"
#include "servo.h"
#include "pid.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
/* USER CODE END Includes */

/* USER CODE BEGIN PTD */
typedef enum {
    SYS_NORMAL = 0,
    SYS_FAULT_IMU,
    SYS_SAFE_STATE
} SystemState_t;

typedef struct {
    float roll;
    float pitch;
    float out_roll;
    float out_pitch;
    uint32_t imu_ok_count;
    uint32_t imu_err_count;
    SystemState_t state;
} AttitudeData_t;

typedef struct {
    float last_period_ms;
    float max_jitter_ms;
    float exec_time_us;
    float max_exec_time_us;
} RTStats_t;
/* USER CODE END PTD */

/* USER CODE BEGIN Variables */
/* main.c içinde tanımlı donanım ve kontrol nesneleri */
extern UART_HandleTypeDef huart2;
extern Servo_t servo_roll;
extern Servo_t servo_pitch;
extern PID_t pid_roll;
extern PID_t pid_pitch;
extern float target_roll;
extern float target_pitch;
extern uint8_t sensor_status;

/* Paylaşılan uçuş verisi ve gerçek zamanlılık istatistikleri */
AttitudeData_t g_att = {0};
RTStats_t g_rt_ctrl  = {0};

/* FreeRTOS Task ve Mutex Handle'ları */
osMutexId_t attMutexHandle;
osThreadId_t imuTaskHandle;
osThreadId_t controlTaskHandle;
osThreadId_t healthTaskHandle;
osThreadId_t telemetryTaskHandle;
/* USER CODE END Variables */

/* USER CODE BEGIN FunctionPrototypes */
void StartIMUTask(void *argument);
void StartControlTask(void *argument);
void StartHealthTask(void *argument);
void StartTelemetryTask(void *argument);
void MX_FREERTOS_Init(void);
/* USER CODE END FunctionPrototypes */

void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  /* DWT sayacını mikrosaniye (us) ölçümleri için aktif et */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  const osMutexAttr_t attMutex_attributes = {
    .name = "attMutex"
  };
  attMutexHandle = osMutexNew(&attMutex_attributes);
  /* USER CODE END RTOS_MUTEX */
  if (sensor_status == 0) {
      g_att.state = SYS_FAULT_IMU;
  }

  /* USER CODE BEGIN RTOS_THREADS */
  const osThreadAttr_t imuTask_attributes = {
    .name = "Task_IMU",
    .stack_size = 512 * 4,
    .priority = (osPriority_t) osPriorityRealtime,
  };
  imuTaskHandle = osThreadNew(StartIMUTask, NULL, &imuTask_attributes);

  const osThreadAttr_t controlTask_attributes = {
    .name = "Task_Control",
    .stack_size = 512 * 4,
    .priority = (osPriority_t) osPriorityHigh,
  };
  controlTaskHandle = osThreadNew(StartControlTask, NULL, &controlTask_attributes);

  const osThreadAttr_t healthTask_attributes = {
    .name = "Task_Health",
    .stack_size = 256 * 4,
    .priority = (osPriority_t) osPriorityAboveNormal,
  };
  healthTaskHandle = osThreadNew(StartHealthTask, NULL, &healthTask_attributes);

  const osThreadAttr_t telemetryTask_attributes = {
    .name = "Task_Telemetry",
    .stack_size = 512 * 4,
    .priority = (osPriority_t) osPriorityLow,
  };
  telemetryTaskHandle = osThreadNew(StartTelemetryTask, NULL, &telemetryTask_attributes);
  /* USER CODE END RTOS_THREADS */
}

/* USER CODE BEGIN Application */

/* 1. GÖREV: IMU Okuma ve Sensör Füzyonu (100 Hz - 10 ms) */
void StartIMUTask(void *argument)
{
    int16_t ax, ay, az;
    float gyro_x_dps, gyro_y_dps, gyro_z_dps;
    float roll = 0.0f, pitch = 0.0f;
    float roll_trim = 0.0f, pitch_trim = 0.0f;

    /* Başlangıç açısını ivmeölçerden al */
    if (sensor_status == 1 && MPU9250_ReadAccel(&ax, &ay, &az) == HAL_OK) {
        float ax_g = ((ax / ACCEL_SENS) - ACC_X_OFFSET) / ACC_X_SCALE;
        float ay_g = ((ay / ACCEL_SENS) - ACC_Y_OFFSET) / ACC_Y_SCALE;
        float az_g = ((az / ACCEL_SENS) - ACC_Z_OFFSET) / ACC_Z_SCALE;
        roll  = atan2f(ay_g, az_g) * RAD_TO_DEG;
        pitch = atan2f(-ax_g, sqrtf(ay_g * ay_g + az_g * az_g)) * RAD_TO_DEG;
    }

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); /* 10 ms */
    uint32_t last_cyc = DWT->CYCCNT;

    for (;;)
    {
        uint32_t now_cyc = DWT->CYCCNT;
        float dt = (now_cyc - last_cyc) / (float)SystemCoreClock;
        last_cyc = now_cyc;
        if (dt <= 0.0f || dt > 0.1f) dt = 0.01f;

        if (MPU9250_ReadAccel(&ax, &ay, &az) == HAL_OK &&
            MPU9250_ReadGyroDPS(&gyro_x_dps, &gyro_y_dps, &gyro_z_dps) == HAL_OK)
        {
            float ax_g = ((ax / ACCEL_SENS) - ACC_X_OFFSET) / ACC_X_SCALE;
            float ay_g = ((ay / ACCEL_SENS) - ACC_Y_OFFSET) / ACC_Y_SCALE;
            float az_g = ((az / ACCEL_SENS) - ACC_Z_OFFSET) / ACC_Z_SCALE;

            float roll_acc  = atan2f(ay_g, az_g) * RAD_TO_DEG;
            float pitch_acc = atan2f(-ax_g, sqrtf(ay_g * ay_g + az_g * az_g)) * RAD_TO_DEG;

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

            if (osMutexAcquire(attMutexHandle, 5) == osOK) {
                g_att.roll  = roll  - roll_trim;
                g_att.pitch = pitch - pitch_trim;
                g_att.imu_ok_count++;
                g_att.imu_err_count = 0;
                if (g_att.state == SYS_FAULT_IMU) {
                    g_att.state = SYS_NORMAL;
                }
                osMutexRelease(attMutexHandle);
            }
        }
        else
        {
            if (osMutexAcquire(attMutexHandle, 5) == osOK) {
                g_att.imu_err_count++;
                osMutexRelease(attMutexHandle);
            }
            xLastWakeTime = xTaskGetTickCount();
        }

        /* Deterministik 10 ms uyuma */
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

/* 2. GÖREV: PID Kontrol + Servo + 10. Hafta Jitter/ExecTime Ölçümü (100 Hz - 10 ms) */
void StartControlTask(void *argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); /* 10 ms */
    uint32_t prev_start_cyc = DWT->CYCCNT;
    uint8_t warmup = 0;

    for (;;)
    {
        uint32_t start_cyc = DWT->CYCCNT;

        /* Periyot ve Jitter hesabı (ilk 5 döngü ısınma hariç) */
        float period_ms = ((start_cyc - prev_start_cyc) / (float)SystemCoreClock) * 1000.0f;
        prev_start_cyc = start_cyc;

        if (period_ms > 20.0f) {
        	xLastWakeTime = xTaskGetTickCount();
        }

        if (warmup < 5) {
            warmup++;
        } else {
            g_rt_ctrl.last_period_ms = period_ms;
            float jitter = fabsf(period_ms - 10.0f);
            if (jitter > g_rt_ctrl.max_jitter_ms) {
                g_rt_ctrl.max_jitter_ms = jitter;
            }
        }

        float cur_roll = 0.0f, cur_pitch = 0.0f;
        SystemState_t cur_state = SYS_NORMAL;

        if (osMutexAcquire(attMutexHandle, 5) == osOK) {
            cur_roll  = g_att.roll;
            cur_pitch = g_att.pitch;
            cur_state = g_att.state;
            osMutexRelease(attMutexHandle);
        }

        float out_r = 0.0f, out_p = 0.0f;

        if (cur_state == SYS_NORMAL) {
            out_r = PID_Update(&pid_roll,  target_roll,  cur_roll,  0.01f);
            out_p = PID_Update(&pid_pitch, target_pitch, cur_pitch, 0.01f);

            Servo_SetTarget(&servo_roll,  90.0f + out_r);
            Servo_SetTarget(&servo_pitch, 90.0f + out_p);
        } else {
            /* SAFE STATE: Servoları 90° merkeze kilitle */
            PID_Reset(&pid_roll);
            PID_Reset(&pid_pitch);
            Servo_SetTarget(&servo_roll,  90.0f);
            Servo_SetTarget(&servo_pitch, 90.0f);
        }

        Servo_Update(&servo_roll);
        Servo_Update(&servo_pitch);

        if (osMutexAcquire(attMutexHandle, 5) == osOK) {
            g_att.out_roll  = out_r;
            g_att.out_pitch = out_p;
            osMutexRelease(attMutexHandle);
        }

        /* Görevin kendi çalışma süresini (Execution Time - us) ölç */
        uint32_t end_cyc = DWT->CYCCNT;
        float exec_us = ((end_cyc - start_cyc) / (float)SystemCoreClock) * 1000000.0f;
        g_rt_ctrl.exec_time_us = exec_us;
        if (exec_us > g_rt_ctrl.max_exec_time_us) {
            g_rt_ctrl.max_exec_time_us = exec_us;
        }

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

/* 3. GÖREV: Sistem Sağlığı / Fault Detection (20 Hz - 50 ms) */
void StartHealthTask(void *argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(50);

    for (;;)
    {
        if (osMutexAcquire(attMutexHandle, 5) == osOK) {
            /* Arka arkaya 5 kez (50 ms) IMU okunamazsa FAULT/SAFE STATE ilan et */
            if (g_att.imu_err_count >= 5) {
                g_att.state = SYS_FAULT_IMU;
            }
            osMutexRelease(attMutexHandle);
        }

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

/* 4. GÖREV: Telemetri ve Real-Time Raporlama (10 Hz - 100 ms) */
void StartTelemetryTask(void *argument)
{
    char tx_buf[160];
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(100);

    for (;;)
    {
        AttitudeData_t snap;
        if (osMutexAcquire(attMutexHandle, 10) == osOK) {
            snap = g_att;
            osMutexRelease(attMutexHandle);
        }
        const char *st_str = (snap.state == SYS_NORMAL) ? "OK" : "FAULT_SAFE";
        snprintf(tx_buf, sizeof(tx_buf),
        "ST:%s | R:%6.2f OutR:%6.2f | P:%6.2f OutP:%6.2f | T:%5.2fms Jit:%4.2fms Exec:%5.1fus\r\n",
        st_str,
        snap.roll, snap.out_roll,
        snap.pitch, snap.out_pitch,
        g_rt_ctrl.last_period_ms,
        g_rt_ctrl.max_jitter_ms,
        g_rt_ctrl.exec_time_us);
        HAL_UART_Transmit(&huart2, (uint8_t *)tx_buf, strlen(tx_buf), 30);
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
        }
        }
        /* USER CODE END Application */

