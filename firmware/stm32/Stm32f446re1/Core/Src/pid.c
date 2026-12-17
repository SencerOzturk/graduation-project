#include "pid.h"

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void PID_Init(PID_t *pid, float kp, float ki, float kd, float out_min, float out_max)
{
    pid->kp             = kp;
    pid->ki             = ki;
    pid->kd             = kd;
    pid->out_min        = out_min;
    pid->out_max        = out_max;
    pid->integral_limit = (out_max - out_min) * 0.5f;
    pid->d_filter_alpha = 0.7f; /* Hafif alçak geçiren filtre */

    PID_Reset(pid);
}

void PID_Reset(PID_t *pid)
{
    pid->integral         = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->prev_derivative  = 0.0f;
    pid->initialized      = 0U;
}

float PID_Update(PID_t *pid, float target, float measurement, float dt)
{
    if (dt <= 0.0f) return 0.0f;

    float error = target - measurement;

    /* İlk çalışmada türev sıçramasını önle */
    if (!pid->initialized) {
        pid->prev_measurement = measurement;
        pid->initialized      = 1U;
    }

    /* 1. Oransal (P) Terim */
    float p_out = pid->kp * error;

    /* 2. İntegral (I) Terim + Clamping Anti-Windup */
    pid->integral += error * dt;
    pid->integral = clampf(pid->integral, -pid->integral_limit, pid->integral_limit);
    float i_out = pid->ki * pid->integral;

    /* 3. Türev (D) Terim (Hedef değişiminden etkilenmemesi için ölçüm üzerinden) */
    float raw_derivative = -(measurement - pid->prev_measurement) / dt;
    float filtered_derivative = pid->d_filter_alpha * raw_derivative
                              + (1.0f - pid->d_filter_alpha) * pid->prev_derivative;
    float d_out = pid->kd * filtered_derivative;

    pid->prev_measurement = measurement;
    pid->prev_derivative  = filtered_derivative;

    /* Toplam Çıkış ve Sınırlama */
    float output = p_out + i_out + d_out;
    output = clampf(output, pid->out_min, pid->out_max);

    return output;
}
