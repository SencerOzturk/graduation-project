/**
 * servo.c — Hobi servo sürücüsü (STM32 HAL, TIM PWM 50 Hz)
 */
#include "servo.h"
#include <math.h>

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* 3 noktalı parçalı doğrusal açı -> µs dönüşümü */
static uint16_t deg_to_us(const Servo_t *s, float deg)
{
    float us;

    if (deg <= 90.0f) {
        us = (float)s->us_0
           + (float)((int32_t)s->us_90 - (int32_t)s->us_0) * (deg / 90.0f);
    } else {
        us = (float)s->us_90
           + (float)((int32_t)s->us_180 - (int32_t)s->us_90) * ((deg - 90.0f) / 90.0f);
    }

    us = clampf(us, (float)SERVO_US_ABS_MIN, (float)SERVO_US_ABS_MAX);
    return (uint16_t)(us + 0.5f);
}

void Servo_WriteUs(Servo_t *s, uint16_t us)
{
    if (us < SERVO_US_ABS_MIN) us = SERVO_US_ABS_MIN;
    if (us > SERVO_US_ABS_MAX) us = SERVO_US_ABS_MAX;
    __HAL_TIM_SET_COMPARE(s->htim, s->channel, us);   /* 1 tick = 1 µs */
}

void Servo_Init(Servo_t *s, float start_deg)
{
    start_deg      = clampf(start_deg, s->min_deg, s->max_deg);
    s->target_deg  = start_deg;
    s->current_deg = start_deg;

    /* Önce CCR'yi yaz, sonra PWM'i başlat: ilk pulse bile doğru olsun */
    Servo_WriteUs(s, deg_to_us(s, start_deg));
    HAL_TIM_PWM_Start(s->htim, s->channel);

    s->last_tick = HAL_GetTick();
}

void Servo_SetTarget(Servo_t *s, float deg)
{
    s->target_deg = clampf(deg, s->min_deg, s->max_deg);
}

void Servo_Update(Servo_t *s)
{
    uint32_t now   = HAL_GetTick();
    uint32_t dt_ms = now - s->last_tick;          /* taşmaya dayanıklı */

    if (dt_ms < SERVO_UPDATE_MS) return;
    s->last_tick = now;

    float err = s->target_deg - s->current_deg;

    /* Hız (slew) limiti: ani akım çekişini azaltır — STM32'den beslerken kritik */
    if (s->max_speed_dps > 0.0f) {
        float step = s->max_speed_dps * ((float)dt_ms / 1000.0f);
        err = clampf(err, -step, step);
    }

    s->current_deg += err;
    Servo_WriteUs(s, deg_to_us(s, s->current_deg));
}

uint8_t Servo_AtTarget(const Servo_t *s)
{
    return (fabsf(s->target_deg - s->current_deg) < 0.01f) ? 1U : 0U;
}

void Servo_Stop(Servo_t *s)
{
    HAL_TIM_PWM_Stop(s->htim, s->channel);
}
