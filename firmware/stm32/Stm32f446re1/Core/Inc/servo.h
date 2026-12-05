/*
 * servo.h
 *
 *  Created on: 5 Ara 2026
 *      Author: Muhammed Sencer
 */

#ifndef INC_SERVO_H_
#define INC_SERVO_H_

/**
 * servo.h — Hobi servo sürücüsü (STM32 HAL, TIM PWM 50 Hz)
 *
 * Varsayım: Timer tick = 1 MHz (1 tick = 1 µs), ARR = 19999 -> 20 ms periyot.
 * Bu sayede CCR değeri doğrudan mikro-saniye cinsinden pulse genişliğidir.
 *
 * Açı gösterimi: 0..180°, 90° = merkez (gimbal nötr konumu).
 * Kalibrasyon 3 noktalı (0°, 90°, 180°) ve parçalı doğrusal — merkez ayrı
 * ayarlanabildiği için asimetrik servolarda da nötr konum doğru kalır.
 */
#ifndef SERVO_H
#define SERVO_H

#include "main.h"      /* HAL ve TIM_HandleTypeDef buradan gelir */
#include <stdint.h>

#define SERVO_UPDATE_MS   20U     /* 1 PWM periyodu; daha sık güncellemenin anlamı yok */
#define SERVO_US_ABS_MIN  500U    /* Mutlak güvenlik sınırı — kalibrasyonda bile aşılmaz */
#define SERVO_US_ABS_MAX  2500U

typedef struct {
    /* --- Donanım --- */
    TIM_HandleTypeDef *htim;
    uint32_t channel;             /* TIM_CHANNEL_1, TIM_CHANNEL_2 ... */

    /* --- Kalibrasyon (µs) --- */
    uint16_t us_0;                /* 0°   için pulse */
    uint16_t us_90;               /* 90°  için pulse (merkez) */
    uint16_t us_180;              /* 180° için pulse */

    /* --- Yazılım limitleri (derece) — mekanik/gimbal sınırlarının İÇİNDE --- */
    float min_deg;
    float max_deg;

    /* --- Hız limiti (derece/saniye), 0 = limitsiz --- */
    float max_speed_dps;

    /* --- İç durum (elle doldurma) --- */
    float    target_deg;
    float    current_deg;
    uint32_t last_tick;
} Servo_t;

/* PWM'i başlatır ve servoyu start_deg konumuna yollar. */
void    Servo_Init(Servo_t *s, float start_deg);

/* Hedef açıyı ayarlar (limitlere kırpılır). Hareket Servo_Update ile yapılır. */
void    Servo_SetTarget(Servo_t *s, float deg);

/* Ana döngüde olabildiğince sık çağır; bloklamaz. Hız limitini uygular. */
void    Servo_Update(Servo_t *s);

/* Mevcut konum hedefe ulaştı mı? */
uint8_t Servo_AtTarget(const Servo_t *s);

/* Ham pulse yazma (kalibrasyon için). Bunu kullanırken Servo_Update çağırma. */
void    Servo_WriteUs(Servo_t *s, uint16_t us);

/* PWM'i durdurur — servo tork uygulamayı bırakır (gevşer). */
void    Servo_Stop(Servo_t *s);

#endif /* SERVO_H */

#endif /* INC_SERVO_H_ */
