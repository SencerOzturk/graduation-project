#ifndef INC_PID_H_
#define INC_PID_H_

#include <stdint.h>

typedef struct {
    /* --- Kazanç Katsayıları --- */
    float kp;
    float ki;
    float kd;

    /* --- Sınırlar --- */
    float out_min;          /* Örn: -30.0f derece */
    float out_max;          /* Örn: +30.0f derece */
    float integral_limit;   /* Anti-windup üst sınırı */

    /* --- Türev Filtre Katsayısı (0.0 .. 1.0, düşük = daha fazla filtre) --- */
    float d_filter_alpha;

    /* --- İç Durum Değişkenleri --- */
    float integral;
    float prev_measurement;
    float prev_derivative;
    uint8_t initialized;
} PID_t;

/* PID yapısını sıfırlar ve başlatır */
void PID_Init(PID_t *pid, float kp, float ki, float kd, float out_min, float out_max);

/* İntegral ve türev geçmişini temizler (Mod değişimi veya Fault sonrası) */
void PID_Reset(PID_t *pid);

/* 100 Hz döngüde çağrılır; dt saniye cinsindendir (0.01f) */
float PID_Update(PID_t *pid, float target, float measurement, float dt);

#endif /* INC_PID_H_ */
