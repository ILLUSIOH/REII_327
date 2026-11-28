#ifndef REII_PWM_BENCH_H
#define REII_PWM_BENCH_H

#include "esp_err.h"
#include "reii_rf.h"

#define PWM_STREAM_SECONDS 30

typedef struct {
    uint32_t span_us[REII_PWM_CHANNELS];
    uint16_t period_us[REII_PWM_CHANNELS];
    uint8_t duty[REII_PWM_CHANNELS];
    unsigned pulses[REII_PWM_CHANNELS];
    uint8_t flags;
} pwm_bench_result;

esp_err_t pwm_bench_init(void);
pwm_bench_result pwm_bench_measure(const uint8_t requested[REII_PWM_CHANNELS], bool stream);

#endif
