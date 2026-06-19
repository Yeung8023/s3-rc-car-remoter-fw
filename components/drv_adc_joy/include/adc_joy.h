#pragma once
/**
 * @file adc_joy.h
 * @brief 2-axis ADC joystick component — IDF v6 adc_oneshot.
 *
 * Both axes live on ADC_UNIT_1.
 * Centre voltage is auto-calibrated at init (16-sample average).
 * Output normalised to [-1.0, +1.0] with dead-zone applied.
 */
#include "esp_err.h"
#include <stdint.h>

typedef struct {
    int adc_unit;   /* ADC_UNIT_1 ordinal (1) */
    int ch_vx;      /* ADC channel for steering  */
    int ch_vy;      /* ADC channel for throttle  */
    float deadzone; /* e.g. 0.08 */
} adc_joy_config_t;

typedef struct {
    float vx;  /* steering  [-1.0, +1.0] */
    float vy;  /* throttle  [-1.0, +1.0] */
} joy_data_t;

esp_err_t adc_joy_init(const adc_joy_config_t *cfg);
void      adc_joy_read(joy_data_t *out);
