#pragma once
/**
 * @file app_config.h
 * @brief codebase_remoter pin assignments.
 * Pins chosen to match the codebase car — edit if your PCB differs.
 */

/* ─── NRF24L01+ (SPI2) ────────────────────────────────────────── */
#define APP_NRF_MOSI     11
#define APP_NRF_MISO     13
#define APP_NRF_SCK      12
#define APP_NRF_CSN      10
#define APP_NRF_CE       14
#define APP_NRF_CHANNEL  76

/* ─── Joystick ADC ────────────────────────────────────────────── */
#define APP_ADC_UNIT_ID  1   /* ADC_UNIT_1 ordinal */
#define APP_JOY_VX_CH    3   /* ADC_CHANNEL_3 — steering  */
#define APP_JOY_VY_CH    4   /* ADC_CHANNEL_4 — throttle  */
#define APP_JOY_DEADZONE 0.08f

/* ─── I2C + OLED ──────────────────────────────────────────────── */
#define APP_I2C_PORT     0
#define APP_I2C_SDA      8
#define APP_I2C_SCL      9
#define APP_I2C_FREQ_HZ  400000
#define APP_OLED_ADDR    0x3C
