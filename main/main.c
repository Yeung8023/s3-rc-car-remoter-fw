/**
 * @file main.c
 * @brief codebase_remoter — joystick → NRF24L01+ TX at 50 Hz.
 *
 * Reuses `shared/rc_types.h` for rc_cmd_t (same type as the car).
 * Reuses `drv_ssd1306` OLED driver from the codebase project.
 *
 * OLED display (10 Hz):
 *   Row 0:  CODEBASE REMOTER
 *   Row 1:  VX: +0.85
 *   Row 2:  VY: +0.42
 *   Row 3:  SEQ: 00001234
 *   Row 4:  OK:NNN  MISS:NNN
 *   Row 5:  CH:76  50Hz
 */
#include "app_config.h"
#include "rc_types.h"
#include "nrf24_tx.h"
#include "adc_joy.h"
#include "ssd1306.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/spi_types.h"
#include "esp_log.h"
#include <stdio.h>

static const char *TAG = "remoter";
static i2c_master_bus_handle_t s_i2c;

void app_main(void)
{
    ESP_LOGI(TAG, "codebase_remoter booting");

    /* ── I2C ─────────────────────────────────────────────────── */
    i2c_master_bus_config_t bc = {
        .i2c_port      = APP_I2C_PORT,
        .sda_io_num    = APP_I2C_SDA,
        .scl_io_num    = APP_I2C_SCL,
        .clk_source    = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bc, &s_i2c));

    /* ── OLED ─────────────────────────────────────────────────── */
    ESP_ERROR_CHECK(ssd1306_init(s_i2c, APP_OLED_ADDR));
    ssd1306_clear();
    ssd1306_draw_str(0, 2, " CODEBASE REMOTER");
    ssd1306_draw_str(0, 4, "  NRF24 TX");
    ssd1306_flush();
    vTaskDelay(pdMS_TO_TICKS(1000));

    /* ── NRF24 TX ─────────────────────────────────────────────── */
    nrf24_tx_config_t nrf = {
        .mosi        = APP_NRF_MOSI,   .miso = APP_NRF_MISO,
        .sck         = APP_NRF_SCK,    .csn  = APP_NRF_CSN,
        .ce          = APP_NRF_CE,
        .spi_host    = SPI2_HOST,
        .channel     = APP_NRF_CHANNEL,
        .payload_len = (uint8_t)sizeof(rc_cmd_t),
    };
    ESP_ERROR_CHECK(nrf24_tx_init(&nrf));

    /* ── ADC joystick ─────────────────────────────────────────── */
    adc_joy_config_t joy_cfg = {
        .adc_unit = APP_ADC_UNIT_ID,
        .ch_vx    = APP_JOY_VX_CH,
        .ch_vy    = APP_JOY_VY_CH,
        .deadzone = APP_JOY_DEADZONE,
    };
    ESP_ERROR_CHECK(adc_joy_init(&joy_cfg));

    /* ── 50 Hz transmit loop ─────────────────────────────────── */
    rc_cmd_t cmd = {0};
    uint32_t ok_cnt = 0, miss_cnt = 0;
    TickType_t wake      = xTaskGetTickCount();
    TickType_t oled_wake = wake;
    char buf[22];

    ESP_LOGI(TAG, "running — 50 Hz NRF24 TX");

    while (1) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));

        joy_data_t joy;
        adc_joy_read(&joy);
        cmd.vx  = joy.vx;
        cmd.vy  = joy.vy;
        cmd.seq++;

        if (nrf24_tx_send((const uint8_t*)&cmd, sizeof(cmd)) == ESP_OK) {
            ok_cnt++;
        } else {
            miss_cnt++;
        }

        if ((xTaskGetTickCount() - oled_wake) >= pdMS_TO_TICKS(100)) {
            oled_wake = xTaskGetTickCount();
            ssd1306_clear();

            ssd1306_draw_str(0, 0, "CODEBASE REMOTER");

            snprintf(buf, sizeof(buf), "VX: %+.2f", (double)cmd.vx);
            ssd1306_draw_str(0, 1, buf);

            snprintf(buf, sizeof(buf), "VY: %+.2f", (double)cmd.vy);
            ssd1306_draw_str(0, 2, buf);

            snprintf(buf, sizeof(buf), "SEQ:%-8lu", (unsigned long)cmd.seq);
            ssd1306_draw_str(0, 3, buf);

            snprintf(buf, sizeof(buf), "OK:%-5lu MISS:%-4lu",
                     (unsigned long)ok_cnt, (unsigned long)miss_cnt);
            ssd1306_draw_str(0, 4, buf);

            snprintf(buf, sizeof(buf), "CH:%d  50Hz", APP_NRF_CHANNEL);
            ssd1306_draw_str(0, 5, buf);

            ssd1306_flush();
        }
    }
}
