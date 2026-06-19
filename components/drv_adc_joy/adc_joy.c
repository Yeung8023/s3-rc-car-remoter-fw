/**
 * @file adc_joy.c
 * @brief 2-axis ADC joystick — IDF v6 adc_oneshot + curve-fitting cal.
 */
#include "adc_joy.h"
#include "esp_check.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"

static const char *TAG = "adc_joy";

static adc_oneshot_unit_handle_t s_hdl;
static adc_cali_handle_t         s_cal_vx, s_cal_vy;
static int                       s_ctr_vx, s_ctr_vy;
static adc_channel_t             s_ch_vx, s_ch_vy;
static float                     s_dz;

static esp_err_t cali_init(adc_unit_t unit, adc_channel_t ch,
                            adc_cali_handle_t *out)
{
    adc_cali_curve_fitting_config_t c = {
        .unit_id  = unit,
        .chan     = ch,
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    return adc_cali_create_scheme_curve_fitting(&c, out);
}

static int read_mv(adc_channel_t ch, adc_cali_handle_t cal)
{
    int raw, mv;
    adc_oneshot_read(s_hdl, ch, &raw);
    adc_cali_raw_to_voltage(cal, raw, &mv);
    return mv;
}

esp_err_t adc_joy_init(const adc_joy_config_t *cfg)
{
    s_ch_vx = (adc_channel_t)cfg->ch_vx;
    s_ch_vy = (adc_channel_t)cfg->ch_vy;
    s_dz    = cfg->deadzone;

    adc_oneshot_unit_init_cfg_t uc = { .unit_id = (adc_unit_t)cfg->adc_unit };
    ESP_RETURN_ON_ERROR(adc_oneshot_new_unit(&uc, &s_hdl), TAG, "unit");

    adc_oneshot_chan_cfg_t cc = {
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_RETURN_ON_ERROR(adc_oneshot_config_channel(s_hdl, s_ch_vx, &cc), TAG, "ch_vx");
    ESP_RETURN_ON_ERROR(adc_oneshot_config_channel(s_hdl, s_ch_vy, &cc), TAG, "ch_vy");
    ESP_RETURN_ON_ERROR(cali_init((adc_unit_t)cfg->adc_unit, s_ch_vx, &s_cal_vx), TAG, "cal_vx");
    ESP_RETURN_ON_ERROR(cali_init((adc_unit_t)cfg->adc_unit, s_ch_vy, &s_cal_vy), TAG, "cal_vy");

    /* Auto-centre: 16-sample average */
    long svx = 0, svy = 0;
    for (int i=0; i<16; i++) { svx += read_mv(s_ch_vx, s_cal_vx); svy += read_mv(s_ch_vy, s_cal_vy); }
    s_ctr_vx = (int)(svx / 16);
    s_ctr_vy = (int)(svy / 16);

    ESP_LOGI(TAG, "joy init OK  ctr_vx=%dmV ctr_vy=%dmV", s_ctr_vx, s_ctr_vy);
    return ESP_OK;
}

void adc_joy_read(joy_data_t *out)
{
    int mvx = read_mv(s_ch_vx, s_cal_vx);
    int mvy = read_mv(s_ch_vy, s_cal_vy);

    float vx = (float)(mvx - s_ctr_vx) / (float)s_ctr_vx;
    float vy = (float)(mvy - s_ctr_vy) / (float)s_ctr_vy;

    if (vx >  1.0f) { vx =  1.0f; } if (vx < -1.0f) { vx = -1.0f; }
    if (vy >  1.0f) { vy =  1.0f; } if (vy < -1.0f) { vy = -1.0f; }
    if (vx > -s_dz && vx < s_dz) { vx = 0.0f; }
    if (vy > -s_dz && vy < s_dz) { vy = 0.0f; }

    out->vx = vx;
    out->vy = vy;
}
