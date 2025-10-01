#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/adc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/ledc.h"
#include "esp_log.h"

#define TAG "LDR_LED_PWM"

// --------- ADC (LDR) ----------
#define LDR_CHANNEL     ADC_CHANNEL_7        // GPIO35
#define ADC_UNIT        ADC_UNIT_1
#define OVERSAMPLES     64
#define MA_WINDOW       10

// --------- LEDC (PWM) ----------
#define LED_PIN         25                   // GPIO สำหรับ LED PWM
#define LEDC_MODEX      LEDC_LOW_SPEED_MODE
#define LEDC_TIMERX     LEDC_TIMER_0
#define LEDC_CHANNELX   LEDC_CHANNEL_0
#define LEDC_FREQ_HZ    5000
#define LEDC_DUTY_RES   LEDC_TIMER_13_BIT
#define LEDC_MAX_DUTY   ((1 << LEDC_DUTY_RES) - 1)
#define LED_ACTIVE_LOW  1                    // LED ต่อแบบ Active-Low (GPIO ดึงลงให้ติด)

// --------- GAMMA Correction ----------
#define USE_GAMMA       1
#define GAMMA           2.2f

// ตัวแปร global
static adc_oneshot_unit_handle_t adc_handle;
static adc_cali_handle_t cali_handle;
static int ma_idx = 0, ma_filled = 0;
static float ma_buf[MA_WINDOW];

// Moving Average Filter
static float moving_average(float x) {
    ma_buf[ma_idx] = x;
    ma_idx = (ma_idx + 1) % MA_WINDOW;
    if (ma_filled < MA_WINDOW) ma_filled++;
    float s = 0.0f;
    for (int i = 0; i < ma_filled; i++) s += ma_buf[i];
    return s / ma_filled;
}

// Oversampling
static int adc_read_oversample(int samples) {
    int sum = 0;
    for (int i = 0; i < samples; i++) {
        int raw;
        adc_oneshot_read(adc_handle, LDR_CHANNEL, &raw);
        sum += raw;
    }
    return sum / samples;
}

// Clamp 0..1
static inline float clamp01(float v) {
    if (v < 0.0f) return 0.0f;
    if (v > 1.0f) return 1.0f;
    return v;
}

void app_main(void) {
    // ---------- ADC Oneshot Init ----------
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    adc_oneshot_new_unit(&unit_cfg, &adc_handle);

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,     // ครอบคลุม ~3.9V
        .bitwidth = ADC_BITWIDTH_12,
    };
    adc_oneshot_config_channel(adc_handle, LDR_CHANNEL, &chan_cfg);

    // ---------- Calibration Init ----------
    adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id = ADC_UNIT,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    esp_err_t ret = adc_cali_create_scheme_line_fitting(&cali_cfg, &cali_handle);
    if (ret == ESP_OK) ESP_LOGI(TAG, "ADC Calibration Enabled");
    else ESP_LOGW(TAG, "ADC Calibration not supported");

    // ---------- LEDC Init ----------
    ledc_timer_config_t tcfg = {
        .speed_mode       = LEDC_MODEX,
        .timer_num        = LEDC_TIMERX,
        .duty_resolution  = LEDC_DUTY_RES,
        .freq_hz          = LEDC_FREQ_HZ,
        .clk_cfg          = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&tcfg);

    ledc_channel_config_t ccfg = {
        .gpio_num       = LED_PIN,
        .speed_mode     = LEDC_MODEX,
        .channel        = LEDC_CHANNELX,
        .intr_type      = LEDC_INTR_DISABLE,
        .timer_sel      = LEDC_TIMERX,
        .duty           = 0,
        .hpoint         = 0,
    };
    ledc_channel_config(&ccfg);

    ESP_LOGI(TAG, "LDR on GPIO35 (ADC1_CH7), LED PWM on GPIO%d", LED_PIN);

    // ---------- กำหนดช่วงปรับ ----------
    int adc_min = 200;   // ค่าที่วัดได้ตอนมืดมาก
    int adc_max = 3800;  // ค่าที่วัดได้ตอนแสงจ้า

    while (1) {
        // 1) อ่านค่า ADC (oversampling + filter)
        int raw = adc_read_oversample(OVERSAMPLES);
        float smooth = moving_average((float)raw);

        // 2) คาลิเบรตเป็นแรงดัน (mV)
        int mv = 0;
        if (cali_handle) adc_cali_raw_to_voltage(cali_handle, (int)smooth, &mv);

        float volt = mv / 1000.0f;

        // 3) Normalize 0..1
        float x = ((float)smooth - adc_min) / (adc_max - adc_min);
        x = clamp01(x);

        // 4) Apply gamma
        #if USE_GAMMA
        x = powf(x, GAMMA);
        #endif

        // 5) Map → duty
        int duty = (int)(x * LEDC_MAX_DUTY + 0.5f);
        if (LED_ACTIVE_LOW) duty = LEDC_MAX_DUTY - duty;

        ledc_set_duty(LEDC_MODEX, LEDC_CHANNELX, duty);
        ledc_update_duty(LEDC_MODEX, LEDC_CHANNELX);

        ESP_LOGI(TAG, "ADC=%.0f, Volt=%.2fV, x=%.2f, duty=%d/%d",
                 smooth, volt, x, duty, LEDC_MAX_DUTY);

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
