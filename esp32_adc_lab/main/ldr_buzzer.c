#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"

// --- ADC (API ใหม่) ---
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#define TAG "LDR_BUZZER"

// --------- พิน/พารามิเตอร์ ----------
#define LDR_ADC_UNIT         ADC_UNIT_1
#define LDR_ADC_CHANNEL      ADC_CHANNEL_7     // GPIO35 (ADC1_CH7)
#define LDR_ADC_ATTEN        ADC_ATTEN_DB_12   // ครอบคลุม ~3.9V
#define LDR_ADC_BITW         ADC_BITWIDTH_12
#define OVERSAMPLES          32                // อ่านหลายครั้งแล้วเฉลี่ย
#define MA_WINDOW            8                 // Moving Average

#define BUZZER_PIN           19                // GPIO19 → R 10k → Base 2N3904
#define USE_PASSIVE_BUZZER   0                 // 0=Active (แค่ ON/OFF), 1=Passive (ต้อง PWM โทนเสียง)

// -- ถ้าเป็น Passive buzzer ตั้งค่า PWM โทน --
#define BUZZER_PWM_FREQ_HZ   2000              // 2 kHz
#define BUZZER_PWM_RES       LEDC_TIMER_10_BIT
#define BUZZER_PWM_DUTY      ((1 << BUZZER_PWM_RES) / 2)
#define BUZZER_PWM_TIMER     LEDC_TIMER_1
#define BUZZER_PWM_MODE      LEDC_LOW_SPEED_MODE
#define BUZZER_PWM_CHANNEL   LEDC_CHANNEL_1

// --- เกณฑ์แจ้งเตือนแบบ Hysteresis (แก้เอาตามค่าจริงที่อ่านได้) ---
#define THRESH_LOW_RAW       1000              // ต่ำกว่านี้ = "มืด" → ให้ร้อง
#define THRESH_HIGH_RAW      1100              // สูงเกินนี้ = "สว่างพอ" → เงียบ

// (ถ้ามีไฟสถานะ เพิ่มได้)
// #define STATUS_LED_PIN    2

// --------- ตัวแปรภายใน ----------
static adc_oneshot_unit_handle_t adc_handle;
static adc_cali_handle_t cali_handle;

static int ma_idx = 0, ma_filled = 0;
static float ma_buf[MA_WINDOW];

// --------- ฟังก์ชันช่วย ----------
static float moving_average(float x) {
    ma_buf[ma_idx] = x;
    ma_idx = (ma_idx + 1) % MA_WINDOW;
    if (ma_filled < MA_WINDOW) ma_filled++;
    float s = 0.0f;
    for (int i = 0; i < ma_filled; i++) s += ma_buf[i];
    return s / ma_filled;
}

static int adc_read_oversample(int samples) {
    int sum = 0, raw;
    for (int i = 0; i < samples; i++) {
        adc_oneshot_read(adc_handle, LDR_ADC_CHANNEL, &raw);
        sum += raw;
    }
    return sum / samples;
}

static void buzzer_on(void) {
#if USE_PASSIVE_BUZZER
    ledc_set_duty(BUZZER_PWM_MODE, BUZZER_PWM_CHANNEL, BUZZER_PWM_DUTY);
    ledc_update_duty(BUZZER_PWM_MODE, BUZZER_PWM_CHANNEL);
#else
    gpio_set_level(BUZZER_PIN, 1); // ขับฐานทรานซิสเตอร์ → Buzzer ติด
#endif
}

static void buzzer_off(void) {
#if USE_PASSIVE_BUZZER
    ledc_set_duty(BUZZER_PWM_MODE, BUZZER_PWM_CHANNEL, 0);
    ledc_update_duty(BUZZER_PWM_MODE, BUZZER_PWM_CHANNEL);
#else
    gpio_set_level(BUZZER_PIN, 0);
#endif
}

void app_main(void) {
    // ---------- ADC Oneshot ----------
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = LDR_ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc_handle));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = LDR_ADC_ATTEN,
        .bitwidth = LDR_ADC_BITW,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, LDR_ADC_CHANNEL, &chan_cfg));

    // ---------- Calibration (ถ้าบอร์ดรองรับ eFuse) ----------
    adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id = LDR_ADC_UNIT,
        .atten   = LDR_ADC_ATTEN,
        .bitwidth= LDR_ADC_BITW,
    };
    if (adc_cali_create_scheme_line_fitting(&cali_cfg, &cali_handle) == ESP_OK) {
        ESP_LOGI(TAG, "ADC Calibration Enabled");
    } else {
        cali_handle = NULL;
        ESP_LOGW(TAG, "ADC Calibration not supported, ใช้ raw เป็นหลัก");
    }

    // ---------- ตั้งค่า Buzzer ----------
#if USE_PASSIVE_BUZZER
    // ใช้ PWM ที่ขา BUZZER_PIN
    ledc_timer_config_t tcfg = {
        .speed_mode      = BUZZER_PWM_MODE,
        .timer_num       = BUZZER_PWM_TIMER,
        .duty_resolution = BUZZER_PWM_RES,
        .freq_hz         = BUZZER_PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&tcfg));

    ledc_channel_config_t ccfg = {
        .gpio_num   = BUZZER_PIN,
        .speed_mode = BUZZER_PWM_MODE,
        .channel    = BUZZER_PWM_CHANNEL,
        .timer_sel  = BUZZER_PWM_TIMER,
        .duty       = 0,
        .hpoint     = 0,
        .intr_type  = LEDC_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ccfg));
#else
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << BUZZER_PIN,
        .mode = GPIO_MODE_OUTPUT,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    gpio_set_level(BUZZER_PIN, 0);
#endif

    // // ถ้ามีไฟสถานะ
    // gpio_reset_pin(STATUS_LED_PIN);
    // gpio_set_direction(STATUS_LED_PIN, GPIO_MODE_OUTPUT);

    ESP_LOGI(TAG, "LDR: GPIO35 (ADC1_CH7) | BUZZER: GPIO%d | Type: %s",
             BUZZER_PIN, USE_PASSIVE_BUZZER ? "PASSIVE(PWM)" : "ACTIVE(ON/OFF)");

    bool alarm = false;

    while (1) {
        // 1) อ่านค่า LDR ให้เรียบ
        int raw = adc_read_oversample(OVERSAMPLES);
        float smooth = moving_average((float)raw);

        // 2) (ถ้าคาลิเบรตได้) แสดงแรงดัน mV เพื่ออ้างอิง
        int mv = -1;
        if (cali_handle) adc_cali_raw_to_voltage(cali_handle, (int)smooth, &mv);

        // 3) Hysteresis กันกระพริบ
        if (!alarm && smooth < THRESH_LOW_RAW)  alarm = true;   // มืด → เปิดเตือน
        if (alarm  && smooth > THRESH_HIGH_RAW) alarm = false;  // สว่าง → ปิดเตือน

        if (alarm) buzzer_on(); else buzzer_off();

        // // ถ้ามีไฟสถานะ
        // gpio_set_level(STATUS_LED_PIN, alarm ? 1 : 0);

        ESP_LOGI(TAG, "RAW=%.0f  %s%s%s  %s",
                 smooth,
                 (mv >= 0 ? "V=" : ""), (mv >= 0 ? "" : ""),
                 (mv >= 0 ? "" : ""), alarm ? "[ALARM]" : "[OK]");

        vTaskDelay(pdMS_TO_TICKS(50)); // อัปเดต ~20Hz
    }
}
