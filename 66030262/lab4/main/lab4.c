#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/adc.h"
#include "driver/gpio.h" // เพิ่ม header สำหรับ GPIO
#include "esp_adc_cal.h"
#include "esp_log.h"

// --- ส่วน ADC (เหมือนเดิม) ---
#define LDR_CHANNEL         ADC1_CHANNEL_7  // GPIO35 (ADC1_CH7)
#define DEFAULT_VREF        1100
#define NO_OF_SAMPLES       64

// --- ส่วน GPIO ที่เพิ่มเข้ามา ---
#define STATUS_LED_GPIO     GPIO_NUM_2      // ขาสำหรับ LED แสดงสถานะ
#define BUZZER_GPIO         GPIO_NUM_4      // ขาสำหรับ Buzzer
#define LDR_THRESHOLD       1000            // ตั้งค่าเกณฑ์แจ้งเตือนที่ 1000

static const char *TAG = "LDR_ALARM";
static esp_adc_cal_characteristics_t *adc_chars;


// --- ฟังก์ชัน check_efuse และ print_char_val_type (เหมือนเดิม) ---
static bool check_efuse(void)
{
    if (esp_adc_cal_check_efuse(ESP_ADC_CAL_VAL_EFUSE_TP) == ESP_OK) {
        ESP_LOGI(TAG, "eFuse Two Point: รองรับ");
    } else {
        ESP_LOGI(TAG, "eFuse Two Point: ไม่รองรับ");
    }
    if (esp_adc_cal_check_efuse(ESP_ADC_CAL_VAL_EFUSE_VREF) == ESP_OK) {
        ESP_LOGI(TAG, "eFuse Vref: รองรับ");
    } else {
        ESP_LOGI(TAG, "eFuse Vref: ไม่รองรับ");
    }
    return true;
}

static void print_char_val_type(esp_adc_cal_value_t val_type)
{
    if (val_type == ESP_ADC_CAL_VAL_EFUSE_TP) {
        ESP_LOGI(TAG, "ใช้การปรับเทียบแบบ Two Point Value");
    } else if (val_type == ESP_ADC_CAL_VAL_EFUSE_VREF) {
        ESP_LOGI(TAG, "ใช้การปรับเทียบแบบ eFuse Vref");
    } else {
        ESP_LOGI(TAG, "ใช้การปรับเทียบแบบ Default Vref");
    }
}


void app_main(void)
{
    // --- ตั้งค่า ADC (เหมือนเดิม) ---
    check_efuse();
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(LDR_CHANNEL, ADC_ATTEN_DB_11);
    adc_chars = calloc(1, sizeof(esp_adc_cal_characteristics_t));
    esp_adc_cal_value_t val_type = esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN_DB_11, ADC_WIDTH_BIT_12, DEFAULT_VREF, adc_chars);
    print_char_val_type(val_type);


    // --- ตั้งค่า GPIO สำหรับ LED และ Buzzer ---
    gpio_reset_pin(STATUS_LED_GPIO);
    gpio_set_direction(STATUS_LED_GPIO, GPIO_MODE_OUTPUT); // ตั้งค่าขา LED เป็น Output
    
    gpio_reset_pin(BUZZER_GPIO);
    gpio_set_direction(BUZZER_GPIO, GPIO_MODE_OUTPUT);     // ตั้งค่าขา Buzzer เป็น Output

    // --- เปิด LED แสดงสถานะว่าระบบพร้อมทำงาน ---
    gpio_set_level(STATUS_LED_GPIO, 1);
    ESP_LOGI(TAG, "ระบบแจ้งเตือนพร้อมทำงาน, LED สถานะติดแล้ว");
    ESP_LOGI(TAG, "---------------------------------------------");


    // --- วนลูปอ่านค่าและตรวจสอบเงื่อนไข ---
    while (1) {
        uint32_t adc_reading = 0;
        
        // การสุ่มสัญญาณหลายครั้ง (เหมือนเดิม)
        for (int i = 0; i < NO_OF_SAMPLES; i++) {
            adc_reading += adc1_get_raw((adc1_channel_t)LDR_CHANNEL);
        }
        adc_reading /= NO_OF_SAMPLES;
        
        // แสดงค่าที่อ่านได้ทาง Serial Monitor
        ESP_LOGI(TAG, "ADC Reading: %lu", (unsigned long)adc_reading);
        
        // --- ตรวจสอบเงื่อนไขการแจ้งเตือน ---
        if (adc_reading < LDR_THRESHOLD) {
            // ถ้าแสงน้อยกว่าเกณฑ์
            ESP_LOGW(TAG, "ตรวจพบแสงน้อย! Buzzer ทำงาน!");
            gpio_set_level(BUZZER_GPIO, 1); // สั่งให้ Buzzer ดัง
        } else {
            // ถ้าแสงมากกว่าหรือเท่ากับเกณฑ์
            gpio_set_level(BUZZER_GPIO, 0); // สั่งให้ Buzzer หยุด
        }
        
        vTaskDelay(pdMS_TO_TICKS(500));  // หน่วงเวลา 0.5 วินาที
    }
}