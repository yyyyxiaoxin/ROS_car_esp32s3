#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"

static const char *TAG = "motor_test";

#define PIN_MOTOR_STBY 19
#define PIN_MOTOR_AIN1 16
#define PIN_MOTOR_AIN2 18

// 编码器引脚定义（E?B, E?A 对应用户输入）
// 左前轮 E1B=5, E1A=7
// 左后轮 E2B=4, E2A=6
// 右后轮 E3B=10, E3A=47
// 右前轮 E4B=9, E4A=14

typedef struct {
    int pin_a; // A 相
    int pin_b; // B 相
    volatile int32_t count;
    volatile uint8_t last_state;
    const char *name;
} encoder_t;

static encoder_t encoders[] = {
    { .pin_a = 7,  .pin_b = 5,  .count = 0, .last_state = 0, .name = "LEFT_FRONT"  }, // 左前
    { .pin_a = 6,  .pin_b = 4,  .count = 0, .last_state = 0, .name = "LEFT_REAR"   }, // 左后
    { .pin_a = 47, .pin_b = 10, .count = 0, .last_state = 0, .name = "RIGHT_REAR"  }, // 右后
    { .pin_a = 14, .pin_b = 9,  .count = 0, .last_state = 0, .name = "RIGHT_FRONT" }, // 右前
};

static const int ENCODER_COUNT = sizeof(encoders) / sizeof(encoders[0]);

#define CALIBRATION_REVOLUTIONS 10.0f
#define WHEEL_DIAMETER_M 0.065f
#define WHEEL_CIRCUMFERENCE_M (WHEEL_DIAMETER_M * 3.1415926f)

// ISR: 只做最小工作量，更新对应编码器的计数和状态
static inline uint8_t encoder_read_state_pins(int pin_a, int pin_b)
{
    return (uint8_t)((gpio_get_level(pin_a) << 1) | gpio_get_level(pin_b));
}

static void IRAM_ATTR encoder_isr_handler(void *arg)
{
    encoder_t *enc = (encoder_t *)arg;
    uint8_t state = encoder_read_state_pins(enc->pin_a, enc->pin_b);
    uint8_t last = enc->last_state;

    if (last == state) return;

    if ((last == 0 && state == 1) ||
        (last == 1 && state == 3) ||
        (last == 3 && state == 2) ||
        (last == 2 && state == 0)) {
        enc->count--;
    } else if ((last == 0 && state == 2) ||
               (last == 2 && state == 3) ||
               (last == 3 && state == 1) ||
               (last == 1 && state == 0)) {
        enc->count++;
    }

    enc->last_state = state;
}

static void motor_enable_stby(bool enable)
{
    gpio_set_level(PIN_MOTOR_STBY, enable ? 1 : 0);
}

static void reset_all_encoders(void)
{
    for (int i = 0; i < ENCODER_COUNT; i++) {
        encoders[i].count = 0;
    }
}

// 任务：每秒打印四路编码器计数和 10 圈标定得到的米/脉冲
static void encoder_calibration_task(void *arg)
{
    const float distance_m = CALIBRATION_REVOLUTIONS * WHEEL_CIRCUMFERENCE_M;

    while (1) {
        ESP_LOGI(TAG, "---- encoder calibration: %.1f turns, wheel diameter %.3f m ----",
                 CALIBRATION_REVOLUTIONS, WHEEL_DIAMETER_M);

        for (int i = 0; i < ENCODER_COUNT; i++) {
            int32_t count = encoders[i].count;
            int32_t abs_count = count >= 0 ? count : -count;

            if (abs_count > 0) {
                float meter_per_pulse = distance_m / abs_count;
                ESP_LOGI(TAG, "%s count=%d, abs=%d, meter_per_pulse=%.9f",
                         encoders[i].name, count, abs_count, meter_per_pulse);
            } else {
                ESP_LOGI(TAG, "%s count=0, waiting for rotation", encoders[i].name);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void app_main(void)
{
    esp_log_level_set(TAG, ESP_LOG_INFO);

    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << PIN_MOTOR_STBY) | (1ULL << PIN_MOTOR_AIN1) | (1ULL << PIN_MOTOR_AIN2),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    // 配置所有编码器输入脚
    uint64_t enc_mask = 0;
    for (int i = 0; i < ENCODER_COUNT; i++) {
        enc_mask |= (1ULL << encoders[i].pin_a);
        enc_mask |= (1ULL << encoders[i].pin_b);
    }
    gpio_config_t encoder_conf = {
        .intr_type = GPIO_INTR_ANYEDGE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = enc_mask,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&encoder_conf));

    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    // 为每个编码器的 A/B 引脚注册相同的处理函数，参数为对应的 encoder_t*
    for (int i = 0; i < ENCODER_COUNT; i++) {
        // 初始化 last_state
        encoders[i].last_state = encoder_read_state_pins(encoders[i].pin_a, encoders[i].pin_b);
        encoders[i].count = 0;
        ESP_ERROR_CHECK(gpio_isr_handler_add(encoders[i].pin_a, encoder_isr_handler, &encoders[i]));
        ESP_ERROR_CHECK(gpio_isr_handler_add(encoders[i].pin_b, encoder_isr_handler, &encoders[i]));
    }

    motor_enable_stby(false);
    gpio_set_level(PIN_MOTOR_AIN1, 0);
    gpio_set_level(PIN_MOTOR_AIN2, 0);

    reset_all_encoders();
    ESP_LOGI(TAG, "编码器标定开始：请让每个轮子精确转 %.1f 圈，然后读取对应 count 和 meter_per_pulse",
             CALIBRATION_REVOLUTIONS);

    xTaskCreate(encoder_calibration_task, "encoder_cal", 4096, NULL, 5, NULL);
}
