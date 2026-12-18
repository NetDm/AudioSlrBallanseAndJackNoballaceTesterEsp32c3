// main.c — ESP32-S2 Wemos S2 Mini v1.0.0
// GPIO17 (DAC1) — балансный «+», диапазон 128..255
// GPIO18 (DAC2) — балансный «−» (инверсный), диапазон 128..255
//   Оба канала в верхней половине, чтобы не обрезало из-за подтяжки 10 кОм на GPIO18
// GPIO0 — кнопка BOOT
// GPIO15 — встроенный LED: форма (1/2/3 импульса), амплитуда (инверсная)

#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/dac.h"
#include "esp_timer.h"

#define PIN_LED   GPIO_NUM_15
#define PIN_BTN   GPIO_NUM_0

#define N 256
static uint8_t sine[N], tri[N], sq[N];
static volatile uint8_t *wave = sine;
static volatile int idx = 0;
static volatile int form = 0;
static volatile int amp_low = 1;

static void build_tables(void)
{
    for (int i = 0; i < N; i++) {
        float ph = 2.0f * 3.14159265f * i / N;
        sine[i] = (uint8_t)(191.5f + 63.5f * sinf(ph));
        tri[i]  = (uint8_t)(191.5f + (i < N/2 ? i/2 : 127.5f - i/2));
        sq[i]   = (uint8_t)(191.5f + ((i < N/2) ? 0.0f : 127.5f));
    }
}

static void dac_out(uint8_t val)
{
    // Оба канала в диапазоне 128..255, чтобы DAC2 не обрезался подтяжкой 10 кОм
    uint8_t v_pos = 192 + (val >> 1);        // 128..255
    uint8_t v_neg = 192 + ((128 - val) >> 1); // 128..255, инверсный
    dac_output_voltage(DAC_CHANNEL_1, v_pos);
    dac_output_voltage(DAC_CHANNEL_2, v_neg);
}

static void IRAM_ATTR on_timer(void *arg)
{
    (void)arg;
    uint8_t *w = (uint8_t *)wave;
    dac_out(w[idx]);
    idx = (idx + 1) % N;
}

static void set_amp(int low)
{
    amp_low = low;
}

static void btn_task(void *arg)
{
    (void)arg;
    enum { IDLE, ARMED, HELD } st = IDLE;
    int held_ms = 0;
    while (1) {
        int lvl = gpio_get_level(PIN_BTN);
        switch (st) {
        case IDLE:
            if (lvl == 0) {
                vTaskDelay(pdMS_TO_TICKS(50));
                if (gpio_get_level(PIN_BTN) == 0) {
                    st = ARMED;
                    held_ms = 0;
                }
            }
            break;
        case ARMED:
            if (lvl == 0) {
                held_ms += 20;
                if (held_ms >= 500) {
                    set_amp(amp_low ^ 1);
                    st = HELD;
                }
            } else {
                vTaskDelay(pdMS_TO_TICKS(50));
                if (gpio_get_level(PIN_BTN) == 1) {
                    if (held_ms < 500) {
                        form = (form + 1) % 3;
                        wave = (form == 0) ? sine : (form == 1) ? tri : sq;
                    }
                    st = IDLE;
                }
            }
            break;
        case HELD:
            if (lvl == 1) {
                vTaskDelay(pdMS_TO_TICKS(50));
                if (gpio_get_level(PIN_BTN) == 1) st = IDLE;
            }
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static void led_task(void *arg)
{
    (void)arg;
    while (1) {
        int n = form + 1;
        for (int i = 0; i < n; i++) {
            gpio_set_level(PIN_LED, amp_low ? 1 : 0);
            vTaskDelay(pdMS_TO_TICKS(100));
            gpio_set_level(PIN_LED, amp_low ? 0 : 1);
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        gpio_set_level(PIN_LED, amp_low ? 0 : 1);
        vTaskDelay(pdMS_TO_TICKS(300));
    }
}

void app_main(void)
{
    build_tables();

    dac_output_enable(DAC_CHANNEL_1);
    dac_output_enable(DAC_CHANNEL_2);

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_LED),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = 0,
        .pull_down_en = 0,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    gpio_set_direction(PIN_BTN, GPIO_MODE_INPUT);
    gpio_pullup_en(PIN_BTN);

    const esp_timer_create_args_t targs = {
        .callback = on_timer,
        .arg = NULL,
        .name = "dac_timer",
    };
    esp_timer_handle_t timer;
    esp_timer_create(&targs, &timer);
    esp_timer_start_periodic(timer, 1000000 / 256000);

    set_amp(1);

    xTaskCreate(btn_task, "btn", 2048, NULL, 1, NULL);
    xTaskCreate(led_task, "led", 2048, NULL, 1, NULL);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}