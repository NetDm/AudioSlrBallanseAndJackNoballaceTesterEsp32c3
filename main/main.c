
//
//--GPIO4 --- 165K -------.--------||------.----------------- OUT_BAL +
//--GPIO5 ----- 100 Ом -----'    100мкФ    |
//                          |             .-.
//--DGND ------6K8 ---------'             | | 2K4
//                                        '-' 
//                              DGND ------+------------------ SLR-GND
//                                         |
//                                        .-.
//                                        | | 2K4
//                                        '-'
//--GPIO6 --- 165K -------.-----||---------'----------------- OUT_BAL -
//--GPIO7 -----100 ОМ ---'    100мкФ
//--DGND ------6K8 ------'
//
//                           DGND ------.--------------------- jack-GND
//                                      |             |
//                                     .-.            |
//                                     | | 2K4       === 10n
//                                     '-'            |
//                                      |             |
//--GPIO3 ---- 165K ------.-----||------'--------------------- OUT_BAL -
//                       |     100мкФ
//--DGND ------1K0 ------'
//


// main.c — 2 legacy-таймера (НЕ gptimer — gptimer на v0.4 висит в start = wdt, два ваших лога)
// OUT_UNB  GPIO3  — небаланс 20 мВ (165к/1к0/100мкФ), прямая форма, 1000 Гц ВСЕГДА (TIMER_0 — не кнопка)
// OUT_BAL+ GPIO4  — баланс «+» (прямая, 165к/2к4/100мкФ, 6к8→sleeve)
// OUT_BAL- GPIO6  — баланс «−» (инверс <=127, 165к/2к4/100мкФ, 6к8→sleeve)
// GPIO5 — шунт 2к4 «+» (0 = 2 мВ, Hi-Z = 47 мВ)
// GPIO7 — шунт 2к4 «−» (0 = 2 мВ, Hi-Z = 47 мВ)
// D4 GPIO12 — LED1 форма (1/2/3 вспышки 150мс, пауза 500мс)
// D5 GPIO13 — LED2 уровень (горит = 2 мВ@1к, не горит = 47 мВ@100 Гц)
// GPIO9 — BOOT: <1с — форма, >1с — уровень+частота баланса (небаланс не трогается)
// 2к4 — низ плеч 1/2 на DGND (не между +/−). 6к8 — только sleeve (не к узлу). 1к0 — низ 3-го канала. 600 Ом — не паять.

#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/timer.h"                         // legacy — warning deprecated в 5.1 — ок (не gptimer)
#include "soc/timer_periph.h"                      // ПРАВКА 1/3: TIMER_0/TIMER_1 (в 5.1 legacy enum — не подтянулся из timer.h)
#include "esp_task_wdt.h"

#define PIN_POS  GPIO_NUM_4
#define PIN_NEG  GPIO_NUM_6
#define PIN_UNB  GPIO_NUM_3
#define PIN_MICA GPIO_NUM_5
#define PIN_MICB GPIO_NUM_7
#define PIN_LED1 GPIO_NUM_12
#define PIN_LED2 GPIO_NUM_13
#define PIN_BTN  GPIO_NUM_9

#define N 256
static uint8_t sine[N], tri[N], sq[N];
static volatile uint8_t *wave = sq;
static volatile int idx_bal = 0, idx_unb = 0;
static volatile int form = 0;
static volatile int mic = 1;

static void build_tables(void) {
    for (int i = 0; i < N; i++) {
        float ph = 2.0f * 3.14159265f * i / N;
        sine[i] = (uint8_t)(127.5f + 127.5f * sinf(ph));
        tri[i]  = (uint8_t)(i < N/2 ? i*255/(N/2) : (N-1-i)*255/(N/2));
        sq[i]   = (i < N/2) ? 255 : 0;
    }
}

static void IRAM_ATTR isr_unb(void *arg) {          // TIMER_0: 1000 Гц всегда, 20 мВ (TIMER_1 не трогает)
    (void)arg;
    gpio_set_level(PIN_UNB, wave[idx_unb] > 127);
    idx_unb = (idx_unb + 1) % N;
}

static void IRAM_ATTR isr_bal(void *arg) {          // TIMER_1: 100/1000 Гц — кнопка (небаланс вне)
    (void)arg;
    uint8_t v = wave[idx_bal];
    gpio_set_level(PIN_POS, v > 127);
    gpio_set_level(PIN_NEG, v <= 127);
    idx_bal = (idx_bal + 1) % N;
}

static void set_mode(int m) {
    mic = m;
    gpio_set_level(PIN_LED2, m ? 1 : 0);
    if (m) {
        gpio_set_direction(PIN_MICA, GPIO_MODE_OUTPUT); gpio_set_level(PIN_MICA, 0);
        gpio_set_direction(PIN_MICB, GPIO_MODE_OUTPUT); gpio_set_level(PIN_MICB, 0);
    } else {
        gpio_set_direction(PIN_MICA, GPIO_MODE_INPUT);
        gpio_set_direction(PIN_MICB, GPIO_MODE_INPUT);
    }
}

static void set_freq(void) {                         // ТОЛЬКО баланс (TIMER_1). TIMER_0 (небаланс) не трогается
    // ПРАВКА 2/3: timer_stop() не существует в legacy 5.1 — УДАЛЕНА (timer_init переинициализирует сам)
    timer_config_t tcfg = {.divider = mic ? 80 : 800, .counter_dir = TIMER_COUNT_UP,
                           .alarm_en = TIMER_ALARM_EN};
    timer_init(TIMER_GROUP_0, 1, &tcfg);
    timer_set_alarm_value(TIMER_GROUP_0, 1, 4);    // 976 Гц (не мерить) | 100,0 Гц ровно
    timer_isr_register(TIMER_GROUP_0, 1, isr_bal, NULL, ESP_INTR_FLAG_IRAM, NULL);
    timer_start(TIMER_GROUP_0, 1);
}

static void wdt_feed(void) { esp_task_wdt_reset(); }

static void btn_task(void *arg) {
    esp_task_wdt_add(NULL);
    enum { IDLE, ARMED, HELD } st = IDLE;
    int held_ms = 0;
    while (1) {
        wdt_feed();
        int lvl = gpio_get_level(PIN_BTN);        // 0 = зажато (BOOT на GND)
        switch (st) {
        case IDLE:
            if (lvl == 0) { vTaskDelay(pdMS_TO_TICKS(50));        // подтверждение 50 мс (дребезг 20–50 — не «нажатие»)
                if (gpio_get_level(PIN_BTN) == 0) { st = ARMED; held_ms = 0; } }   // 50 мс стабильно 0
            break;
        case ARMED:                                               // зажато, считаем время
            if (lvl == 0) { held_ms += 20;
                if (held_ms >= 500) { set_mode(mic ^ 1); set_freq(); st = HELD; } } // ≥500 мс — уровень (не форма)
            else { vTaskDelay(pdMS_TO_TICKS(50));                  // подтверждение отпускания 50 мс
                if (gpio_get_level(PIN_BTN) == 1) { if (held_ms < 500) { form = (form + 1) % 3;   // <500 мс — форма
                    wave = (form==0)? sine : (form==1)? tri : sq; } st = IDLE; } }
            break;
        case HELD:                                                // ждём отпускания (длинное уже сработало)
            if (lvl == 1) { vTaskDelay(pdMS_TO_TICKS(50));
                if (gpio_get_level(PIN_BTN) == 1) st = IDLE; }
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static void led_task(void *arg) {
    esp_task_wdt_add(NULL);
    while (1) {
        wdt_feed();
        int n = form + 1;
        for (int i = 0; i < n; i++) {
            gpio_set_level(PIN_LED1, 1); vTaskDelay(pdMS_TO_TICKS(100)); wdt_feed();
            gpio_set_level(PIN_LED1, 0); vTaskDelay(pdMS_TO_TICKS(100)); wdt_feed();
        }
        vTaskDelay(pdMS_TO_TICKS(300));
    }
}

void app_main(void) {
    build_tables();
    gpio_config_t io = {.pin_bit_mask = (1ULL<<PIN_POS)|(1ULL<<PIN_NEG)|(1ULL<<PIN_UNB)|
                                       (1ULL<<PIN_LED1)|(1ULL<<PIN_LED2),
                        .mode = GPIO_MODE_OUTPUT, .pull_up_en = 0};
    gpio_config(&io);
    gpio_set_direction(PIN_BTN, GPIO_MODE_INPUT); gpio_pullup_en(PIN_BTN);

    // ПРАВКА 3/3: esp_task_wdt_init в 5.1 — структура, не (5, true) — 4.x API убран
    esp_task_wdt_config_t wcfg = {.timeout_ms = 5000, .trigger_panic = false};
    esp_task_wdt_init(&wcfg);

    // небаланс: TIMER_0 — 256 кГц ВСЕГДА (один раз, кнопкой не трогается)
    timer_config_t ucfg = {.divider = 80, .counter_dir = TIMER_COUNT_UP, .alarm_en = TIMER_ALARM_EN};
    timer_init(TIMER_GROUP_0, TIMER_0, &ucfg);
    timer_set_alarm_value(TIMER_GROUP_0, TIMER_0, 4);
    timer_isr_register(TIMER_GROUP_0, TIMER_0, isr_unb, NULL, ESP_INTR_FLAG_IRAM, NULL);
    timer_start(TIMER_GROUP_0, TIMER_0);

    set_mode(1); set_freq();                          // баланс: 2 мВ @ 976 Гц (старт)
    esp_task_wdt_add(NULL);
    xTaskCreate(btn_task, "btn", 2048, NULL, 1, NULL);
    xTaskCreate(led_task, "led", 2048, NULL, 1, NULL);
    while (1) { wdt_feed(); vTaskDelay(pdMS_TO_TICKS(1000)); }
}

