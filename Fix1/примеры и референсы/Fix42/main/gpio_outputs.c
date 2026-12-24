// ============================================
// gpio_outputs.c — Fix7: GPIO 13/14/21 как переключаемые выходы (реле)
//                  Fix25: + режим ШИМ (LEDC) с ползунком-диммером
//                  Fix26: + удаление канала («Удалить»/«Вернуть»)
//                  Fix39: + переходы ВКЛ/ВЫКЛ (плавный фейд ШИМ)
//                         + поведение при перезагрузке (на канал)
//                  Fix44: + пины 1-Wire 47/48/17/40 как выходы (переделка)
//                         + динамическое распределение LEDC-таймеров
//
// Для каждого пина на вкладке «Выходы» выбирается режим:
//   - «Сухой контакт» — обычный GPIO Вкл/Выкл (как было до Fix25);
//   - «ШИМ (PWM)»     — аппаратный ШИМ LEDC: яркость 0..100 %,
//     частота и разрешение настраиваются отдельно для каждого канала.
//
// Fix44: выходов СЕМЬ: GPIO13/14/21 (idx 0..2 — «свои» выходы, как было)
// и GPIO47/48/17/40 (idx 3..6 — пины 1-Wire, по умолчанию заняты шинами
// DS18B20). Пин 47/48/17/40 переделывается в выход на вкладке «Выходы»:
// шина 1-Wire на нём закрывается (onewire_manager_bus_detach), выход
// открывается с прежними настройками; «Удалить» возвращает пин шине
// 1-Wire (onewire_manager_bus_attach, датчики ищутся заново).
//
// Fix39: у каждого канала задаются:
//   - переход ВКЛ / переход ВЫКЛ — время ПОЛНОГО хода яркости 0->100 %
//     и 100->0 % в секундах (0..10, 0 = мгновенно). Применимо к ШИМ;
//     «сухой контакт» переключается всегда мгновенно (реле не умеет
//     плавно). Фейд ведёт отдельная задача (тик 20 мс) через ledc_set_duty;
//   - поведение при перезагрузке: «выключен» или «восстановить» —
//     по умолчанию «восстановить» (как раньше: состояние из NVS).
//
// Fix26: канал можно удалить — пин переводится в высокоимпедансный
// ввод и освобождается («свои» выходы) или возвращается шине 1-Wire
// (переделанные пины, Fix44). Канал исчезает с вкладки, из Home Assistant
// и из регистра Modbus (читается 0, записи игнорируются). Настройки
// остаются в NVS (ключ e0..e6 = 0), поэтому «Вернуть выход» восстанав-
// ливает канал с прежними режимом/частотой/разрешением/яркостью.
//
// LEDC ESP32-S3: 8 каналов и 4 таймера в low speed mode. Fix44: канал
// ШИМ = индекс выхода (LEDC_CHANNEL_0..6), а таймеры выделяются
// ДИНАМИЧЕСКИ (до Fix44 таймер был жёстко привязан к индексу):
//   1) если уже есть таймер с той же парой «частота+разрешение» — канал
//      присоединяется к нему (несколько каналов могут делить таймер);
//   2) иначе берётся свободный таймер;
//   3) если свободных нет, но канал сидит на своём таймере один —
//      таймер перенастраивается под новую пару;
//   4) иначе ошибка «нет свободного LEDC-таймера»: независимых частот
//      ШИМ одновременно не больше 4 (ограничение периферии ESP32-S3).
// До Fix44 поведение полностью сохраняется: три канала с разными
// настройками получат таймеры 0/1/2, как и раньше.
//
// Ограничение LEDC: счётчик считает 2^разрешение тиков за период, поэтому
// частота не может быть выше 80 МГц / 2^разрешение (при 10 битах — 78 кГц,
// при 14 битах — 4.8 кГц). Пара «частота + разрешение» проверяется до
// перенастройки железа — в интерфейс возвращается понятное сообщение.
// ============================================

#include "gpio_outputs.h"
#include "modules.h"
#include "onewire_manager.h"   // Fix44: attach/detach шины при переделке пина
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_timer.h"   // Fix41: окно приоритета восстановления
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <string.h>
#include <stdio.h>

#define TAG "GPIO_OUT"

#define GPIO_NVS_NAMESPACE "gpioout"

/* Fix44: размер статуса должен совпадать с числом выходов */
_Static_assert(GPIO_OUT_COUNT == (int)(sizeof(GPIO_OUT_PINS) / sizeof(GPIO_OUT_PINS[0])),
               "GPIO_OUT_COUNT must match GPIO_OUT_PINS size");
_Static_assert(sizeof(((dm4_status_t *)0)->gpio_out) / sizeof(((dm4_status_t *)0)->gpio_out[0]) == GPIO_OUT_COUNT,
               "dm4_status_t gpio arrays must be sized GPIO_OUT_COUNT");

// Fix39: плавный фейд ШИМ
#define GPIO_RAMP_TICK_MS       20      // тик задачи фейда, мс
#define GPIO_RAMP_INSTANT_RATE  5000.0f // %/с — «мгновенно» (один тик)
// Поведение при перезагрузке
#define GPIO_BOOT_OFF       0           // после перезагрузки выключен
#define GPIO_BOOT_RESTORE   1           // восстановить состояние до перезагрузки

// LEDC ESP32-S3: низкоскоростной режим. Fix44: канал ШИМ = индекс выхода
// (LEDC_CHANNEL_0..6), таймер — динамический (см. s_tmr_* ниже).
#define PWM_SPEED_MODE  LEDC_LOW_SPEED_MODE
#define PWM_TIMER_MAX   4      // LEDC_TIMER_0..3

// Fix44: динамическое распределение LEDC-таймеров. Каналы с одинаковой
// парой «частота+разрешение» делят один таймер; независимых пар не больше 4.
static int8_t  s_tmr_of[GPIO_OUT_COUNT] = { -1, -1, -1, -1, -1, -1, -1 }; // таймер канала (-1 — нет)
static bool    s_tmr_used[PWM_TIMER_MAX] = { false, false, false, false };
static int     s_tmr_freq[PWM_TIMER_MAX];
static int     s_tmr_bits[PWM_TIMER_MAX];
static uint8_t s_tmr_refs[PWM_TIMER_MAX];

static bool            s_on[GPIO_OUT_COUNT];
static gpio_out_mode_t s_mode[GPIO_OUT_COUNT];
static int             s_freq[GPIO_OUT_COUNT];
static int             s_bits[GPIO_OUT_COUNT];
static int             s_duty[GPIO_OUT_COUNT];
/* Fix26/Fix44: канал на месте? Для idx 0..2 по умолчанию true (как было);
   для общих пинов 47/48/17/40 (idx 3..6) по умолчанию false — пин занят
   шиной 1-Wire, переделывается в выход на вкладке «Выходы». */
static bool            s_present[GPIO_OUT_COUNT] = { true, true, true, false, false, false, false };

/* Fix39: переходы и поведение при перезагрузке (на канал) */
static uint16_t s_ton10[GPIO_OUT_COUNT];    // переход ВКЛ, десятые секунды (0..100, 0 = мгновенно)
static uint16_t s_toff10[GPIO_OUT_COUNT];   // переход ВЫКЛ, десятые секунды
static uint8_t  s_boot_mode[GPIO_OUT_COUNT];

/* Fix41: канал был восстановлен при загрузке как ВКЛЮЧЕННЫЙ (bt=RESTORE и
   в NVS было g=1). Автосброс правил при старте такие каналы не трогает —
   «как до перезагрузки» важнее автосброса. */
static bool     s_boot_restored_on[GPIO_OUT_COUNT];

/* Fix41: окно приоритета восстановления: 10 с после загрузки MQTT-команды и
   команды соседа не гасят восстановленные GPIO-выходы. Веб и кнопки — нет. */
#define GPIO_BOOT_GRACE_MS  10000
static int64_t  s_boot_ms = 0;

/* Fix43: пин занят самопроверкой (gpio_diag): на ~100 мс команды
   автоматизации/MQTT/сети на этот канал отклоняются, чтобы тест шёл
   по чистому паду и не был перебит сменой режима/уровня */
static bool     s_diag_busy[GPIO_OUT_COUNT];

/* Fix39: плавный фейд ШИМ: применённый уровень и цель, по каналу */
typedef struct {
    float cur;      // применённая яркость, %
    float target;   // цель, %
    bool  active;   // фейд идёт
} gpio_ramp_t;
static gpio_ramp_t s_ramp[GPIO_OUT_COUNT];

static dm4_status_t *s_status = NULL;
static SemaphoreHandle_t s_lock = NULL;

// --------------------------------------------
// Fix44: динамическое распределение LEDC-таймеров.
// Вызывается под s_lock (лезет в общие таблицы таймеров).
// --------------------------------------------
// освободить таймер канала (при уходе из ШИМ)
static void tmr_release(int idx)
{
    int t = s_tmr_of[idx];
    if (t < 0 || t >= PWM_TIMER_MAX) { s_tmr_of[idx] = -1; return; }
    if (s_tmr_refs[t] > 0) s_tmr_refs[t]--;
    if (s_tmr_refs[t] == 0) s_tmr_used[t] = false;
    s_tmr_of[idx] = -1;
}

// выделить таймер каналу под пару freq/bits:
//   1) таймер с той же парой (можно свой — пара совпадает);
//   2) свободный таймер;
//   3) свой таймер, если канал сидит на нём один (пере-настройка);
//   4) -1 — нет свободного таймера.
static int tmr_alloc(int idx, int freq, int bits)
{
    int old = s_tmr_of[idx];
    // 1. таймер с той же парой настроек
    for (int t = 0; t < PWM_TIMER_MAX; t++) {
        if (!s_tmr_used[t] || s_tmr_freq[t] != freq || s_tmr_bits[t] != bits) continue;
        if (t == old) return t;                       // настройки не менялись
        if (old >= 0) tmr_release(idx);               // переехать со старого
        s_tmr_of[idx] = (int8_t)t;
        s_tmr_refs[t]++;
        return t;
    }
    // 2. свободный таймер
    for (int t = 0; t < PWM_TIMER_MAX; t++) {
        if (s_tmr_used[t]) continue;
        if (old >= 0) tmr_release(idx);
        s_tmr_used[t]  = true;
        s_tmr_freq[t]  = freq;
        s_tmr_bits[t]  = bits;
        s_tmr_refs[t]  = 1;
        s_tmr_of[idx]  = (int8_t)t;
        return t;
    }
    // 3. свой таймер, если канал единственный на нём
    if (old >= 0 && s_tmr_refs[old] == 1) {
        s_tmr_freq[old] = freq;
        s_tmr_bits[old] = bits;
        return old;
    }
    return -1;   // не хватило таймеров (максимум 4 независимых пары)
}

// Отразить состояние в общий статус (для /api/status и slave-регистров)
static void reflect(int idx)
{
    if (!s_status) return;
    s_status->gpio_out[idx]  = s_present[idx] ? s_on[idx] : false;   // Fix26
    s_status->gpio_mode[idx] = (uint8_t)s_mode[idx];
    s_status->gpio_freq[idx] = (uint32_t)s_freq[idx];
    s_status->gpio_bits[idx] = (uint8_t)s_bits[idx];
    s_status->gpio_duty[idx] = (uint8_t)s_duty[idx];
    s_status->gpio_present[idx] = s_present[idx];                    // Fix26/Fix44: false для общих пинов = у 1-Wire
}

// duty в единицах LEDC-счётчика из процентов
static uint32_t duty_counts(int idx, int pct)
{
    if (pct <= 0) return 0;
    if (pct > 100) pct = 100;
    uint32_t max = (1u << s_bits[idx]);           // полная шкала 2^бит
    return (uint32_t)(((uint32_t)pct * (max - 1)) / 100u);
}

// --------------------------------------------
// Железо: сухой контакт
// --------------------------------------------
static void hw_apply_dry(int idx)
{
    // если пин был отдан LEDC — вернуть его обычному GPIO
    ledc_stop(PWM_SPEED_MODE, (ledc_channel_t)idx, 0);   // Fix44: канал = idx
    tmr_release(idx);                                    // Fix44: таймер освободился

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << GPIO_OUT_PINS[idx]),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        /* Fix40: внутренняя подтяжка к GND (~45 кОм) — пока устройство
           включено, пин «сухого контакта» не висит в воздухе при выключенном
           состоянии (защита от наводок/незаданного уровня на входе реле или
           драйвера MOSFET). */
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&io);
    gpio_set_level((gpio_num_t)GPIO_OUT_PINS[idx], s_on[idx] ? 1 : 0);
    ESP_LOGI(TAG, "GPIO%d: режим «сухой контакт», уровень %s (%s)",
             GPIO_OUT_PINS[idx], s_on[idx] ? "ON" : "OFF", esp_err_to_name(err));
}

// --------------------------------------------
// Железо: ШИМ (LEDC)
// --------------------------------------------
static esp_err_t hw_apply_pwm(int idx)
{
    /* Fix44: динамический таймер — тот же пара «частота+разрешение»,
       свободный или свой единоличный; -1 = не хватило таймеров */
    int t = tmr_alloc(idx, s_freq[idx], s_bits[idx]);
    if (t < 0 || t >= PWM_TIMER_MAX) {
        ESP_LOGE(TAG, "GPIO%d: не хватило LEDC-таймера для %d Гц/%d бит "
                      "(независимых частот ШИМ не больше %d)",
                 GPIO_OUT_PINS[idx], s_freq[idx], s_bits[idx], PWM_TIMER_MAX);
        return ESP_ERR_NO_MEM;
    }

    ledc_timer_config_t timer_conf = {
        .speed_mode      = PWM_SPEED_MODE,
        .duty_resolution = (ledc_timer_bit_t)s_bits[idx],
        .timer_num       = (ledc_timer_t)t,
        .freq_hz         = (uint32_t)s_freq[idx],
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer_conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO%d: LEDC timer %u бит @ %u Гц: %s",
                 GPIO_OUT_PINS[idx], s_bits[idx], s_freq[idx], esp_err_to_name(err));
        return err;
    }

    ledc_channel_config_t ch_conf = {
        .gpio_num   = GPIO_OUT_PINS[idx],
        .speed_mode = PWM_SPEED_MODE,
        .channel    = (ledc_channel_t)idx,            // Fix44: канал = idx
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = (ledc_timer_t)t,
        .duty       = s_on[idx] ? duty_counts(idx, s_duty[idx]) : 0,
        .hpoint     = 0,
        .flags.output_invert = 0,
    };
    err = ledc_channel_config(&ch_conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO%d: LEDC channel: %s", GPIO_OUT_PINS[idx], esp_err_to_name(err));
        return err;
    }
    /* Fix40: подтяжка к GND на pad'е (только регистры подтяжек, матрицу
       GPIO не трогает): пока устройство включено, пин ШИМ не «висит» при
       выключенном выходе — драйвер MOSFET не приоткрывается от наводок. */
    gpio_pullup_dis((gpio_num_t)GPIO_OUT_PINS[idx]);
    gpio_pulldown_en((gpio_num_t)GPIO_OUT_PINS[idx]);
    ESP_LOGI(TAG, "GPIO%d: ШИМ %s — %d Гц, %d бит, яркость %d %% (LEDC timer %d)",
             GPIO_OUT_PINS[idx], s_on[idx] ? "ВКЛ" : "выкл",
             s_freq[idx], s_bits[idx], s_on[idx] ? s_duty[idx] : 0, t);
    return ESP_OK;
}

// применить текущий режим канала к железу
static void hw_apply(int idx)
{
    if (s_mode[idx] == GPIO_OUT_MODE_PWM) {
        if (hw_apply_pwm(idx) != ESP_OK) {
            // несовместимая частота/разрешение не должны сюда попадать
            // (проверяются в gpio_outputs_configure), но на всякий случай
            // откатываем канал в безопасные настройки по умолчанию
            s_freq[idx] = GPIO_PWM_FREQ_DEFAULT;
            s_bits[idx] = GPIO_PWM_BITS_DEFAULT;
            if (hw_apply_pwm(idx) != ESP_OK) {
                /* Fix44: даже с настройками по умолчанию таймера нет —
                   оставляем канал в сухом контакте как самый безопасный
                   вариант (LEDC для него всё равно остановлен). */
                s_mode[idx] = GPIO_OUT_MODE_DRY;
                hw_apply_dry(idx);
                ESP_LOGE(TAG, "GPIO%d: ШИМ не настроен — канал переведён в сухой контакт",
                         GPIO_OUT_PINS[idx]);
            }
        }
    } else {
        hw_apply_dry(idx);
    }
}

// --------------------------------------------
// Fix39: плавный фейд ШИМ (задача, тик 20 мс).
// Ведёт яркость от cur к target со скоростью перехода ВКЛ (вверх)
// или ВЫКЛ (вниз); 0 с = мгновенно. По завершении — итог в NVS.
// --------------------------------------------
static float ramp_rate_for(int idx, bool up)
{
    uint16_t t10 = up ? s_ton10[idx] : s_toff10[idx];
    float seconds = t10 / 10.0f;
    if (seconds <= 0.05f) return GPIO_RAMP_INSTANT_RATE;
    if (seconds > 10.0f) seconds = 10.0f;
    return 100.0f / seconds;
}

// запустить фейд (или мгновенно применить при 0 с). Вызывается под s_lock.
static void ramp_start_locked(int idx, float target);   // fwd — см. ниже
static void nvs_save(int idx);                          // fwd — определение ниже
static void ramp_start_locked(int idx, float target)
{
    if (!s_present[idx] || s_mode[idx] != GPIO_OUT_MODE_PWM) return;

    if (target == s_ramp[idx].cur) {
        s_ramp[idx].active = false;
        return;
    }
    bool up = target > s_ramp[idx].cur;
    float seconds = (up ? s_ton10[idx] : s_toff10[idx]) / 10.0f;
    if (seconds <= 0.05f) {
        // мгновенно — один шаг
        s_ramp[idx].cur    = target;
        s_ramp[idx].target = target;
        s_ramp[idx].active = false;
        uint32_t d = duty_counts(idx, (int)(target + 0.5f));
        ledc_set_duty(PWM_SPEED_MODE, (ledc_channel_t)idx, d);
        ledc_update_duty(PWM_SPEED_MODE, (ledc_channel_t)idx);
        return;
    }
    s_ramp[idx].target = target;
    s_ramp[idx].active = true;
}

static void ramp_task(void *pv)
{
    TickType_t last_wake = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(GPIO_RAMP_TICK_MS));
        bool finished[GPIO_OUT_COUNT] = { false };

        if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
        for (int i = 0; i < GPIO_OUT_COUNT; i++) {
            if (!s_ramp[i].active) continue;
            // канал удалён или выведен из ШИМ — фейд немедленно прекращаем
            if (!s_present[i] || s_mode[i] != GPIO_OUT_MODE_PWM) {
                s_ramp[i].active = false;
                continue;
            }
            bool up = s_ramp[i].target > s_ramp[i].cur;
            float step = ramp_rate_for(i, up) * (GPIO_RAMP_TICK_MS / 1000.0f);
            if (up) {
                s_ramp[i].cur = (s_ramp[i].target - s_ramp[i].cur <= step)
                                ? s_ramp[i].target : s_ramp[i].cur + step;
            } else {
                s_ramp[i].cur = (s_ramp[i].cur - s_ramp[i].target <= step)
                                ? s_ramp[i].target : s_ramp[i].cur - step;
            }
            uint32_t d = duty_counts(i, (int)(s_ramp[i].cur + 0.5f));
            ledc_set_duty(PWM_SPEED_MODE, (ledc_channel_t)i, d);
            ledc_update_duty(PWM_SPEED_MODE, (ledc_channel_t)i);
            if (s_ramp[i].cur == s_ramp[i].target) {
                s_ramp[i].active = false;
                finished[i] = true;              // итоговая яркость — в NVS
            }
        }
        if (s_status) {
            for (int i = 0; i < GPIO_OUT_COUNT; i++) {
                if (s_ramp[i].active) s_status->gpio_duty[i] = (uint8_t)(s_ramp[i].cur + 0.5f);
            }
        }
        if (s_lock) xSemaphoreGive(s_lock);

        for (int i = 0; i < GPIO_OUT_COUNT; i++) {
            if (finished[i]) nvs_save(i);        // NVS под своим локом внутри
        }
    }
}

// --------------------------------------------
// NVS
// --------------------------------------------
static void nvs_save(int idx)
{
    nvs_handle_t h;
    if (nvs_open(GPIO_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return;
    char key[8];
    snprintf(key, sizeof(key), "e%d", idx); nvs_set_u8(h, key, s_present[idx] ? 1 : 0);   // Fix26
    snprintf(key, sizeof(key), "g%d", idx); nvs_set_u8(h, key, s_on[idx] ? 1 : 0);
    snprintf(key, sizeof(key), "m%d", idx); nvs_set_u8(h, key, (uint8_t)s_mode[idx]);
    snprintf(key, sizeof(key), "f%d", idx); nvs_set_u32(h, key, (uint32_t)s_freq[idx]);
    snprintf(key, sizeof(key), "r%d", idx); nvs_set_u8(h, key, (uint8_t)s_bits[idx]);
    snprintf(key, sizeof(key), "d%d", idx); nvs_set_u8(h, key, (uint8_t)s_duty[idx]);
    /* Fix39: переходы + поведение при перезагрузке */
    snprintf(key, sizeof(key), "ton%d", idx);  nvs_set_u16(h, key, s_ton10[idx]);
    snprintf(key, sizeof(key), "toff%d", idx); nvs_set_u16(h, key, s_toff10[idx]);
    snprintf(key, sizeof(key), "bt%d", idx);   nvs_set_u8(h, key, s_boot_mode[idx]);
    nvs_commit(h);
    nvs_close(h);
}

// --------------------------------------------
// API
// --------------------------------------------
void gpio_outputs_init(dm4_status_t *status)
{
    s_boot_ms = esp_timer_get_time() / 1000;   /* Fix41: старт окна приоритета */
    s_status = status;
    if (s_lock == NULL) s_lock = xSemaphoreCreateMutex();

    /* Fix44: настройки по умолчанию для ВСЕХ каналов (массивы больше не
       имеют статических инициализаторов для 7 элементов) */
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        s_on[i]            = false;
        s_mode[i]          = GPIO_OUT_MODE_DRY;
        s_freq[i]          = GPIO_PWM_FREQ_DEFAULT;
        s_bits[i]          = GPIO_PWM_BITS_DEFAULT;
        s_duty[i]          = GPIO_PWM_DUTY_DEFAULT;
        s_ton10[i]         = 0;
        s_toff10[i]        = 0;
        s_boot_mode[i]     = GPIO_BOOT_RESTORE;
        s_boot_restored_on[i] = false;
        s_diag_busy[i]     = false;
        s_ramp[i].cur = s_ramp[i].target = 0.0f;
        s_ramp[i].active = false;
        s_tmr_of[i]        = -1;
        /* состав каналов: для общих пинов 47/48/17/40 по умолчанию false
           (пин у 1-Wire); ключ NVS e%d ниже переопределит, если пин был
           переделен в выход (e=1) или «свой» выход удалён (e=0) */
        s_present[i] = (i < GPIO_OUT_BASE_COUNT);
    }

    // Восстановление последнего состояния и настроек из NVS
    nvs_handle_t h;
    if (nvs_open(GPIO_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        for (int i = 0; i < GPIO_OUT_COUNT; i++) {
            uint8_t v = 0;
            char key[8];
            // Fix26: канал на месте? ключ отсутствует у обновлений с прошлых
            // версий — считаем канал присутствующим (обратная совместимость)
            snprintf(key, sizeof(key), "e%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_present[i] = (v != 0);
            snprintf(key, sizeof(key), "g%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_on[i] = (v == 1);
            snprintf(key, sizeof(key), "m%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_mode[i] = (v == 1) ? GPIO_OUT_MODE_PWM : GPIO_OUT_MODE_DRY;
            snprintf(key, sizeof(key), "f%d", i);
            uint32_t f = 0;
            if (nvs_get_u32(h, key, &f) == ESP_OK && f >= 1 && f <= GPIO_PWM_FREQ_MAX_HZ) s_freq[i] = (int)f;
            snprintf(key, sizeof(key), "r%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK && v >= 1 && v <= GPIO_PWM_BITS_MAX) s_bits[i] = v;
            snprintf(key, sizeof(key), "d%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_duty[i] = (v > 100) ? 100 : v;
            /* Fix39: переходы + поведение при перезагрузке.
               Ключей может не быть у обновлений с прошлых версий —
               defaults: переходы мгновенные (как раньше), состояние
               восстанавливается (как раньше). */
            snprintf(key, sizeof(key), "ton%d", i);
            uint16_t t16 = 0;
            if (nvs_get_u16(h, key, &t16) == ESP_OK) s_ton10[i] = (t16 > 100) ? 100 : t16;
            snprintf(key, sizeof(key), "toff%d", i);
            if (nvs_get_u16(h, key, &t16) == ESP_OK) s_toff10[i] = (t16 > 100) ? 100 : t16;
            snprintf(key, sizeof(key), "bt%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) {
                s_boot_mode[i] = (v == GPIO_BOOT_RESTORE) ? GPIO_BOOT_RESTORE : GPIO_BOOT_OFF;
            }
            // защита от невалидной пары «частота + разрешение» в NVS
            int max_freq = 0;
            if (!gpio_outputs_freq_bits_ok(s_freq[i], s_bits[i], &max_freq)) {
                s_freq[i] = GPIO_PWM_FREQ_DEFAULT;
                s_bits[i] = GPIO_PWM_BITS_DEFAULT;
            }
        }
        nvs_close(h);
    }

    /* Fix39: «после перезагрузки выключен» (bt=0) — состояние из NVS
       игнорируется, канал включается погашенным. По умолчанию (bt=1)
       состояние восстанавливается, как раньше. */
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        s_boot_restored_on[i] = false;   /* Fix41 */
        if (s_boot_mode[i] == GPIO_BOOT_OFF) {
            if (s_on[i]) {
                ESP_LOGI(TAG, "GPIO%d: после перезагрузки выключен (настройка канала)", GPIO_OUT_PINS[i]);
            }
            s_on[i] = false;
        } else if (s_on[i] && s_present[i]) {
            /* Fix41: канал восстановлен как включённый — автосброс правил
               при старте его не погасит */
            s_boot_restored_on[i] = true;
        }
        // Fix39: стартовая точка фейда = применённая яркость
        s_ramp[i].cur    = (s_mode[i] == GPIO_OUT_MODE_PWM && s_on[i]) ? (float)s_duty[i] : 0.0f;
        s_ramp[i].target = s_ramp[i].cur;
        s_ramp[i].active = false;
    }

    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        if (s_present[i]) {
            hw_apply(i);                     // Fix26: удалённый канал железа не трогаем
        }
        reflect(i);
        if (!s_present[i]) {
            if (gpio_outputs_is_shared(i)) {
                /* Fix44: общий пин не переделен в выход — работает шина 1-Wire */
                ESP_LOGI(TAG, "GPIO%d (idx %d): пин занят шиной 1-Wire (переделать в выход: вкладка «Выходы»)",
                         GPIO_OUT_PINS[i], i);
            } else {
                ESP_LOGI(TAG, "GPIO%d (idx %d): канал удалён — пин свободен (вернуть: вкладка «Выходы»)",
                         GPIO_OUT_PINS[i], i);
            }
        }
    }

    /* Fix39: задача плавного фейда ШИМ */
    if (xTaskCreate(ramp_task, "gpio_ramp", 2560, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create gpio ramp task!");
    }
}

void gpio_outputs_set(int idx, bool on)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_present[idx]) {                   // Fix26: канал удалён — управлять нельзя
        if (s_lock) xSemaphoreGive(s_lock);
        return;
    }
    if (s_diag_busy[idx]) {                  // Fix43: идёт самопроверка пина
        if (s_lock) xSemaphoreGive(s_lock);
        ESP_LOGW(TAG, "GPIO%d: команда отклонена — идёт самопроверка пина", GPIO_OUT_PINS[idx]);
        return;
    }
    s_on[idx] = on;
    if (s_mode[idx] == GPIO_OUT_MODE_PWM) {
        /* Fix39: яркость ведём плавно — переход ВКЛ (вверх) или ВЫКЛ
           (в 0); 0 с в настройке = мгновенно, как раньше */
        float target = on ? (float)s_duty[idx] : 0.0f;
        ramp_start_locked(idx, target);
        ESP_LOGI(TAG, "GPIO%d ШИМ -> %s (яркость %d %%)%s",
                 GPIO_OUT_PINS[idx], on ? "ON" : "OFF", on ? s_duty[idx] : 0,
                 s_ramp[idx].active ? " — плавно" : "");
    } else {
        gpio_set_level((gpio_num_t)GPIO_OUT_PINS[idx], on ? 1 : 0);
        ESP_LOGI(TAG, "GPIO%d -> %s", GPIO_OUT_PINS[idx], on ? "ON" : "OFF");
    }
    reflect(idx);
    nvs_save(idx);
    if (s_lock) xSemaphoreGive(s_lock);
}

void gpio_outputs_toggle(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    gpio_outputs_set(idx, !gpio_outputs_get(idx));
}

bool gpio_outputs_get(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return false;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    /* Fix44: пин у 1-Wire (idx 3..6, present=false) состояния не имеет */
    bool v = s_present[idx] ? s_on[idx] : false;
    if (s_lock) xSemaphoreGive(s_lock);
    return v;
}

int gpio_outputs_pin(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return -1;
    return GPIO_OUT_PINS[idx];
}

// --- Fix25: ШИМ ---

gpio_out_mode_t gpio_outputs_mode(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return GPIO_OUT_MODE_DRY;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    gpio_out_mode_t m = s_mode[idx];
    if (s_lock) xSemaphoreGive(s_lock);
    return m;
}

int gpio_outputs_freq(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return GPIO_PWM_FREQ_DEFAULT;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    int v = s_freq[idx];
    if (s_lock) xSemaphoreGive(s_lock);
    return v;
}

int gpio_outputs_bits(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return GPIO_PWM_BITS_DEFAULT;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    int v = s_bits[idx];
    if (s_lock) xSemaphoreGive(s_lock);
    return v;
}

int gpio_outputs_duty(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return 0;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    int v = s_duty[idx];
    if (s_lock) xSemaphoreGive(s_lock);
    return v;
}

bool gpio_outputs_freq_bits_ok(int freq, int bits, int *max_freq)
{
    if (bits < 1 || bits > GPIO_PWM_BITS_MAX) return false;
    if (freq < 1 || freq > GPIO_PWM_FREQ_MAX_HZ) return false;
    // LEDC: период = 2^бит тиков счётчика при такте 80 МГц
    int max = 80000000 >> bits;
    if (max_freq) *max_freq = max;
    return freq <= max;
}

esp_err_t gpio_outputs_configure(int idx, gpio_out_mode_t mode, int freq, int bits)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return ESP_ERR_INVALID_ARG;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    bool present = s_present[idx];           // Fix26: удалённый канал не конфигурируем
    if (s_lock) xSemaphoreGive(s_lock);
    if (!present) return ESP_ERR_INVALID_STATE;
    if (mode != GPIO_OUT_MODE_DRY && mode != GPIO_OUT_MODE_PWM) return ESP_ERR_INVALID_ARG;

    int max_freq = 0;
    if (!gpio_outputs_freq_bits_ok(freq, bits, &max_freq)) {
        ESP_LOGW(TAG, "GPIO%d: отвергнута конфигурация %d Гц / %d бит (макс %d Гц)",
                 GPIO_OUT_PINS[idx], freq, bits, max_freq);
        return ESP_ERR_INVALID_ARG;
    }

    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    gpio_out_mode_t old_mode = s_mode[idx];
    s_mode[idx] = mode;
    s_freq[idx] = freq;
    s_bits[idx] = bits;
    hw_apply(idx);
    reflect(idx);
    nvs_save(idx);
    if (s_lock) xSemaphoreGive(s_lock);

    if (old_mode != mode) {
        ESP_LOGI(TAG, "GPIO%d: режим изменён на «%s»",
                 GPIO_OUT_PINS[idx], (mode == GPIO_OUT_MODE_PWM) ? "ШИМ" : "сухой контакт");
    }
    return ESP_OK;
}

void gpio_outputs_set_duty(int idx, int pct)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;

    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_mode[idx] != GPIO_OUT_MODE_PWM || !s_present[idx]) {   // Fix26: удалённый — тоже нет
        if (s_lock) xSemaphoreGive(s_lock);
        return;                     // сухой контакт яркостью не управляется
    }
    if (s_diag_busy[idx]) {                  // Fix43: идёт самопроверка пина
        if (s_lock) xSemaphoreGive(s_lock);
        ESP_LOGW(TAG, "GPIO%d: яркость отклонена — идёт самопроверка пина", GPIO_OUT_PINS[idx]);
        return;
    }
    s_duty[idx] = pct;
    s_on[idx] = (pct > 0);          // 0 % = выключен
    /* Fix39: яркость ведём плавно — вверх переход ВКЛ, вниз ВЫКЛ;
       0 с в настройке = мгновенно, как раньше */
    ramp_start_locked(idx, (float)pct);
    reflect(idx);
    nvs_save(idx);
    if (s_lock) xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "GPIO%d ШИМ яркость -> %d %% (%s)%s", GPIO_OUT_PINS[idx], pct, s_on[idx] ? "ON" : "OFF",
             s_ramp[idx].active ? " — плавно" : "");
}

// --- Fix26/Fix44: удаление канала и возврат ---

bool gpio_outputs_present(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return false;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    bool p = s_present[idx];
    if (s_lock) xSemaphoreGive(s_lock);
    return p;
}

// Fix44: общий ли пин (idx 3..6 — клеммы 1-Wire 47/48/17/40)?
bool gpio_outputs_is_shared(int idx)
{
    return (idx >= GPIO_OUT_BASE_COUNT && idx < GPIO_OUT_COUNT);
}

// Fix44: занят ли ЭТОТ GPIO настроенным выходом? Для onewire_manager:
// шина на пине не создаётся, если пин отдан выходу.
bool gpio_outputs_pin_is_output_gpio(int gpio)
{
    bool used = false;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        if (GPIO_OUT_PINS[i] == gpio && s_present[i]) { used = true; break; }
    }
    if (s_lock) xSemaphoreGive(s_lock);
    return used;
}

void gpio_outputs_remove(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_present[idx]) {                       // уже удалён / уже у 1-Wire
        if (s_lock) xSemaphoreGive(s_lock);
        return;
    }
    s_on[idx] = false;
    if (s_mode[idx] == GPIO_OUT_MODE_PWM) {
        ledc_stop(PWM_SPEED_MODE, (ledc_channel_t)idx, 0);   // ШИМ на пине останавливаем
    }
    tmr_release(idx);                            // Fix44: таймер освободился
    // Пин -> высокоимпедансный ввод: выход «отстёгнут» от GPIO-матрицы,
    // внешний прибор/провод к пину ничего не получит. gpio_reset_pin
    // возвращает пин в состояние по умолчанию (ввод, без подтяжек).
    gpio_reset_pin((gpio_num_t)GPIO_OUT_PINS[idx]);
    s_present[idx] = false;
    reflect(idx);
    nvs_save(idx);                               // e%d = 0; настройки m/f/r/d сохранены
    bool shared = gpio_outputs_is_shared(idx);   // Fix44: вернуть пин 1-Wire?
    if (s_lock) xSemaphoreGive(s_lock);
    if (shared) {
        /* Fix44: пин 47/48/17/40 передан шине 1-Wire — шина открывается
           заново, датчики ищутся автоматически (вне s_lock — там свой лок) */
        onewire_manager_bus_attach(idx - GPIO_OUT_BASE_COUNT);
        ESP_LOGW(TAG, "GPIO%d: выход УДАЛЁН — пин возвращён шине 1-Wire (переделать в выход: вкладка «Выходы»)",
                 GPIO_OUT_PINS[idx]);
    } else {
        ESP_LOGW(TAG, "GPIO%d: выход УДАЛЁН — пин освобождён (вернуть: вкладка «Выходы» → «Вернуть выход»)",
                 GPIO_OUT_PINS[idx]);
    }
}

void gpio_outputs_restore(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    if (gpio_outputs_is_shared(idx)) {
        /* Fix44: переделка пина 1-Wire в выход — сначала закрываем шину
           (RMT отпускает пин), затем открываем выход. Если модуль 1-Wire
           выключен или шины не было — no-op. */
        onewire_manager_bus_detach(idx - GPIO_OUT_BASE_COUNT);
    }
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_present[idx]) {                        // уже на месте
        if (s_lock) xSemaphoreGive(s_lock);
        return;
    }
    s_present[idx] = true;
    s_ramp[idx].cur    = (s_mode[idx] == GPIO_OUT_MODE_PWM && s_on[idx]) ? (float)s_duty[idx] : 0.0f;
    s_ramp[idx].target = s_ramp[idx].cur;
    s_ramp[idx].active = false;
    hw_apply(idx);                               // сухой контакт или ШИМ с сохранёнными настройками
    reflect(idx);
    nvs_save(idx);                               // e%d = 1
    if (s_lock) xSemaphoreGive(s_lock);
    if (gpio_outputs_is_shared(idx)) {
        ESP_LOGI(TAG, "GPIO%d: ПИН ПЕРЕДЕЛАН В ВЫХОД (%s, %d Гц, %d бит, яркость %d %%) — шина 1-Wire на пине закрыта",
                 GPIO_OUT_PINS[idx],
                 (s_mode[idx] == GPIO_OUT_MODE_PWM) ? "ШИМ" : "сухой контакт",
                 s_freq[idx], s_bits[idx], s_duty[idx]);
    } else {
        ESP_LOGI(TAG, "GPIO%d: выход ВЕРНУТ (%s, %d Гц, %d бит, яркость %d %%)",
                 GPIO_OUT_PINS[idx],
                 (s_mode[idx] == GPIO_OUT_MODE_PWM) ? "ШИМ" : "сухой контакт",
                 s_freq[idx], s_bits[idx], s_duty[idx]);
    }
}

// ============================================
// Fix39: переходы и поведение при перезагрузке — по каналам GPIO.
// ton_s / toff_s — время ПОЛНОГО хода яркости 0->100 / 100->0, секунды
// (0..10, 0 = мгновенно); применимо к ШИМ, «сухой контакт» всегда
// мгновенный. boot_mode: 0 = после перезагрузки выключен,
// 1 = восстановить состояние до перезагрузки (по умолчанию).
// ============================================
esp_err_t gpio_outputs_conf_set(int idx, float ton_s, float toff_s, int boot_mode)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return ESP_ERR_INVALID_ARG;
    if (ton_s  < 0.0f || ton_s  > 10.0f) return ESP_ERR_INVALID_ARG;
    if (toff_s < 0.0f || toff_s > 10.0f) return ESP_ERR_INVALID_ARG;

    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    s_ton10[idx]     = (uint16_t)(ton_s  * 10.0f + 0.5f);
    s_toff10[idx]    = (uint16_t)(toff_s * 10.0f + 0.5f);
    s_boot_mode[idx] = (boot_mode == 1) ? GPIO_BOOT_RESTORE : GPIO_BOOT_OFF;
    if (s_lock) xSemaphoreGive(s_lock);

    nvs_save(idx);
    ESP_LOGI(TAG, "GPIO%d конфиг: переход ВКЛ %.1f с, ВЫКЛ %.1f с, при перезагрузке %s",
             GPIO_OUT_PINS[idx], (double)ton_s, (double)toff_s,
             (boot_mode == 1) ? "восстановить" : "выключен");
    return ESP_OK;
}

void gpio_outputs_conf_get(int idx, float *ton_s, float *toff_s, int *boot_mode)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    if (ton_s)     *ton_s     = s_ton10[idx] / 10.0f;
    if (toff_s)    *toff_s    = s_toff10[idx] / 10.0f;
    if (boot_mode) *boot_mode = (s_boot_mode[idx] == GPIO_BOOT_RESTORE) ? 1 : 0;
    if (s_lock) xSemaphoreGive(s_lock);
}

// Fix41: канал восстановлен при загрузке как включённый (bt=RESTORE, g=1)?
// Автосброс правил без «восстанавливать состояние» такие каналы не гасит —
// иначе сохранённое состояние уничтожалось каждую загрузку.
bool gpio_outputs_boot_restored(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return false;
    return s_boot_restored_on[idx];
}

// Fix41: идёт ли ещё окно приоритета восстановления (первые 10 с после
// загрузки). Сеть (net_sync) и MQTT гасят восстановленные GPIO-выходы
// только после его окончания; веб и кнопки не ограничены.
bool gpio_outputs_boot_grace_active(void)
{
    return (esp_timer_get_time() / 1000 - s_boot_ms) < GPIO_BOOT_GRACE_MS;
}

// ============================================
// Fix43: самопроверка пинов (gpio_diag.c). На время теста канал выводится
// из штатного управления: гасится фейд, останавливается LEDC (для ШИМ),
// сторонние команды (веб/автоматизация/MQTT/сеть) на канал отклоняются.
// По окончании gpio_outputs_diag_attach возвращает рабочий режим железа
// (сухой контакт с прежним уровнем / LEDC с прежней яркостью).
// ============================================
bool gpio_outputs_diag_detach(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return false;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_present[idx]) {                   // удалённый канал / пин у 1-Wire: пин не наш
        if (s_lock) xSemaphoreGive(s_lock);
        return false;
    }
    s_diag_busy[idx] = true;
    s_ramp[idx].active = false;              // фейд немедленно прекращаем
    if (s_mode[idx] == GPIO_OUT_MODE_PWM) {
        ledc_stop(PWM_SPEED_MODE, (ledc_channel_t)idx, 0);   // LEDC отпускает пад
    }
    if (s_lock) xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "GPIO%d: самопроверка — пин освобождён от штатного управления", GPIO_OUT_PINS[idx]);
    return true;
}

void gpio_outputs_diag_attach(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    s_diag_busy[idx] = false;
    if (s_present[idx]) {
        // синхронизировать фейд с фактическим уровнем, который сейчас
        // применит hw_apply (фейд был остановлен на время теста)
        if (s_mode[idx] == GPIO_OUT_MODE_PWM) {
            s_ramp[idx].active = false;
            s_ramp[idx].cur    = s_on[idx] ? (float)s_duty[idx] : 0.0f;
            s_ramp[idx].target = s_ramp[idx].cur;
        }
        hw_apply(idx);                       // вернуть сухой контакт / LEDC с настройками канала
        reflect(idx);
    }
    if (s_lock) xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "GPIO%d: самопроверка завершена — канал вернулся в рабочий режим", GPIO_OUT_PINS[idx]);
}
