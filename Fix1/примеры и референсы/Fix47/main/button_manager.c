// ============================================
// button_manager.c — распознавание нажатий входов DM4 (этап 2 + Fix2)
//
// 4 входа (сухие контакты через оптрон, активный уровень — LOW) на P0..P3
// PCF8574 (0x24). Опрос одной транзакцией каждые 10 мс + программный
// дебаунс 30 мс.
//
// Fix42: два режима входа (хранятся в NVS "btnmap", ключи m0..m3):
//   «звонкового типа» (BTN_MODE_BELL, по умолчанию — как работало):
//     click1 / click2 / click3 — одиночное/двойное/тройное нажатие
//         (интервал между нажатиями до 300 мс);
//     hold_start — удержание достигло порога (600 мс); прежнее имя long;
//     hold_release — кнопка отпущена после удержания.
//   «стандартный выключатель» (BTN_MODE_SWITCH):
//     контакт замкнут  — событие on  (включено);
//     контакт разомкнут — событие off (выключено).
//
// Каждому событию кнопки можно назначить действие (toggle/on/off/dim/
// brightness_set) с указанием ОДНОГО или НЕСКОЛЬКИХ выходов (маска);
// конфиг хранится в NVS (namespace "btnmap") и переживает перезагрузку.
// Заводские значения: click1 -> toggle своего выхода, hold -> диммирование.
//
// Кнопки можно переименовывать (NVS "btnmap", ключи n0..n3) —
// имя используется в топиках Home Assistant.
// ============================================

#include "button_manager.h"
#include "pcf8574.h"
#include "channel_manager.h"
#include "mqtt_manager.h"
#include "modules.h"
#include "automation.h"     // Fix7: правила с триггером-кнопкой
#include "esp_log.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include <string.h>
#include <stdio.h>

static const char *TAG = "BTN_MGR";

#define BTN_POLL_MS        10
#define BTN_DEBOUNCE_COUNT 3    // 3 подряд выборки = 30 мс
#define BTN_HOLD_PRESS_MS  600  // порог удержания
#define BTN_MULTI_CLICK_MS 300  // макс. пауза между нажатиями серии
#define BTN_MAX_CLICKS     3

#define BTN_NVS_NAMESPACE  "btnmap"

typedef enum {
    BS_IDLE = 0,     // ждём нажатия
    BS_DOWN,         // кнопка нажата
    BS_WAIT_MULTI    // отпущена, ждём повторного нажатия серии
} btn_state_t;

typedef struct {
    btn_state_t state;
    bool     raw_pressed;       // дебаунсированный физический уровень
    uint8_t  debounce_cnt;
    int64_t  t_down;            // мс последнего нажатия
    int64_t  t_release;         // мс последнего отпускания
    uint8_t  clicks;            // счётчик нажатий в серии (1..3)
    bool     hold_fired;        // hold_start уже отправлен для этого удержания
    char     last_event[24];    // последнее распознанное событие
    uint32_t last_event_ms;     // мс с момента загрузки
    char     prev_event[24];    // предыдущая сработка
    uint32_t prev_event_ms;     // мс с момента загрузки
    // Fix7: состояния (нажата/отпущена) — последнее и предыдущее
    char     last_state[24];
    uint32_t last_state_ms;
    char     prev_state[12];
    uint32_t prev_state_ms;
} btn_rt_t;

static dm4_status_t *s_status = NULL;
static SemaphoreHandle_t s_lock = NULL;
static btn_action_cfg_t s_cfg[BTN_COUNT][BTN_EVENT_COUNT];
static btn_rt_t s_rt[BTN_COUNT];
static char s_names[BTN_COUNT][BTN_NAME_MAX_LEN];   // пользовательские имена
static btn_input_mode_t s_modes[BTN_COUNT];         // Fix42: режим входа

static const char *ev_name(btn_event_t ev)
{
    switch (ev) {
        case BTN_EV_CLICK1: return "click1";
        case BTN_EV_CLICK2: return "click2";
        case BTN_EV_CLICK3: return "click3";
        case BTN_EV_HOLD:   return "hold";
        case BTN_EV_HOLD_RELEASE: return "hold_release";
        case BTN_EV_ON:     return "on";
        case BTN_EV_OFF:    return "off";
        default:            return "?";
    }
}

// ============================================
// Заводские назначения: click1 -> toggle своего выхода,
// удержание -> диммирование своего выхода.
// ============================================
static void config_defaults(void)
{
    for (int b = 0; b < BTN_COUNT; b++) {
        for (int e = 0; e < BTN_EVENT_COUNT; e++) {
            s_cfg[b][e].action = BTN_ACTION_NONE;
            s_cfg[b][e].channel = (uint8_t)b;
            s_cfg[b][e].channel_mask = (uint8_t)(1u << b);
            s_cfg[b][e].brightness = 50;
        }
        s_cfg[b][BTN_EV_CLICK1].action = BTN_ACTION_TOGGLE;
        s_cfg[b][BTN_EV_HOLD].action = BTN_ACTION_DIM;
    }
    for (int b = 0; b < BTN_COUNT; b++) {
        s_names[b][0] = '\0';
        s_modes[b] = BTN_MODE_BELL;   // Fix42: по умолчанию — звонкового типа
    }
}

static void config_load_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(BTN_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) return;

    for (int b = 0; b < BTN_COUNT; b++) {
        for (int e = 0; e < BTN_EVENT_COUNT; e++) {
            char key[12];
            uint8_t v;
            snprintf(key, sizeof(key), "b%de%da", b, e);
            if (nvs_get_u8(h, key, &v) == ESP_OK && v <= BTN_ACTION_BRIGHTNESS_SET)
                s_cfg[b][e].action = v;
            snprintf(key, sizeof(key), "b%de%dc", b, e);
            if (nvs_get_u8(h, key, &v) == ESP_OK && v < BTN_COUNT)
                s_cfg[b][e].channel = v;
            snprintf(key, sizeof(key), "b%de%dm", b, e);
            if (nvs_get_u8(h, key, &v) == ESP_OK && v <= 0x0F)
                s_cfg[b][e].channel_mask = v;
            snprintf(key, sizeof(key), "b%de%dv", b, e);
            if (nvs_get_u8(h, key, &v) == ESP_OK && v <= 100)
                s_cfg[b][e].brightness = v;
        }
        // пользовательское имя кнопки
        {
            char key[8];
            snprintf(key, sizeof(key), "n%d", b);
            size_t len = sizeof(s_names[b]);
            if (nvs_get_str(h, key, s_names[b], &len) != ESP_OK) {
                s_names[b][0] = '\0';
            }
        }
        // Fix42: режим входа (m0..m3): 0 = звонкового типа, 1 = выключатель
        {
            char key[8];
            uint8_t v = 0;
            snprintf(key, sizeof(key), "m%d", b);
            if (nvs_get_u8(h, key, &v) == ESP_OK) {
                s_modes[b] = (v == BTN_MODE_SWITCH) ? BTN_MODE_SWITCH : BTN_MODE_BELL;
            }
        }
    }
    nvs_close(h);
}

static void config_save_nvs_btn_ev(uint8_t b, uint8_t e)
{
    nvs_handle_t h;
    if (nvs_open(BTN_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(TAG, "NVS open failed, config not saved");
        return;
    }
    char key[12];
    snprintf(key, sizeof(key), "b%de%da", b, e);
    nvs_set_u8(h, key, s_cfg[b][e].action);
    snprintf(key, sizeof(key), "b%de%dc", b, e);
    nvs_set_u8(h, key, s_cfg[b][e].channel);
    snprintf(key, sizeof(key), "b%de%dm", b, e);
    nvs_set_u8(h, key, s_cfg[b][e].channel_mask);
    snprintf(key, sizeof(key), "b%de%dv", b, e);
    nvs_set_u8(h, key, s_cfg[b][e].brightness);
    nvs_commit(h);
    nvs_close(h);
}

// ============================================
// Действие по маске выходов: бит i = выход i (0..3).
// Если маска пуста (старый конфиг) — используется одиночный канал.
// ============================================
static uint8_t action_mask(const btn_action_cfg_t *cfg)
{
    uint8_t mask = cfg->channel_mask & 0x0F;
    if (mask == 0) mask = (uint8_t)(1u << (cfg->channel & 0x03));
    return mask;
}

// ============================================
// Выполнение действия, назначенного событию
// ============================================
static void dispatch_event(uint8_t b, btn_event_t ev)
{
    const btn_action_cfg_t *cfg = &s_cfg[b][ev];
    uint8_t mask = action_mask(cfg);

    for (uint8_t ch = 0; ch < BTN_COUNT; ch++) {
        if (!(mask & (1u << ch))) continue;

        switch (cfg->action) {
            case BTN_ACTION_TOGGLE:
                channel_toggle(ch, CH_SRC_BUTTON);
                break;
            case BTN_ACTION_ON:
                channel_on(ch, CH_SRC_BUTTON);
                break;
            case BTN_ACTION_OFF:
                channel_off(ch, CH_SRC_BUTTON);
                break;
            case BTN_ACTION_DIM:
                if (ev == BTN_EV_HOLD)
                    channel_dim_start(ch, DIM_DIR_TOGGLE, CH_SRC_BUTTON);
                break;
            case BTN_ACTION_BRIGHTNESS_SET:
                channel_set_level(ch, (float)cfg->brightness, CH_SRC_BUTTON);
                break;
            default:
                break;
        }
    }
}

// Отпускание после удержания: всегда останавливаем диммирование, если
// оно запущено событием hold; Fix42: hold_release — самостоятельное
// назначаемое событие (действие выполняется ПОВЕРХ остановки диммирования)
static void dispatch_hold_release(uint8_t b)
{
    const btn_action_cfg_t *cfg = &s_cfg[b][BTN_EV_HOLD];
    if (cfg->action == BTN_ACTION_DIM) {
        uint8_t mask = action_mask(cfg);
        for (uint8_t ch = 0; ch < BTN_COUNT; ch++) {
            if (mask & (1u << ch)) channel_dim_stop(ch);
        }
    }
    dispatch_event(b, BTN_EV_HOLD_RELEASE);
}

// Fix7: зафиксировать смену СОСТОЯНИЯ кнопки (нажата/отпущена)
static void note_state(uint8_t b, bool pressed)
{
    btn_rt_t *rt = &s_rt[b];
    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if (rt->last_state[0] != '\0') {
        strncpy(rt->prev_state, rt->last_state, sizeof(rt->prev_state) - 1);
        rt->prev_state[sizeof(rt->prev_state) - 1] = '\0';
        rt->prev_state_ms = rt->last_state_ms;
    }
    snprintf(rt->last_state, sizeof(rt->last_state), "%s", pressed ? "нажата" : "отпущена");
    rt->last_state_ms = now_ms;
}

static void note_event(uint8_t b, const char *ev)
{
    btn_rt_t *rt = &s_rt[b];
    // предыдущая сработка <- последняя
    strncpy(rt->prev_event, rt->last_event, sizeof(rt->prev_event) - 1);
    rt->prev_event[sizeof(rt->prev_event) - 1] = '\0';
    rt->prev_event_ms = rt->last_event_ms;

    strncpy(rt->last_event, ev, sizeof(rt->last_event) - 1);
    rt->last_event[sizeof(rt->last_event) - 1] = '\0';
    rt->last_event_ms = (uint32_t)(esp_timer_get_time() / 1000);
    ESP_LOGI(TAG, "BTN%d: %s", b + 1, ev);

    // Fix14: ВСЕ события кнопки -> MQTT (sensor «Событие» в Home Assistant):
    // click1/click2/click3/hold_start/hold_release. Публикация — только если
    // для кнопки включена иконка MQTT.
    if (ev != NULL && ev[0] != '\0' && modules_btn_mqtt_enabled((int)b)) {
        mqtt_manager_publish_button_event((int)b, ev);
    }

    // Fix7: событие кнопки как триггер правил автоматизации
    if (ev == NULL) return;
    if (strcmp(ev, "click1") == 0)      automation_on_button_event(b, BTN_EV_CLICK1);
    else if (strcmp(ev, "click2") == 0) automation_on_button_event(b, BTN_EV_CLICK2);
    else if (strcmp(ev, "click3") == 0) automation_on_button_event(b, BTN_EV_CLICK3);
    else if (strcmp(ev, "hold_start") == 0) automation_on_button_event(b, BTN_EV_HOLD);
    // Fix42: hold_release и события режима «выключатель» — тоже триггеры
    else if (strcmp(ev, "hold_release") == 0) automation_on_button_event(b, BTN_EV_HOLD_RELEASE);
    else if (strcmp(ev, "on") == 0)  automation_on_button_event(b, BTN_EV_ON);
    else if (strcmp(ev, "off") == 0) automation_on_button_event(b, BTN_EV_OFF);
}

// Публикация нажатия/отпускания кнопки в Home Assistant
// (только если для этой кнопки включена иконка MQTT).
static void publish_button_state(uint8_t b, bool pressed)
{
    if (modules_btn_mqtt_enabled((int)b)) {
        mqtt_manager_publish_button_state((int)b, pressed);
    }
}

// ============================================
// Задача опроса PCF8574 и конечный автомат
// ============================================
static void button_task(void *pv)
{
    while (1) {
        // Одна транзакция I2C на все 4 входа; при ошибке вернётся 0xFF
        // (все входы «отпущены» — безопасное значение)
        uint8_t raw = pcf8574_read_all(I2C_NUM_0);
        int64_t now = esp_timer_get_time() / 1000;

        for (int b = 0; b < BTN_COUNT; b++) {
            btn_rt_t *rt = &s_rt[b];
            // Сухой контакт через оптрон: нажат = LOW
            bool pressed_now = ((raw & (1u << b)) == 0);

            if (s_status) s_status->button_state[b] = rt->raw_pressed;

            // --- Дебаунс: 3 подряд выборки, отличающиеся от состояния ---
            if (pressed_now != rt->raw_pressed) {
                rt->debounce_cnt++;
                if (rt->debounce_cnt < BTN_DEBOUNCE_COUNT) continue;
                rt->debounce_cnt = 0;
                rt->raw_pressed = pressed_now;

                // Fix7: смена состояния -> в журнал состояний
                note_state((uint8_t)b, pressed_now);

                // Нажатие/отпускание -> в Home Assistant (binary_sensor)
                publish_button_state((uint8_t)b, pressed_now);

                // Fix42: режим «стандартный выключатель» — события
                // on/off по каждому переключению, без кликов/удержаний
                if (s_modes[b] == BTN_MODE_SWITCH) {
                    rt->state = BS_IDLE;
                    rt->clicks = 0;
                    rt->hold_fired = false;
                    note_event(b, pressed_now ? "on" : "off");
                    dispatch_event(b, pressed_now ? BTN_EV_ON : BTN_EV_OFF);
                    continue;
                }

                if (pressed_now) {
                    // ============ НАЖАТИЕ ============
                    rt->t_down = now;
                    rt->hold_fired = false;
                    if (rt->state == BS_WAIT_MULTI) {
                        if (rt->clicks < BTN_MAX_CLICKS) rt->clicks++;
                    } else {
                        rt->clicks = 1;
                    }
                    rt->state = BS_DOWN;
                } else {
                    // ============ ОТПУСКАНИЕ ============
                    if (rt->hold_fired) {
                        note_event(b, "hold_release");
                        dispatch_hold_release(b);
                        rt->state = BS_IDLE;
                        rt->clicks = 0;
                    } else {
                        rt->t_release = now;
                        rt->state = BS_WAIT_MULTI;   // клик отправим по таймауту
                    }
                }
            } else {
                rt->debounce_cnt = 0;

                // --- Пока нажата: детект удержания ---
                if (rt->state == BS_DOWN && rt->raw_pressed &&
                    !rt->hold_fired && (now - rt->t_down) >= BTN_HOLD_PRESS_MS) {
                    rt->hold_fired = true;
                    rt->clicks = 0;                  // сбрасываем незавершённую серию
                    note_event(b, "hold_start");
                    dispatch_event(b, BTN_EV_HOLD);
                }
                // --- Пауза серии закончилась: отправляем клик ---
                else if (rt->state == BS_WAIT_MULTI && !rt->raw_pressed &&
                         (now - rt->t_release) >= BTN_MULTI_CLICK_MS) {
                    btn_event_t ev = (rt->clicks >= 3) ? BTN_EV_CLICK3
                                   : (rt->clicks == 2) ? BTN_EV_CLICK2
                                   : BTN_EV_CLICK1;
                    note_event(b, ev_name(ev));
                    dispatch_event(b, ev);
                    rt->state = BS_IDLE;
                    rt->clicks = 0;
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(BTN_POLL_MS));
    }
}

// ============================================
// Fix42: режим входа (звонковый / стандартный выключатель)
// ============================================
btn_input_mode_t button_manager_get_mode(uint8_t btn)
{
    if (btn >= BTN_COUNT) return BTN_MODE_BELL;
    return s_modes[btn];
}

esp_err_t button_manager_set_mode(uint8_t btn, btn_input_mode_t mode)
{
    if (btn >= BTN_COUNT) return ESP_ERR_INVALID_ARG;
    if (mode != BTN_MODE_BELL && mode != BTN_MODE_SWITCH) return ESP_ERR_INVALID_ARG;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_modes[btn] = mode;
    // сброс конечного автомата входа: чтобы незавершённая серия кликов
    // или запомненное удержание не сработали после смены режима
    s_rt[btn].state = BS_IDLE;
    s_rt[btn].clicks = 0;
    s_rt[btn].hold_fired = false;
    xSemaphoreGive(s_lock);

    nvs_handle_t h;
    if (nvs_open(BTN_NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        char key[8];
        snprintf(key, sizeof(key), "m%d", btn);
        nvs_set_u8(h, key, (uint8_t)mode);
        nvs_commit(h);
        nvs_close(h);
    }

    ESP_LOGI(TAG, "BTN%d: режим входа — %s", btn + 1,
             (mode == BTN_MODE_SWITCH) ? "стандартный выключатель (on/off)"
                                       : "звонкового типа (click/hold)");
    return ESP_OK;
}

// ============================================
// Публичный API
// ============================================
esp_err_t button_manager_init(dm4_status_t *status)
{
    s_status = status;
    if (s_lock == NULL) s_lock = xSemaphoreCreateMutex();

    config_defaults();
    config_load_nvs();

    memset(s_rt, 0, sizeof(s_rt));
    for (int b = 0; b < BTN_COUNT; b++) {
        s_rt[b].state = BS_IDLE;
        s_rt[b].raw_pressed = false;
        snprintf(s_rt[b].last_state, sizeof(s_rt[b].last_state), "отпущена");
    }

    BaseType_t ok = xTaskCreate(button_task, "btn_task", 4096, NULL, 5, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "Failed to create button task");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Button manager started: poll %d ms, debounce %d ms, "
             "hold %d ms, multi %d ms (defaults: click1=toggle, hold=dim)",
             BTN_POLL_MS, BTN_DEBOUNCE_COUNT * BTN_POLL_MS,
             BTN_HOLD_PRESS_MS, BTN_MULTI_CLICK_MS);
    return ESP_OK;
}

void button_manager_get_actions(btn_action_cfg_t out[BTN_COUNT][BTN_EVENT_COUNT])
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    memcpy(out, s_cfg, sizeof(s_cfg));
    xSemaphoreGive(s_lock);
}

esp_err_t button_manager_set_action(uint8_t btn, btn_event_t ev, const btn_action_cfg_t *cfg)
{
    if (btn >= BTN_COUNT || ev >= BTN_EVENT_COUNT || cfg == NULL) return ESP_ERR_INVALID_ARG;
    if (cfg->action > BTN_ACTION_BRIGHTNESS_SET) return ESP_ERR_INVALID_ARG;
    if (cfg->channel >= BTN_COUNT) return ESP_ERR_INVALID_ARG;
    if (cfg->brightness > 100) return ESP_ERR_INVALID_ARG;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cfg[btn][ev] = *cfg;
    xSemaphoreGive(s_lock);

    config_save_nvs_btn_ev(btn, (uint8_t)ev);
    ESP_LOGI(TAG, "BTN%d %s -> action=%d ch=%d mask=0x%02X val=%d (saved)",
             btn + 1, ev_name(ev), cfg->action, cfg->channel, cfg->channel_mask, cfg->brightness);
    return ESP_OK;
}

void button_manager_reset_defaults(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    config_defaults();
    xSemaphoreGive(s_lock);

    // Перезаписываем все ключи заводскими значениями (имена НЕ трогаем)
    for (int b = 0; b < BTN_COUNT; b++)
        for (int e = 0; e < BTN_EVENT_COUNT; e++)
            config_save_nvs_btn_ev((uint8_t)b, (uint8_t)e);

    ESP_LOGI(TAG, "Button config reset to defaults");
}

bool button_manager_get_runtime(uint8_t btn, btn_runtime_t *out)
{
    if (btn >= BTN_COUNT || out == NULL) return false;
    // s_rt пишет только btn_task — некритичная гонка, мьютекс не нужен
    out->pressed = s_rt[btn].raw_pressed;
    strncpy(out->last_event, s_rt[btn].last_event, sizeof(out->last_event) - 1);
    out->last_event[sizeof(out->last_event) - 1] = '\0';
    out->last_event_ms = s_rt[btn].last_event_ms;
    strncpy(out->prev_event, s_rt[btn].prev_event, sizeof(out->prev_event) - 1);
    out->prev_event[sizeof(out->prev_event) - 1] = '\0';
    out->prev_event_ms = s_rt[btn].prev_event_ms;
    // Fix7: состояния
    strncpy(out->last_state, s_rt[btn].last_state, sizeof(out->last_state) - 1);
    out->last_state[sizeof(out->last_state) - 1] = '\0';
    out->last_state_ms = s_rt[btn].last_state_ms;
    strncpy(out->prev_state, s_rt[btn].prev_state, sizeof(out->prev_state) - 1);
    out->prev_state[sizeof(out->prev_state) - 1] = '\0';
    out->prev_state_ms = s_rt[btn].prev_state_ms;
    return true;
}

void button_manager_get_name(uint8_t btn, char *out, size_t out_len)
{
    if (btn >= BTN_COUNT || out == NULL || out_len == 0) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    strncpy(out, s_names[btn], out_len - 1);
    out[out_len - 1] = '\0';
    xSemaphoreGive(s_lock);
}

esp_err_t button_manager_set_name(uint8_t btn, const char *name)
{
    if (btn >= BTN_COUNT || name == NULL) return ESP_ERR_INVALID_ARG;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    strncpy(s_names[btn], name, BTN_NAME_MAX_LEN - 1);
    s_names[btn][BTN_NAME_MAX_LEN - 1] = '\0';
    xSemaphoreGive(s_lock);

    nvs_handle_t h;
    if (nvs_open(BTN_NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        char key[8];
        snprintf(key, sizeof(key), "n%d", btn);
        nvs_set_str(h, key, s_names[btn]);
        nvs_commit(h);
        nvs_close(h);
    }

    ESP_LOGI(TAG, "BTN%d renamed to '%s'", btn + 1, s_names[btn]);
    return ESP_OK;
}

const char *button_manager_action_to_name(uint8_t action)
{
    switch (action) {
        case BTN_ACTION_TOGGLE:         return BTN_NAME_ACTION_TOGGLE;
        case BTN_ACTION_ON:             return BTN_NAME_ACTION_ON;
        case BTN_ACTION_OFF:            return BTN_NAME_ACTION_OFF;
        case BTN_ACTION_DIM:            return BTN_NAME_ACTION_DIM;
        case BTN_ACTION_BRIGHTNESS_SET: return BTN_NAME_ACTION_BRIGHTNESS_SET;
        default:                        return BTN_NAME_ACTION_NONE;
    }
}

int button_manager_action_from_name(const char *name)
{
    if (!name) return BTN_ACTION_NONE;
    if (strcmp(name, BTN_NAME_ACTION_TOGGLE) == 0)         return BTN_ACTION_TOGGLE;
    if (strcmp(name, BTN_NAME_ACTION_ON) == 0)             return BTN_ACTION_ON;
    if (strcmp(name, BTN_NAME_ACTION_OFF) == 0)            return BTN_ACTION_OFF;
    if (strcmp(name, BTN_NAME_ACTION_DIM) == 0)            return BTN_ACTION_DIM;
    if (strcmp(name, BTN_NAME_ACTION_BRIGHTNESS_SET) == 0) return BTN_ACTION_BRIGHTNESS_SET;
    return BTN_ACTION_NONE;
}

// ============================================
// Fix42: имя события <-> код (web API): click1..3, hold, hold_release, on, off
// ============================================
const char *button_manager_event_to_name(uint8_t ev)
{
    if (ev >= BTN_EVENT_COUNT) return "?";
    return ev_name((btn_event_t)ev);
}

int button_manager_event_from_name(const char *name)
{
    if (!name) return -1;
    if (strcmp(name, "click1") == 0)      return BTN_EV_CLICK1;
    if (strcmp(name, "click2") == 0)      return BTN_EV_CLICK2;
    if (strcmp(name, "click3") == 0)      return BTN_EV_CLICK3;
    if (strcmp(name, "hold") == 0)        return BTN_EV_HOLD;
    if (strcmp(name, "long") == 0)        return BTN_EV_HOLD;   // совместимость
    if (strcmp(name, "hold_release") == 0) return BTN_EV_HOLD_RELEASE;
    if (strcmp(name, "hold-start") == 0)  return BTN_EV_HOLD;   // совместимость
    if (strcmp(name, "hold_start") == 0)  return BTN_EV_HOLD;   // совместимость
    if (strcmp(name, "on") == 0)          return BTN_EV_ON;
    if (strcmp(name, "off") == 0)         return BTN_EV_OFF;
    return -1;
}
