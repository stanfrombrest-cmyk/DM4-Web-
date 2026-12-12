#ifndef BUTTON_MANAGER_H
#define BUTTON_MANAGER_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "webserver.h"   // dm4_status_t

#ifdef __cplusplus
extern "C" {
#endif

#define BTN_COUNT 4

// Действие, назначенное событию кнопки
typedef enum {
    BTN_ACTION_NONE = 0,
    BTN_ACTION_TOGGLE = 1,          // вкл/выкл канал
    BTN_ACTION_ON = 2,              // включить канал
    BTN_ACTION_OFF = 3,             // выключить канал
    BTN_ACTION_DIM = 4,             // удержание: диммирование до отпускания
    BTN_ACTION_BRIGHTNESS_SET = 5,  // установить фиксированную яркость
} btn_action_t;

// Событие кнопки (для настройки доступны 4)
typedef enum {
    BTN_EV_CLICK1 = 0,
    BTN_EV_CLICK2 = 1,
    BTN_EV_CLICK3 = 2,
    BTN_EV_LONG   = 3,      // длинное удержание (>600 мс)
    BTN_EVENT_COUNT = 4
} btn_event_t;

// Настройка одного события одной кнопки
typedef struct {
    uint8_t action;      // btn_action_t
    uint8_t channel;     // 0..3 — канал назначения
    uint8_t brightness;  // 0..100 — для BTN_ACTION_BRIGHTNESS_SET
} btn_action_cfg_t;

// Живое состояние кнопки (для web/API)
typedef struct {
    bool     pressed;
    char     last_event[24];    // "click1"/"click2"/"click3"/"long_start"/"long_release"
    uint32_t last_event_ms;     // мс с момента загрузки
} btn_runtime_t;

#define BTN_NAME_ACTION_NONE           "none"
#define BTN_NAME_ACTION_TOGGLE         "toggle"
#define BTN_NAME_ACTION_ON             "on"
#define BTN_NAME_ACTION_OFF            "off"
#define BTN_NAME_ACTION_DIM            "dim"
#define BTN_NAME_ACTION_BRIGHTNESS_SET "brightness_set"

esp_err_t button_manager_init(dm4_status_t *status);

void button_manager_get_actions(btn_action_cfg_t out[BTN_COUNT][BTN_EVENT_COUNT]);
esp_err_t button_manager_set_action(uint8_t btn, btn_event_t ev, const btn_action_cfg_t *cfg);
void button_manager_reset_defaults(void);

bool button_manager_get_runtime(uint8_t btn, btn_runtime_t *out);

// Имя действия <-> код (для web API)
const char *button_manager_action_to_name(uint8_t action);
int button_manager_action_from_name(const char *name);

#ifdef __cplusplus
}
#endif
#endif // BUTTON_MANAGER_H