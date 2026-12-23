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
#define BTN_NAME_MAX_LEN 24   // макс. длина пользовательского имени кнопки

// Действие, назначенное событию кнопки
typedef enum {
    BTN_ACTION_NONE = 0,
    BTN_ACTION_TOGGLE = 1,          // вкл/выкл выход
    BTN_ACTION_ON = 2,              // включить выход
    BTN_ACTION_OFF = 3,             // выключить выход
    BTN_ACTION_DIM = 4,             // удержание: диммирование до отпускания
    BTN_ACTION_BRIGHTNESS_SET = 5,  // установить фиксированную яркость
} btn_action_t;

// Событие кнопки
// Fix42: + hold_release (отпускание после удержания — можно назначить
//         действие, раньше внутреннее), + on/off — события входа в
//         режиме «стандартный выключатель».
typedef enum {
    BTN_EV_CLICK1 = 0,
    BTN_EV_CLICK2 = 1,
    BTN_EV_CLICK3 = 2,
    BTN_EV_HOLD   = 3,      // удержание (>600 мс); прежнее название long
    BTN_EV_HOLD_RELEASE = 4,// Fix42: отпускание после удержания
    BTN_EV_ON   = 5,        // Fix42: режим «выключатель»: контакт замкнут
    BTN_EV_OFF  = 6,        // Fix42: режим «выключатель»: контакт разомкнут
    BTN_EVENT_COUNT = 7
} btn_event_t;

// Fix42: режим входа «Кнопки / сухие контакты»
//   BTN_MODE_BELL   — звонкового типа (без фиксации): клики/удержание;
//   BTN_MODE_SWITCH — стандартный выключатель: замкнут = «включено»,
//                     разомкнут = «выключено».
typedef enum {
    BTN_MODE_BELL   = 0,
    BTN_MODE_SWITCH = 1
} btn_input_mode_t;

// Совместимость со старым кодом
#define BTN_EV_LONG BTN_EV_HOLD

// Настройка одного события одной кнопки
typedef struct {
    uint8_t action;        // btn_action_t
    uint8_t channel;       // 0..3 — выход назначения (основной, для совместимости)
    uint8_t channel_mask;  // битовая маска выходов (bit i = выход i+1); 0 -> только channel
    uint8_t brightness;    // 0..100 — для BTN_ACTION_BRIGHTNESS_SET
} btn_action_cfg_t;

// Живое состояние кнопки (для web/API)
typedef struct {
    bool     pressed;
    char     last_event[24];    // "click1"/"click2"/"click3"/"hold_start"/"hold_release"
    uint32_t last_event_ms;     // мс с момента загрузки
    char     prev_event[24];    // предыдущая сработка (до последней)
    uint32_t prev_event_ms;     // мс с момента загрузки
    // Fix7: СОСТОЯНИЯ (вместо сработок): "нажата"/"отпущена" + когда изменилось
    char     last_state[24];
    uint32_t last_state_ms;
    char     prev_state[12];
    uint32_t prev_state_ms;
} btn_runtime_t;

#define BTN_NAME_ACTION_NONE           "none"
#define BTN_NAME_ACTION_TOGGLE         "toggle"
#define BTN_NAME_ACTION_ON             "on"
#define BTN_NAME_ACTION_OFF            "off"
#define BTN_NAME_ACTION_DIM            "dim"
#define BTN_NAME_ACTION_BRIGHTNESS_SET "brightness_set"

esp_err_t button_manager_init(dm4_status_t *status);

// Fix42: режим входа (звонковый / стандартный выключатель); хранится в NVS
btn_input_mode_t button_manager_get_mode(uint8_t btn);
esp_err_t button_manager_set_mode(uint8_t btn, btn_input_mode_t mode);

void button_manager_get_actions(btn_action_cfg_t out[BTN_COUNT][BTN_EVENT_COUNT]);
esp_err_t button_manager_set_action(uint8_t btn, btn_event_t ev, const btn_action_cfg_t *cfg);
void button_manager_reset_defaults(void);

bool button_manager_get_runtime(uint8_t btn, btn_runtime_t *out);

// Пользовательское имя кнопки (BTN1..BTN4 можно переименовать;
// имя используется в топиках Home Assistant)
void button_manager_get_name(uint8_t btn, char *out, size_t out_len);
esp_err_t button_manager_set_name(uint8_t btn, const char *name);

// Имя действия <-> код (для web API)
const char *button_manager_action_to_name(uint8_t action);
int button_manager_action_from_name(const char *name);

// Имя события <-> код (для web API): click1..3, hold, hold_release, on, off
const char *button_manager_event_to_name(uint8_t ev);
int button_manager_event_from_name(const char *name);

#ifdef __cplusplus
}
#endif
#endif // BUTTON_MANAGER_H
