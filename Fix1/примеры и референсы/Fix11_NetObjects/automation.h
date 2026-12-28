#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "webserver.h"

#define MAX_AUTOMATION_RULES 8

// Fix7: тип источника правила
// Fix9: + SENSOR_TYPE_MODBUS — триггер по значению Modbus-объекта (RS485)
// Fix11: + SENSOR_TYPE_NETOBJ — триггер по сетевому объекту (свои NET-объекты
//        и объекты соседних устройств DM4, полученные через mDNS).
//        Правило хранит ID объекта (rule.net_id), например "dm4-a1b2c3:ain0".
typedef enum {
    SENSOR_TYPE_MOTION = 0,        // аналоговый вход (как раньше)
    SENSOR_TYPE_TEMPERATURE = 1,
    SENSOR_TYPE_BUTTON = 2,        // Fix7: триггер — событие кнопки
    SENSOR_TYPE_MODBUS = 3,        // Fix9: триггер — Modbus-объект (RS485)
    SENSOR_TYPE_NETOBJ = 4         // Fix11: триггер — сетевой объект (mDNS)
} sensor_type_t;

// Fix7: типы условий (для аналоговых источников)
typedef enum {
    CONDITION_RANGE = 0,           // в диапазоне [min..max]
    CONDITION_GREATER = 1,
    CONDITION_LESS = 2,
    CONDITION_EQUAL = 3,
    CONDITION_OUT_RANGE = 4,       // Fix7: ВНЕ диапазона [min..max]
    CONDITION_DELTA = 5            // Fix7: изменился на >= min_value
} condition_type_t;

typedef enum {
    ACTION_TURN_ON = 0,
    ACTION_TURN_OFF = 1,
    ACTION_SET_BRIGHTNESS = 2,
    ACTION_TOGGLE = 3              // Fix7: переключить выход
} action_type_t;

typedef struct {
    uint8_t id;
    char name[32];
    bool enabled;
    bool resume_state;
    sensor_type_t sensor_type;
    uint8_t input_channel;         // AIN для 0/1; номер кнопки BTN1..4 для SENSOR_TYPE_BUTTON;
                                   // индекс Modbus-объекта (rs485_entity) для SENSOR_TYPE_MODBUS
    condition_type_t condition_type;
    float min_value;
    float max_value;
    float hysteresis;
    uint8_t output_channel;
    action_type_t action;
    uint8_t brightness;
    uint16_t off_delay;            // задержка ВЫКЛЮЧЕНИЯ, с (0 = сразу)
    uint16_t on_delay;             // Fix7: задержка ВКЛЮЧЕНИЯ действия, с (0 = сразу)
    uint8_t btn_event;             // Fix7: событие кнопки (btn_event_t) для SENSOR_TYPE_BUTTON
    char    net_id[52];            // Fix11: ID сетевого объекта для SENSOR_TYPE_NETOBJ
                                   // ("<hostname>:ch0", ":ow<base32>" и т.п.)
} automation_rule_t;

typedef struct {
    bool condition_met;
    bool output_active;
    uint32_t off_timer_start;
    bool off_timer_running;
    float last_reading;
    float prev_reading;            // Fix7: предыдущее показание (для CONDITION_DELTA)
    bool  prev_valid;              // Fix7: prev_reading заполнено
    uint32_t on_timer_start;       // Fix7: таймер задержки включения
    bool  on_timer_running;        // Fix7
    bool  pending_action;          // Fix7: условие выполнено, ждём on_delay
} automation_state_t;

void automation_set_status_ptr(dm4_status_t *status);
void automation_init(void);
bool automation_process(const float *analog_values);
uint8_t automation_get_rule_count(void);
bool automation_get_rule(uint8_t id, automation_rule_t *rule);
bool automation_add_rule(const automation_rule_t *rule, uint8_t *new_id);
bool automation_update_rule(uint8_t id, const automation_rule_t *rule);
bool automation_delete_rule(uint8_t id);
bool automation_get_state(uint8_t id, automation_state_t *state);

// Fix7: триггер от кнопки — вызывается из button_manager при распознавании
// события (btn = 0..3, ev = btn_event_t BTN_EV_CLICK1/2/3/HOLD).
void automation_on_button_event(uint8_t btn, uint8_t ev);

// Fix11: имя сетевого объекта для отображения в списке правил.
// Возвращает true, если объект найден (свой NET-объект или чужой),
// и копирует его имя в out (до out_len символов).
bool automation_netobj_name(const char *id, char *out, size_t out_len);

// Fix10: принудительно записать все правила в NVS (кнопка «Сохранить всё»)
void automation_save_all(void);
