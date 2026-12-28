#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "webserver.h"

#define MAX_AUTOMATION_RULES 8

typedef enum {
    SENSOR_TYPE_MOTION = 0,
    SENSOR_TYPE_TEMPERATURE = 1
} sensor_type_t;

typedef enum {
    CONDITION_RANGE = 0,
    CONDITION_GREATER = 1,
    CONDITION_LESS = 2,
    CONDITION_EQUAL = 3
} condition_type_t;

typedef enum {
    ACTION_TURN_ON = 0,
    ACTION_TURN_OFF = 1,
    ACTION_SET_BRIGHTNESS = 2
} action_type_t;

typedef struct {
    uint8_t id;              // <-- НОВОЕ: стабильный уникальный ID
    char name[32];
    bool enabled;
    bool resume_state;
    sensor_type_t sensor_type;
    uint8_t input_channel;
    condition_type_t condition_type;
    float min_value;
    float max_value;
    float hysteresis;
    uint8_t output_channel;
    action_type_t action;
    uint8_t brightness;
    uint16_t off_delay;
} automation_rule_t;

typedef struct {
    bool condition_met;
    bool output_active;
    uint32_t off_timer_start;
    bool off_timer_running;
    float last_reading;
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