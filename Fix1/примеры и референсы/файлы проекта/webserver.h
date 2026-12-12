#ifndef WEBSERVER_H
#define WEBSERVER_H

#include <stdbool.h>
#include "mcp4728.h"

// Статус устройства (общий для web/MQTT/автоматизации).
// ЭТАП 3: расширены поля аналоговых входов —
//   analog_inputs[]  — инженерное значение (В / мА / кОм по режиму канала),
//   analog_raw_mv[]  — отфильтрованное сырое значение ADS1115, мВ,
//   analog_percent[] — нормировка 0..100 по шкале канала,
//   analog_fault[]   — 0 none / 1 loop_break / 2 over_range.
// Заполняет модуль analog_input (задача analog_in).
typedef struct {
    float brightness[4];
    bool  button_state[4];
    float analog_inputs[4];
    float analog_raw_mv[4];     // ЭТАП 3: сырое значение, мВ
    float analog_percent[4];    // ЭТАП 3: 0..100
    uint8_t analog_fault[4];    // ЭТАП 3: ai_fault_t
    bool  wifi_connected;
    char  ip_address[16];
} dm4_status_t;

void webserver_start(void);
void webserver_update_status(dm4_status_t *status);
bool webserver_is_running(void);

#endif
