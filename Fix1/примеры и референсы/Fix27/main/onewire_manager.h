// ============================================
// onewire_manager.h — 1-Wire (DS18B20) для KinCony DM4
//
// По схеме DM4 на плате разведены 4 отдельных шины 1-Wire
// (с подтягивающими резисторами на плате):
//     1-Wire 1 — GPIO47
//     1-Wire 2 — GPIO48
//     1-Wire 3 — GPIO17
//     1-Wire 4 — GPIO40
//
// На каждой шине автоматически ищутся датчики DS18B20
// (до 4 шт. на шину). Температуры опрашиваются фоновой задачей
// и публикуются в dm4_status_t (webserver.h):
//     onewire_temp[]   — температура первого датчика шины, °C
//     onewire_valid[]  — данные актуальны
//     onewire_count[]  — число найденных датчиков на шине
//
// Модуль включается чекбоксом "1-WIRE" на странице "Настройки"
// (NVS modules/onewire), запускается из main.c после перезагрузки.
// ============================================

#ifndef ONEWIRE_MANAGER_H
#define ONEWIRE_MANAGER_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "webserver.h"   // dm4_status_t

#ifdef __cplusplus
extern "C" {
#endif

#define OW_BUS_COUNT            4    // число шин 1-Wire на плате
#define OW_MAX_DEVICES_PER_BUS  4    // максимум датчиков на одной шине

void onewire_manager_set_status_ptr(dm4_status_t *status);
void onewire_manager_init(void);                 // создать шины, искать датчики, запустить задачу
bool onewire_manager_is_running(void);

void onewire_manager_rescan(void);               // повторный поиск датчиков (из web)

// Данные для web/API (потокобезопасные)
int    onewire_manager_get_gpio(int bus);        // GPIO шины
int    onewire_manager_get_device_count(int bus);
bool   onewire_manager_get_device(int bus, int dev,
                                  uint64_t *addr, float *temp, bool *valid);

#ifdef __cplusplus
}
#endif
#endif // ONEWIRE_MANAGER_H
