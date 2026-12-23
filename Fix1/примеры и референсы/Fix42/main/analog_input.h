// ============================================
// analog_input.h — аналоговые входы DM4 (ЭТАП 3)
//
// Плата: ADS1115 (0x48), 4 входа на клеммах:
//   A1 = AIN0 : DC 0-5V
//   A2 = AIN1 : DC 0-5V
//   A3 = AIN2 : DC 4-20mA (шунт 150 Ом на плате: 4мА=0.6В, 20мА=3.0В)
//   A4 = AIN3 : DC 4-20mA (шунт 150 Ом на плате)
//
// Возможности:
//  - фоновая задача опроса ADS1115 (все 4 канала раз в 200 мс);
//  - фильтрация: медиана (окно 5) + экспоненциальное сглаживание;
//  - режимы канала: 0-5V / 4-20mA / потенциометр (сопротивление) / выкл;
//  - двухточечная калибровка raw(mV) -> инженерное значение,
//    хранится в NVS и переживает перезагрузку;
//  - нормировка 0..100% для сопряжения с диммером;
//  - привязка входа к каналу диммера (уровень канала = % входа);
//  - диагностика токовой петли: обрыв (<3.6 мА) / перегрузка (>20.5 мА).
//
// Значения публикуются в g_dm4_status: analog_inputs[] — инженерное
// значение (В / мА / кОм), analog_raw_mv[], analog_percent[],
// analog_fault[]. Автоматизация (automation_process) сравнивает
// правила уже с ИНЖЕНЕРНЫМИ значениями.
// ============================================

#ifndef ANALOG_INPUT_H
#define ANALOG_INPUT_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "webserver.h"   // dm4_status_t

#ifdef __cplusplus
extern "C" {
#endif

#define AI_COUNT 4

// Режим работы аналогового входа
typedef enum {
    AI_MODE_DISABLED   = 0,   // вход отключён (значение 0)
    AI_MODE_VOLTAGE    = 1,   // DC 0-5V, единицы — вольты
    AI_MODE_CURRENT    = 2,   // 4-20mA, единицы — миллиамперы
    AI_MODE_RESISTANCE = 3    // потенциометр/резистивный датчик, кОм
} ai_mode_t;

// Диагностика (актуальна для режима 4-20mA)
typedef enum {
    AI_FAULT_NONE       = 0,
    AI_FAULT_LOOP_BREAK = 1,   // ток петли < 3.6 мА — обрыв линии
    AI_FAULT_OVER_RANGE = 2    // ток > 20.5 мА — перегрузка/КЗ шунта
} ai_fault_t;

// Конфиг одного входа (хранится в NVS, namespace "anain")
typedef struct {
    uint8_t mode;         // ai_mode_t
    float   raw_low;      // мВ нижней калибровочной точки
    float   eng_low;      // инженерное значение нижней точки
    float   raw_high;     // мВ верхней калибровочной точки
    float   eng_high;     // инженерное значение верхней точки
    float   map_min;      // чему соответствует 0%  (инж. единицы)
    float   map_max;      // чему соответствует 100% (инж. единицы)
    bool    map_enabled;  // вести канал диммера за значением входа
    uint8_t map_channel;  // 0..3 — какой канал вести
    bool    map_invert;   // инверсная шкала (4мА = 100%, 20мА = 0%)
    uint8_t units;        // Fix42: единицы отображения: 0 = инженерные (В/мА/кОм),
                          //        1 = проценты 0..100% (по шкале map_min..map_max)
} ai_config_t;

// Живое состояние входа (для web/API)
typedef struct {
    float    raw_mv;       // отфильтрованное сырое значение, мВ
    float    value;        // инженерное значение (В / мА / кОм)
    float    percent;      // 0..100 по шкале map_min..map_max
    uint8_t  fault;        // ai_fault_t
    uint32_t updated_ms;   // мс с загрузки, когда значение обновилось
} ai_runtime_t;

esp_err_t analog_input_init(dm4_status_t *status);

void analog_input_get_config(int ch, ai_config_t *out);
esp_err_t analog_input_set_config(int ch, const ai_config_t *cfg);
esp_err_t analog_input_reset_channel(int ch);          // ch = -1 → все
void analog_input_save_all(void);                      // Fix10: записать все конфигурации/калибровки в NVS
bool analog_input_get_runtime(int ch, ai_runtime_t *out);

// Захват калибровочной точки: берёт ТЕКУЩЕЕ отфильтрованное raw
// как raw_low/raw_high и сохраняет eng_value как пару к нему.
// eng_value = NAN — оставить прежнее инженерное значение точки.
esp_err_t analog_input_capture_point(int ch, bool high_point, float eng_value);

// Имена режимов / единиц / аварий (для web и MQTT discovery)
const char *analog_input_mode_to_name(uint8_t mode);
int   analog_input_mode_from_name(const char *name);
const char *analog_input_unit(uint8_t mode);           // "V"/"mA"/"kOhm"/""
const char *analog_input_fault_to_name(uint8_t fault); // "none"/"loop_break"/"over_range"

// Fix42: единицы отображения значения входа (для веб-интерфейса и автоматизации)
//   "eng" — инженерные (В / мА / кОм), "pct" — проценты 0..100% по шкале
//   map_min..map_max. Хранятся в NVS вместе с конфигом канала.
const char *analog_input_units_to_name(uint8_t units); // "eng"/"pct"
int   analog_input_units_from_name(const char *name);  // -> 0/1 (-1 ошибка)
// Подпись единиц для отображения текущего значения канала: "%"/"V"/"mA"/"kOhm"
const char *analog_input_display_unit(int ch);
// Значение канала в ЕДИНИЦАХ ОТОБРАЖЕНИЯ (для автоматизации: пороги
// правил сравниваются с этим значением — единицы порогов = единицы
// отображения входа)
float analog_input_eng_to_display(int ch, float eng);

#ifdef __cplusplus
}
#endif
#endif // ANALOG_INPUT_H
