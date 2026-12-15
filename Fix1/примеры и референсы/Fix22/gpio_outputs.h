// ============================================
// gpio_outputs.h — Fix7: свободные GPIO 13/14/21 как переключаемые выходы
//
// На плате DM4 пины GPIO13, GPIO14, GPIO21 свободны (по данным владельца
// платы). Их можно использовать под управление внешних реле/SSR-модулей:
// на вкладке «Выходы» появляются три переключателя Вкл/Выкл.
//
// Состояние сохраняется в NVS (namespace "gpioout", ключи g0..g2) и
// восстанавливается при старте. Публикация в Home Assistant (switch,
// автодискавери) управляется значком MQTT (modules.h, по умолчанию ВЫКЛ).
// Регистры Modbus-slave: 64/65/66 (чтение и запись FC06).
// ============================================

#ifndef GPIO_OUTPUTS_H
#define GPIO_OUTPUTS_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "webserver.h"   // dm4_status_t

#ifdef __cplusplus
extern "C" {
#endif

// GPIO-выходы: индекс -> пин
static const int GPIO_OUT_PINS[3] = { 13, 14, 21 };

// idx 0..2 (GPIO13/14/21)
void     gpio_outputs_init(dm4_status_t *status);
void     gpio_outputs_set(int idx, bool on);
void     gpio_outputs_toggle(int idx);
bool     gpio_outputs_get(int idx);
int      gpio_outputs_pin(int idx);   // номер GPIO или -1

#ifdef __cplusplus
}
#endif
#endif // GPIO_OUTPUTS_H
