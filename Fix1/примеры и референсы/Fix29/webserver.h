#ifndef WEBSERVER_H
#define WEBSERVER_H

// Версия прошивки: показывается на Настройках/Log и публикуется
// в mDNS TXT-записях сервисов _http._tcp и _kincony._tcp.
// Fix25: DM4 4.5 — ШИМ-режим GPIO13/14/21, авто-применение времени NTP.
// Fix26: DM4 4.6 — удаление каналов GPIO13/14/21, авто-диапазон датчика
// температуры чипа (устранена ошибка «temperature_sensor: Out of testing
// range» из лога загрузки).
// Fix27: DM4 4.7 — автоматизация: «Точное время» (дни недели + дата),
// выбор дней у «Между (таймер)», сетевые объекты и GPIO-реле в «Выход (ТО)»,
// исправлен сброс «ЕСЛИ→ТО №1» при добавлении пары; тёмные выпадающие
// списки; кнопка «Записать в RTC время браузера» ставит время и на систему.
// Fix28: DM4 4.8 — в «Условии» снова выбираются ВСЕ пункты («Точное время»
// откатывалось при выборе); команды «ВКЛ» работают и для обычных реле GPIO
// (автоматизация и сеть — раньше молча игнорировались); реле соседа можно
// переключить со вкладки «Сетевые объекты» (кнопка Вкл/Выкл + /api/net/toggle);
// сетевые реле/диммеры соседей публикуются switch-сущностями в Home Assistant.
// Fix29: починен обмен командами с CH6 — CONFIG_LWIP_MAX_SOCKETS 10 -> 20,
// max_open_sockets = 8, lru_purge_enable = false (исчерпание сокетов lwIP
// ломало исходящие /api/net/cmd: «Failed to create socket», «accept (23)»).
// ВАЖНО: после прошивки на Настройках должно быть видно именно «DM4 4.9» —
// если видна другая версия, прошивка не применилась. Обновлять нужно ОБА
// устройства сети (каждое принимает команды POST /api/net/cmd).
#define DM4_FW_VERSION "DM4 4.9"

#include <stdbool.h>
#include "mcp4728.h"

// Статус устройства (общий для web/MQTT/автоматизации).
// ЭТАП 3: расширены поля аналоговых входов —
//   analog_inputs[]  — инженерное значение (В / мА / кОм по режиму канала),
//   analog_raw_mv[]  — отфильтрованное сырое значение ADS1115, мВ,
//   analog_percent[] — нормировка 0..100 по шкале канала,
//   analog_fault[]   — 0 none / 1 loop_break / 2 over_range.
// Fix2: добавлены поля 1-Wire (onewire_manager, модуль "1-WIRE"):
//   onewire_temp[]   — температура первого датчика шины, °C
//   onewire_valid[]  — данные актуальны (есть датчик и чтение успешно)
//   onewire_count[]  — число найденных датчиков на шине (0..4)
typedef struct {
    float brightness[4];
    bool  button_state[4];
    float analog_inputs[4];
    float analog_raw_mv[4];     // ЭТАП 3: сырое значение, мВ
    float analog_percent[4];    // ЭТАП 3: 0..100
    uint8_t analog_fault[4];    // ЭТАП 3: ai_fault_t
    float onewire_temp[4];      // Fix2: 1-Wire, °C
    bool  onewire_valid[4];     // Fix2: данные актуальны
    uint8_t onewire_count[4];   // Fix2: датчиков на шине
    bool  gpio_out[3];          // Fix7: GPIO13/14/21 (выходы-реле)
    bool  gpio_present[3];      // Fix26: канал на месте (false = удалён, пин свободен)
    // Fix25: режимы GPIO-выходов (сухой контакт / ШИМ) и настройки ШИМ
    uint8_t  gpio_mode[3];      // gpio_out_mode_t: 0 = сухой контакт, 1 = ШИМ
    uint32_t gpio_freq[3];      // частота ШИМ, Гц (до 100000 — u16 не хватает)
    uint8_t  gpio_bits[3];      // разрешение ШИМ, бит (1..14)
    uint8_t  gpio_duty[3];      // яркость ШИМ при включении, % (0..100)
    bool  wifi_connected;
    char  ip_address[16];
} dm4_status_t;

void webserver_start(void);
void webserver_update_status(dm4_status_t *status);
bool webserver_is_running(void);

#endif
