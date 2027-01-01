// ============================================
// time_manager.h — Fix24: источник времени устройства
//                  Fix25: NTP-время применяется к системе автоматически
//
// Время нужно трём вещам:
//   1) метки времени у сохранений (вкладка «Сохранить»);
//   2) триггер «Время суток» в автоматизации (правила и блоки);
//   3) отображение текущего времени в интерфейсе.
//
// Источник выбирается на вкладке «Настройки» → блок «Время»:
//   - NTP (SNTP-клиент, сервер по умолчанию time.nist.gov);
//   - RTC DS3231 на шине I2C (адрес 0x68, батарейка на плате —
//     время сохраняется при отключении питания).
// Чекбокс «Использовать RTC вместо NTP» переключает источник.
//
// Fix25: NTP-время применяется само. Пока SNTP ждёт ответа сервера,
// на систему сразу ставится время из DS3231 (если часы живы) — время
// появляется мгновенно после «Сохранить и применить», переключать
// чекбокс RTC для этого не нужно. Когда сервер отвечает, SNTP уточняет
// время, а точное значение сразу записывается в DS3231.
// Пока работает NTP — часы DS3231 периодически синхронизируются
// от системы, чтобы при потере сети/питания на них было верное время.
//
// Часовой пояс: хранится смещение от UTC в минутах (например,
// Москва = +180). Системное время идёт в локальном поясе —
// триггер «Время суток» и отображения работают в местном времени.
// ============================================

#ifndef TIME_MANAGER_H
#define TIME_MANAGER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <time.h>
#include "driver/i2c.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// DS3231 на шине I2C DM4 (SDA GPIO8 / SCL GPIO18)
#define DS3231_I2C_ADDR     0x68

// NTP-сервер по умолчанию (задаётся пользователем в «Системе»)
#define TIME_NTP_DEFAULT    "time.nist.gov"

// Fix38: резервные NTP-серверы. SNTP стучится К ТРЁМ серверам сразу и
// принимает первый ответ: если в имени сервера опечатка (например,
// time.nw.nist.gov вместо time-nw.nist.gov) или сервер недоступен —
// время всё равно синхронизируется с резервного.
#define TIME_NTP_FALLBACK1  "pool.ntp.org"
#define TIME_NTP_FALLBACK2  "time.google.com"

// «Реальное» время: позже 2020-01-01 (до синхронизации эпоха с 1970)
#define TIME_TS_MIN_REAL    1577836800LL

typedef enum {
    TIME_SRC_NTP = 0,               // SNTP (сервер из настроек)
    TIME_SRC_RTC = 1                // часы DS3231
} time_source_t;

// Инициализация: конфиг из NVS, часовой пояс, чтение DS3231
// (если системного времени ещё нет — взять из RTC), старт SNTP
// или периодическая сверка с RTC. Вызывать ПОСЛЕ i2c_lock_init().
void time_manager_init(i2c_port_t port);

// --- системное время ---
bool time_manager_valid(void);                 // время синхронизировано (> 2020 г.)
bool time_manager_minutes_of_day(float *out);  // минуты с 00:00 (0..1439.98), false если времени нет
void time_manager_string(char *out, size_t len); // "YYYY-MM-DD HH:MM:SS" или "—"

// --- конфиг (вкладка «Настройки» → «Система») ---
time_source_t time_manager_get_source(void);
void          time_manager_get_ntp(char *out, size_t len);
int16_t       time_manager_get_tz_min(void);   // смещение от UTC, минут (восток +)

// Применить и сохранить конфиг: сервер NTP, источник (NTP/RTC),
// часовой пояс. Применяется сразу (SNTP стартует/останавливается,
// при RTC-режиме время сразу берётся из DS3231; Fix25: в NTP-режиме
// время из DS3231 также ставится на систему сразу — NTP-время
// применяется автоматически).
esp_err_t     time_manager_set(const char *ntp_server, bool use_rtc, int16_t tz_min);

// --- Fix25: статус синхронизации NTP (для вкладки «Настройки») ---
bool time_manager_sntp_synced(void);                  // SNTP получал время хотя бы раз
void time_manager_sntp_string(char *out, size_t len); // время последней синхр. или «ожидание синхронизации»

// --- DS3231 ---
bool time_manager_rtc_valid(void);             // осциллятор не терял питание (OSF=0)
void time_manager_rtc_string(char *out, size_t len); // время RTC строкой или "—"
esp_err_t time_manager_rtc_read(struct tm *out);     // BCD -> struct tm (локальное)
esp_err_t time_manager_rtc_write(const struct tm *t); // struct tm -> BCD (+ OSF=0)

#ifdef __cplusplus
}
#endif
#endif // TIME_MANAGER_H
