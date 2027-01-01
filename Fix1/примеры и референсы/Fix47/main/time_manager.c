// ============================================
// time_manager.c — Fix24: источник времени (NTP / RTC DS3231)
//                  Fix25: время NTP применяется к системе автоматически
//
// Что делает:
//   - хранит в NVS (namespace "time"): сервер NTP, источник
//     (0 = SNTP, 1 = RTC), часовой пояс в минутах от UTC;
//   - SNTP-клиент (lwip/esp_sntp): сервер по умолчанию time.nist.gov;
//   - драйвер DS3231 (I2C 0x68) в стиле остальных устройств проекта:
//     через i2c_mutex + i2c_cmd_link_create (шина 100 кГц);
//   - фоновая задача (каждые 30 с):
//       RTC-режим  — читает DS3231 и ставит системное время;
//       NTP-режим  — раз в 10 минут пишет системное время в DS3231,
//                    чтобы батарейные часы всегда были точны;
//   - Fix25: NTP-время применяется к системе БЕЗ лишних действий:
//       * при сохранении настроек (и при старте), пока SNTP стучится к
//         серверу, на систему сразу ставится время из DS3231 — время
//         появляется мгновенно, SNTP потом уточняет его сам;
//       * колбэк синхронизации SNTP сразу отправляет точное время в
//         DS3231 (не ждём плановой записи раз в 10 минут);
//       * в фоновой задаче: нет системного времени — берём из RTC.
//   - при старте, если системного времени ещё нет, а RTC жив
//     (OSF = 0) — время берётся из DS3231 сразу, до сети.
//
// Часовой пояс: newlib TZ (setenv("TZ", ...) + tzset()). Формат POSIX:
// знак инвертирован — «UTC-3» = UTC+3 (Москва). Смещение храним в
// минутах «восток +», строку TZ строим сами.
// ============================================

#include "time_manager.h"

#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <sys/time.h>

#include "esp_log.h"
#include "esp_sntp.h"
#include "esp_netif.h"       // Fix38: проверка «сеть поднята?» для диагностики NTP
#include <netdb.h>           // Fix38: getaddrinfo — проверка имени NTP-сервера (DNS)
#include <sys/socket.h>
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_lock.h"

static const char *TAG = "TIME";

// --------------------------------------------
// Состояние
// --------------------------------------------
static i2c_port_t     s_i2c          = I2C_NUM_0;
static char           s_ntp_server[64] = TIME_NTP_DEFAULT;
static time_source_t  s_src          = TIME_SRC_NTP;
static int16_t        s_tz_min       = 0;          // восток + (Москва = 180)

static const char *NVS_NS   = "time";
static const char *NVS_NTP  = "ntp";
static const char *NVS_SRC  = "src";
static const char *NVS_TZ   = "tzmin";

// --------------------------------------------
// Часовой пояс: minutes east -> POSIX TZ
//   +180 -> "UTC-3";  -210 -> "UTC+3:30";  0 -> "UTC0"
// --------------------------------------------
static void apply_timezone(void)
{
    char tz[24];
    int16_t m = s_tz_min;
    if (m > 14 * 60)  m = 14 * 60;      // предел реальных поясов
    if (m < -12 * 60) m = -12 * 60;
    if (m == 0) {
        strcpy(tz, "UTC0");
    } else {
        int16_t am = (m < 0) ? -m : m;          // |смещение|
        char sign = (m > 0) ? '-' : '+';        // POSIX: знак инвертирован
        snprintf(tz, sizeof(tz), "UTC%c%d", sign, (int)(am / 60));
        if (am % 60) {
            char tail[8];
            snprintf(tail, sizeof(tail), ":%d", (int)(am % 60));
            strncat(tz, tail, sizeof(tz) - strlen(tz) - 1);
        }
    }
    setenv("TZ", tz, 1);
    tzset();
    ESP_LOGI(TAG, "Часовой пояс: %s (%+d мин от UTC)", tz, (int)m);
}

// --------------------------------------------
// NVS
// --------------------------------------------
static void load_config(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return;

    size_t len = sizeof(s_ntp_server);
    if (nvs_get_str(h, NVS_NTP, s_ntp_server, &len) != ESP_OK ||
        s_ntp_server[0] == '\0') {
        strcpy(s_ntp_server, TIME_NTP_DEFAULT);
    }
    uint8_t src = 0;
    if (nvs_get_u8(h, NVS_SRC, &src) == ESP_OK) {
        s_src = (src == 1) ? TIME_SRC_RTC : TIME_SRC_NTP;
    }
    int32_t tz = 0;
    if (nvs_get_i32(h, NVS_TZ, &tz) == ESP_OK) {
        if (tz < -12 * 60) tz = -12 * 60;
        if (tz >  14 * 60) tz =  14 * 60;
        s_tz_min = (int16_t)tz;
    }
    nvs_close(h);
}

static void save_config(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_str(h, NVS_NTP, s_ntp_server);
    nvs_set_u8(h, NVS_SRC, (uint8_t)s_src);
    nvs_set_i32(h, NVS_TZ, (int32_t)s_tz_min);
    nvs_commit(h);
    nvs_close(h);
}

// --------------------------------------------
// DS3231 — низкоуровневый доступ (как у ADS1115/PCF8574: мьютекс +
// i2c_cmd_link, 3 попытки). Адрес 0x68, время в BCD в регистрах 0x00..0x06.
// --------------------------------------------
static uint8_t bcd2bin(uint8_t v) { return (uint8_t)((v & 0x0F) + ((v >> 4) * 10)); }
static uint8_t bin2bcd(uint8_t v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }

// прочитать регистры: REG <- buf[0..n-1]
static esp_err_t ds3231_read_regs(uint8_t reg, uint8_t *buf, size_t n)
{
    for (int retry = 0; retry < 3; retry++) {
        esp_err_t err = ESP_FAIL;
        if (i2c_mutex) xSemaphoreTake(i2c_mutex, portMAX_DELAY);
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        do {
            i2c_master_start(cmd);
            i2c_master_write_byte(cmd, (DS3231_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
            i2c_master_write_byte(cmd, reg, true);
            i2c_master_start(cmd);                      // repeated start
            i2c_master_write_byte(cmd, (DS3231_I2C_ADDR << 1) | I2C_MASTER_READ, true);
            for (size_t i = 0; i < n; i++) {
                i2c_master_read_byte(cmd, &buf[i],
                                     (i == n - 1) ? I2C_MASTER_LAST_NACK : I2C_MASTER_ACK);
            }
            i2c_master_stop(cmd);
            err = i2c_master_cmd_begin(s_i2c, cmd, pdMS_TO_TICKS(100));
        } while (0);
        i2c_cmd_link_delete(cmd);
        if (i2c_mutex) xSemaphoreGive(i2c_mutex);
        if (err == ESP_OK) return ESP_OK;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return ESP_FAIL;
}

// записать регистры: REG <- buf[0..n-1]
static esp_err_t ds3231_write_regs(uint8_t reg, const uint8_t *buf, size_t n)
{
    for (int retry = 0; retry < 3; retry++) {
        esp_err_t err = ESP_FAIL;
        if (i2c_mutex) xSemaphoreTake(i2c_mutex, portMAX_DELAY);
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        do {
            i2c_master_start(cmd);
            i2c_master_write_byte(cmd, (DS3231_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
            i2c_master_write_byte(cmd, reg, true);
            i2c_master_write(cmd, (uint8_t *)buf, n, true);
            i2c_master_stop(cmd);
            err = i2c_master_cmd_begin(s_i2c, cmd, pdMS_TO_TICKS(100));
        } while (0);
        i2c_cmd_link_delete(cmd);
        if (i2c_mutex) xSemaphoreGive(i2c_mutex);
        if (err == ESP_OK) return ESP_OK;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return ESP_FAIL;
}

// регистра 0x0E (control): бит 7 EOSC — 0 = осциллятор работает (нужно!)
#define DS3231_REG_CONTROL 0x0E
#define DS3231_REG_STATUS  0x0F
#define DS3231_STATUS_OSF  0x80   // 1 = осциллятор стоял, времени доверять нельзя

static void ds3231_oscillator_on(void)
{
    uint8_t ctl = 0;
    if (ds3231_read_regs(DS3231_REG_CONTROL, &ctl, 1) == ESP_OK) {
        ctl &= ~0x80;                       // EOSC = 0 — осциллятор включён
        ds3231_write_regs(DS3231_REG_CONTROL, &ctl, 1);
    }
}

bool time_manager_rtc_valid(void)
{
    uint8_t st = 0xFF;
    if (ds3231_read_regs(DS3231_REG_STATUS, &st, 1) != ESP_OK) return false;
    return (st & DS3231_STATUS_OSF) == 0;
}

esp_err_t time_manager_rtc_read(struct tm *out)
{
    if (!out) return ESP_ERR_INVALID_ARG;
    uint8_t r[7];
    esp_err_t err = ds3231_read_regs(0x00, r, 7);
    if (err != ESP_OK) return err;

    memset(out, 0, sizeof(*out));
    out->tm_sec  = bcd2bin(r[0] & 0x7F);
    out->tm_min  = bcd2bin(r[1] & 0x7F);
    uint8_t h    = r[2];
    if (h & 0x40) {                         // 12-часовой формат (не наш, но обработаем)
        uint8_t hr = bcd2bin(h & 0x1F);
        if (h & 0x20 && hr < 12) hr += 12;
        out->tm_hour = hr;
    } else {
        out->tm_hour = bcd2bin(h & 0x3F);
    }
    out->tm_mday = bcd2bin(r[4] & 0x3F);
    int year = 2000 + bcd2bin(r[6]);
    if (r[5] & 0x80) year += 100;           // бит century (после 2099)
    out->tm_mon  = bcd2bin(r[5] & 0x1F) - 1;
    out->tm_year = year - 1900;
    out->tm_isdst = 0;
    return ESP_OK;
}

esp_err_t time_manager_rtc_write(const struct tm *t)
{
    if (!t) return ESP_ERR_INVALID_ARG;
    uint8_t w[8];
    w[0] = bin2bcd((uint8_t)(t->tm_sec  % 60));
    w[1] = bin2bcd((uint8_t)(t->tm_min  % 60));
    w[2] = bin2bcd((uint8_t)(t->tm_hour % 24));           // 24-часовой формат
    w[3] = 1;                                             // день недели (не используем)
    w[4] = bin2bcd((uint8_t)(t->tm_mday));
    uint8_t mon = bin2bcd((uint8_t)(t->tm_mon + 1));
    int year = t->tm_year + 1900;
    if (year >= 2100) { mon |= 0x80; year -= 100; }       // бит century
    w[5] = mon;
    w[6] = bin2bcd((uint8_t)(year % 100));
    w[7] = 0;                                             // статус: OSF = 0

    esp_err_t err = ds3231_write_regs(0x00, w, 7);
    if (err == ESP_OK) {
        ds3231_oscillator_on();
        ds3231_write_regs(DS3231_REG_STATUS, &w[7], 1);   // сбросить «осциллятор стоял»
    }
    return err;
}

// --------------------------------------------
// Системное время
// --------------------------------------------
bool time_manager_valid(void)
{
    return time(NULL) >= TIME_TS_MIN_REAL;
}

// --------------------------------------------
// Fix25: время NTP применяется автоматически.
// Пока SNTP ждёт ответа сервера (сеть поднимается, DNS, маршрут), на
// систему сразу ставится время из DS3231 — пользователь видит правильные
// часы сразу после «Сохранить и применить», без переключения чекбокса RTC.
// --------------------------------------------
static void apply_rtc_to_system(const char *why)
{
    struct tm tmv;
    if (time_manager_rtc_read(&tmv) != ESP_OK) return;
    if (!time_manager_rtc_valid()) return;
    time_t rtc_t = mktime(&tmv);          // локальное -> epoch
    if (rtc_t < TIME_TS_MIN_REAL) return;
    struct timeval tv = { .tv_sec = rtc_t, .tv_usec = 0 };
    settimeofday(&tv, NULL);
    ESP_LOGI(TAG, "%s: время из DS3231 применено к системе", why);
}

bool time_manager_minutes_of_day(float *out)
{
    if (!out || !time_manager_valid()) return false;
    time_t now = time(NULL);
    struct tm tmv;
    localtime_r(&now, &tmv);
    *out = (float)(tmv.tm_hour * 60 + tmv.tm_min) + (float)tmv.tm_sec / 60.0f;
    return true;
}

void time_manager_string(char *out, size_t len)
{
    if (!out || len == 0) return;
    if (!time_manager_valid()) { strcpy(out, "—"); return; }
    time_t now = time(NULL);
    struct tm tmv;
    localtime_r(&now, &tmv);
    strftime(out, len, "%Y-%m-%d %H:%M:%S", &tmv);
}

// --------------------------------------------
// SNTP
// --------------------------------------------
static bool     sntp_running       = false;
static time_t   s_last_sync        = 0;      // Fix25: последняя синхр. NTP (epoch)
static volatile bool s_rtc_write_pending = false;  // Fix25: записать систему в DS3231

// Fix38: диагностика «почему NTP ещё не ответил». Раз в 2,5 мин (когда
// синхронизации ещё не было) проверяем сеть и имена серверов через DNS и
// показываем ЧЕСТНЫЙ статус: нет сети / имя не найдено / сервер молчит.
typedef enum {
    TIME_DIAG_NONE = 0,        // проверка ещё не выполнялась
    TIME_DIAG_NO_NET,          // нет ни одного поднятого сетевого интерфейса
    TIME_DIAG_DNS_FAIL,        // DNS недоступен — не резолвится даже pool.ntp.org
    TIME_DIAG_NAME_FAIL,       // имя сервера не найдено (опечатка?); резервные работают
    TIME_DIAG_WAIT_UDP         // имена резолвятся — ждём ответ UDP/123
} time_diag_t;
static volatile time_diag_t s_diag      = TIME_DIAG_NONE;
static char s_diag_server[64] = "";     // имя сервера, которое проверяли последним

// Fix38: поднят ли хоть один сетевой интерфейс (Ethernet или Wi-Fi)
static bool net_any_up(void)
{
    esp_netif_t *netif = esp_netif_get_default_netif();
    if (netif && esp_netif_is_netif_up(netif)) return true;
    /* default netif бывает не заполнен при старте — дополнительно смотрим
       числом: esp_netif_get_nr_of_netifs не даёт статуса, поэтому простого
       проверки default достаточно: в DM4 при рабочей сети он поднят */
    return false;
}

// Fix38: резолвится ли имя (быстрая проверка DNS, без соединения)
static bool dns_resolve_ok(const char *name)
{
    if (!name || !name[0]) return false;
    struct addrinfo hint;
    struct addrinfo *res = NULL;
    memset(&hint, 0, sizeof(hint));
    hint.ai_family = AF_INET;
    int rc = getaddrinfo(name, NULL, &hint, &res);
    if (rc == 0 && res) {
        freeaddrinfo(res);
        return true;
    }
    return false;
}

// Fix38: обновить диагноз (вызывается из фоновой задачи раз в 2,5 мин,
// пока синхронизации ещё не было)
static void diag_update(void)
{
    snprintf(s_diag_server, sizeof(s_diag_server), "%s", s_ntp_server);

    if (!net_any_up()) {
        s_diag = TIME_DIAG_NO_NET;
        return;
    }
    if (dns_resolve_ok(s_ntp_server)) {
        s_diag = TIME_DIAG_WAIT_UDP;      // имя есть — ждём UDP-ответ
        return;
    }
    /* имя пользователя не резолвится: если резервный тоже нет — это отсутствие
       интернета (DNS мёртв); если резервный есть — опечатка в имени сервера */
    if (dns_resolve_ok(TIME_NTP_FALLBACK1)) {
        s_diag = TIME_DIAG_NAME_FAIL;
        ESP_LOGW(TAG, "DNS: сервер '%s' не найден (проверьте имя). Работает резервный %s",
                 s_ntp_server, TIME_NTP_FALLBACK1);
    } else {
        s_diag = TIME_DIAG_DNS_FAIL;
        ESP_LOGW(TAG, "DNS: не резолвится ни '%s', ни %s — нет доступа к интернету",
                 s_ntp_server, TIME_NTP_FALLBACK1);
    }
}

// Fix25: колбэк lwIP SNTP (вызывается в потоке tcpip) — только флаги,
// запись в DS3231 (I2C) делаем в фоновой задаче
static void sntp_sync_cb(struct timeval *tv)
{
    s_last_sync = tv ? tv->tv_sec : time(NULL);
    s_rtc_write_pending = true;
    ESP_LOGI(TAG, "SNTP: время синхронизировано с сервером");
}

static void sntp_start(void)
{
    if (sntp_running) esp_sntp_stop();
    esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
    /* Fix38: сервер пользователя + резервные (CONFIG_LWIP_SNTP_MAX_SERVERS=3).
       SNTP опрашивает ВСЕ назначенные серверы и берёт первый ответ — время
       синхронизируется, даже если имя пользователя с опечаткой или сервер
       лежит. Слоты без имени в lwIP просто пропускаются. */
    int slot = 1;
    esp_sntp_setservername(0, s_ntp_server);
    if (strcmp(s_ntp_server, TIME_NTP_FALLBACK1) != 0) {
        esp_sntp_setservername(slot++, TIME_NTP_FALLBACK1);
    }
    if (strcmp(s_ntp_server, TIME_NTP_FALLBACK2) != 0 && slot <= 2) {
        esp_sntp_setservername(slot++, TIME_NTP_FALLBACK2);
    }
    for (; slot < 3; slot++) {
        esp_sntp_setservername(slot, NULL);   // слоты, не занятые резервами
    }
    esp_sntp_set_time_sync_notification_cb(sntp_sync_cb);   // Fix25
    esp_sntp_init();
    sntp_running = true;
    ESP_LOGI(TAG, "SNTP запущен: сервер %s + резервные %s / %s",
             s_ntp_server, TIME_NTP_FALLBACK1, TIME_NTP_FALLBACK2);
}

static void sntp_stop_if_running(void)
{
    if (sntp_running) {
        esp_sntp_stop();
        sntp_running = false;
        ESP_LOGI(TAG, "SNTP остановлен");
    }
}

// --------------------------------------------
// Фоновая задача: сверка RTC <-> система (каждые 30 с)
// --------------------------------------------
static void time_sync_task(void *pv)
{
    int ntp_to_rtc_counter = 0;   // раз в 10 тиков (5 мин) пишем систему в RTC
    int diag_counter = 0;         // Fix38: диагностика DNS раз в 5 тиков (2,5 мин)
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(30000));

        if (s_src == TIME_SRC_RTC) {
            struct tm tmv;
            if (time_manager_rtc_read(&tmv) == ESP_OK && time_manager_rtc_valid()) {
                time_t rtc_t = mktime(&tmv);          // локальное -> epoch
                if (rtc_t >= TIME_TS_MIN_REAL) {
                    struct timeval tv = { .tv_sec = rtc_t, .tv_usec = 0 };
                    settimeofday(&tv, NULL);
                }
            }
        } else {
            // Fix25: NTP-время должно попадать в систему само.
            // Пока SNTP не ответил (нет сети / сервер молчит), а DS3231
            // жив — ставим на систему время из RTC, часы не стоят.
            if (!time_manager_valid()) {
                apply_rtc_to_system("NTP ещё не синхронизирован");
            }
            // Fix38: пока синхронизации нет — раз в 2,5 мин обновляем
            // диагноз для интерфейса (нет сети / DNS / ждём UDP)
            if (!time_manager_sntp_synced() && ++diag_counter >= 5) {
                diag_counter = 0;
                diag_update();
            }
            // SNTP синхронизировался — точное время сразу в DS3231
            if (s_rtc_write_pending) {
                s_rtc_write_pending = false;
                if (time_manager_valid()) {
                    time_t now = time(NULL);
                    struct tm tmv;
                    localtime_r(&now, &tmv);
                    if (time_manager_rtc_write(&tmv) == ESP_OK) {
                        ESP_LOGI(TAG, "Точное время SNTP записано в RTC (DS3231)");
                    }
                }
            }
            // NTP: если системное время есть — поддерживаем DS3231
            ntp_to_rtc_counter++;
            if (ntp_to_rtc_counter >= 10) {
                ntp_to_rtc_counter = 0;
                if (time_manager_valid()) {
                    time_t now = time(NULL);
                    struct tm tmv;
                    localtime_r(&now, &tmv);
                    time_manager_rtc_write(&tmv);
                    ESP_LOGI(TAG, "Системное время записано в RTC (DS3231)");
                }
            }
        }
    }
}

// --------------------------------------------
// API
// --------------------------------------------
time_source_t time_manager_get_source(void)   { return s_src; }
int16_t       time_manager_get_tz_min(void)   { return s_tz_min; }

void time_manager_get_ntp(char *out, size_t len)
{
    if (!out || len == 0) return;
    strncpy(out, s_ntp_server, len - 1);
    out[len - 1] = '\0';
}

void time_manager_rtc_string(char *out, size_t len)
{
    if (!out || len == 0) return;
    struct tm tmv;
    if (time_manager_rtc_read(&tmv) != ESP_OK) { strcpy(out, "нет ответа"); return; }
    if (!time_manager_rtc_valid()) { strcpy(out, "не заведены (OSF)"); return; }
    strftime(out, len, "%Y-%m-%d %H:%M:%S", &tmv);
}

// --- Fix25/Fix38: статус синхронизации NTP (для интерфейса) ---
bool time_manager_sntp_synced(void)
{
    return s_last_sync != 0;
}

void time_manager_sntp_string(char *out, size_t len)
{
    if (!out || len == 0) return;
    if (s_last_sync != 0) {
        time_t t = s_last_sync;
        struct tm tmv;
        localtime_r(&t, &tmv);
        strftime(out, len, "%Y-%m-%d %H:%M:%S", &tmv);
        return;
    }
    /* Fix38: честный диагноз, почему сервер ещё не ответил */
    switch (s_diag) {
        case TIME_DIAG_NO_NET:
            strcpy(out, "нет сети — запросы начнутся при подключении");
            break;
        case TIME_DIAG_DNS_FAIL:
            strcpy(out, "DNS недоступен — нет выхода в интернет");
            break;
        case TIME_DIAG_NAME_FAIL:
            snprintf(out, len, "сервер '%s' не найден — работает резервный", s_diag_server);
            break;
        case TIME_DIAG_WAIT_UDP:
            strcpy(out, "запросы идут, сервер ещё не ответил (UDP 123)");
            break;
        default:
            strcpy(out, "запросы идут, сервер ещё не ответил");
            break;
    }
}

esp_err_t time_manager_set(const char *ntp_server, bool use_rtc, int16_t tz_min)
{
    if (ntp_server && ntp_server[0]) {
        strncpy(s_ntp_server, ntp_server, sizeof(s_ntp_server) - 1);
        s_ntp_server[sizeof(s_ntp_server) - 1] = '\0';
    } else {
        strcpy(s_ntp_server, TIME_NTP_DEFAULT);
    }
    if (tz_min < -12 * 60) tz_min = -12 * 60;
    if (tz_min >  14 * 60) tz_min =  14 * 60;
    s_tz_min = tz_min;
    s_src = use_rtc ? TIME_SRC_RTC : TIME_SRC_NTP;

    save_config();
    apply_timezone();

    if (s_src == TIME_SRC_NTP) {
        sntp_start();
        // Fix25: применяем время NTP автоматически — пока сервер не ответил,
        // сразу ставим на систему время из DS3231 (если оно там есть).
        // Раньше время применялось только после переключения чекбокса RTC —
        // теперь без лишних действий.
        if (!time_manager_valid()) {
            apply_rtc_to_system("Сохранены настройки времени (NTP)");
        }
    } else {
        sntp_stop_if_running();
        // переключились на RTC — сразу берём время из DS3231
        struct tm tmv;
        if (time_manager_rtc_read(&tmv) == ESP_OK && time_manager_rtc_valid()) {
            time_t rtc_t = mktime(&tmv);
            if (rtc_t >= TIME_TS_MIN_REAL) {
                struct timeval tv = { .tv_sec = rtc_t, .tv_usec = 0 };
                settimeofday(&tv, NULL);
                ESP_LOGI(TAG, "Источник времени: RTC (DS3231), время применено");
            }
        }
    }
    ESP_LOGI(TAG, "Конфиг времени: сервер=%s, источник=%s, пояc=%+d мин",
             s_ntp_server, (s_src == TIME_SRC_RTC) ? "RTC" : "NTP", (int)s_tz_min);
    return ESP_OK;
}

void time_manager_init(i2c_port_t port)
{
    s_i2c = port;
    load_config();
    apply_timezone();

    // Осциллятор DS3231 должен работать всегда
    ds3231_oscillator_on();

    // Системного времени ещё нет, а RTC жив — берём время из DS3231 сразу
    if (!time_manager_valid()) {
        struct tm tmv;
        if (time_manager_rtc_read(&tmv) == ESP_OK && time_manager_rtc_valid()) {
            time_t rtc_t = mktime(&tmv);
            if (rtc_t >= TIME_TS_MIN_REAL) {
                struct timeval tv = { .tv_sec = rtc_t, .tv_usec = 0 };
                settimeofday(&tv, NULL);
                ESP_LOGI(TAG, "Системное время из RTC: %s", asctime(&tmv));
            }
        }
    }

    if (s_src == TIME_SRC_NTP) {
        // SNTP можно запускать до сети: клиент сам повторяет запросы,
        // пока не получит ответ (сеть стартует следом)
        sntp_start();
    } else {
        ESP_LOGI(TAG, "Источник времени: RTC DS3231 (SNTP выключен)");
    }

    if (xTaskCreate(time_sync_task, "time_sync", 4096, NULL, 4, NULL) != pdTRUE) {
        ESP_LOGE(TAG, "time_sync task create failed");
    }
}
