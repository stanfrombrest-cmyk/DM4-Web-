// ============================================
// analog_input.c — аналоговые входы DM4 (ЭТАП 3)
//
// Заменяет прямые вызовы ads1115_read_voltage() из main.c.
// Одна задача раз в 200 мс опрашивает все 4 канала ADS1115
// (single-shot, ~10 мс на канал), фильтрует и считает:
//   raw(mV) -> инженерное значение -> 0..100% -> канал диммера.
//
// Фильтрация: окно 5 выборок, медиана (давит выбросы), затем
// экспоненциальное сглаживание (ALPHA 0.5). Итоговая задержка ~1-1.5 с,
// что нормально для 4-20mA-датчиков и потенциометров.
//
// Калибровка: две точки (raw_low -> eng_low, raw_high -> eng_high),
// линейная интерполяция между ними. Точки задаются через web API
// либо захватом текущего raw (POST /api/analog/calibrate).
//
// Привязка к диммеру: map_enabled -> канал непрерывно ведётся за
// процентом входа через channel_set_level() (CH_SRC_ANALOG).
// Мёртвая зона 1% — чтобы не гонять I2C при дрожании сигнала.
//
// NVS: namespace "anain", JSON-конфиг на канал ("cfg0".."cfg3").
// ============================================

#include "analog_input.h"
#include "ads1115.h"
#include "channel_manager.h"
#include "esp_log.h"
#include "nvs.h"
#include "cJSON.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

static const char *TAG = "ANALOG_IN";

#define AI_POLL_MS          200     // период опроса всех каналов
#define AI_MEDIAN_WINDOW    5       // окно медианного фильтра
#define AI_EMA_ALPHA        0.5f    // сглаживание: 0.5 = 50% новой выборки
#define AI_MAP_DEADBAND     1.0f    // %, мёртвая зона привязки к диммеру

#define AI_LOOP_BREAK_MA    3.6f    // < — обрыв токовой петли
#define AI_OVER_RANGE_MA    20.5f   // > — перегрузка петли
#define AI_OVER_RANGE_MV    5200.0f // сырое мВ сверх шкалы (для 0-5V)

#define AI_NVS_NAMESPACE    "anain"

typedef struct {
    float  buf[AI_MEDIAN_WINDOW];   // окно сырых выборок, мВ
    uint8_t idx;                    // позиция записи в кольце
    uint8_t filled;                 // сколько выборок набрано
    float  ema;                     // сглаженное значение, мВ
    bool   ema_init;
    float  raw_mv;                  // фильтрованное raw (для API)
    float  value;                   // инженерное значение
    float  percent;                 // 0..100
    uint8_t fault;                  // ai_fault_t
    float  last_map_pct;            // последний отправленный в диммер %
    bool   map_sent_zero;           // уже отправили 0 при аварии
    uint32_t updated_ms;
} ai_rt_t;

static ai_config_t s_cfg[AI_COUNT];
static ai_rt_t     s_rt[AI_COUNT];
static dm4_status_t *s_status = NULL;
static SemaphoreHandle_t s_lock = NULL;

// Диагностика: счётчик неудачных замеров подряд (на канал)
static uint32_t s_fail_run[AI_COUNT];
// Счётчик циклов опроса — для периодической печати сырых значений
static uint32_t s_cycle;

// ============================================
// Заводские конфиги по умолчанию
// Клеммы A1/A2 (AIN0/AIN1) — 0-5V, A3/A4 (AIN2/AIN3) — 4-20mA/150 Ом
// ============================================
static void config_defaults_ch(int ch)
{
    ai_config_t *c = &s_cfg[ch];
    memset(c, 0, sizeof(*c));

    c->map_channel = (uint8_t)ch;   // по умолчанию вход ведёт «свой» канал
    c->units = 0;                   // Fix42: единицы отображения — инженерные

    if (ch <= 1) {
        // 0-5V: сырые мВ = вольты*1000
        c->mode      = AI_MODE_VOLTAGE;
        c->raw_low   = 0.0f;
        c->eng_low   = 0.0f;
        c->raw_high  = 5000.0f;
        c->eng_high  = 5.0f;
        c->map_min   = 0.0f;
        c->map_max   = 5.0f;
    } else {
        // 4-20mA: шунт 150 Ом -> 4мА=600мВ, 20мА=3000мВ
        c->mode      = AI_MODE_CURRENT;
        c->raw_low   = 600.0f;
        c->eng_low   = 4.0f;
        c->raw_high  = 3000.0f;
        c->eng_high  = 20.0f;
        c->map_min   = 4.0f;
        c->map_max   = 20.0f;
    }
}

// ============================================
// NVS: конфиг канала как JSON-строка
// ============================================
static void save_cfg_nvs(int ch)
{
    nvs_handle_t h;
    if (nvs_open(AI_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(TAG, "NVS open failed, config not saved");
        return;
    }

    cJSON *r = cJSON_CreateObject();
    if (r) {
        cJSON_AddNumberToObject(r, "mode", s_cfg[ch].mode);
        cJSON_AddNumberToObject(r, "raw_low", s_cfg[ch].raw_low);
        cJSON_AddNumberToObject(r, "eng_low", s_cfg[ch].eng_low);
        cJSON_AddNumberToObject(r, "raw_high", s_cfg[ch].raw_high);
        cJSON_AddNumberToObject(r, "eng_high", s_cfg[ch].eng_high);
        cJSON_AddNumberToObject(r, "map_min", s_cfg[ch].map_min);
        cJSON_AddNumberToObject(r, "map_max", s_cfg[ch].map_max);
        cJSON_AddBoolToObject(r, "map_enabled", s_cfg[ch].map_enabled);
        cJSON_AddNumberToObject(r, "map_channel", s_cfg[ch].map_channel);
        cJSON_AddBoolToObject(r, "map_invert", s_cfg[ch].map_invert);
        cJSON_AddNumberToObject(r, "units", s_cfg[ch].units);   /* Fix42 */

        char *json = cJSON_Print(r);
        cJSON_Delete(r);
        if (json) {
            char key[8];
            snprintf(key, sizeof(key), "cfg%d", ch);
            nvs_set_str(h, key, json);
            free(json);
        }
    }
    nvs_commit(h);
    nvs_close(h);
}

static void load_cfg_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(AI_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) return;

    for (int ch = 0; ch < AI_COUNT; ch++) {
        char key[8];
        snprintf(key, sizeof(key), "cfg%d", ch);

        size_t len = 0;
        if (nvs_get_str(h, key, NULL, &len) != ESP_OK) continue;

        char *json = malloc(len + 1);
        if (!json) continue;
        if (nvs_get_str(h, key, json, &len) != ESP_OK) { free(json); continue; }

        cJSON *r = cJSON_Parse(json);
        free(json);
        if (!r) continue;

        ai_config_t c = s_cfg[ch];   // база: заводские значения
        cJSON *f;
        f = cJSON_GetObjectItem(r, "mode");
        if (f && cJSON_IsNumber(f) && f->valueint >= AI_MODE_DISABLED &&
            f->valueint <= AI_MODE_RESISTANCE) c.mode = (uint8_t)f->valueint;
        f = cJSON_GetObjectItem(r, "raw_low");   if (f && cJSON_IsNumber(f)) c.raw_low   = (float)f->valuedouble;
        f = cJSON_GetObjectItem(r, "eng_low");   if (f && cJSON_IsNumber(f)) c.eng_low   = (float)f->valuedouble;
        f = cJSON_GetObjectItem(r, "raw_high");  if (f && cJSON_IsNumber(f)) c.raw_high  = (float)f->valuedouble;
        f = cJSON_GetObjectItem(r, "eng_high");  if (f && cJSON_IsNumber(f)) c.eng_high  = (float)f->valuedouble;
        f = cJSON_GetObjectItem(r, "map_min");   if (f && cJSON_IsNumber(f)) c.map_min   = (float)f->valuedouble;
        f = cJSON_GetObjectItem(r, "map_max");   if (f && cJSON_IsNumber(f)) c.map_max   = (float)f->valuedouble;
        f = cJSON_GetObjectItem(r, "map_enabled"); if (f && cJSON_IsBool(f)) c.map_enabled = cJSON_IsTrue(f);
        f = cJSON_GetObjectItem(r, "map_channel");
        if (f && cJSON_IsNumber(f) && f->valueint >= 0 && f->valueint < AI_COUNT) c.map_channel = (uint8_t)f->valueint;
        f = cJSON_GetObjectItem(r, "map_invert");  if (f && cJSON_IsBool(f)) c.map_invert = cJSON_IsTrue(f);
        f = cJSON_GetObjectItem(r, "units");       /* Fix42 */
        if (f && cJSON_IsNumber(f) && (f->valueint == 0 || f->valueint == 1)) c.units = (uint8_t)f->valueint;

        s_cfg[ch] = c;
        cJSON_Delete(r);
    }
    nvs_close(h);
    ESP_LOGI(TAG, "Analog config loaded from NVS");
}

// ============================================
// Пересчёт значений канала
// ============================================
static float raw_to_eng(const ai_config_t *c, float raw)
{
    if (fabsf(c->raw_high - c->raw_low) < 1.0f) return c->eng_low;
    float k = (raw - c->raw_low) / (c->raw_high - c->raw_low);
    return c->eng_low + k * (c->eng_high - c->eng_low);
}

static float eng_to_percent(const ai_config_t *c, float eng)
{
    if (fabsf(c->map_max - c->map_min) < 1e-6f) return 0.0f;
    float pct = (eng - c->map_min) / (c->map_max - c->map_min) * 100.0f;
    if (c->map_invert) pct = 100.0f - pct;
    if (pct < 0.0f)   pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;
    return pct;
}

static uint8_t detect_fault(const ai_config_t *c, float raw, float eng)
{
    if (c->mode == AI_MODE_CURRENT) {
        if (eng < AI_LOOP_BREAK_MA)  return AI_FAULT_LOOP_BREAK;
        if (eng > AI_OVER_RANGE_MA)  return AI_FAULT_OVER_RANGE;
        return AI_FAULT_NONE;
    }
    if (c->mode == AI_MODE_VOLTAGE || c->mode == AI_MODE_RESISTANCE) {
        if (raw > AI_OVER_RANGE_MV)  return AI_FAULT_OVER_RANGE;
        return AI_FAULT_NONE;
    }
    return AI_FAULT_NONE;
}

// Медиана окна 5 (сортировка вставками по месту)
static float median5(float *v, int n)
{
    float t[AI_MEDIAN_WINDOW];
    memcpy(t, v, sizeof(float) * n);
    for (int i = 1; i < n; i++) {
        float key = t[i];
        int j = i - 1;
        while (j >= 0 && t[j] > key) { t[j + 1] = t[j]; j--; }
        t[j + 1] = key;
    }
    return t[n / 2];
}

// ============================================
// Задача опроса ADS1115
// ============================================
static void analog_task(void *pv)
{
    TickType_t last_wake = xTaskGetTickCount();
    int64_t now_ms;
    float raw[AI_COUNT];

    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(AI_POLL_MS));
        now_ms = esp_timer_get_time() / 1000;

        // 1. Опрос всех 4 каналов ПО ПОРЯДКУ AIN0->AIN3 — ровно как в fix3,
        //    где аналоговые входы работали (внутри драйвера — i2c_mutex).
        //
        //    Чтение канала в драйвере: запуск преобразования (single-shot)
        //    -> гарантированная пауза, длиннее преобразования (7.9 мс)
        //    -> чтение CONVERSION. Никакого опроса OS-бита: при
        //    CONFIG_FREERTOS_HZ=100 паузы схлопывались в 0-1 тик, OS
        //    читался до старта нового преобразования, и в фильтр уходило
        //    значение ПРЕДЫДУЩЕГО канала («вход 1 -> AIN2», «вход 1 менял
        //    входы 2 и 3»), либо канал навсегда залипал на старом значении.
        //
        //    Вход в режиме «Отключён» не опрашивается (всегда ровно 0).
        bool valid[AI_COUNT] = { false, false, false, false };
        for (int ch = 0; ch < AI_COUNT; ch++) {

            if (s_cfg[ch].mode == AI_MODE_DISABLED) { raw[ch] = 0.0f; continue; }

            int16_t mv = ads1115_read_mv_ok(I2C_NUM_0, (ads1115_channel_t)ch, &valid[ch]);

            if (!valid[ch]) {
                // ошибка шины: держим прошлое сглаженное значение канала
                s_fail_run[ch]++;
                if (s_fail_run[ch] == 1 || (s_fail_run[ch] % 50) == 0) {
                    if (!ads1115_check(I2C_NUM_0)) {
                        ESP_LOGW(TAG, "AI%d: шина I2C недоступна (неудач подряд: %u), держим прошлое значение",
                                 ch + 1, (unsigned)s_fail_run[ch]);
                    } else {
                        ESP_LOGI(TAG, "AI%d: замер не прошёл (неудач подряд: %u), держим прошлое значение",
                                 ch + 1, (unsigned)s_fail_run[ch]);
                    }
                }
                raw[ch] = s_rt[ch].raw_mv;
                continue;
            }

            if (s_fail_run[ch] > 0) {
                ESP_LOGI(TAG, "AI%d: чтение восстановлено после %u неудач подряд",
                         ch + 1, (unsigned)s_fail_run[ch]);
                s_fail_run[ch] = 0;
            }
            raw[ch] = (float)mv;
        }

        // 2. Фильтрация + пересчёт (под локом)
        xSemaphoreTake(s_lock, portMAX_DELAY);
        for (int ch = 0; ch < AI_COUNT; ch++) {
            ai_rt_t *rt = &s_rt[ch];
            ai_config_t *c = &s_cfg[ch];

            if (c->mode == AI_MODE_DISABLED) {
                rt->raw_mv = 0; rt->value = 0; rt->percent = 0; rt->fault = AI_FAULT_NONE;
                rt->updated_ms = (uint32_t)now_ms;
                if (s_status) {
                    s_status->analog_inputs[ch]  = 0.0f;
                    s_status->analog_raw_mv[ch]  = 0.0f;
                    s_status->analog_percent[ch] = 0.0f;
                    s_status->analog_fault[ch]   = AI_FAULT_NONE;
                }
                continue;
            }

            // медиана окна
            rt->buf[rt->idx] = raw[ch];
            rt->idx = (uint8_t)((rt->idx + 1) % AI_MEDIAN_WINDOW);
            if (rt->filled < AI_MEDIAN_WINDOW) rt->filled++;
            float med = median5(rt->buf, rt->filled);

            // EMA поверх медианы; сброс сглаживания — только у канала,
            // чтение которого было невалидным, а не у всех сразу
            if (!rt->ema_init || !valid[ch]) {
                rt->ema = med;
                rt->ema_init = true;
            } else {
                rt->ema += AI_EMA_ALPHA * (med - rt->ema);
            }

            rt->raw_mv  = rt->ema;
            rt->value   = raw_to_eng(c, rt->ema);
            rt->fault   = detect_fault(c, rt->ema, rt->value);
            rt->percent = (rt->fault == AI_FAULT_NONE)
                        ? eng_to_percent(c, rt->value) : 0.0f;
            rt->updated_ms = (uint32_t)now_ms;

            if (s_status) {
                s_status->analog_inputs[ch]  = rt->value;
                s_status->analog_raw_mv[ch]  = rt->raw_mv;
                s_status->analog_percent[ch] = rt->percent;
                s_status->analog_fault[ch]   = rt->fault;
            }
        }
        xSemaphoreGive(s_lock);

        // Периодическая диагностика: раз в 5 с (25 циклов по 200 мс)
        // печатаем сырые мВ всех каналов — в мониторе сразу видно,
        // что АЦП читается и каналы не перепутаны.
        s_cycle++;
        if ((s_cycle % 25) == 0) {
            ESP_LOGI(TAG, "AI raw: AIN1=%.0f мВ | AIN2=%.0f мВ | AIN3=%.0f мВ | AIN4=%.0f мВ",
                     (double)raw[0], (double)raw[1], (double)raw[2], (double)raw[3]);
        }

        // 3. Привязка входа к каналу диммера (вне лока — I2C внутри)
        for (int ch = 0; ch < AI_COUNT; ch++) {
            ai_rt_t *rt = &s_rt[ch];
            ai_config_t *c = &s_cfg[ch];
            if (!c->map_enabled) continue;

            if (rt->fault != AI_FAULT_NONE) {
                // авария петли: один раз глушим ведомый канал
                if (!rt->map_sent_zero) {
                    channel_set_level(c->map_channel, 0.0f, CH_SRC_ANALOG);
                    rt->map_sent_zero = true;
                    rt->last_map_pct = 0.0f;
                    ESP_LOGW(TAG, "AI%d fault=%s -> CH%d off",
                             ch + 1, analog_input_fault_to_name(rt->fault), c->map_channel + 1);
                }
                continue;
            }

            rt->map_sent_zero = false;
            if (fabsf(rt->percent - rt->last_map_pct) >= AI_MAP_DEADBAND) {
                channel_set_level(c->map_channel, rt->percent, CH_SRC_ANALOG);
                rt->last_map_pct = rt->percent;
            }
        }
    }
}

// ============================================
// Публичный API
// ============================================
esp_err_t analog_input_init(dm4_status_t *status)
{
    s_status = status;
    if (s_lock == NULL) s_lock = xSemaphoreCreateMutex();

    for (int ch = 0; ch < AI_COUNT; ch++) {
        config_defaults_ch(ch);
        memset(&s_rt[ch], 0, sizeof(s_rt[ch]));
    }
    load_cfg_nvs();

    if (xTaskCreate(analog_task, "analog_in", 3584, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create analog task");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Analog input manager started: poll %d ms, median %d + EMA %.1f",
             AI_POLL_MS, AI_MEDIAN_WINDOW, (double)AI_EMA_ALPHA);
    return ESP_OK;
}

void analog_input_get_config(int ch, ai_config_t *out)
{
    if (ch < 0 || ch >= AI_COUNT || !out) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_cfg[ch];
    xSemaphoreGive(s_lock);
}

esp_err_t analog_input_set_config(int ch, const ai_config_t *cfg)
{
    if (ch < 0 || ch >= AI_COUNT || !cfg) return ESP_ERR_INVALID_ARG;
    if (cfg->mode > AI_MODE_RESISTANCE)            return ESP_ERR_INVALID_ARG;
    if (cfg->map_channel >= AI_COUNT)              return ESP_ERR_INVALID_ARG;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cfg[ch] = *cfg;
    // сброс фильтра, чтобы новый режим не ждал старого окна выборок
    memset(&s_rt[ch], 0, sizeof(s_rt[ch]));
    xSemaphoreGive(s_lock);

    save_cfg_nvs(ch);
    ESP_LOGI(TAG, "AI%d config saved: mode=%s map=%s ch=%d%s",
             ch + 1, analog_input_mode_to_name(cfg->mode),
             cfg->map_enabled ? "on" : "off", cfg->map_channel + 1,
             cfg->map_invert ? " inv" : "");
    return ESP_OK;
}

esp_err_t analog_input_reset_channel(int ch)
{
    int from = (ch < 0) ? 0 : ch;
    int to   = (ch < 0) ? AI_COUNT - 1 : ch;
    for (int i = from; i <= to; i++) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        config_defaults_ch(i);
        memset(&s_rt[i], 0, sizeof(s_rt[i]));
        xSemaphoreGive(s_lock);
        save_cfg_nvs(i);
    }
    ESP_LOGI(TAG, "Analog config reset: %s", ch < 0 ? "all channels" : "channel");
    return ESP_OK;
}

// Fix10: записать конфигурации/калибровки всех входов в NVS
// (кнопка «Сохранить всё» в веб-интерфейсе, POST /api/save_all)
void analog_input_save_all(void)
{
    for (int i = 0; i < AI_COUNT; i++) {
        save_cfg_nvs(i);
    }
    ESP_LOGI(TAG, "Analog config: all %d channels saved to NVS", AI_COUNT);
}

bool analog_input_get_runtime(int ch, ai_runtime_t *out)
{
    if (ch < 0 || ch >= AI_COUNT || !out) return false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    out->raw_mv     = s_rt[ch].raw_mv;
    out->value      = s_rt[ch].value;
    out->percent    = s_rt[ch].percent;
    out->fault      = s_rt[ch].fault;
    out->updated_ms = s_rt[ch].updated_ms;
    xSemaphoreGive(s_lock);
    return true;
}

esp_err_t analog_input_capture_point(int ch, bool high_point, float eng_value)
{
    if (ch < 0 || ch >= AI_COUNT) return ESP_ERR_INVALID_ARG;

    // Текущее отфильтрованное raw берём прямо из состояния (под локом)
    float raw_now;
    uint32_t upd;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    raw_now = s_rt[ch].raw_mv;
    upd     = s_rt[ch].updated_ms;
    if (upd == 0) {
        xSemaphoreGive(s_lock);
        ESP_LOGW(TAG, "AI%d: no fresh reading yet", ch + 1);
        return ESP_ERR_INVALID_STATE;
    }

    float eng_saved;
    ai_config_t *c = &s_cfg[ch];
    if (high_point) {
        c->raw_high = raw_now;
        if (!isnan(eng_value)) c->eng_high = eng_value;
        eng_saved = c->eng_high;
    } else {
        c->raw_low = raw_now;
        if (!isnan(eng_value)) c->eng_low = eng_value;
        eng_saved = c->eng_low;
    }
    xSemaphoreGive(s_lock);

    save_cfg_nvs(ch);
    ESP_LOGI(TAG, "AI%d cal point %s captured: raw=%.0f mV, eng=%.3f",
             ch + 1, high_point ? "high" : "low", (double)raw_now,
             (double)eng_saved);
    return ESP_OK;
}

const char *analog_input_mode_to_name(uint8_t mode)
{
    switch (mode) {
        case AI_MODE_VOLTAGE:    return "voltage";
        case AI_MODE_CURRENT:    return "current";
        case AI_MODE_RESISTANCE: return "resistance";
        default:                 return "disabled";
    }
}

int analog_input_mode_from_name(const char *name)
{
    if (!name) return AI_MODE_DISABLED;
    if (strcmp(name, "voltage")    == 0) return AI_MODE_VOLTAGE;
    if (strcmp(name, "current")    == 0) return AI_MODE_CURRENT;
    if (strcmp(name, "resistance") == 0) return AI_MODE_RESISTANCE;
    if (strcmp(name, "disabled")   == 0) return AI_MODE_DISABLED;
    return AI_MODE_DISABLED;
}

const char *analog_input_unit(uint8_t mode)
{
    switch (mode) {
        case AI_MODE_VOLTAGE:    return "V";
        case AI_MODE_CURRENT:    return "mA";
        case AI_MODE_RESISTANCE: return "kOhm";
        default:                 return "";
    }
}

const char *analog_input_fault_to_name(uint8_t fault)
{
    switch (fault) {
        case AI_FAULT_LOOP_BREAK: return "loop_break";
        case AI_FAULT_OVER_RANGE: return "over_range";
        default:                  return "none";
    }
}

// ============================================
// Fix42: единицы отображения (инженерные / проценты)
// ============================================
const char *analog_input_units_to_name(uint8_t units)
{
    return (units == 1) ? "pct" : "eng";
}

int analog_input_units_from_name(const char *name)
{
    if (!name) return -1;
    if (strcmp(name, "pct") == 0 || strcmp(name, "%") == 0) return 1;
    if (strcmp(name, "eng") == 0) return 0;
    return -1;
}

// Подпись единиц ДЛЯ ОТОБРАЖЕНИЯ: при единицах «проценты» — "%",
// иначе — инженерные единицы режима (V / mA / kOhm)
const char *analog_input_display_unit(int ch)
{
    ai_config_t cfg;
    if (ch < 0 || ch >= AI_COUNT) return "";
    analog_input_get_config(ch, &cfg);
    if (cfg.units == 1) return "%";
    return analog_input_unit(cfg.mode);
}

// Значение в единицах отображения (для автоматизации): при единицах
// «проценты» — нормировка 0..100% по шкале map_min..map_max (с учётом
// инверсии), иначе значение проходит без изменений
float analog_input_eng_to_display(int ch, float eng)
{
    ai_config_t cfg;
    if (ch < 0 || ch >= AI_COUNT) return eng;
    analog_input_get_config(ch, &cfg);
    if (cfg.units != 1) return eng;
    return eng_to_percent(&cfg, eng);
}
