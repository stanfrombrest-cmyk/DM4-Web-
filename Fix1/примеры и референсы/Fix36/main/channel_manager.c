// ============================================
// channel_manager.c — единый менеджер выходных каналов DM4 (этап 2)
//
// Единственная точка записи яркости: кнопки, MQTT, web и автоматизация
// вызывают channel_set_level()/channel_dim_*() вместо того, чтобы каждый
// писать в MCP4728 напрямую. Это убирает гонки «кто последний записал»
// и рассинхронизацию g_dm4_status.brightness.
//
// Возможности:
//  - плавный фейд к целевому уровню (отдельная задача, тик 20 мс);
//  - удержание-диммирование с разворотом у краёв шкалы;
//  - запись в ЦАП только при изменении 12-битного кода (без лишнего I2C);
//  - Fix17: публикация состояния в MQTT ТОЛЬКО по цели движения
//    (state + brightness) — немедленно при задании уровня и по завершении;
//    промежуточных значений нет — тумблер и ползунок в HA без «отскоков»;
//  - синхронизация dm4_status.brightness для /api/status и периодического
//    mqtt_manager_publish_status();
//  - «экран яркости» на OLED: 3 с после последнего изменения уровень
//    отображается вместо IP (с redraw не чаще 1 раза/с).
// ============================================

#include "channel_manager.h"
#include "mcp4728.h"
#include "mqtt_manager.h"
#include "oled_display.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include <string.h>
#include <math.h>

static const char *TAG = "CH_MGR";

#define CHANNEL_TICK_MS          20
#define OLED_HOLD_MS             3000   // сколько показывать экран яркости после изменения
#define OLED_MIN_INTERVAL_MS     1000   // минимальный интервал перерисовки OLED

typedef struct {
    float    level;          // текущий уровень, 0..100
    float    target;         // куда движемся
    float    last_on;        // уровень для восстановления при ON
    bool     dimming;        // идёт удержание-диммирование
    int      dim_dir;        // текущее направление диммирования: +1/-1
    int      last_dim_dir;   // последнее завершённое направление
    uint16_t last_dac_code;  // последний записанный 12-битный код
    int64_t  last_pub_ms;    // время последней публикации состояния в MQTT
    bool     pub_pending;    // форс-публикация (например, после dim_stop)
} ch_state_t;

static ch_state_t s_ch[CHANNEL_COUNT] = {0};
static SemaphoreHandle_t s_lock = NULL;
static dm4_status_t *s_status = NULL;
static float s_fade_rate = CHANNEL_FADE_RATE_DEFAULT;
static int64_t s_last_change_ms = 0;
static int64_t s_oled_shown_ms = 0;
static int    s_oled_shown_int[CHANNEL_COUNT] = {-1, -1, -1, -1};
static bool   s_oled_pending = false;

static const char *src_name(channel_src_t src)
{
    switch (src) {
        case CH_SRC_BUTTON:    return "button";
        case CH_SRC_ANALOG:    return "analog";
        case CH_SRC_MQTT:      return "mqtt";
        case CH_SRC_WEB:       return "web";
        case CH_SRC_AUTOMATION:return "automation";
        default:               return "system";
    }
}

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

static uint16_t dac_code(float level)
{
    if (level <= 0.0f) return 0;
    if (level >= 100.0f) return 4095;
    return (uint16_t)(level * 40.95f + 0.5f);
}

// Записать в ЦАП, только если 12-битный код изменился.
// Возвращает true, если была запись (или power-down) в MCP4728.
static bool dac_write_if_changed(int ch, float level, uint16_t *written_code)
{
    ch_state_t *c = &s_ch[ch];
    // Всё ниже 1% записываем как один Power Down (в драйвере 0% = PD):
    // иначе диммирование вниз трижды триггерит PD (0.9%, 0.4%, 0%) и логи
    float lvl = (level < 1.0f) ? 0.0f : level;
    uint16_t code = dac_code(lvl);

    if (code == c->last_dac_code) return false;

    esp_err_t err = mcp4728_set_voltage_percent(I2C_NUM_0, (mcp4728_channel_t)ch, lvl);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "CH%d DAC write failed: %s", ch, esp_err_to_name(err));
        return false;   // код не запоминаем — повторим на следующем тике
    }

    c->last_dac_code = code;
    if (written_code) *written_code = code;
    return true;
}

// ============================================
// Задача плавного изменения уровня
// ============================================
static void channel_task(void *pv)
{
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CHANNEL_TICK_MS));
        int64_t now = now_ms();

        bool  dac_changed[CHANNEL_COUNT] = {false};
        bool  move_finished[CHANNEL_COUNT] = {false};
        float snap[CHANNEL_COUNT] = {0};
        bool  any_dac = false;

        // 1. Двинуть уровни (под локом, быстро)
        xSemaphoreTake(s_lock, portMAX_DELAY);
        for (int i = 0; i < CHANNEL_COUNT; i++) {
            ch_state_t *c = &s_ch[i];
            float rate = c->dimming ? CHANNEL_DIM_RATE_DEFAULT : s_fade_rate;
            float step = rate * (CHANNEL_TICK_MS / 1000.0f);

            bool was_moving = (c->level != c->target);
            if (was_moving) {
                if (c->level < c->target) {
                    c->level = (c->target - c->level <= step) ? c->target : c->level + step;
                } else {
                    c->level = (c->level - c->target <= step) ? c->target : c->level - step;
                }
            }

            // Диммирование с разворотом у краёв шкалы
            if (c->dimming) {
                if (c->level >= 100.0f) { c->dim_dir = -1; c->target = 0.0f; }
                else if (c->level <= 0.0f) { c->dim_dir = +1; c->target = 100.0f; }
            }

            snap[i] = c->level;
            if (was_moving && c->level == c->target && !c->dimming) {
                move_finished[i] = true;    // доехали до цели на этом тике
            }
            if (was_moving || c->dimming) {
                s_last_change_ms = now;
            }
        }
        xSemaphoreGive(s_lock);

        // 2. Записать ЦАП при изменении кода (I2C под i2c_mutex внутри драйвера)
        for (int i = 0; i < CHANNEL_COUNT; i++) {
            dac_changed[i] = dac_write_if_changed(i, snap[i], NULL);
            if (dac_changed[i]) any_dac = true;
        }

        // 3. Синхронизировать статус, MQTT и OLED
        // Fix17: ОДИН источник правды для HA — ЦЕЛЬ движения (target).
        // Полная публикация (state + brightness ПО ЦЕЛИ) — только по
        // «авторитетному» поводу: новое задание уровня (pub_pending,
        // ставит channel_set_level/dim_stop) или конец движения.
        // Промежуточные публикации brightness во время фейда УБРАНЫ:
        // они дёргали ползунок в HA (цель -> текущий -> цель) и вместе
        // с периодическим publish_status могли «отскакивать» тумблер.
        // Сразу после задания цели HA получает мгновенный правильный
        // ON/OFF и яркость цели; финал движения подтверждает то же
        // значение — рассинхрона нет в любой момент времени.
        for (int i = 0; i < CHANNEL_COUNT; i++) {
            if (s_status) s_status->brightness[i] = snap[i];   // Fix17: статус актуален каждый тик

            bool pub_full = s_ch[i].pub_pending || move_finished[i];
            if (!pub_full) continue;

            xSemaphoreTake(s_lock, portMAX_DELAY);
            float target = s_ch[i].target;
            s_ch[i].pub_pending = false;
            s_ch[i].last_pub_ms = now;
            xSemaphoreGive(s_lock);

            mqtt_manager_publish_channel_target(i, target);
        }

        // OLED: перерисовка экрана яркости не чаще 1 раза/с и только когда
        // изменилось целочисленное значение (полный redraw ~120 мс I2C!)
        if (any_dac) {
            bool int_changed = false;
            for (int i = 0; i < CHANNEL_COUNT; i++) {
                int cur = (int)(snap[i] + 0.5f);
                if (cur != s_oled_shown_int[i]) {
                    s_oled_shown_int[i] = cur;
                    int_changed = true;
                }
            }
            if (int_changed) s_oled_pending = true;
        }
        if (s_oled_pending && (now - s_oled_shown_ms) >= OLED_MIN_INTERVAL_MS) {
            oled_show_brightness(s_oled_shown_int[0], s_oled_shown_int[1],
                                 s_oled_shown_int[2], s_oled_shown_int[3]);
            s_oled_shown_ms = now;
            s_oled_pending = false;
        }
    }
}

// ============================================
// Публичный API
// ============================================
void channel_manager_set_status_ptr(dm4_status_t *status)
{
    s_status = status;
}

void channel_manager_init(void)
{
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
    }

    for (int i = 0; i < CHANNEL_COUNT; i++) {
        s_ch[i].level         = 0.0f;
        s_ch[i].target        = 0.0f;
        s_ch[i].last_on       = 100.0f;
        s_ch[i].dimming       = false;
        s_ch[i].dim_dir       = +1;
        s_ch[i].last_dim_dir  = +1;
        s_ch[i].last_dac_code = 0xFFFF;   // форсируем первую запись в ЦАП
        s_ch[i].last_pub_ms   = 0;
        s_ch[i].pub_pending   = false;
    }
    s_last_change_ms = now_ms();

    if (s_status) {
        for (int i = 0; i < CHANNEL_COUNT; i++) s_status->brightness[i] = 0.0f;
    }

    if (xTaskCreate(channel_task, "channel_mgr", 3072, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create channel task!");
        return;
    }
    ESP_LOGI(TAG, "Channel manager started (fade %.0f %%/s, dim %.0f %%/s)",
             s_fade_rate, (double)CHANNEL_DIM_RATE_DEFAULT);
}

esp_err_t channel_set_level(int ch, float level, channel_src_t src)
{
    if (ch < 0 || ch >= CHANNEL_COUNT || s_lock == NULL) return ESP_ERR_INVALID_ARG;
    if (level < 0.0f)   level = 0.0f;
    if (level > 100.0f) level = 100.0f;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    ch_state_t *c = &s_ch[ch];
    if (level > 0.5f) c->last_on = level;
    c->dimming = false;
    c->dim_dir = (level >= c->level) ? +1 : -1;
    c->last_dim_dir = c->dim_dir;
    c->target = level;
    /* Fix16: любое новое задание уровня -> немедленная публикация
       «авторитетного» состояния (state по цели) на следующем тике задачи.
       HA получает правильный ON/OFF сразу, а не после фейда. */
    c->pub_pending = true;
    xSemaphoreGive(s_lock);

    s_last_change_ms = now_ms();
    ESP_LOGD(TAG, "CH%d -> %.1f%% (src=%s)", ch, level, src_name(src));
    return ESP_OK;
}

float channel_get_level(int ch)
{
    if (ch < 0 || ch >= CHANNEL_COUNT) return 0.0f;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    float lvl = s_ch[ch].level;
    xSemaphoreGive(s_lock);
    return lvl;
}

bool channel_is_moving(int ch)
{
    if (ch < 0 || ch >= CHANNEL_COUNT || s_lock == NULL) return false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool moving = s_ch[ch].dimming || (s_ch[ch].level != s_ch[ch].target);
    xSemaphoreGive(s_lock);
    return moving;
}

// Fix17: целевой уровень канала (куда движемся / где стоим).
// Используется mqtt_manager (publish_status и немедленный отклик HA)
// вместо кэша status->brightness, который обновлялся только при публикациях.
float channel_target_get(int ch)
{
    if (ch < 0 || ch >= CHANNEL_COUNT || s_lock == NULL) return 0.0f;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    float target = s_ch[ch].target;
    xSemaphoreGive(s_lock);
    return target;
}

esp_err_t channel_on(int ch, channel_src_t src)
{
    if (ch < 0 || ch >= CHANNEL_COUNT) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    float lvl = s_ch[ch].last_on;
    xSemaphoreGive(s_lock);
    if (lvl < 1.0f) lvl = 100.0f;
    return channel_set_level(ch, lvl, src);
}

esp_err_t channel_off(int ch, channel_src_t src)
{
    if (ch < 0 || ch >= CHANNEL_COUNT) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_ch[ch].level > 0.5f) s_ch[ch].last_on = s_ch[ch].level;
    xSemaphoreGive(s_lock);
    return channel_set_level(ch, 0.0f, src);
}

esp_err_t channel_toggle(int ch, channel_src_t src)
{
    if (ch < 0 || ch >= CHANNEL_COUNT) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool is_on = s_ch[ch].level > 0.5f;
    xSemaphoreGive(s_lock);
    return is_on ? channel_off(ch, src) : channel_on(ch, src);
}

esp_err_t channel_dim_start(int ch, dim_dir_t dir, channel_src_t src)
{
    if (ch < 0 || ch >= CHANNEL_COUNT) return ESP_ERR_INVALID_ARG;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    ch_state_t *c = &s_ch[ch];

    if (c->level <= 0.5f)        c->dim_dir = +1;                       // с пола — только вверх
    else if (c->level >= 99.5f)  c->dim_dir = -1;                       // с потолка — только вниз
    else if (dir == DIM_DIR_UP)  c->dim_dir = +1;
    else if (dir == DIM_DIR_DOWN) c->dim_dir = -1;
    else                         c->dim_dir = -c->last_dim_dir;         // TOGGLE: разворот

    int dir_now = c->dim_dir;
    c->last_dim_dir = dir_now;
    c->dimming = true;
    c->target  = (dir_now > 0) ? 100.0f : 0.0f;
    /* Fix16: удержание с пола вверх — свет реально включается: публикуем
       ON сразу. При удержании вниз state не трогаем (свет ещё горит,
       OFF придёт по завершении/на конце движения). */
    if (dir_now > 0 && c->level <= 0.5f) c->pub_pending = true;
    xSemaphoreGive(s_lock);

    s_last_change_ms = now_ms();
    ESP_LOGD(TAG, "CH%d dim start dir=%+d (src=%s)", ch, dir_now, src_name(src));
    return ESP_OK;
}

esp_err_t channel_dim_stop(int ch)
{
    if (ch < 0 || ch >= CHANNEL_COUNT) return ESP_ERR_INVALID_ARG;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    ch_state_t *c = &s_ch[ch];
    if (c->dimming) {
        c->dimming = false;
        c->target = c->level;           // остановиться на текущем уровне
        c->last_dim_dir = c->dim_dir;
        c->pub_pending = true;          // немедленно опубликовать итоговый уровень
        ESP_LOGD(TAG, "CH%d dim stop at %.1f%%", ch, c->level);
    }
    xSemaphoreGive(s_lock);

    s_last_change_ms = now_ms();
    return ESP_OK;
}

void channel_manager_set_fade_rate(float pct_per_sec)
{
    if (pct_per_sec < 1.0f) pct_per_sec = 1.0f;
    if (pct_per_sec > 500.0f) pct_per_sec = 500.0f;
    s_fade_rate = pct_per_sec;
}

float channel_manager_get_fade_rate(void)
{
    return s_fade_rate;
}

bool channel_manager_oled_busy(void)
{
    return (now_ms() - s_last_change_ms) < OLED_HOLD_MS;
}
