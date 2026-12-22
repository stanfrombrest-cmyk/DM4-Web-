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
//  - Fix39: ПЕРЕХОДЫ на каждый канал: время полного включения (0->100 %)
//    и полного выключения (100->0 %), 0 = мгновенно. Раньше скорость
//    фейда была одной на все каналы (100 %/с = 1 с);
//  - Fix39: ПОВЕДЕНИЕ ПРИ ПЕРЕЗАГРУЗКЕ на каждый канал: «выключен»
//    (по умолчанию) или «восстановить прежний уровень» (уровень
//    сохраняется в NVS с задержкой 10 с после последнего изменения);
//  - Fix40: СОСТОЯНИЕ ПРИ ПОДАЧЕ ПИТАНИЯ хранится в EEPROM ЦАП MCP4728:
//    при подаче питания микросхема сама загружает EEPROM в выходы, поэтому
//    EEPROM синхронизируется с желаемым состоянием при включении:
//    «выключен» -> 0 + PD 1 кОм на GND (тёмный старт), «восстановить» ->
//    уровень канала (свет возвращается сразу при подаче питания, ещё до
//    загрузки прошивки). Раньше в EEPROM лежали заводские значения
//    (VDD/2 -> усилитель 0-10В давал ~100%) — лента вспыхивала на полную
//    при каждой подаче питания и «не слушалась» настройки канала;
//  - Fix39: экран яркости на OLED удалён — экран IP с индикацией ошибок
//    теперь постоянный (см. oled_display.c / main.c).
//  - Fix41: ПРИОРИТЕТ ВОССТАНОВЛЕНИЯ: в первые 10 с после загрузки команды
//    каналов от автоматизации/аналогового входа/сети/MQTT отклоняются —
//    раньше автоматизация (правила без «восстанавливать состояние») и другие
//    источники успевали погасить восстановленный уровень в первые же секунды,
//    а через 10 с автосохранение записывало 0 вместо яркости — после этого
//    «как до перезагрузки» навсегда стартовало тёмным. Веб и физические
//    кнопки работают сразу — живой человек важнее автостарта.
//  - Fix41: кнопка «Сохранить» в шестерёнке выхода фиксирует и ТЕКУЩИЕ
//    уровни каналов (раньше уровень попадал в NVS только через 10 с
//    тишины — перезагрузка сразу после настройки теряла яркость).
//  - Fix41: последний уровень «Вкл» (last_on) тоже сохраняется в NVS —
//    после перезагрузки кнопка/HA «Вкл» возвращает не 100% по умолчанию,
//    а яркость, которая была запомнена до перезагрузки.
// ============================================

#include "channel_manager.h"
#include "mcp4728.h"
#include "mqtt_manager.h"
#include "esp_log.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include <string.h>
#include <math.h>

static const char *TAG = "CH_MGR";

#define CHANNEL_TICK_MS          20

// Fix39: конфигурация каналов (переходы + поведение при перезагрузке) в NVS
#define CHCONF_NVS_NS            "chconf"
// сколько ждать после последнего изменения уровня, чтобы записать
// его в NVS (защита flash от записи при каждом движении ползунка)
#define LVL_SAVE_DELAY_MS        10000
// Fix41: окно приоритета восстановления после загрузки: команды каналов
// от автоматизации/аналога/сети/MQTT в первые 10 с отклоняются (веб и
// кнопки — нет). Иначе автосброс правил и retained-команды брокера гасили
// восстановленный уровень и через 10 с записывали 0 в NVS — «как до
// перезагрузки» переставало работать до следующей ручной установки яркости.
#define CH_BOOT_GRACE_MS         10000
// скорость «мгновенного» перехода при ton/toff = 0, %/с (один тик 20 мс)
#define FADE_RATE_INSTANT        5000.0f

// Поведение при перезагрузке
#define CH_BOOT_OFF      0       // после перезагрузки канал выключен (как раньше)
#define CH_BOOT_RESTORE  1       // восстановить уровень до перезагрузки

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
    bool     eeprom_dirty;   /* Fix40: уровень мог измениться без «движения»
                                  (dim_stop остановил удержание на текущем
                                  уровне) — EEPROM не синхронизирован */
    /* Fix39: переходы и поведение при перезагрузке (на канал) */
    float    fade_on_rate;   // скорость включения, %/с (100/ton_s)
    float    fade_off_rate;  // скорость выключения, %/с (100/toff_s)
    uint8_t  boot_mode;      // CH_BOOT_OFF / CH_BOOT_RESTORE
} ch_state_t;
static ch_state_t s_ch[CHANNEL_COUNT] = {0};
static SemaphoreHandle_t s_lock = NULL;
static dm4_status_t *s_status = NULL;
static int64_t s_last_change_ms = 0;
static bool    s_lvl_dirty = false;   // Fix39: уровень изменился — ждём тишины и пишем в NVS
static int64_t s_boot_ms = 0;          // Fix41: момент инициализации (для окна приоритета)

// Fix39: скорость фейда из времени перехода (секунды полного хода 0..100)
static float fade_rate_from_seconds(float seconds)
{
    if (seconds < 0.0f) seconds = 0.0f;
    if (seconds > 10.0f) seconds = 10.0f;
    if (seconds <= 0.05f) return FADE_RATE_INSTANT;   // 0 = мгновенно
    return 100.0f / seconds;
}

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

// ============================================
// Fix40: синхронизация EEPROM ЦАП с «состоянием при подаче питания».
// Канал с bt=RESTORE -> EEPROM = текущий целевой уровень (при подаче
// питания свет сразу на этом уровне, ещё до старта прошивки).
// Канал с bt=OFF     -> EEPROM = 0 + PD 1 кОм на GND (тёмный старт).
// Вызывается при загрузке и по завершении каждого движения канала.
// I2C под i2c_mutex внутри драйвера; задержка цикла записи EEPROM (~15 мс)
// внутри функции — вызывать ВНЕ блокировки s_lock и вне тиков фейда.
// ============================================
static uint16_t dac_code(float level);   // Fix40: fwd — определение ниже

static void ch_eeprom_sync(int i, float level)
{
    if (i < 0 || i >= CHANNEL_COUNT) return;
    bool restore = (s_ch[i].boot_mode == CH_BOOT_RESTORE);
    float lvl = restore ? level : 0.0f;              // bt=OFF: питание -> тёмный старт
    uint8_t  pd    = (lvl > 0.5f) ? MCP4728_PD_NORMAL : MCP4728_PD_1K;
    uint16_t value = (lvl > 0.5f) ? dac_code(lvl) : 0;
    esp_err_t err = mcp4728_eeprom_write_one(I2C_NUM_0, (mcp4728_channel_t)i, pd, value);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "CH%d: EEPROM «состояние при подаче питания» не записано (%s)",
                 i, esp_err_to_name(err));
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
// Fix39: NVS-конфигурация каналов («chconf»):
//   ton0..3 — переход ВКЛ, десятые доли секунды (0..100, 0 = мгновенно);
//   toff0..3 — переход ВЫКЛ, десятые доли секунды;
//   bt0..3 — поведение при перезагрузке (0 = выключен, 1 = восстановить);
//   lv0..3 — последний уровень x10 (для восстановления), пишется
//            через 10 с тишины после последнего изменения.
// ============================================
static void chconf_load_all(void)
{
    nvs_handle_t h;
    if (nvs_open(CHCONF_NVS_NS, NVS_READONLY, &h) != ESP_OK) return;

    for (int i = 0; i < CHANNEL_COUNT; i++) {
        char key[8];
        uint16_t t = 0;
        uint8_t  b = 0;

        snprintf(key, sizeof(key), "ton%d", i);
        if (nvs_get_u16(h, key, &t) == ESP_OK) {
            s_ch[i].fade_on_rate = fade_rate_from_seconds(t / 10.0f);
        }
        snprintf(key, sizeof(key), "toff%d", i);
        if (nvs_get_u16(h, key, &t) == ESP_OK) {
            s_ch[i].fade_off_rate = fade_rate_from_seconds(t / 10.0f);
        }
        snprintf(key, sizeof(key), "bt%d", i);
        if (nvs_get_u8(h, key, &b) == ESP_OK) {
            s_ch[i].boot_mode = (b == CH_BOOT_RESTORE) ? CH_BOOT_RESTORE : CH_BOOT_OFF;
        }
    }
    nvs_close(h);
}

// записать уровни всех каналов (для восстановления при перезагрузке)
static void chconf_save_levels(void)
{
    nvs_handle_t h;
    if (nvs_open(CHCONF_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;

    for (int i = 0; i < CHANNEL_COUNT; i++) {
        char key[8];
        snprintf(key, sizeof(key), "lv%d", i);
        uint16_t v = (uint16_t)(s_ch[i].target * 10.0f + 0.5f);   // % x10
        nvs_set_u16(h, key, (v > 1000) ? 1000 : v);
        /* Fix41: уровень «Вкл» (для кнопки/HA после перезагрузки) */
        snprintf(key, sizeof(key), "lo%d", i);
        uint16_t lo = (uint16_t)(s_ch[i].last_on * 10.0f + 0.5f);
        nvs_set_u16(h, key, (lo > 1000) ? 1000 : lo);
    }
    nvs_commit(h);
    nvs_close(h);
    ESP_LOGD(TAG, "chconf: уровни каналов сохранены");
}

// записать конфиг одного канала (переходы + поведение при перезагрузке)
static esp_err_t chconf_save_one(int i)
{
    if (i < 0 || i >= CHANNEL_COUNT) return ESP_ERR_INVALID_ARG;
    nvs_handle_t h;
    if (nvs_open(CHCONF_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return ESP_FAIL;

    char key[8];
    // из скорости обратно в десятые доли секунды (для интерфейса)
    uint16_t ton10  = (s_ch[i].fade_on_rate  >= FADE_RATE_INSTANT) ? 0
                      : (uint16_t)(100.0f / s_ch[i].fade_on_rate  * 10.0f + 0.5f);
    uint16_t toff10 = (s_ch[i].fade_off_rate >= FADE_RATE_INSTANT) ? 0
                      : (uint16_t)(100.0f / s_ch[i].fade_off_rate * 10.0f + 0.5f);

    snprintf(key, sizeof(key), "ton%d", i);  nvs_set_u16(h, key, ton10);
    snprintf(key, sizeof(key), "toff%d", i); nvs_set_u16(h, key, toff10);
    snprintf(key, sizeof(key), "bt%d", i);   nvs_set_u8(h, key, s_ch[i].boot_mode);
    esp_err_t err = nvs_commit(h);
    nvs_close(h);
    return err;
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

        bool  move_finished[CHANNEL_COUNT] = {false};
        bool  ee_sync[CHANNEL_COUNT] = {false};
        float snap[CHANNEL_COUNT] = {0};

        // 1. Двинуть уровни (под локом, быстро)
        xSemaphoreTake(s_lock, portMAX_DELAY);
        for (int i = 0; i < CHANNEL_COUNT; i++) {
            ch_state_t *c = &s_ch[i];
            /* Fix39: скорость фейда — НА КАЖДЫЙ канал и НАПРАВЛЕНИЕ:
               вверх — переход ВКЛ (ton), вниз — переход ВЫКЛ (toff).
               Удержание-диммирование идёт с прежней скоростью. */
            float rate = c->dimming ? CHANNEL_DIM_RATE_DEFAULT
                        : (c->target > c->level) ? c->fade_on_rate
                        : c->fade_off_rate;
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
            /* Fix40: EEPROM нужен синхронизации если движение закончилось
               или dim_stop остановил удержание без «движения» */
            if (c->eeprom_dirty) {
                ee_sync[i] = true;
                c->eeprom_dirty = false;
            }
        }
        xSemaphoreGive(s_lock);

        // 2. Записать ЦАП при изменении кода (I2C под i2c_mutex внутри драйвера)
        for (int i = 0; i < CHANNEL_COUNT; i++) {
            dac_write_if_changed(i, snap[i], NULL);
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

        // Fix39: сохранение последнего уровня в NVS (для «восстановить
        // при перезагрузке») — через 10 с тишины после последнего изменения,
        // чтобы не писать flash при каждом движении ползунка.
        if (s_lvl_dirty && (now - s_last_change_ms) >= LVL_SAVE_DELAY_MS) {
            chconf_save_levels();
            s_lvl_dirty = false;
        }

        /* Fix40: канал «доехал» до цели — синхронизировать EEPROM ЦАП с
           желаемым состоянием при подаче питания (вне локов: I2C + пауза
           цикла записи EEPROM внутри функции). */
        for (int i = 0; i < CHANNEL_COUNT; i++) {
            if (move_finished[i] || ee_sync[i]) ch_eeprom_sync(i, s_ch[i].target);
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
        /* Fix39: переходы по умолчанию — как раньше: 1 с полный ход
           (100 %/с), при перезагрузке канал выключен */
        s_ch[i].fade_on_rate  = fade_rate_from_seconds(1.0f);
        s_ch[i].fade_off_rate = fade_rate_from_seconds(1.0f);
        s_ch[i].boot_mode     = CH_BOOT_OFF;
    }

    /* Fix39: конфигурация каналов из NVS (переходы ton/toff + bt) */
    chconf_load_all();

    s_last_change_ms = now_ms();
    s_boot_ms = now_ms();             /* Fix41: старт окна приоритета восстановления */

    /* Fix39: восстановление уровней при перезагрузке (bt=1): канал
       включается СРАЗУ на сохранённый уровень (без фейда — свет должен
       просто продолжить гореть, как до перезагрузки). Уровень (lv) был
       сохранён через 10 с тишины после последнего изменения. */
    {
        nvs_handle_t h;
        if (nvs_open(CHCONF_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
            for (int i = 0; i < CHANNEL_COUNT; i++) {
                if (s_ch[i].boot_mode != CH_BOOT_RESTORE) continue;
                char key[8];
                uint16_t v = 0;
                snprintf(key, sizeof(key), "lv%d", i);
                if (nvs_get_u16(h, key, &v) == ESP_OK && v > 0) {
                    float lvl = (v > 1000) ? 100.0f : (v / 10.0f);
                    s_ch[i].level  = lvl;
                    s_ch[i].target = lvl;
                    if (lvl > 0.5f) s_ch[i].last_on = lvl;
                    ESP_LOGI(TAG, "CH%d: восстановлен уровень %.0f%% после перезагрузки", i, (double)lvl);
                }
            }
            /* Fix41: уровень «Вкл» из NVS — для ВСЕХ каналов: кнопка/HA
               «Вкл» после перезагрузки вернёт запомненную яркость, а не
               100% по умолчанию (в т. ч. если до перезагрузки канал был
               выключен — вернётся яркость, которая была до выключения). */
            for (int i = 0; i < CHANNEL_COUNT; i++) {
                char key[8];
                uint16_t v = 0;
                snprintf(key, sizeof(key), "lo%d", i);
                if (nvs_get_u16(h, key, &v) == ESP_OK && v > 0) {
                    float lo = (v > 1000) ? 100.0f : (v / 10.0f);
                    if (lo > 0.5f) s_ch[i].last_on = lo;
                }
            }
            nvs_close(h);
        }
    }

    /* Fix39/Fix40: понятный лог решения по каждому каналу + EEPROM ЦАП
       синхронизируется с желаемым СОСТОЯНИЕМ ПРИ ПОДАЧЕ ПИТАНИЯ:
       bt=«восстановить» -> уровень канала (свет возвращается сразу при
       подаче питания), bt=«выключен» -> 0 + PD (тёмный старт). */
    for (int i = 0; i < CHANNEL_COUNT; i++) {
        if (s_ch[i].boot_mode == CH_BOOT_RESTORE) {
            ESP_LOGI(TAG, "CH%d: при перезагрузке — «восстановить» (уровень %.0f%%)",
                     i, (double)s_ch[i].target);
        } else {
            ESP_LOGI(TAG, "CH%d: при перезагрузке — «выключен» (тёмный старт)", i);
        }
        ch_eeprom_sync(i, s_ch[i].target);
    }

    if (s_status) {
        for (int i = 0; i < CHANNEL_COUNT; i++) s_status->brightness[i] = s_ch[i].target;
    }

    if (xTaskCreate(channel_task, "channel_mgr", 3072, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create channel task!");
        return;
    }
    ESP_LOGI(TAG, "Channel manager started (Fix39: переходы и восстановление на канал, dim %.0f %%/s)",
             (double)CHANNEL_DIM_RATE_DEFAULT);
}

esp_err_t channel_set_level(int ch, float level, channel_src_t src)
{
    if (ch < 0 || ch >= CHANNEL_COUNT || s_lock == NULL) return ESP_ERR_INVALID_ARG;
    if (level < 0.0f)   level = 0.0f;
    if (level > 100.0f) level = 100.0f;

    /* Fix41: приоритет восстановления после загрузки. В первые 10 с после
       старта команды автоматизации/аналогового входа/сети/MQTT отклоняются:
       автосброс правил (без «восстанавливать состояние»), retained-команды
       брокера и команды соседа успевали погасить восстановленный уровень в
       первые же секунды, а через 10 с автосохранение записывало 0 вместо
       яркости — после этого «как до перезагрузки» стартовало тёмным всегда.
       Веб и физические кнопки не ограничиваются: живой человек важнее. */
    if (src != CH_SRC_WEB && src != CH_SRC_BUTTON &&
        (now_ms() - s_boot_ms) < CH_BOOT_GRACE_MS) {
        ESP_LOGI(TAG, "CH%d: «%.0f%%» от %s в первые 10 с после загрузки отклонено (приоритет восстановления)",
                 ch, (double)level, src_name(src));
        return ESP_OK;
    }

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
    s_lvl_dirty = true;                 /* Fix39: уровень уйдет в NVS после 10 с тишины */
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
        c->eeprom_dirty = true;         /* Fix40: движения не будет — EEPROM
                                           синхронизируем по флагу */
        ESP_LOGD(TAG, "CH%d dim stop at %.1f%%", ch, c->level);
    }
    xSemaphoreGive(s_lock);

    s_last_change_ms = now_ms();
    s_lvl_dirty = true;                 /* Fix39: итоговый уровень удержания уйдет в NVS */
    return ESP_OK;
}

// ============================================
// Fix39: переходы и поведение при перезагрузке — по каналам.
// ton_s / toff_s — время ПОЛНОГО хода 0->100 / 100->0, секунды (0..10,
// 0 = мгновенно); boot_mode: 0 = после перезагрузки выключен,
// 1 = восстановить уровень до перезагрузки.
// ============================================
esp_err_t channel_conf_set(int ch, float ton_s, float toff_s, int boot_mode)
{
    if (ch < 0 || ch >= CHANNEL_COUNT || s_lock == NULL) return ESP_ERR_INVALID_ARG;
    if (ton_s  < 0.0f || ton_s  > 10.0f) return ESP_ERR_INVALID_ARG;
    if (toff_s < 0.0f || toff_s > 10.0f) return ESP_ERR_INVALID_ARG;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_ch[ch].fade_on_rate  = fade_rate_from_seconds(ton_s);
    s_ch[ch].fade_off_rate = fade_rate_from_seconds(toff_s);
    s_ch[ch].boot_mode     = (boot_mode == 1) ? CH_BOOT_RESTORE : CH_BOOT_OFF;
    xSemaphoreGive(s_lock);

    esp_err_t err = chconf_save_one(ch);
    /* Fix41: «Сохранить» фиксирует и ТЕКУЩИЕ уровни всех каналов — яркость,
       установленная к моменту сохранения настроек, гарантированно станет
       уровнем восстановления (раньше она попадала в NVS только через 10 с
       тишины, и перезагрузка сразу после настройки теряла её). */
    chconf_save_levels();
    /* Fix40: режим «при перезагрузке» изменился — сразу пересинхронизировать
       EEPROM ЦАП (состояние при подаче питания): «выключен» -> тёмный старт,
       «восстановить» -> текущий уровень канала. */
    ch_eeprom_sync(ch, s_ch[ch].target);
    ESP_LOGI(TAG, "CH%d конфиг: переход ВКЛ %.1f с, ВЫКЛ %.1f с, при перезагрузке %s (%s)",
             ch, (double)ton_s, (double)toff_s,
             (boot_mode == 1) ? "восстановить" : "выключен",
             (err == ESP_OK) ? "сохранено" : "ошибка NVS");
    return err;
}

void channel_conf_get(int ch, float *ton_s, float *toff_s, int *boot_mode)
{
    if (ch < 0 || ch >= CHANNEL_COUNT) return;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    if (ton_s) {
        float r = s_ch[ch].fade_on_rate;
        *ton_s = (r >= FADE_RATE_INSTANT) ? 0.0f : 100.0f / r;
    }
    if (toff_s) {
        float r = s_ch[ch].fade_off_rate;
        *toff_s = (r >= FADE_RATE_INSTANT) ? 0.0f : 100.0f / r;
    }
    if (boot_mode) *boot_mode = (s_ch[ch].boot_mode == CH_BOOT_RESTORE) ? 1 : 0;
    if (s_lock) xSemaphoreGive(s_lock);
}
