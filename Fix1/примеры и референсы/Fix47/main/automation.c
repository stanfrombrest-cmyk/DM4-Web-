// ============================================
// automation.c — движок автоматизаций DM4
//
// Fix13 (переработка):
//  - правило = набор пар «ЕСЛИ (условие) → ТО (действие)» (до 4 веток);
//    каждая ветка отслеживается и срабатывает независимо;
//  - УБРАНА скрытая семантика «при снятии условия всегда выключать выход»:
//    поведение при снятии условия задаётся явно (branch.off_behavior):
//      0 — выключить выход ветки (как раньше, для совместимости),
//      1 — ничего не делать (для взаимных правил: включение и выключение
//          выполняют РАЗНЫЕ правила — раньше они конфликтовали и свет
//          включался «сам», результат зависел от порядка правил);
//  - таймеры on_delay/off_delay и гистерезис — на каждую ветку;
//  - MQTT-команды выходов и slave-регистры — через channel_manager
//    (см. mqtt_manager.c/rs485_manager.c), здесь без изменений.
//
// Изменения этапа 2 (история): set_output() через единый channel_manager
// (фейд, синхронизация статуса, MQTT-публикация и Power Down при 0%).
// ============================================

#include "automation.h"
#include "autoblock.h"        // Fix22: функциональные блоки (источник правил)
#include "time_manager.h"     // Fix24: триггер «Время» (минуты от 00:00)
#include "mqtt_manager.h"
#include "channel_manager.h"   // выходы через менеджер каналов
#include "gpio_outputs.h"     // Fix27: GPIO-реле 13/14/21 как цель «ТО»
#include "modules.h"          // GPIO_OUT_COUNT
#include "rs485_manager.h"     // Fix9: значения Modbus-объектов для правил
#include "net_sync.h"          // Fix11: сетевые объекты (mDNS); Fix27: команды ТО по сети
#include "analog_input.h"      // Fix42: единицы отображения аналоговых входов
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "cJSON.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

static const char *TAG = "AUTOMATION";

static automation_rule_t s_rules[MAX_AUTOMATION_RULES];
static automation_state_t s_states[MAX_AUTOMATION_RULES];
static uint8_t s_rule_count = 0;
static uint8_t s_next_rule_id = 0;
static dm4_status_t *s_dm4_status = NULL;

/* Fix38: предупреждение «время не установлено» — один раз за загрузку */
static bool s_time_missing_logged = false;

static const char *nvs_automation_namespace = "automation";

// ==============================
// Вспомогательные
// ==============================
static void set_output(uint8_t ch, float pct) {
    channel_set_level(ch, pct, CH_SRC_AUTOMATION);
}

// ==============================
// Fix27: применить действие к цели ветки «ТО».
//   target 0 — канал CH1..4 (0-10В) как раньше;
//   target 1 — сетевой объект: команда уходит в очередь net_sync
//              (у себя или по сети у владельца — не блокирует тик);
//   target 2 — GPIO-реле 13/14/21 (0 = выключить, >0 = вкл с яркостью ШИМ).
// ==============================
static void target_apply(const automation_branch_t *br, float pct)
{
    if (br->target_kind == TARGET_NET) {
        if (br->out_id[0]) net_sync_send_command(br->out_id, pct);
        return;
    }
    if (br->target_kind == TARGET_LOCAL_GPIO) {
        if (br->output_channel >= GPIO_OUT_COUNT) return;
        if (pct <= 0.0f) gpio_outputs_set(br->output_channel, false);
        else gpio_outputs_set_duty(br->output_channel, (int)(pct + 0.5f));
        return;
    }
    set_output(br->output_channel, pct);
}

// Fix27: действие «Переключить» для цели ветки
static void target_toggle(const automation_branch_t *br)
{
    if (br->target_kind == TARGET_NET) {
        if (br->out_id[0]) net_sync_send_command(br->out_id, -1.0f);   // -1 = toggle
        return;
    }
    if (br->target_kind == TARGET_LOCAL_GPIO) {
        if (br->output_channel < GPIO_OUT_COUNT) gpio_outputs_toggle(br->output_channel);
        return;
    }
    channel_toggle(br->output_channel, CH_SRC_AUTOMATION);
}

static uint8_t rule_branches(const automation_rule_t *rule)
{
    uint8_t n = rule->branch_count;
    if (n < 1) n = 1;
    if (n > MAX_RULE_BRANCHES) n = MAX_RULE_BRANCHES;
    return n;
}

// ==============================
// Fix15: действие «Импульс» — выход включается на pulse_ms миллисекунд
// (по умолчанию 10 мс), затем автоматически выключается.
// automation_process тикает раз в 500 мс — для коротких импульсов
// используется одноразовый esp_timer на каждую ветку каждого правила.
// ==============================
typedef struct { uint8_t rule; uint8_t branch; } pulse_ctx_t;
static esp_timer_handle_t s_pulse_timers[MAX_AUTOMATION_RULES][MAX_RULE_BRANCHES];
static pulse_ctx_t s_pulse_ctx[MAX_AUTOMATION_RULES][MAX_RULE_BRANCHES];

static void recalc_aggregates(automation_state_t *state);   // forward (ниже по файлу)

static void pulse_timer_cb(void *arg)
{
    pulse_ctx_t *ctx = (pulse_ctx_t *)arg;
    if (ctx->rule >= s_rule_count) return;
    const automation_rule_t *rule = &s_rules[ctx->rule];
    const automation_branch_t *br = &rule->branches[ctx->branch];
    ESP_LOGI(TAG, "Rule %u (%s) br%u: pulse end -> output OFF",
             rule->id, rule->name, ctx->branch);
    target_apply(br, 0.0f);   // Fix27: цель ветки (CH / GPIO / сеть)
    s_states[ctx->rule].branch_active[ctx->branch] = false;
    recalc_aggregates(&s_states[ctx->rule]);
}

/* Запуск импульса: включить выход на 100% и поставить таймер выключения.
   Повторный срабатывание до истечения таймера перезапускает его. */
static void pulse_start(uint8_t rule_idx, uint8_t branch_idx, const automation_branch_t *br)
{
    uint32_t ms = br->pulse_ms ? br->pulse_ms : AUTOMATION_PULSE_DEFAULT_MS;
    ESP_LOGI(TAG, "Rule %u (%s) br%u: pulse %u ms -> output ON",
             s_rules[rule_idx].id, s_rules[rule_idx].name, branch_idx, (unsigned)ms);
    target_apply(br, 100.0f);   // Fix27: цель ветки (CH / GPIO / сеть)
    s_states[rule_idx].branch_active[branch_idx] = true;
    if (s_pulse_timers[rule_idx][branch_idx]) {
        esp_timer_stop(s_pulse_timers[rule_idx][branch_idx]);
        esp_timer_start_once(s_pulse_timers[rule_idx][branch_idx], (uint64_t)ms * 1000ULL);
    }
}

/* Остановить все таймеры импульсов (при добавлении/изменении/удалении
   правил — индексы правил сдвигаются, старые таймеры не должны сработать
   по чужой ветке). Выходы при этом не трогаем — импульс просто не завершится. */
static void pulse_timers_stop_all(void)
{
    for (int r = 0; r < MAX_AUTOMATION_RULES; r++) {
        for (int b = 0; b < MAX_RULE_BRANCHES; b++) {
            if (s_pulse_timers[r][b]) esp_timer_stop(s_pulse_timers[r][b]);
        }
    }
}

// ==============================
// NVS: сохранить все правила как JSON
// ==============================
static void save_all_to_nvs(void)
{
    nvs_handle_t handle;
    if (nvs_open(nvs_automation_namespace, NVS_READWRITE, &handle) != ESP_OK) return;

    cJSON *root = cJSON_CreateObject();
    cJSON *arr = cJSON_AddArrayToObject(root, "rules");

    for (int i = 0; i < s_rule_count; i++) {
        const automation_rule_t *rule = &s_rules[i];
        cJSON *r = cJSON_CreateObject();
        cJSON_AddNumberToObject(r, "id", rule->id);
        cJSON_AddStringToObject(r, "name", rule->name);
        cJSON_AddBoolToObject(r, "enabled", rule->enabled);
        cJSON_AddBoolToObject(r, "resume_state", rule->resume_state);
        cJSON_AddNumberToObject(r, "on_delay", rule->on_delay);
        cJSON_AddNumberToObject(r, "off_delay", rule->off_delay);
        cJSON_AddNumberToObject(r, "branch_count", rule_branches(rule));

        cJSON *brs = cJSON_AddArrayToObject(r, "branches");
        uint8_t nb = rule_branches(rule);
        for (uint8_t b = 0; b < nb; b++) {
            const automation_branch_t *br = &rule->branches[b];
            cJSON *o = cJSON_CreateObject();
            cJSON_AddNumberToObject(o, "sensor_type", br->sensor_type);
            cJSON_AddNumberToObject(o, "input_channel", br->input_channel);
            cJSON_AddStringToObject(o, "net_id", br->net_id);
            cJSON_AddNumberToObject(o, "btn_event", br->btn_event);
            cJSON_AddNumberToObject(o, "condition_type", br->condition_type);
            cJSON_AddNumberToObject(o, "min_value", br->min_value);
            cJSON_AddNumberToObject(o, "max_value", br->max_value);
            cJSON_AddNumberToObject(o, "hysteresis", br->hysteresis);
            cJSON_AddNumberToObject(o, "days_mask", br->days_mask);       // Fix27
            cJSON_AddNumberToObject(o, "date_ymd", (double)br->date_ymd); // Fix27
            cJSON_AddNumberToObject(o, "target_kind", br->target_kind);   // Fix27
            cJSON_AddStringToObject(o, "out_id", br->out_id);             // Fix27
            cJSON_AddNumberToObject(o, "output_channel", br->output_channel);
            cJSON_AddNumberToObject(o, "action", br->action);
            cJSON_AddNumberToObject(o, "brightness", br->brightness);
            cJSON_AddNumberToObject(o, "pulse_ms", br->pulse_ms);   // Fix15
            cJSON_AddNumberToObject(o, "off_behavior", br->off_behavior);
            cJSON_AddItemToArray(brs, o);
        }

        cJSON_AddItemToArray(arr, r);
    }

    char *json = cJSON_Print(root);
    cJSON_Delete(root);
    if (json) {
        nvs_set_str(handle, "rules_json", json);
        free(json);
    }
    nvs_commit(handle);
    nvs_close(handle);
}

// ==============================
// Fix10: принудительно сохранить все правила в NVS
// (кнопка «Сохранить всё» в веб-интерфейсе, POST /api/save_all)
// ==============================
void automation_save_all(void)
{
    save_all_to_nvs();
    autoblock_save_all();   // Fix22: функциональные блоки пишутся вместе с правилами
}

// ==============================
// Разобрать ветку из JSON-объекта
// ==============================
static void load_branch_json(const cJSON *item, automation_branch_t *br)
{
    memset(br, 0, sizeof(*br));
    cJSON *f;
    f = cJSON_GetObjectItem(item, "sensor_type");    if (f && cJSON_IsNumber(f)) br->sensor_type = (uint8_t)f->valueint;
    f = cJSON_GetObjectItem(item, "input_channel");  if (f && cJSON_IsNumber(f)) br->input_channel = (uint8_t)f->valueint;
    f = cJSON_GetObjectItem(item, "net_id");
    if (f && cJSON_IsString(f) && f->valuestring) {
        strncpy(br->net_id, f->valuestring, sizeof(br->net_id) - 1);
        br->net_id[sizeof(br->net_id) - 1] = '\0';
    }
    f = cJSON_GetObjectItem(item, "btn_event");      if (f && cJSON_IsNumber(f)) br->btn_event = (uint8_t)f->valueint;
    f = cJSON_GetObjectItem(item, "condition_type"); if (f && cJSON_IsNumber(f)) br->condition_type = (uint8_t)f->valueint;
    f = cJSON_GetObjectItem(item, "min_value");      if (f && cJSON_IsNumber(f)) br->min_value = (float)f->valuedouble;
    f = cJSON_GetObjectItem(item, "max_value");      if (f && cJSON_IsNumber(f)) br->max_value = (float)f->valuedouble;
    f = cJSON_GetObjectItem(item, "hysteresis");     if (f && cJSON_IsNumber(f)) br->hysteresis = (float)f->valuedouble;
    /* Fix27: дни недели, дата и цель «ТО» */
    f = cJSON_GetObjectItem(item, "days_mask");      if (f && cJSON_IsNumber(f)) br->days_mask = (uint8_t)(f->valueint & 0x7F);
    f = cJSON_GetObjectItem(item, "date_ymd");       if (f && cJSON_IsNumber(f) && f->valuedouble > 0) br->date_ymd = (uint32_t)f->valuedouble;
    f = cJSON_GetObjectItem(item, "target_kind");    if (f && cJSON_IsNumber(f)) {
        int tk = f->valueint;
        br->target_kind = (tk == TARGET_NET || tk == TARGET_LOCAL_GPIO) ? (uint8_t)tk : TARGET_LOCAL_CH;
    }
    f = cJSON_GetObjectItem(item, "out_id");
    if (f && cJSON_IsString(f) && f->valuestring) {
        strncpy(br->out_id, f->valuestring, sizeof(br->out_id) - 1);
        br->out_id[sizeof(br->out_id) - 1] = '\0';
    }
    /* Fix27: если цель сетевая, но ID не задан — откат на локальный канал */
    if (br->target_kind == TARGET_NET && br->out_id[0] == '\0') br->target_kind = TARGET_LOCAL_CH;
    f = cJSON_GetObjectItem(item, "output_channel"); if (f && cJSON_IsNumber(f)) br->output_channel = (uint8_t)f->valueint;
    f = cJSON_GetObjectItem(item, "action");         if (f && cJSON_IsNumber(f)) br->action = (uint8_t)f->valueint;
    f = cJSON_GetObjectItem(item, "brightness");     if (f && cJSON_IsNumber(f)) br->brightness = (uint8_t)f->valueint;
    f = cJSON_GetObjectItem(item, "pulse_ms");       if (f && cJSON_IsNumber(f)) br->pulse_ms = (uint16_t)f->valueint;   // Fix15
    f = cJSON_GetObjectItem(item, "off_behavior");   if (f && cJSON_IsNumber(f)) {
        br->off_behavior = (f->valueint == 1) ? RULE_OFF_NOTHING : RULE_OFF_TURN_OFF;
    } else {
        br->off_behavior = RULE_OFF_TURN_OFF;   // старые правила: как раньше
    }
}

// ==============================
// Миграция старого (до Fix13) формата правила: плоские поля -> ветка 0
// ==============================
static void migrate_legacy_rule(const cJSON *item, automation_rule_t *rule)
{
    automation_branch_t *br = &rule->branches[0];
    memset(br, 0, sizeof(*br));
    cJSON *f;
    f = cJSON_GetObjectItem(item, "sensor_type");    if (f && cJSON_IsNumber(f)) br->sensor_type = (uint8_t)f->valueint;
    f = cJSON_GetObjectItem(item, "input_channel");  if (f && cJSON_IsNumber(f)) br->input_channel = (uint8_t)f->valueint;
    f = cJSON_GetObjectItem(item, "net_id");
    if (f && cJSON_IsString(f) && f->valuestring) {
        strncpy(br->net_id, f->valuestring, sizeof(br->net_id) - 1);
        br->net_id[sizeof(br->net_id) - 1] = '\0';
    }
    f = cJSON_GetObjectItem(item, "btn_event");      if (f && cJSON_IsNumber(f)) br->btn_event = (uint8_t)f->valueint;
    f = cJSON_GetObjectItem(item, "condition_type"); if (f && cJSON_IsNumber(f)) br->condition_type = (uint8_t)f->valueint;
    f = cJSON_GetObjectItem(item, "min_value");      if (f && cJSON_IsNumber(f)) br->min_value = (float)f->valuedouble;
    f = cJSON_GetObjectItem(item, "max_value");      if (f && cJSON_IsNumber(f)) br->max_value = (float)f->valuedouble;
    f = cJSON_GetObjectItem(item, "hysteresis");     if (f && cJSON_IsNumber(f)) br->hysteresis = (float)f->valuedouble;
    f = cJSON_GetObjectItem(item, "output_channel"); if (f && cJSON_IsNumber(f)) br->output_channel = (uint8_t)f->valueint;
    f = cJSON_GetObjectItem(item, "action");         if (f && cJSON_IsNumber(f)) br->action = (uint8_t)f->valueint;
    f = cJSON_GetObjectItem(item, "brightness");     if (f && cJSON_IsNumber(f)) br->brightness = (uint8_t)f->valueint;
    br->off_behavior = RULE_OFF_TURN_OFF;            // старое поведение
    rule->branch_count = 1;
}

// ==============================
// NVS: загрузить все правила из JSON
// ==============================
static void load_all_from_nvs(void)
{
    nvs_handle_t handle;
    if (nvs_open(nvs_automation_namespace, NVS_READONLY, &handle) != ESP_OK) {
        s_rule_count = 0;
        s_next_rule_id = 0;
        return;
    }

    size_t len = 0;
    if (nvs_get_str(handle, "rules_json", NULL, &len) != ESP_OK) {
        nvs_close(handle);
        s_rule_count = 0;
        s_next_rule_id = 0;
        return;
    }

    char *json = malloc(len + 1);
    if (!json) { nvs_close(handle); s_rule_count = 0; s_next_rule_id = 0; return; }
    if (nvs_get_str(handle, "rules_json", json, &len) != ESP_OK) {
        free(json);
        nvs_close(handle);
        s_rule_count = 0;
        s_next_rule_id = 0;
        return;
    }
    nvs_close(handle);

    cJSON *root = cJSON_Parse(json);
    free(json);
    if (!root) { s_rule_count = 0; s_next_rule_id = 0; return; }

    cJSON *arr = cJSON_GetObjectItem(root, "rules");
    if (!arr || !cJSON_IsArray(arr)) {
        cJSON_Delete(root);
        s_rule_count = 0;
        s_next_rule_id = 0;
        return;
    }

    int count = cJSON_GetArraySize(arr);
    if (count > MAX_AUTOMATION_RULES) count = MAX_AUTOMATION_RULES;
    s_rule_count = count;

    for (int i = 0; i < count; i++) {
        cJSON *item = cJSON_GetArrayItem(arr, i);
        if (!item) continue;
        automation_rule_t *rule = &s_rules[i];
        memset(rule, 0, sizeof(*rule));

        cJSON *f;
        f = cJSON_GetObjectItem(item, "id");
        if (f && cJSON_IsNumber(f)) {
            rule->id = (uint8_t)f->valueint;
        } else {
            rule->id = (uint8_t)i;   // миграция для старых данных
        }
        if (rule->id >= s_next_rule_id) s_next_rule_id = (uint8_t)(rule->id + 1);

        f = cJSON_GetObjectItem(item, "name"); if (f && cJSON_IsString(f)) strncpy(rule->name, f->valuestring, sizeof(rule->name) - 1);
        f = cJSON_GetObjectItem(item, "enabled"); if (f && cJSON_IsBool(f)) rule->enabled = cJSON_IsTrue(f);
        f = cJSON_GetObjectItem(item, "resume_state"); if (f && cJSON_IsBool(f)) rule->resume_state = cJSON_IsTrue(f);
        f = cJSON_GetObjectItem(item, "off_delay"); if (f && cJSON_IsNumber(f)) rule->off_delay = (uint16_t)f->valueint;
        f = cJSON_GetObjectItem(item, "on_delay");  if (f && cJSON_IsNumber(f)) rule->on_delay = (uint16_t)f->valueint;

        cJSON *brs = cJSON_GetObjectItem(item, "branches");
        if (brs && cJSON_IsArray(brs)) {
            int nb = cJSON_GetArraySize(brs);
            if (nb > MAX_RULE_BRANCHES) nb = MAX_RULE_BRANCHES;
            if (nb < 1) nb = 1;
            rule->branch_count = (uint8_t)nb;
            for (int b = 0; b < nb; b++) {
                cJSON *bi = cJSON_GetArrayItem(brs, b);
                if (bi) load_branch_json(bi, &rule->branches[b]);
            }
        } else {
            migrate_legacy_rule(item, rule);
        }

        s_states[i] = (automation_state_t){0};
    }

    cJSON_Delete(root);
}

// ==============================
// Fix27: календарные фильтры триггера «Время».
//   - days_mask: бит 0 = Пн … бит 6 = Вс; 0 = все дни (старые правила);
//   - date_ymd:  конкретная дата YYYYMMDD — если задана, дни недели
//     игнорируются (проверяется только она).
// ==============================
static bool time_days_ok(const automation_branch_t *br)
{
    if (br->days_mask == 0) return true;   // маска пуста — каждый день
    time_t now = time(NULL);
    struct tm tmv;
    localtime_r(&now, &tmv);
    // tm_wday: 0 = Вс … 6 = Сб -> бит маски: Вс = 6, Пн = 0 …
    int bit = (tmv.tm_wday == 0) ? 6 : (tmv.tm_wday - 1);
    return (br->days_mask >> bit) & 0x01;
}

static bool time_cal_ok(const automation_branch_t *br)
{
    if (br->date_ymd != 0) {
        time_t now = time(NULL);
        struct tm tmv;
        localtime_r(&now, &tmv);
        uint32_t ymd = (uint32_t)((tmv.tm_year + 1900) * 10000
                                + (tmv.tm_mon + 1) * 100
                                + tmv.tm_mday);
        return (ymd == br->date_ymd);
    }
    return time_days_ok(br);
}

// ==============================
// Fix24: условие по времени суток.
// Значение — минуты от 00:00 (местное время, time_manager).
// Диапазон может переходить через полночь (min > max):
// «22:00..06:00» = (v >= 22:00) ИЛИ (v <= 06:00).
// Гистерезис — в минутах (плавный переход на границе диапазона).
// Fix27: «Точное время» (CONDITION_EXACT_TIME) — условие выполнено
// в течение минуты цели (min_value .. min_value+1); срабатывание
// действия происходит на фронте false -> true в момент наступления
// указанного времени. Поведение ПОСЛЕ минуты — по настройке
// «При снятии условия» ветки.
// ==============================
static bool time_between(float v, float a, float b, float h, bool cur)
{
    if (a <= b) {
        if (cur) return (v >= a - h) && (v <= b + h);
        return (v >= a) && (v <= b);
    }
    // через полночь
    if (cur) return (v >= a - h) || (v <= b + h);
    return (v >= a) || (v <= b);
}

static bool evaluate_time_condition(const automation_branch_t *br, float v, bool cur)
{
    float h = br->hysteresis;
    if (h < 0.0f) h = 0.0f;

    switch (br->condition_type) {
        case CONDITION_RANGE:
            return time_between(v, br->min_value, br->max_value, h, cur);
        case CONDITION_GREATER:               // «После»
            return cur ? (v > br->min_value - h) : (v > br->min_value);
        case CONDITION_LESS:                  // «До»
            return cur ? (v < br->min_value + h) : (v < br->min_value);
        case CONDITION_EXACT_TIME:            // Fix27: «Точное время»
            return (v >= br->min_value) && (v < br->min_value + 1.0f);
        default:                              // РАВНО/ВНЕ/ДЕЛЬТА для времени не даёт UI
            return false;
    }
}

// ==============================
// Проверка условия ветки с гистерезисом
// ==============================
static bool evaluate_condition(const automation_branch_t *br, float value, bool current_condition) {
    float min = br->min_value;
    float max = br->max_value;
    float hyst = br->hysteresis;
    if (hyst < 0.0f) hyst = 0.0f;

    switch (br->condition_type) {
        case CONDITION_RANGE:
            if (current_condition) return (value >= min - hyst) && (value <= max + hyst);
            else return (value >= min) && (value <= max);
        case CONDITION_GREATER:
            if (current_condition) return value > (min - hyst);
            else return value > min;
        case CONDITION_LESS:
            if (current_condition) return value < (min + hyst);
            else return value < min;
        case CONDITION_EQUAL:
            if (current_condition) return fabsf(value - min) <= (hyst + 0.01f);
            else return fabsf(value - min) <= hyst;
        case CONDITION_OUT_RANGE:
            if (current_condition) return (value < min + hyst) || (value > max - hyst);
            else return (value < min) || (value > max);
        default:
            return false;
    }
}

// ==============================
// Применить действие ветки (Fix15: + rule_idx/branch_idx для «Импульса»)
// ==============================
static void apply_action(uint8_t rule_idx, uint8_t branch_idx, const automation_branch_t *br) {
    switch (br->action) {
        case ACTION_TURN_ON:
            target_apply(br, 100.0f);
            break;
        case ACTION_TURN_OFF:
            target_apply(br, 0.0f);
            break;
        case ACTION_SET_BRIGHTNESS:
            target_apply(br, (float)br->brightness);
            break;
        case ACTION_TOGGLE:
            target_toggle(br);
            break;
        case ACTION_PULSE:
            pulse_start(rule_idx, branch_idx, br);
            break;
    }
}

// ==============================
// Fix13: обновление ОДНОЙ ветки правила
// (источник — аналоговый вход / Modbus-объект / сетевой объект /
//  функциональный блок)
// ==============================
static void update_branch(const automation_rule_t *rule, automation_state_t *state,
                          uint8_t bi, float value, uint8_t rule_idx) {
    const automation_branch_t *br = &rule->branches[bi];

    state->reading[bi] = value;

    // Условие «изменился на >= N» — по предыдущему показанию ветки.
    // Fix22: для функционального блока condition_type 0/1 = «Блок выполнен»/
    // «не выполнен» — блок уже учёл гистерезис и «держать N секунд».
    // Fix24: для времени суток — свой расчёт (диапазон через полночь).
    // Fix27: у «Времени» — календарный фильтр (дни недели/дата): вне
    //    выбранных дней условие считается невыполненным.
    bool new_condition;
    if (br->sensor_type == SENSOR_TYPE_BLOCK) {
        new_condition = (br->condition_type == 1) ? (value < 0.5f) : (value >= 0.5f);
    } else if (br->sensor_type == SENSOR_TYPE_TIME) {
        new_condition = time_cal_ok(br) &&
                        evaluate_time_condition(br, value, state->branch_met[bi]);
    } else if (br->condition_type == CONDITION_DELTA) {
        if (state->prev_valid[bi]) {
            float delta = fabsf(value - state->prev_reading[bi]);
            new_condition = (delta >= br->min_value);
        } else {
            new_condition = false;   // нет предыдущего показания
        }
        state->prev_reading[bi] = value;
        state->prev_valid[bi] = true;
    } else {
        new_condition = evaluate_condition(br, value, state->branch_met[bi]);
    }

    if (new_condition != state->branch_met[bi]) {
        state->branch_met[bi] = new_condition;
        ESP_LOGI(TAG, "Rule %u (%s) branch %u: condition %s",
                 rule->id, rule->name, bi, new_condition ? "TRUE" : "FALSE");

        if (new_condition) {
            if (rule->on_delay > 0) {
                // задержка включения — действие позже, по таймеру ветки
                state->on_timer_running[bi] = true;
                state->on_timer_start[bi] = esp_timer_get_time();
                state->pending_action[bi] = true;
                ESP_LOGI(TAG, "Rule %u br%u: on timer started (%u s)",
                         rule->id, bi, rule->on_delay);
            } else {
                apply_action(rule_idx, bi, br);
                state->branch_active[bi] = true;
            }
            state->off_timer_running[bi] = false;
            state->off_timer_start[bi] = 0;
        } else {
            // Fix13/15: снятие условия — поведение задаётся НАСТРОЙКОЙ ветки;
            // «Импульс» гаснет сам по своему таймеру — при снятии условия
            // выход НЕ трогаем (иначе импульс можно случайно оборвать).
            if (br->action == ACTION_PULSE) {
                ESP_LOGD(TAG, "Rule %u br%u: condition cleared, pulse keeps running",
                         rule->id, bi);
            } else if (br->off_behavior == RULE_OFF_TURN_OFF) {
                if (rule->off_delay > 0) {
                    state->off_timer_running[bi] = true;
                    state->off_timer_start[bi] = esp_timer_get_time();
                    ESP_LOGI(TAG, "Rule %u br%u: off timer started (%u s)",
                             rule->id, bi, rule->off_delay);
                } else {
                    target_apply(br, 0.0f);   // Fix27: цель ветки (CH / GPIO / сеть)
                    state->branch_active[bi] = false;
                }
            } else {
                // RULE_OFF_NOTHING: правило не трогает выход при снятии условия
                // (выключение выполняет обратное правило)
                ESP_LOGD(TAG, "Rule %u br%u: condition cleared, output kept (off_behavior=nothing)",
                         rule->id, bi);
            }
            // отменить ещё не выполненную задержку включения
            state->on_timer_running[bi] = false;
            state->pending_action[bi] = false;
        }
    }

    // таймер задержки включения ветки
    if (state->on_timer_running[bi] && state->pending_action[bi]) {
        uint32_t elapsed_ms = (uint32_t)((esp_timer_get_time() - state->on_timer_start[bi]) / 1000);
        if (elapsed_ms >= (uint32_t)rule->on_delay * 1000) {
            ESP_LOGI(TAG, "Rule %u br%u: on timer expired, applying action", rule->id, bi);
            apply_action(rule_idx, bi, br);
            state->branch_active[bi] = true;
            state->on_timer_running[bi] = false;
            state->pending_action[bi] = false;
        }
    }

    // таймер задержки выключения ветки (только для off_behavior = выключить)
    if (state->off_timer_running[bi] && !state->branch_met[bi] &&
        br->off_behavior == RULE_OFF_TURN_OFF) {
        uint32_t elapsed_ms = (uint32_t)((esp_timer_get_time() - state->off_timer_start[bi]) / 1000);
        uint32_t timeout_ms = (uint32_t)rule->off_delay * 1000;
        if (elapsed_ms >= timeout_ms) {
            ESP_LOGI(TAG, "Rule %u br%u: off timer expired, turning off", rule->id, bi);
            target_apply(br, 0.0f);   // Fix27: цель ветки
            state->branch_active[bi] = false;
            state->off_timer_running[bi] = false;
        }
    }
}

// ==============================
// Пересчитать агрегаты состояния (для HA/UI/Modbus-регистров)
// ==============================
static void recalc_aggregates(automation_state_t *state)
{
    bool met = false, active = false;
    for (int b = 0; b < MAX_RULE_BRANCHES; b++) {
        if (state->branch_met[b]) met = true;
        if (state->branch_active[b]) active = true;
    }
    state->condition_met = met;
    state->output_active = active;
}

// ==============================
// Fix7/13: триггер от кнопки (SENSOR_TYPE_BUTTON в любой ветке)
// Вызывается из button_manager при распознавании события.
// ==============================
void automation_on_button_event(uint8_t btn, uint8_t ev)
{
    bool changed_any = false;

    for (int i = 0; i < s_rule_count; i++) {
        automation_rule_t *rule = &s_rules[i];
        automation_state_t *state = &s_states[i];
        if (!rule->enabled) continue;

        uint8_t nb = rule_branches(rule);
        for (uint8_t b = 0; b < nb; b++) {
            automation_branch_t *br = &rule->branches[b];
            if (br->sensor_type != SENSOR_TYPE_BUTTON) continue;
            if (br->input_channel != btn) continue;
            if (br->btn_event != ev) continue;

            // Событие совпало — выполняем действие ветки
            ESP_LOGI(TAG, "Rule %d (%s) br%u: button BTN%d event %d -> action",
                     i, rule->name, b, btn + 1, ev);
            apply_action((uint8_t)i, b, br);
            state->branch_met[b] = true;
            state->branch_active[b] = true;
            state->reading[b] = (float)(btn + 1);
            changed_any = true;

            if (rule->off_delay > 0) {
                state->off_timer_running[b] = true;
                state->off_timer_start[b] = esp_timer_get_time();
            }
        }
        recalc_aggregates(state);
    }

    if (changed_any && mqtt_manager_is_enabled()) {
        for (int i = 0; i < s_rule_count; i++) {
            if (s_rules[i].enabled && s_rules[i].branches[0].sensor_type == SENSOR_TYPE_BUTTON) {
                mqtt_manager_publish_automation_state(&s_rules[i], &s_states[i]);
            }
        }
    }
}

// ==============================
// Инициализация
// ==============================
void automation_init(void)
{
    load_all_from_nvs();
    ESP_LOGI(TAG, "Loaded %u automation rules from NVS", s_rule_count);

    /* Fix22: функциональные блоки — собственное хранилище в том же
       namespace "automation" (ключ blocks_json). */
    autoblock_init();

    /* Fix15: таймеры «Импульс» — по одному на каждую ветку каждого правила
       (32 шт.), создаются один раз при старте. */
    for (int r = 0; r < MAX_AUTOMATION_RULES; r++) {
        for (int b = 0; b < MAX_RULE_BRANCHES; b++) {
            s_pulse_ctx[r][b].rule = (uint8_t)r;
            s_pulse_ctx[r][b].branch = (uint8_t)b;
            s_pulse_timers[r][b] = NULL;
            const esp_timer_create_args_t targs = {
                .callback = pulse_timer_cb,
                .arg = &s_pulse_ctx[r][b],
                .name = "aut_pulse"
            };
            if (esp_timer_create(&targs, &s_pulse_timers[r][b]) != ESP_OK) {
                s_pulse_timers[r][b] = NULL;
                ESP_LOGE(TAG, "pulse timer create failed (r%d b%d)", r, b);
            }
        }
    }

    // Обработка resume_state (только для ВКЛЮЧЁННЫХ правил — Fix13:
    // раньше выключенное правило тоже обнуляло свой выход при старте)
    for (int i = 0; i < s_rule_count; i++) {
        if (!s_rules[i].enabled) continue;
        if (s_rules[i].resume_state) continue;

        uint8_t nb = rule_branches(&s_rules[i]);
        for (uint8_t b = 0; b < nb; b++) {
            /* Fix27: сброс при старте — только для локальных целей;
               GPIO-реле (target 2) выключаем тоже, сетевые (target 1) — нет */
            if (s_rules[i].branches[b].target_kind == TARGET_NET) continue;
            if (s_rules[i].branches[b].target_kind == TARGET_LOCAL_GPIO) {
                if (s_rules[i].branches[b].output_channel < GPIO_OUT_COUNT) {
                    /* Fix41: канал, восстановленный при загрузке как
                       включённый («как до перезагрузки»), не гасим — раньше
                       автосброс записывал g=0 в NVS и сохранённое состояние
                       уничтожалось каждую загрузку (выход всегда стартовал
                       выключенным). Сброс остаётся для остальных каналов. */
                    if (gpio_outputs_boot_restored(s_rules[i].branches[b].output_channel)) {
                        ESP_LOGI(TAG, "Правило %u: выход GPIO сброс при старте пропущен — канал восстановлен «как до перезагрузки»",
                                 s_rules[i].id);
                        continue;
                    }
                    gpio_outputs_set(s_rules[i].branches[b].output_channel, false);
                }
                continue;
            }
            channel_set_level(s_rules[i].branches[b].output_channel, 0.0f, CH_SRC_AUTOMATION);
        }
    }

    // Если MQTT уже запущен, публикуем discovery для всех включенных правил
    if (mqtt_manager_is_enabled()) {
        for (int i = 0; i < s_rule_count; i++) {
            if (s_rules[i].enabled) {
                mqtt_manager_publish_automation(&s_rules[i], &s_states[i]);
                mqtt_manager_publish_automation_state(&s_rules[i], &s_states[i]);
            }
        }
    }
}

// ==============================
// Процесс (вызывается каждые 500 мс)
// ==============================
bool automation_process(const float *analog_values)
{
    bool anything_changed = false;

    /* Fix22: сначала вычисляем функциональные блоки — их итог читают
       ветки правил с SENSOR_TYPE_BLOCK (значение ниже в этом же тике). */
    autoblock_process(analog_values);

    for (int i = 0; i < s_rule_count; i++) {
        automation_rule_t *rule = &s_rules[i];
        automation_state_t *state = &s_states[i];
        automation_state_t old_state = *state;

        uint8_t nb = rule_branches(rule);

        for (uint8_t b = 0; b < nb; b++) {
            automation_branch_t *br = &rule->branches[b];

            // Кнопочные ветки — по событию, тут только off-таймер
            if (br->sensor_type == SENSOR_TYPE_BUTTON) {
                if (state->off_timer_running[b]) {
                    uint32_t elapsed_ms = (uint32_t)((esp_timer_get_time() - state->off_timer_start[b]) / 1000);
                    if (elapsed_ms >= (uint32_t)rule->off_delay * 1000) {
                        ESP_LOGI(TAG, "Rule %d br%u: button off timer expired, turning off", i, b);
                        if (br->off_behavior == RULE_OFF_TURN_OFF) {
                            target_apply(br, 0.0f);   // Fix27: цель ветки
                            state->branch_active[b] = false;
                        }
                        state->off_timer_running[b] = false;
                        state->branch_met[b] = false;
                        anything_changed = true;
                    }
                }
                continue;
            }

            // Источник значения ветки: аналоговый вход / Modbus-объект /
            // сетевой объект / функциональный блок (Fix22) / время суток (Fix24)
            float value;
            if (br->sensor_type == SENSOR_TYPE_BLOCK) {
                /* итог блока: 1.0 = выполнен, 0.0 = нет; гистерезис и
                   «держать N секунд» учтены внутри блока */
                value = autoblock_get_result(br->input_channel) ? 1.0f : 0.0f;
            } else if (br->sensor_type == SENSOR_TYPE_TIME) {
                /* Fix24: минуты от 00:00 (местное время). Пока время
                   не синхронизировано (нет NTP и RTC) — не дёргаем правило.
                   Fix38: причина видна в логе (один раз) — «Правило 0 не
                   сработало, потому что время устройства не установлено». */
                if (!time_manager_minutes_of_day(&value)) {
                    if (!s_time_missing_logged) {
                        s_time_missing_logged = true;
                        ESP_LOGW(TAG, "Время устройства не установлено (нет NTP/RTC): "
                                 "правило «%s» (ветка «Время») не проверяется — "
                                 "время придёт из NTP или будет установлено автоматически "
                                 "при открытии веб-интерфейса", rule->name);
                    }
                    continue;
                }
            } else if (br->sensor_type == SENSOR_TYPE_MODBUS) {
                rs485_entity_t e;
                if (!rs485_entity_get(br->input_channel, &e) || !e.used) continue;
                if (!e.ok) continue;   // Fix13: последний опрос с ошибкой — не дёргаем правило
                value = (float)e.value;   // последнее прочитанное значение
            } else if (br->sensor_type == SENSOR_TYPE_NETOBJ) {
                bool valid = false;
                if (!net_sync_value_by_id(br->net_id, &value, &valid)) continue;  // объект пропал
                if (!valid) continue;                                             // сосед недоступен
            } else {
                if (br->input_channel >= 4) continue;
                /* Fix42: пороги правила задаются в ЕДИНИЦАХ ОТОБРАЖЕНИЯ
                   входа (шестерёнка в «Аналоговых входах»: инженерные
                   В/мА/кОм или проценты 0..100%). Приводим значение к
                   выбранным единицам — правило сравнивает одинаковые
                   величины, что на экране, то и в правиле. */
                value = analog_input_eng_to_display(br->input_channel,
                                                    analog_values[br->input_channel]);
            }
            update_branch(rule, state, b, value, (uint8_t)i);
        }

        recalc_aggregates(state);

        if (old_state.condition_met != state->condition_met ||
            old_state.output_active != state->output_active ||
            memcmp(old_state.off_timer_running, state->off_timer_running,
                   sizeof(old_state.off_timer_running)) != 0)
        {
            if (mqtt_manager_is_enabled()) {
                mqtt_manager_publish_automation_state(rule, state);
            }
            anything_changed = true;
        }
    }

    return anything_changed;
}

// ==============================
// Fix11: имя сетевого объекта по ID (для списка правил в веб-интерфейсе)
// ==============================
bool automation_netobj_name(const char *id, char *out, size_t out_len)
{
    if (!out || out_len == 0) return false;
    out[0] = '\0';
    if (!id || !id[0]) return false;

    net_object_t o;
    if (net_sync_value_by_id(id, NULL, NULL)) {
        // найден — берём имя через net_sync_get (перебор; число объектов невелико)
        int total = net_sync_total();
        for (int i = 0; i < total; i++) {
            if (!net_sync_get(i, &o)) break;
            if (strcmp(o.id, id) == 0) {
                snprintf(out, out_len, "%s", o.name);
                return true;
            }
        }
    }
    return false;
}

// ==============================
// API
// ==============================
void automation_set_status_ptr(dm4_status_t *status) {
    s_dm4_status = status;
}

uint8_t automation_get_rule_count(void) {
    return s_rule_count;
}

bool automation_get_rule(uint8_t id, automation_rule_t *rule) {
    if (id >= s_rule_count) return false;
    *rule = s_rules[id];
    return true;
}

bool automation_add_rule(const automation_rule_t *rule, uint8_t *new_id) {
    if (s_rule_count >= MAX_AUTOMATION_RULES) return false;

    pulse_timers_stop_all();   // Fix15: старые таймеры не должны сработать по сдвинутым индексам

    s_rules[s_rule_count] = *rule;
    s_rules[s_rule_count].id = s_next_rule_id++;
    s_states[s_rule_count] = (automation_state_t){0};

    if (new_id) *new_id = s_rule_count;
    s_rule_count++;

    save_all_to_nvs();

    if (mqtt_manager_is_enabled()) {
        mqtt_manager_publish_automation(&s_rules[s_rule_count - 1], &s_states[s_rule_count - 1]);
        mqtt_manager_publish_automation_state(&s_rules[s_rule_count - 1], &s_states[s_rule_count - 1]);
    }

    return true;
}

bool automation_update_rule(uint8_t id, const automation_rule_t *rule) {
    if (id >= s_rule_count) return false;

    pulse_timers_stop_all();   // Fix15

    uint8_t old_id = s_rules[id].id;   // сохраняем стабильный ID
    s_rules[id] = *rule;
    s_rules[id].id = old_id;           // восстанавливаем
    s_states[id] = (automation_state_t){0};

    save_all_to_nvs();

    if (mqtt_manager_is_enabled()) {
        mqtt_manager_publish_automation(&s_rules[id], &s_states[id]);
        mqtt_manager_publish_automation_state(&s_rules[id], &s_states[id]);
    }

    return true;
}

bool automation_delete_rule(uint8_t id) {
    if (id >= s_rule_count) return false;

    // Удаляем сущность из HA
    if (mqtt_manager_is_enabled()) {
        mqtt_manager_remove_automation(&s_rules[id]);
    }

    pulse_timers_stop_all();   // Fix15: после сдвига индексов таймеры указывали бы на чужие ветки

    // Сдвигаем массив
    for (int i = id; i < s_rule_count - 1; i++) {
        s_rules[i] = s_rules[i + 1];
        s_states[i] = s_states[i + 1];
    }
    s_rule_count--;

    save_all_to_nvs();
    return true;
}

bool automation_get_state(uint8_t id, automation_state_t *state) {
    if (id >= s_rule_count) return false;
    *state = s_states[id];
    return true;
}
