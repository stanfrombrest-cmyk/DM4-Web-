// ============================================
// automation.c — автоматизация по аналоговым входам (этап 2)
//
// Изменения этапа 2:
//  - set_output() и выключение по !resume_state идут через ЕДИНЫЙ
//    channel_manager (фейд, синхронизация статуса, MQTT-публикация
//    и Power Down при 0% — всё внутри менеджера каналов);
//  - добавлен <stdlib.h>: malloc/free использовались без включения.
//  Остальная логика (правила, гистерезис, off_delay) не менялась.
// ============================================

#include "automation.h"
#include "mqtt_manager.h"
#include "channel_manager.h"   // <-- ЭТАП 2: выходы через менеджер каналов
#include "rs485_manager.h"     // <-- Fix9: значения Modbus-объектов для правил
#include "net_sync.h"          // <-- Fix11: сетевые объекты (mDNS)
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
static uint8_t s_next_rule_id = 0;          // <-- НОВОЕ
static dm4_status_t *s_dm4_status = NULL;

static const char *nvs_automation_namespace = "automation";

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
        cJSON *r = cJSON_CreateObject();
        cJSON_AddNumberToObject(r, "id", s_rules[i].id);   // <-- НОВОЕ
        cJSON_AddStringToObject(r, "name", s_rules[i].name);
        cJSON_AddBoolToObject(r, "enabled", s_rules[i].enabled);
        cJSON_AddBoolToObject(r, "resume_state", s_rules[i].resume_state);
        cJSON_AddNumberToObject(r, "sensor_type", s_rules[i].sensor_type);
        cJSON_AddNumberToObject(r, "input_channel", s_rules[i].input_channel);
        cJSON_AddNumberToObject(r, "condition_type", s_rules[i].condition_type);
        cJSON_AddNumberToObject(r, "min_value", s_rules[i].min_value);
        cJSON_AddNumberToObject(r, "max_value", s_rules[i].max_value);
        cJSON_AddNumberToObject(r, "hysteresis", s_rules[i].hysteresis);
        cJSON_AddNumberToObject(r, "output_channel", s_rules[i].output_channel);
        cJSON_AddNumberToObject(r, "action", s_rules[i].action);
        cJSON_AddNumberToObject(r, "brightness", s_rules[i].brightness);
        cJSON_AddNumberToObject(r, "off_delay", s_rules[i].off_delay);
        cJSON_AddNumberToObject(r, "on_delay", s_rules[i].on_delay);
        cJSON_AddNumberToObject(r, "btn_event", s_rules[i].btn_event);
        cJSON_AddStringToObject(r, "net_id", s_rules[i].net_id);   // Fix11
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
}

// ==============================
// NVS: загрузить все правила из JSON
// ==============================
static void load_all_from_nvs(void)
{
    nvs_handle_t handle;
    if (nvs_open(nvs_automation_namespace, NVS_READONLY, &handle) != ESP_OK) {
        s_rule_count = 0;
        s_next_rule_id = 0;              // <-- НОВОЕ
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

        cJSON *f;
        f = cJSON_GetObjectItem(item, "id");
        if (f && cJSON_IsNumber(f)) {
            rule->id = f->valueint;
            if (rule->id >= s_next_rule_id) s_next_rule_id = rule->id + 1;
        } else {
            rule->id = i;   // миграция для старых данных
            if (rule->id >= s_next_rule_id) s_next_rule_id = rule->id + 1;
        }

        f = cJSON_GetObjectItem(item, "name"); if (f && cJSON_IsString(f)) strncpy(rule->name, f->valuestring, sizeof(rule->name) - 1);
        f = cJSON_GetObjectItem(item, "enabled"); if (f && cJSON_IsBool(f)) rule->enabled = cJSON_IsTrue(f);
        f = cJSON_GetObjectItem(item, "resume_state"); if (f && cJSON_IsBool(f)) rule->resume_state = cJSON_IsTrue(f);
        f = cJSON_GetObjectItem(item, "sensor_type"); if (f && cJSON_IsNumber(f)) rule->sensor_type = f->valueint;
        f = cJSON_GetObjectItem(item, "input_channel"); if (f && cJSON_IsNumber(f)) rule->input_channel = f->valueint;
        f = cJSON_GetObjectItem(item, "condition_type"); if (f && cJSON_IsNumber(f)) rule->condition_type = f->valueint;
        f = cJSON_GetObjectItem(item, "min_value"); if (f && cJSON_IsNumber(f)) rule->min_value = f->valuedouble;
        f = cJSON_GetObjectItem(item, "max_value"); if (f && cJSON_IsNumber(f)) rule->max_value = f->valuedouble;
        f = cJSON_GetObjectItem(item, "hysteresis"); if (f && cJSON_IsNumber(f)) rule->hysteresis = f->valuedouble;
        f = cJSON_GetObjectItem(item, "output_channel"); if (f && cJSON_IsNumber(f)) rule->output_channel = f->valueint;
        f = cJSON_GetObjectItem(item, "action"); if (f && cJSON_IsNumber(f)) rule->action = f->valueint;
        f = cJSON_GetObjectItem(item, "brightness"); if (f && cJSON_IsNumber(f)) rule->brightness = f->valueint;
        f = cJSON_GetObjectItem(item, "off_delay"); if (f && cJSON_IsNumber(f)) rule->off_delay = f->valueint;
        f = cJSON_GetObjectItem(item, "on_delay"); if (f && cJSON_IsNumber(f)) rule->on_delay = f->valueint;
        f = cJSON_GetObjectItem(item, "btn_event"); if (f && cJSON_IsNumber(f)) rule->btn_event = f->valueint;
        f = cJSON_GetObjectItem(item, "net_id");    // Fix11: ID сетевого объекта
        if (f && cJSON_IsString(f) && f->valuestring) {
            strncpy(rule->net_id, f->valuestring, sizeof(rule->net_id) - 1);
            rule->net_id[sizeof(rule->net_id) - 1] = '\0';
        }

        s_states[i] = (automation_state_t){0};
    }

    cJSON_Delete(root);
}

// ==============================
// Вспомогательная: установить выход
// ЭТАП 2: через единый channel_manager (фейд, статус, MQTT)
// ==============================
static void set_output(uint8_t ch, float pct) {
    channel_set_level(ch, pct, CH_SRC_AUTOMATION);
}

// ==============================
// Проверка условия с гистерезисом
// ==============================
static bool evaluate_condition(const automation_rule_t *rule, float value, bool current_condition) {
    float min = rule->min_value;
    float max = rule->max_value;
    float hyst = rule->hysteresis;

    switch (rule->condition_type) {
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
            if (current_condition) return fabs(value - min) <= (hyst + 0.01f);
            else return fabs(value - min) <= hyst;
        case CONDITION_OUT_RANGE:   // Fix7: ВНЕ диапазона
            if (current_condition) return (value < min + hyst) || (value > max - hyst);
            else return (value < min) || (value > max);
        default:
            return false;
    }
}

// ==============================
// Применить действие
// ==============================
static void apply_action(const automation_rule_t *rule) {
    switch (rule->action) {
        case ACTION_TURN_ON:
            set_output(rule->output_channel, 100.0f);
            break;
        case ACTION_TURN_OFF:
            set_output(rule->output_channel, 0.0f);
            break;
        case ACTION_SET_BRIGHTNESS:
            set_output(rule->output_channel, (float)rule->brightness);
            break;
        case ACTION_TOGGLE:   // Fix7: переключить выход
            channel_toggle(rule->output_channel, CH_SRC_AUTOMATION);
            break;
    }
}

// ==============================
// Обновить одно правило (Fix9: источник — аналоговый вход ИЛИ Modbus-объект;
// значение передаётся параметром)
// ==============================
static void update_rule(uint8_t id, float value) {
    automation_rule_t *rule = &s_rules[id];
    automation_state_t *state = &s_states[id];

    if (!rule->enabled) return;

    state->last_reading = value;

    // Fix7: условие «изменился на >= N» — по предыдущему показанию
    bool new_condition;
    if (rule->condition_type == CONDITION_DELTA) {
        if (state->prev_valid) {
            float delta = fabs(value - state->prev_reading);
            new_condition = (delta >= rule->min_value);
        } else {
            new_condition = false;   // нет предыдущего показания
        }
        state->prev_reading = value;
        state->prev_valid = true;
    } else {
        new_condition = evaluate_condition(rule, value, state->condition_met);
    }

    if (new_condition != state->condition_met) {
        state->condition_met = new_condition;
        ESP_LOGI(TAG, "Rule %d (%s): condition changed to %d", id, rule->name, new_condition);

        if (new_condition) {
            if (rule->on_delay > 0) {
                // Fix7: задержка включения — действие позже, по таймеру
                state->on_timer_running = true;
                state->on_timer_start = esp_timer_get_time();
                state->pending_action = true;
                ESP_LOGI(TAG, "Rule %d: on timer started (%d s)", id, rule->on_delay);
            } else {
                apply_action(rule);
                state->output_active = true;
            }
            state->off_timer_running = false;
            state->off_timer_start = 0;
        } else {
            if (rule->off_delay > 0) {
                state->off_timer_running = true;
                state->off_timer_start = esp_timer_get_time();
                ESP_LOGI(TAG, "Rule %d: off timer started (%d sec)", id, rule->off_delay);
            } else {
                set_output(rule->output_channel, 0.0f);
                state->output_active = false;
            }
            // Fix7: отменить ещё не выполненную задержку включения
            state->on_timer_running = false;
            state->pending_action = false;
        }
    }

    // Fix7: таймер задержки включения
    if (state->on_timer_running && state->pending_action) {
        uint32_t elapsed_ms = (esp_timer_get_time() - state->on_timer_start) / 1000;
        if (elapsed_ms >= (uint32_t)rule->on_delay * 1000) {
            ESP_LOGI(TAG, "Rule %d: on timer expired, applying action", id);
            apply_action(rule);
            state->output_active = true;
            state->on_timer_running = false;
            state->pending_action = false;
        }
    }

    if (state->off_timer_running && !state->condition_met) {
        uint32_t elapsed_ms = (esp_timer_get_time() - state->off_timer_start) / 1000;
        uint32_t timeout_ms = (uint32_t)rule->off_delay * 1000;
        if (elapsed_ms >= timeout_ms) {
            ESP_LOGI(TAG, "Rule %d: off timer expired, turning off", id);
            set_output(rule->output_channel, 0.0f);
            state->output_active = false;
            state->off_timer_running = false;
        }
    }
}

// ==============================
// Fix7: триггер от кнопки (SENSOR_TYPE_BUTTON)
// Вызывается из button_manager при распознавании события.
// ==============================
void automation_on_button_event(uint8_t btn, uint8_t ev)
{
    bool changed_any = false;

    for (int i = 0; i < s_rule_count; i++) {
        automation_rule_t *rule = &s_rules[i];
        automation_state_t *state = &s_states[i];

        if (!rule->enabled) continue;
        if (rule->sensor_type != SENSOR_TYPE_BUTTON) continue;
        if (rule->input_channel != btn) continue;
        if (rule->btn_event != ev) continue;

        // Событие совпало — выполняем действие
        ESP_LOGI(TAG, "Rule %d (%s): button BTN%d event %d -> action",
                 i, rule->name, btn + 1, ev);
        apply_action(rule);
        state->condition_met = true;
        state->output_active = true;
        state->last_reading = (float)(btn + 1);
        changed_any = true;

        if (rule->off_delay > 0) {
            state->off_timer_running = true;
            state->off_timer_start = esp_timer_get_time();
        }
    }

    if (changed_any && mqtt_manager_is_enabled()) {
        for (int i = 0; i < s_rule_count; i++) {
            if (s_rules[i].enabled && s_rules[i].sensor_type == SENSOR_TYPE_BUTTON) {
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

    // Обработка resume_state
    for (int i = 0; i < s_rule_count; i++) {
        if (!s_rules[i].resume_state) {
            // ЭТАП 2: выключение через channel_manager
            channel_set_level(s_rules[i].output_channel, 0.0f, CH_SRC_AUTOMATION);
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

    for (int i = 0; i < s_rule_count; i++) {
        automation_state_t old_state = s_states[i];

        if (s_rules[i].sensor_type == SENSOR_TYPE_BUTTON) {
            // Fix7: кнопочные правила — по событию, тут только off-таймер
            automation_state_t *state = &s_states[i];
            if (state->off_timer_running) {
                uint32_t elapsed_ms = (esp_timer_get_time() - state->off_timer_start) / 1000;
                if (elapsed_ms >= (uint32_t)s_rules[i].off_delay * 1000) {
                    ESP_LOGI(TAG, "Rule %d: button off timer expired, turning off", i);
                    set_output(s_rules[i].output_channel, 0.0f);
                    state->output_active = false;
                    state->off_timer_running = false;
                    state->condition_met = false;
                    anything_changed = true;
                }
            }
            continue;
        }

        // Fix9: источник значения — аналоговый вход или Modbus-объект
        // Fix11: сетевой объект (свои NET-объекты + объекты соседей по mDNS)
        float value;
        if (s_rules[i].sensor_type == SENSOR_TYPE_MODBUS) {
            rs485_entity_t e;
            if (!rs485_entity_get(s_rules[i].input_channel, &e) || !e.used) continue;
            value = (float)e.value;   // последнее прочитанное значение (постоянный опрос RS485)
        } else if (s_rules[i].sensor_type == SENSOR_TYPE_NETOBJ) {
            bool valid = false;
            if (!net_sync_value_by_id(s_rules[i].net_id, &value, &valid)) continue;  // объект пропал
            if (!valid) continue;                                                     // сосед недоступен
        } else {
            value = analog_values[s_rules[i].input_channel];
        }
        update_rule(i, value);

        if (old_state.condition_met != s_states[i].condition_met ||
            old_state.output_active != s_states[i].output_active ||
            old_state.off_timer_running != s_states[i].off_timer_running)
        {
            if (mqtt_manager_is_enabled()) {
                mqtt_manager_publish_automation_state(&s_rules[i], &s_states[i]);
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

    s_rules[s_rule_count] = *rule;
    s_rules[s_rule_count].id = s_next_rule_id++;   // <-- НОВОЕ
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

    uint8_t old_id = s_rules[id].id;   // <-- сохраняем стабильный ID
    s_rules[id] = *rule;
    s_rules[id].id = old_id;           // <-- восстанавливаем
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

    // Сдвигаем массив
    for (int i = id; i < s_rule_count - 1; i++) {
        s_rules[i] = s_rules[i + 1];
        s_states[i] = s_states[i + 1];
    }
    s_rule_count--;

    save_all_to_nvs();

    // Не отправляем discovery заново, так как ID правил не изменились
    return true;
}

bool automation_get_state(uint8_t id, automation_state_t *state) {
    if (id >= s_rule_count) return false;
    *state = s_states[id];
    return true;
}