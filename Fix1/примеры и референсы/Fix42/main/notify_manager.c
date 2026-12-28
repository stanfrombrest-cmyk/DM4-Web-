// ============================================
// notify_manager.c — Fix43: оповещения в Telegram (см. notify_manager.h)
// ============================================

#include "notify_manager.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "nvs.h"
#include "cJSON.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

#include "analog_input.h"
#include "button_manager.h"
#include "onewire_manager.h"
#include "net_sync.h"
#include "mqtt_manager.h"

#define TAG "NTF"

#define NTF_NVS_NAMESPACE "ntf"
#define NTF_EVAL_PERIOD_MS 1000
#define NTF_RETRY_S        60     // не чаще раза в минуту при ошибках
#define NTF_QUEUE_LEN      4

// структура сообщения в очереди отправки (уже готовый текст)
typedef struct {
    char text[NTF_TEXT_MAX + 48];
} ntf_msg_t;

// --- конфиг ---
static bool s_en = false;
static char s_tok[NTF_TOKEN_MAX] = "";
static char s_cid[NTF_CHAT_MAX]  = "";

// --- правила + их живое состояние ---
static ntf_rule_t s_rules[NTF_MAX_RULES];
static int        s_count = 0;
static bool       s_active[NTF_MAX_RULES];
static uint32_t   s_last_attempt_s[NTF_MAX_RULES];   // последняя ПОПЫТКА отправки
static uint32_t   s_last_fire_s[NTF_MAX_RULES];      // последняя отправленная сработка

static dm4_status_t *s_status = NULL;
static SemaphoreHandle_t s_lock = NULL;
static QueueHandle_t s_queue = NULL;

// последний результат отправки
static bool     s_last_valid = false;
static bool     s_last_ok = false;
static int      s_last_http = 0;
static char     s_last_status[96] = "";

static uint32_t uptime_s(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000000LL);
}

// =============================================
// NVS
// =============================================
static void nvs_save_config(void)
{
    nvs_handle_t h;
    if (nvs_open(NTF_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "en", s_en ? 1 : 0);
    nvs_set_str(h, "tok", s_tok);
    nvs_set_str(h, "cid", s_cid);
    nvs_commit(h);
    nvs_close(h);
}

static void nvs_save_rules(void)
{
    nvs_handle_t h;
    if (nvs_open(NTF_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return;

    cJSON *arr = cJSON_CreateArray();
    if (arr) {
        for (int i = 0; i < s_count; i++) {
            cJSON *r = cJSON_CreateObject();
            if (!r) break;
            cJSON_AddBoolToObject(r, "enabled", s_rules[i].enabled);
            cJSON_AddNumberToObject(r, "src", s_rules[i].src);
            cJSON_AddNumberToObject(r, "idx", s_rules[i].idx);
            cJSON_AddNumberToObject(r, "bus", s_rules[i].bus);
            cJSON_AddNumberToObject(r, "dev", s_rules[i].dev);
            cJSON_AddStringToObject(r, "net_id", s_rules[i].net_id);
            cJSON_AddNumberToObject(r, "cond", s_rules[i].cond);
            cJSON_AddNumberToObject(r, "thr", (double)s_rules[i].thr);
            cJSON_AddNumberToObject(r, "hys", (double)s_rules[i].hys);
            cJSON_AddNumberToObject(r, "repeat_min", s_rules[i].repeat_min);
            cJSON_AddStringToObject(r, "text", s_rules[i].text);
            cJSON_AddItemToArray(arr, r);
        }
        char *out = cJSON_PrintUnformatted(arr);
        cJSON_Delete(arr);
        if (out) {
            nvs_set_str(h, "rules", out);
            free(out);
        }
    }
    nvs_commit(h);
    nvs_close(h);
}

static void nvs_load_all(void)
{
    nvs_handle_t h;
    if (nvs_open(NTF_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) return;

    uint8_t en = 0;
    if (nvs_get_u8(h, "en", &en) == ESP_OK) s_en = (en != 0);

    size_t len = sizeof(s_tok);
    if (nvs_get_str(h, "tok", s_tok, &len) != ESP_OK) s_tok[0] = '\0';
    len = sizeof(s_cid);
    if (nvs_get_str(h, "cid", s_cid, &len) != ESP_OK) s_cid[0] = '\0';

    char *buf = NULL;
    size_t blen = 0;
    if (nvs_get_str(h, "rules", NULL, &blen) == ESP_OK && blen > 1) {
        buf = malloc(blen);
        if (buf && nvs_get_str(h, "rules", buf, &blen) == ESP_OK) {
            cJSON *arr = cJSON_Parse(buf);
            if (arr && cJSON_IsArray(arr)) {
                int n = cJSON_GetArraySize(arr);
                if (n > NTF_MAX_RULES) n = NTF_MAX_RULES;
                s_count = 0;
                memset(s_active, 0, sizeof(s_active));
                cJSON *it = NULL;
                cJSON_ArrayForEach(it, arr) {
                    if (!cJSON_IsObject(it) || s_count >= n) break;
                    ntf_rule_t *r = &s_rules[s_count];
                    memset(r, 0, sizeof(*r));
                    cJSON *f;
                    f = cJSON_GetObjectItem(it, "enabled");    if (f && cJSON_IsBool(f))   r->enabled = cJSON_IsTrue(f);
                    f = cJSON_GetObjectItem(it, "src");        if (f && cJSON_IsNumber(f)) r->src = (uint8_t)f->valueint;
                    f = cJSON_GetObjectItem(it, "idx");        if (f && cJSON_IsNumber(f)) r->idx = (uint8_t)f->valueint;
                    f = cJSON_GetObjectItem(it, "bus");        if (f && cJSON_IsNumber(f)) r->bus = (uint8_t)f->valueint;
                    f = cJSON_GetObjectItem(it, "dev");        if (f && cJSON_IsNumber(f)) r->dev = (uint8_t)f->valueint;
                    f = cJSON_GetObjectItem(it, "net_id");     if (f && cJSON_IsString(f) && f->valuestring) {
                                                                   strncpy(r->net_id, f->valuestring, sizeof(r->net_id) - 1);
                                                               }
                    f = cJSON_GetObjectItem(it, "cond");       if (f && cJSON_IsNumber(f)) r->cond = (uint8_t)f->valueint;
                    f = cJSON_GetObjectItem(it, "thr");        if (f && cJSON_IsNumber(f)) r->thr = (float)f->valuedouble;
                    f = cJSON_GetObjectItem(it, "hys");        if (f && cJSON_IsNumber(f)) r->hys = (float)f->valuedouble;
                    f = cJSON_GetObjectItem(it, "repeat_min"); if (f && cJSON_IsNumber(f)) r->repeat_min = (uint16_t)f->valueint;
                    f = cJSON_GetObjectItem(it, "text");       if (f && cJSON_IsString(f) && f->valuestring) {
                                                                   strncpy(r->text, f->valuestring, sizeof(r->text) - 1);
                                                               }
                    if (r->hys <= 0.0f) r->hys = 0.2f;
                    s_count++;
                }
            }
            if (arr) cJSON_Delete(arr);
        }
        if (buf) free(buf);
    }
    nvs_close(h);
}

// =============================================
// Отправка в Telegram (задача-отправитель)
// =============================================
static void ntf_set_last(bool ok, int http, const char *msg)
{
    s_last_valid = true;
    s_last_ok = ok;
    s_last_http = http;
    snprintf(s_last_status, sizeof(s_last_status), "%s", msg);
}

// HTTPS POST api.telegram.org/bot<token>/sendMessage {"chat_id":..,"text":..}
// возвращает 0 — доставлено (HTTP 200); != 0 — ошибка (http_code — ответ сервера)
static int ntf_http_send(const char *text, int *http_code)
{
    *http_code = 0;
    if (!s_tok[0] || !s_cid[0]) return -1;

    char url[160];
    snprintf(url, sizeof(url), "https://api.telegram.org/bot%s/sendMessage", s_tok);

    char chat_safe[NTF_CHAT_MAX + 8];
    snprintf(chat_safe, sizeof(chat_safe), "%s", s_cid);

    cJSON *body = cJSON_CreateObject();
    if (!body) return -2;
    cJSON_AddStringToObject(body, "chat_id", chat_safe);
    cJSON_AddStringToObject(body, "text", text);
    char *payload = cJSON_PrintUnformatted(body);
    cJSON_Delete(body);
    if (!payload) return -2;

    esp_http_client_config_t cfg = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = 10000,
        .buffer_size = 2048,
        .buffer_size_tx = 2048,
        // вшитый в IDF комплект корневых сертификатов (Mozilla CA bundle)
        .crt_bundle_attach = esp_crt_bundle_attach,
    };

    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) {
        free(payload);
        return -3;
    }

    esp_http_client_set_header(c, "Content-Type", "application/json");
    int plen = (int)strlen(payload);
    esp_err_t err = esp_http_client_open(c, plen);
    if (err != ESP_OK) {
        esp_http_client_cleanup(c);
        free(payload);
        return -4;   // сеть недоступна / DNS / TLS
    }
    int written = esp_http_client_write(c, payload, plen);
    (void)written;
    esp_http_client_fetch_headers(c);

    char resp[256] = {0};
    int total = 0;
    while (total < (int)sizeof(resp) - 1) {
        int r = esp_http_client_read(c, resp + total, sizeof(resp) - 1 - total);
        if (r <= 0) break;
        total += r;
    }

    int status = esp_http_client_get_status_code(c);
    esp_http_client_close(c);
    esp_http_client_cleanup(c);
    free(payload);

    *http_code = status;
    return (status == 200) ? 0 : -5;
}

static void sender_task(void *pv)
{
    ntf_msg_t msg;
    while (1) {
        if (xQueueReceive(s_queue, &msg, portMAX_DELAY) != pdTRUE) continue;

        if (!s_en || !s_tok[0] || !s_cid[0]) {
            continue;   // выключили, пока сообщение ждало в очереди
        }

        int http = 0;
        int rc = ntf_http_send(msg.text, &http);
        if (rc == 0) {
            ntf_set_last(true, http, "Telegram: HTTP 200, сообщение доставлено");
            ESP_LOGI(TAG, "Отправлено: %s", msg.text);
        } else if (rc == -5) {
            char st[80];
            snprintf(st, sizeof(st), "Telegram ответил HTTP %d — проверьте токен и Chat ID", http);
            ntf_set_last(false, http, st);
            ESP_LOGW(TAG, "Ошибка отправки: %s", st);
        } else {
            ntf_set_last(false, 0, "Ошибка сети: нет выхода в интернет или DNS недоступен");
            ESP_LOGW(TAG, "Ошибка отправки (сеть/TLS), rc=%d", rc);
        }
    }
}

// =============================================
// Оценка правил (задача, раз в NTF_EVAL_PERIOD_MS)
// =============================================
// прочитать значение источника правила; false — значения сейчас нет
static bool rule_read_value(const ntf_rule_t *r, float *value)
{
    switch (r->src) {
    case NTF_SRC_AIN:
        if (!s_status) return false;
        if (r->idx >= AI_COUNT) return false;
        *value = s_status->analog_inputs[r->idx];
        return true;

    case NTF_SRC_OW: {
        uint64_t addr = 0;
        float temp = 0.0f;
        bool valid = false;
        if (!onewire_manager_get_device(r->bus, r->dev, &addr, &temp, &valid)) return false;
        if (!valid) return false;   // датчика нет / чтение не удалось
        *value = temp;
        return true;
    }

    case NTF_SRC_BTN: {
        btn_runtime_t rt;
        if (r->idx >= BTN_COUNT) return false;
        if (!button_manager_get_runtime(r->idx, &rt)) return false;
        *value = rt.pressed ? 1.0f : 0.0f;
        return true;
    }

    case NTF_SRC_NET: {
        bool valid = false;
        if (!r->net_id[0]) return false;
        if (!net_sync_value_by_id(r->net_id, value, &valid)) return false;
        if (!valid) return false;
        return true;
    }
    }
    return false;
}

// условие правила для текущего значения
static bool rule_cond_met(const ntf_rule_t *r, float v)
{
    if (r->src == NTF_SRC_BTN) {
        return (r->cond == NTF_COND_GREATER) ? (v >= 0.5f) : (v < 0.5f);
    }
    float hys = r->hys;
    if (hys <= 0.0f) hys = 0.2f;
    switch (r->cond) {
    case NTF_COND_GREATER: return v > r->thr;
    case NTF_COND_LESS:    return v < r->thr;
    case NTF_COND_EQUAL:   return fabsf(v - r->thr) <= hys;
    }
    return false;
}

static void eval_task(void *pv)
{
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(NTF_EVAL_PERIOD_MS));

        if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
        if (!s_en || s_count == 0) {
            if (s_lock) xSemaphoreGive(s_lock);
            continue;
        }

        uint32_t now = uptime_s();
        for (int i = 0; i < s_count; i++) {
            ntf_rule_t *r = &s_rules[i];
            if (!r->enabled) {
                s_active[i] = false;
                continue;
            }

            float v = 0.0f;
            if (!rule_read_value(r, &v)) {
                // значения нет (датчик отвалился, объект недоступен) —
                // условие считается снятым
                s_active[i] = false;
                continue;
            }

            bool act = rule_cond_met(r, v);
            bool fire = false;

            if (act && !s_active[i]) {
                // граница: условие только что появилось
                fire = true;
            } else if (act && s_active[i] && r->repeat_min > 0 &&
                       (now - s_last_fire_s[i]) >= (uint32_t)r->repeat_min * 60u) {
                // условие держится — повтор по расписанию
                fire = true;
            }

            s_active[i] = act;

            if (fire) {
                if ((int32_t)(now - s_last_attempt_s[i]) < NTF_RETRY_S && s_last_attempt_s[i] != 0) {
                    // недавно уже была неудачная попытка — не заваливаем сеть
                    continue;
                }
                s_last_attempt_s[i] = now;
                s_last_fire_s[i] = now;

                ntf_msg_t msg;
                memset(&msg, 0, sizeof(msg));
                // префикс — имя устройства, чтобы понимать, ОТ КОГО пришло
                mqtt_settings_t ms;
                mqtt_manager_get_settings(&ms);
                if (ms.device_name[0]) {
                    snprintf(msg.text, sizeof(msg.text), "[%s] %s", ms.device_name, r->text);
                } else {
                    snprintf(msg.text, sizeof(msg.text), "[DM4] %s", r->text);
                }

                ESP_LOGI(TAG, "Правило %d: условие выполнено -> отправка «%s»", i + 1, r->text);
                if (xQueueSend(s_queue, &msg, 0) != pdTRUE) {
                    ESP_LOGW(TAG, "Очередь отправки заполнена — сообщение пропущено");
                    ntf_set_last(false, 0, "Очередь отправки заполнена — сообщение пропущено");
                }
            }
        }
        if (s_lock) xSemaphoreGive(s_lock);
    }
}

// =============================================
// Публичный API
// =============================================
void notify_manager_init(dm4_status_t *status)
{
    s_status = status;
    if (s_lock == NULL) s_lock = xSemaphoreCreateMutex();
    nvs_load_all();

    memset(s_active, 0, sizeof(s_active));
    memset(s_last_attempt_s, 0, sizeof(s_last_attempt_s));
    memset(s_last_fire_s, 0, sizeof(s_last_fire_s));

    s_queue = xQueueCreate(NTF_QUEUE_LEN, sizeof(ntf_msg_t));
    if (!s_queue) {
        ESP_LOGE(TAG, "Не удалось создать очередь отправки — оповещения не работают");
        return;
    }

    if (xTaskCreate(sender_task, "ntf_send", 10240, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Не удалось создать задачу отправки");
    }
    if (xTaskCreate(eval_task, "ntf_eval", 4096, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Не удалось создать задачу оценки правил");
    }

    ESP_LOGI(TAG, "Оповещения: %s, правил %d (токен %s, chat %s)",
             s_en ? "включены" : "выключены", s_count,
             s_tok[0] ? "задан" : "нет", s_cid[0] ? "задан" : "нет");
}

bool notify_manager_get_config(bool *en, char *tok, size_t tok_len,
                               char *cid, size_t cid_len)
{
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    if (en) *en = s_en;
    if (tok) { strncpy(tok, s_tok, tok_len - 1); tok[tok_len - 1] = '\0'; }
    if (cid) { strncpy(cid, s_cid, cid_len - 1); cid[cid_len - 1] = '\0'; }
    if (s_lock) xSemaphoreGive(s_lock);
    return true;
}

void notify_manager_set_config(bool en, const char *tok, const char *cid)
{
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    s_en = en;
    if (tok) { strncpy(s_tok, tok, sizeof(s_tok) - 1); s_tok[sizeof(s_tok) - 1] = '\0'; }
    if (cid) { strncpy(s_cid, cid, sizeof(s_cid) - 1); s_cid[sizeof(s_cid) - 1] = '\0'; }
    if (s_lock) xSemaphoreGive(s_lock);
    nvs_save_config();
    ESP_LOGI(TAG, "Настройки оповещений сохранены (%s)", en ? "включены" : "выключены");
}

int notify_manager_rule_count(void)
{
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    int n = s_count;
    if (s_lock) xSemaphoreGive(s_lock);
    return n;
}

bool notify_manager_get_rule(int i, ntf_rule_t *out)
{
    if (i < 0 || !out) return false;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    bool ok = (i < s_count);
    if (ok) *out = s_rules[i];
    if (s_lock) xSemaphoreGive(s_lock);
    return ok;
}

bool notify_manager_set_rules(const ntf_rule_t *rules, int count)
{
    if (!rules || count < 0 || count > NTF_MAX_RULES) return false;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    memcpy(s_rules, rules, sizeof(ntf_rule_t) * (size_t)count);
    s_count = count;
    memset(s_active, 0, sizeof(s_active));   // пересчёт с чистого листа
    if (s_lock) xSemaphoreGive(s_lock);
    nvs_save_rules();
    ESP_LOGI(TAG, "Правила оповещений сохранены (%d шт.)", count);
    return true;
}

bool notify_manager_rule_active(int i)
{
    if (i < 0 || i >= NTF_MAX_RULES) return false;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    bool a = (i < s_count) && s_active[i];
    if (s_lock) xSemaphoreGive(s_lock);
    return a;
}

bool notify_manager_send_test(void)
{
    if (!s_tok[0] || !s_cid[0]) return false;

    ntf_msg_t msg;
    memset(&msg, 0, sizeof(msg));
    mqtt_settings_t ms;
    mqtt_manager_get_settings(&ms);
    if (ms.device_name[0]) {
        snprintf(msg.text, sizeof(msg.text), "[%s] Тестовое уведомление — связь с Telegram работает",
                 ms.device_name);
    } else {
        snprintf(msg.text, sizeof(msg.text), "[DM4] Тестовое уведомление — связь с Telegram работает");
    }
    if (xQueueSend(s_queue, &msg, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Очередь отправки заполнена — тест пропущен");
        return false;
    }
    return true;
}

void notify_manager_get_last(bool *valid, bool *ok, int *http,
                             char *out, size_t out_len)
{
    if (valid) *valid = s_last_valid;
    if (ok) *ok = s_last_ok;
    if (http) *http = s_last_http;
    if (out) { strncpy(out, s_last_status, out_len - 1); out[out_len - 1] = '\0'; }
}
