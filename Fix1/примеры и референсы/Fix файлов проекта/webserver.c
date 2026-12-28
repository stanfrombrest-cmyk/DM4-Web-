// ============================================
// webserver.c — HTTP-сервер KinCony DM4 (ЭТАП 4)
//
// ЭТАП 4: красивый web-интерфейс в стиле SLS.
//   - GET /          — одна SPA-страница (webserver_pages.h, PAGE_MAIN):
//                      вкладки Каналы / Входы / Аналоговые / Кнопки /
//                      Автоматика / Настройки (hash-навигация, русский UI).
//   - GET /setup /settings /automation /rs485 — редирект на разделы SPA,
//                      чтобы старые закладки не ломались.
//   - POST /setup /settings /rs485 — формы отдают JSON {"status":"ok"}
//                      (раньше — HTML-страницы; формат body прежний,
//                      application/x-www-form-urlencoded).
//   - GET /api/status расширен: eth, mqtt, uptime (сек), heap (байт),
//                      name (имя устройства), ver — для чипов статуса.
//   - НОВОЕ: POST /api/toggle        — вкл/выкл канала (channel_manager);
//            GET  /api/mqtt          — текущие настройки MQTT для формы;
//            POST /api/system/reboot — перезагрузка из интерфейса.
//   - /api/rs485/status дополнен полем timeout.
// Все REST-обработчики этапов 2-3 сохранены без изменений формата.
//
// Fix2 (этап 5):
//   - GET  /api/wifi         — {enabled, ssid} для чекбокса "Включить Wi-Fi"
//   - GET  /api/modules      — {rs485, onewire} флаги модулей (NVS)
//   - POST /api/modules      — сохранить флаги (вкладки RS485/1-WIRE, ребут)
//   - POST /api/channel_mqtt — иконка MQTT выхода (HA-дискавери "диммер")
//   - POST /api/button_mqtt  — иконка MQTT кнопки (binary_sensor в HA)
//   - GET  /api/onewire      — шины/датчики DS18B20 (GPIO47/48/17/40)
//   - POST /api/onewire/scan — повторный поиск датчиков
//   - /api/status +: mqtt_ch[], btn_mqtt[], modules{}, wifi_en, ha_prefix, dev_id
//   - /api/buttons +: name, prev_event, channels[]; события "hold" (было long)
//   - /api/mqtt    +: prefix (префикс автодискавери Home Assistant)
// ============================================

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "cJSON.h"
#include "webserver.h"
#include "mcp4728.h"
#include "channel_manager.h"   // <-- ЭТАП 2: запись яркости через менеджер каналов
#include "button_manager.h"    // <-- ЭТАП 2: настройка кнопок
#include "analog_input.h"      // <-- ЭТАП 3: аналоговые входы 0-5V / 4-20mA / R
#include "wifi_manager.h"
#include "ethernet_manager.h"  // <-- ЭТАП 4: статус Ethernet для /api/status
#include "mqtt_manager.h"
#include "automation.h"
#include "rs485_manager.h"
#include "modules.h"          // <-- Fix2: флаги модулей RS485/1-WIRE + MQTT-иконки
#include "onewire_manager.h"  // <-- Fix2: 1-Wire DS18B20

static const char *TAG = "WEBSERVER";
static httpd_handle_t server = NULL;
static dm4_status_t *g_status = NULL;

#define DM4_FW_VERSION "DM4 4.1"

#include "webserver_pages.h"   // <-- ЭТАП 4: SPA-интерфейс (PAGE_MAIN)


// ============================================
// ОБРАБОТЧИК GET / — SPA-интерфейс
// ============================================
static esp_err_t root_get_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> GET %s", req->uri);
    httpd_resp_set_type(req, "text/html; charset=UTF-8");
    /* HOTFIX: страница не должна кэшироваться браузером — после обновления
       прошивки пользователь всегда получает свежий JS (без утечки таймеров) */
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_send(req, PAGE_MAIN, strlen(PAGE_MAIN));
    return ESP_OK;
}

// ============================================
// ЭТАП 4: редиректы старых страниц на разделы SPA
// user_ctx = якорь раздела (#settings / #automation)
// ============================================
static esp_err_t redirect_handler(httpd_req_t *req) {
    const char *anchor = (const char *)req->user_ctx;
    char loc[48];
    snprintf(loc, sizeof(loc), "/%s", anchor);
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", loc);
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
}

// ============================================
// URL DECODER
// ============================================
static void url_decode(const char *src, char *dst, size_t dst_size) {
    size_t i = 0, j = 0;
    while (src[i] && j < dst_size - 1) {
        if (src[i] == '+') {
            dst[j++] = ' ';
            i++;
        } else if (src[i] == '%' && src[i+1] && src[i+2]) {
            char hex[3] = {src[i+1], src[i+2], '\0'};
            dst[j++] = (char)strtol(hex, NULL, 16);
            i += 3;
        } else {
            dst[j++] = src[i++];
        }
    }
    dst[j] = '\0';
}

static void form_field(const char *buf, const char *key, char *out, size_t out_size) {
    char pat[32];
    snprintf(pat, sizeof(pat), "%s=", key);
    const char *p = strstr(buf, pat);
    if (!p) { out[0] = '\0'; return; }
    char raw[128] = {0};
    snprintf(raw, sizeof(raw), "%s", p + strlen(pat));
    char *amp = strchr(raw, '&');
    if (amp) *amp = '\0';
    url_decode(raw, out, out_size);
}

// ============================================
// ОБРАБОТЧИК POST /setup — Wi-Fi (форма, ответ JSON)
// Fix2: поле wifi_enabled=on/off — чекбокс "Включить Wi-Fi".
// ============================================
static esp_err_t setup_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[256] = {0};
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }
    buf[ret] = '\0';

    char ssid[32] = {0};
    char pass[64] = {0};
    form_field(buf, "ssid", ssid, sizeof(ssid));
    form_field(buf, "pass", pass, sizeof(pass));

    // чекбокс "Включить Wi-Fi": форма всегда шлёт on/off
    bool wifi_en = (strstr(buf, "wifi_enabled=on") != NULL);

    ESP_LOGI(TAG, "SSID: '%s' (пароль скрыт), wifi_enabled=%d", ssid, wifi_en);

    if (strlen(ssid) > 0) {
        wifi_apply_credentials(ssid, pass);
    } else if (wifi_en && !wifi_is_enabled()) {
        // пустой SSID и Wi-Fi выключен — подключаться не к чему
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "SSID is empty");
        return ESP_OK;
    }

    wifi_set_enabled(wifi_en);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix2: GET /api/wifi — текущие настройки Wi-Fi для формы
// ============================================
static esp_err_t wifi_api_get_handler(httpd_req_t *req) {
    char ssid[32] = {0};
    char pass[8] = {0};
    wifi_load_credentials(ssid, sizeof(ssid), pass, sizeof(pass));

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    cJSON_AddBoolToObject(root, "enabled", wifi_is_enabled());
    cJSON_AddStringToObject(root, "ssid", ssid);

    char *out = cJSON_Print(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

// ============================================
// Fix2: GET/POST /api/modules — включение модулей RS485 и 1-WIRE.
// Применяются ТОЛЬКО после перезагрузки (вкладки RS485 / 1-WIRE).
// ============================================
static esp_err_t modules_api_get_handler(httpd_req_t *req) {
    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    cJSON_AddBoolToObject(root, "rs485", modules_rs485_enabled());
    cJSON_AddBoolToObject(root, "onewire", modules_onewire_enabled());

    char *out = cJSON_Print(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

static esp_err_t modules_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[128] = {0};
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *j;
    j = cJSON_GetObjectItem(root, "rs485");
    if (j && cJSON_IsBool(j)) modules_set_rs485(cJSON_IsTrue(j));
    j = cJSON_GetObjectItem(root, "onewire");
    if (j && cJSON_IsBool(j)) modules_set_onewire(cJSON_IsTrue(j));

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\",\"reboot_required\":true}");
    return ESP_OK;
}

// ============================================
// Fix2: POST /api/channel_mqtt — иконка MQTT на выходе
// {"channel":0,"enabled":true} — publish/remove discovery (диммер в HA)
// ============================================
static esp_err_t channel_mqtt_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[96] = {0};
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *ch_j = cJSON_GetObjectItem(root, "channel");
    cJSON *en_j = cJSON_GetObjectItem(root, "enabled");
    if (!cJSON_IsNumber(ch_j) || ch_j->valueint < 0 || ch_j->valueint > 3 || !cJSON_IsBool(en_j)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fields");
        return ESP_FAIL;
    }

    int ch = ch_j->valueint;
    bool en = cJSON_IsTrue(en_j);
    modules_set_ch_mqtt(ch, en);

    if (mqtt_manager_is_connected()) {
        if (en) {
            mqtt_manager_publish_channel_discovery(ch);
            if (g_status) mqtt_manager_publish_channel_state(ch, g_status->brightness[ch]);
        } else {
            mqtt_manager_remove_channel_discovery(ch);
        }
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix2: POST /api/button_mqtt — иконка MQTT у BTN1..BTN4
// {"button":0,"enabled":true} — publish/remove discovery (binary_sensor)
// ============================================
static esp_err_t button_mqtt_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[96] = {0};
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *b_j = cJSON_GetObjectItem(root, "button");
    cJSON *en_j = cJSON_GetObjectItem(root, "enabled");
    if (!cJSON_IsNumber(b_j) || b_j->valueint < 0 || b_j->valueint > 3 || !cJSON_IsBool(en_j)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fields");
        return ESP_FAIL;
    }

    int btn = b_j->valueint;
    bool en = cJSON_IsTrue(en_j);
    modules_set_btn_mqtt(btn, en);

    if (mqtt_manager_is_connected()) {
        if (en) {
            mqtt_manager_publish_button_discovery(btn);
            if (g_status) mqtt_manager_publish_button_state(btn, g_status->button_state[btn]);
        } else {
            mqtt_manager_remove_button_discovery(btn);
        }
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// ОБРАБОТЧИК POST /settings — MQTT (форма, ответ JSON)
// ============================================
static esp_err_t settings_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[512] = {0};
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }
    buf[ret] = '\0';

    mqtt_settings_t settings;
    mqtt_manager_get_settings(&settings);

    // чекбокс mqtt_enabled шлётся только когда включён
    settings.enabled = (strstr(buf, "mqtt_enabled=") != NULL);

    char tmp[64] = {0};
    form_field(buf, "mqtt_host", tmp, sizeof(tmp));
    strncpy(settings.host, tmp, sizeof(settings.host) - 1);

    form_field(buf, "mqtt_port", tmp, sizeof(tmp));
    int port = atoi(tmp);
    if (port > 0 && port <= 65535) settings.port = (uint16_t)port;

    form_field(buf, "mqtt_user", tmp, sizeof(tmp));
    strncpy(settings.user, tmp, sizeof(settings.user) - 1);

    form_field(buf, "mqtt_pass", tmp, sizeof(tmp));
    strncpy(settings.pass, tmp, sizeof(settings.pass) - 1);

    form_field(buf, "device_name", tmp, sizeof(tmp));
    strncpy(settings.device_name, tmp, sizeof(settings.device_name) - 1);
    if (settings.device_name[0] == '\0') strcpy(settings.device_name, "DM4");

    // Fix2: префикс автодискавери Home Assistant (по умолчанию homeassistant)
    form_field(buf, "mqtt_prefix", tmp, sizeof(tmp));
    strncpy(settings.prefix, tmp, sizeof(settings.prefix) - 1);
    settings.prefix[sizeof(settings.prefix) - 1] = '\0';
    if (settings.prefix[0] == '\0') strcpy(settings.prefix, "homeassistant");

    mqtt_manager_apply_settings(&settings);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// ОБРАБОТЧИК POST /rs485 — RS485/Modbus (форма, ответ JSON)
// ============================================
static esp_err_t rs485_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[256] = {0};
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }
    buf[ret] = '\0';

    char tmp[16] = {0};
    rs485_config_t cfg;
    rs485_get_config(&cfg);

    form_field(buf, "mode", tmp, sizeof(tmp));
    cfg.mode = atoi(tmp) == 1 ? RS485_MODE_MASTER : RS485_MODE_SLAVE;
    form_field(buf, "baud", tmp, sizeof(tmp));
    cfg.baud_rate = atoi(tmp);
    form_field(buf, "addr", tmp, sizeof(tmp));
    cfg.slave_address = (uint8_t)atoi(tmp);
    form_field(buf, "timeout", tmp, sizeof(tmp));
    cfg.timeout_ms = (uint16_t)atoi(tmp);

    if (cfg.slave_address == 0 || cfg.slave_address > 247) {
        cfg.slave_address = 1;
    }
    if (cfg.timeout_ms < 10) cfg.timeout_ms = 10;

    esp_err_t err = rs485_set_config(&cfg);
    if (err != ESP_OK) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// ОБРАБОТЧИК GET /api/status (ЭТАП 4: + eth/mqtt/uptime/heap/name/ver)
// ============================================
static esp_err_t status_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   /* HOTFIX: опрос раз в секунду — не заваливаем лог */

    if (g_status == NULL) {
        const char *json = "{\"brightness\":[0,0,0,0],\"analog\":[0,0,0,0],\"digital\":[false,false,false,false],\"ip\":\"0.0.0.0\",\"wifi\":false,\"eth\":false,\"mqtt\":false,\"uptime\":0,\"heap\":0,\"name\":\"DM4\",\"ver\":\"" DM4_FW_VERSION "\"}";
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, json, strlen(json));
        return ESP_OK;
    }

    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON *brightness = cJSON_CreateArray();
    for (int i = 0; i < 4; i++) {
        cJSON_AddItemToArray(brightness, cJSON_CreateNumber(g_status->brightness[i]));
    }
    cJSON_AddItemToObject(root, "brightness", brightness);

    cJSON *analog = cJSON_CreateArray();
    for (int i = 0; i < 4; i++) {
        cJSON_AddItemToArray(analog, cJSON_CreateNumber(g_status->analog_inputs[i]));
    }
    cJSON_AddItemToObject(root, "analog", analog);

    cJSON *digital = cJSON_CreateArray();
    for (int i = 0; i < 4; i++) {
        cJSON_AddItemToArray(digital, cJSON_CreateBool(g_status->button_state[i]));
    }
    cJSON_AddItemToObject(root, "digital", digital);

    cJSON_AddStringToObject(root, "ip", g_status->ip_address);
    cJSON_AddBoolToObject(root, "wifi", g_status->wifi_connected);

    // ЭТАП 4: расширенный статус для чипов интерфейса
    cJSON_AddBoolToObject(root, "eth", ethernet_is_connected());
    cJSON_AddBoolToObject(root, "mqtt", mqtt_manager_is_connected());

    mqtt_settings_t s;
    mqtt_manager_get_settings(&s);
    cJSON_AddStringToObject(root, "name", s.device_name);

    // Fix2: флаги для интерфейса (иконки MQTT, модули, Wi-Fi, префикс HA)
    cJSON *mqtt_ch = cJSON_AddArrayToObject(root, "mqtt_ch");
    for (int i = 0; i < 4; i++) {
        cJSON_AddItemToArray(mqtt_ch, cJSON_CreateBool(modules_ch_mqtt_enabled(i)));
    }
    cJSON *btn_mqtt = cJSON_AddArrayToObject(root, "btn_mqtt");
    for (int i = 0; i < 4; i++) {
        cJSON_AddItemToArray(btn_mqtt, cJSON_CreateBool(modules_btn_mqtt_enabled(i)));
    }
    cJSON *mods = cJSON_AddObjectToObject(root, "modules");
    cJSON_AddBoolToObject(mods, "rs485", modules_rs485_enabled());
    cJSON_AddBoolToObject(mods, "onewire", modules_onewire_enabled());
    cJSON_AddBoolToObject(root, "wifi_en", wifi_is_enabled());
    cJSON_AddStringToObject(root, "ha_prefix", s.prefix);
    cJSON_AddStringToObject(root, "dev_id", mqtt_manager_get_device_id());

    cJSON_AddNumberToObject(root, "uptime", (double)(esp_timer_get_time() / 1000000ULL));
    cJSON_AddNumberToObject(root, "heap", (double)esp_get_free_heap_size());
    cJSON_AddStringToObject(root, "ver", DM4_FW_VERSION);

    char *response = cJSON_Print(root);
    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, response, strlen(response));
    free(response);

    return ESP_OK;
}

// ============================================
// ОБРАБОТЧИК POST /api/set
// ============================================
static esp_err_t set_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);
    char buffer[128];
    int ret = httpd_req_recv(req, buffer, sizeof(buffer) - 1);

    if (ret <= 0) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    buffer[ret] = '\0';

    cJSON *root = cJSON_Parse(buffer);
    if (root == NULL) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON *channel_json = cJSON_GetObjectItem(root, "channel");
    cJSON *value_json = cJSON_GetObjectItem(root, "value");

    if (!channel_json || !value_json) {
        cJSON_Delete(root);
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    int channel = channel_json->valueint;
    int value = value_json->valueint;

    if (channel >= 0 && channel < 4 && value >= 0 && value <= 100) {
        // через единый channel_manager (фейд + статус + MQTT state)
        channel_set_level(channel, (float)value, CH_SRC_WEB);
        ESP_LOGI(TAG, "Set CH%d = %d%% (web)", channel, value);
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// ОБРАБОТЧИК POST /api/toggle (ЭТАП 4: вкл/выкл канала из интерфейса)
// {"channel":0} — 0->последний уровень, >0->выкл (через channel_manager)
// ============================================
static esp_err_t toggle_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);
    char buffer[64];
    int ret = httpd_req_recv(req, buffer, sizeof(buffer) - 1);
    if (ret <= 0) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    buffer[ret] = '\0';

    cJSON *root = cJSON_Parse(buffer);
    if (root == NULL) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON *channel_json = cJSON_GetObjectItem(root, "channel");
    if (!channel_json || !cJSON_IsNumber(channel_json) ||
        channel_json->valueint < 0 || channel_json->valueint >= 4) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad channel");
        return ESP_FAIL;
    }

    channel_toggle(channel_json->valueint, CH_SRC_WEB);
    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// ОБРАБОТЧИК POST /api/set_all
// ============================================
static esp_err_t set_all_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);
    char buffer[128];
    int ret = httpd_req_recv(req, buffer, sizeof(buffer) - 1);

    if (ret <= 0) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    buffer[ret] = '\0';

    cJSON *root = cJSON_Parse(buffer);
    if (root == NULL) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON *value_json = cJSON_GetObjectItem(root, "value");

    if (value_json) {
        int value = value_json->valueint;
        if (value >= 0 && value <= 100) {
            for (int i = 0; i < 4; i++) {
                channel_set_level(i, (float)value, CH_SRC_WEB);
            }
            ESP_LOGI(TAG, "Set ALL channels to %d%% (web)", value);
        }
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// ЭТАП 4: GET /api/mqtt — текущие настройки MQTT (для формы в интерфейсе)
// ============================================
static esp_err_t mqtt_api_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   /* HOTFIX: периодический опрос */

    mqtt_settings_t s;
    mqtt_manager_get_settings(&s);

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    cJSON_AddBoolToObject(root, "enabled", s.enabled);
    cJSON_AddStringToObject(root, "host", s.host);
    cJSON_AddNumberToObject(root, "port", (double)s.port);
    cJSON_AddStringToObject(root, "user", s.user);
    cJSON_AddStringToObject(root, "pass", s.pass);   // пароль отдаётся как был введён (старое поведение страницы /settings)
    cJSON_AddStringToObject(root, "device_name", s.device_name);
    cJSON_AddStringToObject(root, "prefix", s.prefix);   // Fix2: префикс автодискавери HA

    char *out = cJSON_Print(root);
    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

// ============================================
// ЭТАП 4: POST /api/system/reboot — перезагрузка из интерфейса
// ============================================
static esp_err_t reboot_post_handler(httpd_req_t *req) {
    ESP_LOGW(TAG, ">>> POST %s — перезагрузка по команде из web", req->uri);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    // дать ответу уйти в сеть, потом перезапуск
    vTaskDelay(pdMS_TO_TICKS(300));
    esp_restart();
    return ESP_OK;   // сюда не доходит
}

// ============================================
// ОБРАБОТЧИК GET /api/automation
// ============================================
static esp_err_t automation_api_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   /* HOTFIX: периодический опрос */

    cJSON *root = cJSON_CreateObject();
    cJSON *rules_json = cJSON_AddArrayToObject(root, "rules");

    uint8_t count = automation_get_rule_count();
    for (uint8_t i = 0; i < count; i++) {
        automation_rule_t rule;
        automation_state_t state;
        if (automation_get_rule(i, &rule)) {
            automation_get_state(i, &state);

            cJSON *r = cJSON_CreateObject();
            cJSON_AddNumberToObject(r, "id", i);
            cJSON_AddStringToObject(r, "name", rule.name);
            cJSON_AddBoolToObject(r, "enabled", rule.enabled);
            cJSON_AddBoolToObject(r, "resume_state", rule.resume_state);
            cJSON_AddNumberToObject(r, "sensor_type", rule.sensor_type);
            cJSON_AddNumberToObject(r, "input_channel", rule.input_channel);
            cJSON_AddNumberToObject(r, "condition_type", rule.condition_type);
            cJSON_AddNumberToObject(r, "min_value", rule.min_value);
            cJSON_AddNumberToObject(r, "max_value", rule.max_value);
            cJSON_AddNumberToObject(r, "hysteresis", rule.hysteresis);
            cJSON_AddNumberToObject(r, "output_channel", rule.output_channel);
            cJSON_AddNumberToObject(r, "action", rule.action);
            cJSON_AddNumberToObject(r, "brightness", rule.brightness);
            cJSON_AddNumberToObject(r, "off_delay", rule.off_delay);
            cJSON_AddBoolToObject(r, "condition_met", state.condition_met);
            cJSON_AddBoolToObject(r, "output_active", state.output_active);
            cJSON_AddNumberToObject(r, "last_reading", state.last_reading);
            cJSON_AddItemToArray(rules_json, r);
        }
    }

    cJSON *analog = cJSON_AddArrayToObject(root, "analog");
    if (g_status) {
        for (int i = 0; i < 4; i++) {
            cJSON_AddItemToArray(analog, cJSON_CreateNumber(g_status->analog_inputs[i]));
        }
    } else {
        for (int i = 0; i < 4; i++) {
            cJSON_AddItemToArray(analog, cJSON_CreateNumber(0.0));
        }
    }

    char *json = cJSON_Print(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    free(json);
    cJSON_Delete(root);
    return ESP_OK;
}

// ============================================
// ОБРАБОТЧИК POST /api/automation
// ============================================
static esp_err_t automation_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[512];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }
    buf[ret] = '\0';

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *id_obj = cJSON_GetObjectItem(root, "id");
    if (!id_obj || !cJSON_IsNumber(id_obj)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing id");
        return ESP_FAIL;
    }

    int id = id_obj->valueint;

    automation_rule_t rule = {0};
    cJSON *item;
    item = cJSON_GetObjectItem(root, "name"); if (item && cJSON_IsString(item)) strncpy(rule.name, item->valuestring, sizeof(rule.name) - 1);
    item = cJSON_GetObjectItem(root, "enabled"); if (item && cJSON_IsBool(item)) rule.enabled = cJSON_IsTrue(item);
    item = cJSON_GetObjectItem(root, "resume_state"); if (item && cJSON_IsBool(item)) rule.resume_state = cJSON_IsTrue(item);
    item = cJSON_GetObjectItem(root, "sensor_type"); if (item && cJSON_IsNumber(item)) rule.sensor_type = item->valueint;
    item = cJSON_GetObjectItem(root, "input_channel"); if (item && cJSON_IsNumber(item)) rule.input_channel = item->valueint;
    item = cJSON_GetObjectItem(root, "condition_type"); if (item && cJSON_IsNumber(item)) rule.condition_type = item->valueint;
    item = cJSON_GetObjectItem(root, "min_value"); if (item && cJSON_IsNumber(item)) rule.min_value = item->valuedouble;
    item = cJSON_GetObjectItem(root, "max_value"); if (item && cJSON_IsNumber(item)) rule.max_value = item->valuedouble;
    item = cJSON_GetObjectItem(root, "hysteresis"); if (item && cJSON_IsNumber(item)) rule.hysteresis = item->valuedouble;
    item = cJSON_GetObjectItem(root, "output_channel"); if (item && cJSON_IsNumber(item)) rule.output_channel = item->valueint;
    item = cJSON_GetObjectItem(root, "action"); if (item && cJSON_IsNumber(item)) rule.action = item->valueint;
    item = cJSON_GetObjectItem(root, "brightness"); if (item && cJSON_IsNumber(item)) rule.brightness = item->valueint;
    item = cJSON_GetObjectItem(root, "off_delay"); if (item && cJSON_IsNumber(item)) rule.off_delay = item->valueint;

    if (id == -1) {
        uint8_t new_id = 0;
        if (!automation_add_rule(&rule, &new_id)) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Max rules reached");
            return ESP_FAIL;
        }
    } else {
        if (!automation_update_rule((uint8_t)id, &rule)) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid rule id");
            return ESP_FAIL;
        }
    }

    cJSON_Delete(root);
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// ОБРАБОТЧИК DELETE /api/automation/delete
// ============================================
static esp_err_t automation_api_delete_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> DELETE %s", req->uri);

    char query[64] = {0};
    httpd_req_get_url_query_str(req, query, sizeof(query));

    char id_str[8] = {0};
    if (httpd_query_key_value(query, "id", id_str, sizeof(id_str)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing id");
        return ESP_FAIL;
    }

    int id = atoi(id_str);
    if (id < 0 || id >= MAX_AUTOMATION_RULES) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid id");
        return ESP_FAIL;
    }

    if (!automation_delete_rule((uint8_t)id)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Rule not found");
        return ESP_FAIL;
    }

    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// ОБРАБОТЧИК GET /rs485/status (ЭТАП 4: + timeout; Fix2: + enabled)
// ============================================
static esp_err_t rs485_status_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   /* HOTFIX: периодический опрос */

    rs485_config_t cfg;
    rs485_get_config(&cfg);

    char json[200];
    snprintf(json, sizeof(json),
             "{\"enabled\":%s,\"mode\":%d,\"baud\":%lu,\"addr\":%u,\"timeout\":%u,\"frames\":%lu,\"errors\":%lu}",
             rs485_is_initialized() ? "true" : "false",
             cfg.mode, (unsigned long)cfg.baud_rate, (unsigned)cfg.slave_address,
             (unsigned)cfg.timeout_ms,
             (unsigned long)rs485_get_frame_count(), (unsigned long)rs485_get_error_count());

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    return ESP_OK;
}

// POST /api/rs485/read
static esp_err_t rs485_api_read_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[128];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }
    buf[ret] = '\0';

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *slave_obj = cJSON_GetObjectItem(root, "slave");
    cJSON *reg_obj   = cJSON_GetObjectItem(root, "reg");
    cJSON *count_obj = cJSON_GetObjectItem(root, "count");

    if (!cJSON_IsNumber(slave_obj) || !cJSON_IsNumber(reg_obj) || !cJSON_IsNumber(count_obj)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing fields");
        return ESP_FAIL;
    }

    uint8_t slave = (uint8_t)slave_obj->valueint;
    uint16_t reg = (uint16_t)reg_obj->valueint;
    uint16_t count = (uint16_t)count_obj->valueint;

    if (count > 125) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Count too high");
        return ESP_FAIL;
    }

    uint16_t values[125];
    esp_err_t err = rs485_master_read_holding(slave, reg, count, values);
    if (err != ESP_OK) {
        cJSON_Delete(root);
        httpd_resp_set_type(req, "application/json");
        httpd_resp_sendstr(req, "{\"error\":\"read failed\"}");
        return ESP_OK;
    }

    cJSON *resp = cJSON_CreateObject();
    cJSON *arr = cJSON_AddArrayToObject(resp, "values");
    for (uint16_t i = 0; i < count; i++) {
        cJSON_AddItemToArray(arr, cJSON_CreateNumber(values[i]));
    }

    char *json = cJSON_Print(resp);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    free(json);
    cJSON_Delete(resp);
    cJSON_Delete(root);
    return ESP_OK;
}

// POST /api/rs485/write
static esp_err_t rs485_api_write_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[128];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }
    buf[ret] = '\0';

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *slave_obj = cJSON_GetObjectItem(root, "slave");
    cJSON *reg_obj   = cJSON_GetObjectItem(root, "reg");
    cJSON *value_obj = cJSON_GetObjectItem(root, "value");

    if (!cJSON_IsNumber(slave_obj) || !cJSON_IsNumber(reg_obj) || !cJSON_IsNumber(value_obj)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing fields");
        return ESP_FAIL;
    }

    uint8_t slave = (uint8_t)slave_obj->valueint;
    uint16_t reg = (uint16_t)reg_obj->valueint;
    uint16_t value = (uint16_t)value_obj->valueint;

    esp_err_t err = rs485_master_write_holding(slave, reg, value);
    if (err != ESP_OK) {
        cJSON_Delete(root);
        httpd_resp_set_type(req, "application/json");
        httpd_resp_sendstr(req, "{\"error\":\"write failed\"}");
        return ESP_OK;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    cJSON_Delete(root);
    return ESP_OK;
}

// ============================================
// HOTFIX: кэш «горячих» GET-ответов (250 мс).
// Страница интерфейса (в т.ч. старая вкладка браузера с утечкой таймеров)
// может опрашивать /api/analog и /api/buttons по несколько раз в секунду.
// Кэш ограничивает нагрузку: JSON собирается не чаще раза в 250 мс,
// остальные запросы получают готовый ответ мгновенно.
// Сбрасывается при изменении конфигурации (POST-обработчики).
// ============================================
#define WS_CACHE_PERIOD_US   250000   /* 250 мс */
static char    s_cache_analog[4096];
static int64_t s_cache_analog_us = 0;
static char    s_cache_buttons[4096];
static int64_t s_cache_buttons_us = 0;

// ============================================
// ЭТАП 2: ОБРАБОТЧИК GET /api/buttons
// Конфигурация событий кнопок + живое состояние
// ============================================
static esp_err_t buttons_api_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   /* HOTFIX: периодический опрос — не заваливаем лог */

    btn_action_cfg_t cfg[BTN_COUNT][BTN_EVENT_COUNT];
    button_manager_get_actions(cfg);

    static const char *const ev_names[BTN_EVENT_COUNT] = { "click1", "click2", "click3", "hold" };

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON *arr = cJSON_AddArrayToObject(root, "buttons");
    for (int b = 0; b < BTN_COUNT; b++) {
        cJSON *jb = cJSON_CreateObject();
        cJSON_AddNumberToObject(jb, "index", b);

        // Fix2: пользовательское имя кнопки
        char bname[BTN_NAME_MAX_LEN];
        button_manager_get_name((uint8_t)b, bname, sizeof(bname));
        cJSON_AddStringToObject(jb, "name", bname);

        btn_runtime_t rt;
        if (button_manager_get_runtime((uint8_t)b, &rt)) {
            cJSON_AddBoolToObject(jb, "pressed", rt.pressed);
            cJSON_AddStringToObject(jb, "last_event", rt.last_event);
            cJSON_AddNumberToObject(jb, "last_event_ms", (double)rt.last_event_ms);
            // Fix2: предыдущая сработка
            cJSON_AddStringToObject(jb, "prev_event", rt.prev_event);
            cJSON_AddNumberToObject(jb, "prev_event_ms", (double)rt.prev_event_ms);
        }

        cJSON *acts = cJSON_AddObjectToObject(jb, "actions");
        for (int e = 0; e < BTN_EVENT_COUNT; e++) {
            cJSON *je = cJSON_CreateObject();
            cJSON_AddStringToObject(je, "action", button_manager_action_to_name(cfg[b][e].action));
            cJSON_AddNumberToObject(je, "channel", cfg[b][e].channel);
            // Fix2: маска выходов как список (bit i = выход i+1);
            // пустая маска (старый конфиг) -> одиночный канал
            uint8_t mask = cfg[b][e].channel_mask & 0x0F;
            if (!mask) mask = (uint8_t)(1u << (cfg[b][e].channel & 0x03));
            cJSON *chs = cJSON_AddArrayToObject(je, "channels");
            for (int c = 0; c < 4; c++) {
                if (mask & (1u << c)) cJSON_AddItemToArray(chs, cJSON_CreateNumber(c));
            }
            cJSON_AddNumberToObject(je, "brightness", cfg[b][e].brightness);
            cJSON_AddItemToObject(acts, ev_names[e], je);
        }
        cJSON_AddItemToArray(arr, jb);
    }

    /* HOTFIX: ответ кэшируется на 250 мс */
    int64_t now_us = esp_timer_get_time();
    if (s_cache_buttons_us == 0 || now_us - s_cache_buttons_us >= WS_CACHE_PERIOD_US) {
        char *out = cJSON_PrintUnformatted(root);
        cJSON_Delete(root);
        if (out) {
            snprintf(s_cache_buttons, sizeof(s_cache_buttons), "%s", out);
            free(out);
            s_cache_buttons_us = now_us;
        }
    } else {
        cJSON_Delete(root);
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, s_cache_buttons, strlen(s_cache_buttons));
    return ESP_OK;
}

// ============================================
// ЭТАП 2: ОБРАБОТЧИК POST /api/buttons
// {"button":0,"event":"click1","action":"toggle",
//  "channels":[0,2],"brightness":50}
// Fix2: событие "hold" (принимается и старое "long");
//       "channels" — несколько выходов на одно действие;
//       "name" — переименование кнопки (BTN1 -> своё имя,
//                имя используется в топиках Home Assistant)
// event:  click1|click2|click3|hold
// action: none|toggle|on|off|dim|brightness_set
// ============================================
static esp_err_t buttons_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buffer[256] = {0};
    int ret = httpd_req_recv(req, buffer, sizeof(buffer) - 1);
    if (ret <= 0) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buffer);
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON *btn_j = cJSON_GetObjectItem(root, "button");
    cJSON *ev_j  = cJSON_GetObjectItem(root, "event");
    cJSON *act_j = cJSON_GetObjectItem(root, "action");
    cJSON *ch_j  = cJSON_GetObjectItem(root, "channel");
    cJSON *br_j  = cJSON_GetObjectItem(root, "brightness");

    if (!cJSON_IsNumber(btn_j) ||
        btn_j->valueint < 0 || btn_j->valueint >= BTN_COUNT) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fields");
        return ESP_FAIL;
    }

    int btn = btn_j->valueint;

    // Fix2: переименование кнопки (может приходить отдельно от события)
    cJSON *name_j = cJSON_GetObjectItem(root, "name");
    if (cJSON_IsString(name_j)) {
        button_manager_set_name((uint8_t)btn, name_j->valuestring);
        // топик кнопки зависит от имени — обновляем discovery
        if (modules_btn_mqtt_enabled(btn) && mqtt_manager_is_connected()) {
            mqtt_manager_publish_button_discovery(btn);
            if (g_status) mqtt_manager_publish_button_state(btn, g_status->button_state[btn]);
        }
    }

    // только переименование (без события) — на этом заканчиваем
    if (!cJSON_IsString(ev_j)) {
        cJSON_Delete(root);
        s_cache_buttons_us = 0;
        httpd_resp_set_type(req, "application/json");
        httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
        return ESP_OK;
    }

    if (!cJSON_IsString(act_j)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fields");
        return ESP_FAIL;
    }

    btn_event_t ev;
    if      (strcmp(ev_j->valuestring, "click1") == 0) ev = BTN_EV_CLICK1;
    else if (strcmp(ev_j->valuestring, "click2") == 0) ev = BTN_EV_CLICK2;
    else if (strcmp(ev_j->valuestring, "click3") == 0) ev = BTN_EV_CLICK3;
    else if (strcmp(ev_j->valuestring, "hold")   == 0) ev = BTN_EV_HOLD;
    else if (strcmp(ev_j->valuestring, "long")   == 0) ev = BTN_EV_HOLD;   // совместимость
    else {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad event");
        return ESP_FAIL;
    }

    btn_action_cfg_t cfg = {0};
    cfg.action     = (uint8_t)button_manager_action_from_name(act_j->valuestring);
    cfg.brightness = cJSON_IsNumber(br_j) ? (uint8_t)br_j->valueint : 50;

    // Fix2: один или несколько выходов на действие
    uint8_t mask = 0;
    cJSON *chs_j = cJSON_GetObjectItem(root, "channels");
    if (cJSON_IsArray(chs_j)) {
        cJSON *it = NULL;
        cJSON_ArrayForEach(it, chs_j) {
            if (cJSON_IsNumber(it) && it->valueint >= 0 && it->valueint < BTN_COUNT) {
                mask |= (uint8_t)(1u << it->valueint);
            }
        }
    } else {
        cJSON *m_j = cJSON_GetObjectItem(root, "channel_mask");
        if (cJSON_IsNumber(m_j) && m_j->valueint >= 0 && m_j->valueint <= 0x0F) {
            mask = (uint8_t)m_j->valueint;
        }
    }
    if (mask == 0) {
        // одиночный канал (старый формат запроса)
        int ch = cJSON_IsNumber(ch_j) ? ch_j->valueint : btn;
        if (ch < 0 || ch >= BTN_COUNT) ch = btn;
        mask = (uint8_t)(1u << ch);
    }
    cfg.channel_mask = mask;
    cfg.channel = (uint8_t)(mask & 0x0F);
    // channel = первый выбранный выход (для совместимости со старым UI)
    for (int c = 0; c < BTN_COUNT; c++) {
        if (mask & (1u << c)) { cfg.channel = (uint8_t)c; break; }
    }

    esp_err_t err = button_manager_set_action((uint8_t)btn, ev, &cfg);
    cJSON_Delete(root);
    s_cache_buttons_us = 0;   /* HOTFIX: конфиг изменился — кэш недействителен */

    httpd_resp_set_type(req, "application/json");
    if (err != ESP_OK) {
        httpd_resp_sendstr(req, "{\"status\":\"error\"}");
        return ESP_OK;
    }
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// ЭТАП 2: ОБРАБОТЧИК POST /api/buttons/reset
// Возврат к заводским назначениям кнопок
// ============================================
static esp_err_t buttons_api_reset_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);
    button_manager_reset_defaults();
    s_cache_buttons_us = 0;   /* HOTFIX: кэш недействителен */
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// ЭТАП 3: ОБРАБОТЧИК GET /api/analog
// Конфиг + живые значения всех аналоговых входов
// ============================================
static esp_err_t analog_api_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   /* HOTFIX: периодический опрос — не заваливаем лог */

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON *arr = cJSON_AddArrayToObject(root, "channels");
    for (int ch = 0; ch < AI_COUNT; ch++) {
        ai_config_t cfg;
        ai_runtime_t rt;
        analog_input_get_config(ch, &cfg);
        analog_input_get_runtime(ch, &rt);

        cJSON *jc = cJSON_CreateObject();
        cJSON_AddNumberToObject(jc, "index", ch);
        cJSON_AddStringToObject(jc, "mode", analog_input_mode_to_name(cfg.mode));
        cJSON_AddStringToObject(jc, "unit", analog_input_unit(cfg.mode));
        cJSON_AddStringToObject(jc, "fault", analog_input_fault_to_name(rt.fault));

        cJSON_AddNumberToObject(jc, "raw_mv", (double)rt.raw_mv);
        cJSON_AddNumberToObject(jc, "value", (double)rt.value);
        cJSON_AddNumberToObject(jc, "percent", (double)rt.percent);

        cJSON *cal = cJSON_AddObjectToObject(jc, "cal");
        cJSON_AddNumberToObject(cal, "raw_low", (double)cfg.raw_low);
        cJSON_AddNumberToObject(cal, "eng_low", (double)cfg.eng_low);
        cJSON_AddNumberToObject(cal, "raw_high", (double)cfg.raw_high);
        cJSON_AddNumberToObject(cal, "eng_high", (double)cfg.eng_high);

        cJSON *map = cJSON_AddObjectToObject(jc, "map");
        cJSON_AddBoolToObject(map, "enabled", cfg.map_enabled);
        cJSON_AddNumberToObject(map, "channel", cfg.map_channel);
        cJSON_AddBoolToObject(map, "invert", cfg.map_invert);
        cJSON_AddNumberToObject(map, "min", (double)cfg.map_min);
        cJSON_AddNumberToObject(map, "max", (double)cfg.map_max);

        cJSON_AddItemToArray(arr, jc);
    }

    /* HOTFIX: ответ кэшируется на 250 мс */
    int64_t now_us = esp_timer_get_time();
    if (s_cache_analog_us == 0 || now_us - s_cache_analog_us >= WS_CACHE_PERIOD_US) {
        char *out = cJSON_PrintUnformatted(root);
        cJSON_Delete(root);
        if (out) {
            snprintf(s_cache_analog, sizeof(s_cache_analog), "%s", out);
            free(out);
            s_cache_analog_us = now_us;
        }
    } else {
        cJSON_Delete(root);
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, s_cache_analog, strlen(s_cache_analog));
    return ESP_OK;
}

// ============================================
// ЭТАП 3: ОБРАБОТЧИК POST /api/analog
// Конфиг канала: {"channel":0, "mode":"voltage",
//   "cal":{"raw_low":0,"eng_low":0,"raw_high":5000,"eng_high":5},
//   "map":{"enabled":true,"channel":1,"invert":false,"min":0,"max":5}}
// mode: disabled|voltage|current|resistance
// Все поля кроме channel — необязательные, обновляются только переданные.
// Сброс к заводским: {"channel":0,"reset":true} или {"reset":true}
// ============================================
static esp_err_t analog_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buffer[512] = {0};
    int ret = httpd_req_recv(req, buffer, sizeof(buffer) - 1);
    if (ret <= 0) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buffer);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad json");
        return ESP_FAIL;
    }

    cJSON *ch_j = cJSON_GetObjectItem(root, "channel");

    // Сброс к заводским (одного канала или всех)
    cJSON *reset_j = cJSON_GetObjectItem(root, "reset");
    if (reset_j && cJSON_IsTrue(reset_j)) {
        analog_input_reset_channel(cJSON_IsNumber(ch_j) ? ch_j->valueint : -1);
        cJSON_Delete(root);
        s_cache_analog_us = 0;   /* HOTFIX: кэш недействителен */
        httpd_resp_set_type(req, "application/json");
        httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
        return ESP_OK;
    }

    if (!cJSON_IsNumber(ch_j) || ch_j->valueint < 0 || ch_j->valueint >= AI_COUNT) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad channel");
        return ESP_FAIL;
    }
    int ch = ch_j->valueint;

    ai_config_t cfg;
    analog_input_get_config(ch, &cfg);

    cJSON *f;
    f = cJSON_GetObjectItem(root, "mode");
    if (f && cJSON_IsString(f)) cfg.mode = (uint8_t)analog_input_mode_from_name(f->valuestring);

    cJSON *cal = cJSON_GetObjectItem(root, "cal");
    if (cal && cJSON_IsObject(cal)) {
        f = cJSON_GetObjectItem(cal, "raw_low");  if (f && cJSON_IsNumber(f)) cfg.raw_low  = (float)f->valuedouble;
        f = cJSON_GetObjectItem(cal, "eng_low");  if (f && cJSON_IsNumber(f)) cfg.eng_low  = (float)f->valuedouble;
        f = cJSON_GetObjectItem(cal, "raw_high"); if (f && cJSON_IsNumber(f)) cfg.raw_high = (float)f->valuedouble;
        f = cJSON_GetObjectItem(cal, "eng_high"); if (f && cJSON_IsNumber(f)) cfg.eng_high = (float)f->valuedouble;
    }

    cJSON *map = cJSON_GetObjectItem(root, "map");
    if (map && cJSON_IsObject(map)) {
        f = cJSON_GetObjectItem(map, "enabled"); if (f && cJSON_IsBool(f))   cfg.map_enabled = cJSON_IsTrue(f);
        f = cJSON_GetObjectItem(map, "channel"); if (f && cJSON_IsNumber(f) && f->valueint >= 0 && f->valueint < AI_COUNT) cfg.map_channel = (uint8_t)f->valueint;
        f = cJSON_GetObjectItem(map, "invert");  if (f && cJSON_IsBool(f))   cfg.map_invert = cJSON_IsTrue(f);
        f = cJSON_GetObjectItem(map, "min");     if (f && cJSON_IsNumber(f)) cfg.map_min = (float)f->valuedouble;
        f = cJSON_GetObjectItem(map, "max");     if (f && cJSON_IsNumber(f)) cfg.map_max = (float)f->valuedouble;
    }

    esp_err_t err = analog_input_set_config(ch, &cfg);
    cJSON_Delete(root);
    s_cache_analog_us = 0;   /* HOTFIX: конфиг изменился — кэш недействителен */

    httpd_resp_set_type(req, "application/json");
    if (err != ESP_OK) {
        httpd_resp_sendstr(req, "{\"status\":\"error\"}");
        return ESP_OK;
    }
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// ЭТАП 3: ОБРАБОТЧИК POST /api/analog/calibrate
// Захват калибровочной точки из ТЕКУЩЕГО показания:
//   {"channel":0,"point":"low","eng_value":0.0}
//   {"channel":0,"point":"high","eng_value":5.0}
// point: low|high; eng_value — необязательно (по умолчанию
// остаётся прежнее инженерное значение точки).
// ============================================
static esp_err_t analog_api_calibrate_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buffer[160] = {0};
    int ret = httpd_req_recv(req, buffer, sizeof(buffer) - 1);
    if (ret <= 0) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buffer);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad json");
        return ESP_FAIL;
    }

    cJSON *ch_j = cJSON_GetObjectItem(root, "channel");
    cJSON *pt_j = cJSON_GetObjectItem(root, "point");
    cJSON *ev_j = cJSON_GetObjectItem(root, "eng_value");

    if (!cJSON_IsNumber(ch_j) || ch_j->valueint < 0 || ch_j->valueint >= AI_COUNT ||
        !cJSON_IsString(pt_j)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fields");
        return ESP_FAIL;
    }

    bool high_point;
    if      (strcmp(pt_j->valuestring, "low")  == 0) high_point = false;
    else if (strcmp(pt_j->valuestring, "high") == 0) high_point = true;
    else {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad point");
        return ESP_FAIL;
    }

    float eng_value = NAN;   // не передано — оставить прежнее значение
    if (ev_j && cJSON_IsNumber(ev_j)) eng_value = (float)ev_j->valuedouble;

    esp_err_t err = analog_input_capture_point(ch_j->valueint, high_point, eng_value);
    cJSON_Delete(root);
    s_cache_analog_us = 0;   /* HOTFIX: калибровка изменилась — кэш недействителен */

    httpd_resp_set_type(req, "application/json");
    if (err != ESP_OK) {
        httpd_resp_sendstr(req, "{\"status\":\"error\"}");
        return ESP_OK;
    }
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix2: GET /api/onewire — состояние шин 1-Wire (DS18B20)
// ============================================
static esp_err_t onewire_api_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    cJSON_AddBoolToObject(root, "enabled", onewire_manager_is_running());

    cJSON *channels = cJSON_AddArrayToObject(root, "channels");
    for (int b = 0; b < OW_BUS_COUNT; b++) {
        cJSON *jc = cJSON_CreateObject();
        cJSON_AddNumberToObject(jc, "index", b);
        cJSON_AddNumberToObject(jc, "gpio", onewire_manager_get_gpio(b));
        int count = onewire_manager_get_device_count(b);
        cJSON_AddNumberToObject(jc, "count", count);

        cJSON *devices = cJSON_AddArrayToObject(jc, "devices");
        for (int d = 0; d < count; d++) {
            uint64_t addr = 0;
            float temp = 0.0f;
            bool valid = false;
            cJSON *jd = cJSON_CreateObject();
            if (onewire_manager_get_device(b, d, &addr, &temp, &valid)) {
                char addr_str[24];
                snprintf(addr_str, sizeof(addr_str), "%016llX", (unsigned long long)addr);
                cJSON_AddStringToObject(jd, "addr", addr_str);
                cJSON_AddNumberToObject(jd, "temp", (double)temp);
                cJSON_AddBoolToObject(jd, "valid", valid);
            } else {
                cJSON_AddStringToObject(jd, "addr", "-");
                cJSON_AddNumberToObject(jd, "temp", 0);
                cJSON_AddBoolToObject(jd, "valid", false);
            }
            cJSON_AddItemToArray(devices, jd);
        }
        cJSON_AddItemToArray(channels, jc);
    }

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

// Fix2: POST /api/onewire/scan — повторный поиск датчиков
static esp_err_t onewire_api_scan_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);
    if (!onewire_manager_is_running()) {
        httpd_resp_set_type(req, "application/json");
        httpd_resp_sendstr(req, "{\"error\":\"1-Wire module disabled\"}");
        return ESP_OK;
    }
    onewire_manager_rescan();
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// CORS
// ============================================
static esp_err_t options_handler(httpd_req_t *req) {
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, DELETE, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
}

// ============================================
// ЗАПУСК ВЕБ-СЕРВЕРА
// ============================================
static void reg(httpd_handle_t h, const char *uri, httpd_method_t m, esp_err_t (*hd)(httpd_req_t *), void *ctx) {
    httpd_uri_t u = { .uri = uri, .method = m, .handler = hd, .user_ctx = ctx };
    httpd_register_uri_handler(h, &u);
}

void webserver_start(void) {
    if (server != NULL) {
        ESP_LOGW(TAG, "Webserver already running");
        return;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.lru_purge_enable = true;
    config.max_uri_handlers = 40;   // Fix2: +/api/wifi +/api/modules +/api/channel_mqtt +/api/button_mqtt +/api/onewire +/api/onewire/scan
    config.stack_size = 8192;
    config.core_id = 0;

    if (httpd_start(&server, &config) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start webserver");
        return;
    }

    reg(server, "/",                        HTTP_GET,   root_get_handler, NULL);

    // ЭТАП 4: старые страницы -> разделы SPA
    reg(server, "/setup",                   HTTP_GET,   redirect_handler, (void *)"#settings");
    reg(server, "/settings",                HTTP_GET,   redirect_handler, (void *)"#settings");
    reg(server, "/automation",              HTTP_GET,   redirect_handler, (void *)"#automation");
    reg(server, "/rs485",                   HTTP_GET,   redirect_handler, (void *)"#rs485");   // Fix2: вкладка RS485

    // формы (ответы JSON)
    reg(server, "/setup",                   HTTP_POST,  setup_post_handler, NULL);
    reg(server, "/settings",                HTTP_POST,  settings_post_handler, NULL);
    reg(server, "/rs485",                   HTTP_POST,  rs485_post_handler, NULL);

    // автоматизация (API этапа 2)
    reg(server, "/api/automation",          HTTP_GET,   automation_api_get_handler, NULL);
    reg(server, "/api/automation",          HTTP_POST,  automation_api_post_handler, NULL);
    reg(server, "/api/automation/delete",   HTTP_DELETE, automation_api_delete_handler, NULL);

    // RS485 Modbus API
    reg(server, "/api/rs485/status",        HTTP_GET,   rs485_status_get_handler, NULL);
    reg(server, "/api/rs485/read",          HTTP_POST,  rs485_api_read_handler, NULL);
    reg(server, "/api/rs485/write",         HTTP_POST,  rs485_api_write_handler, NULL);

    // каналы
    reg(server, "/api/status",              HTTP_GET,   status_get_handler, NULL);
    reg(server, "/api/set",                 HTTP_POST,  set_post_handler, NULL);
    reg(server, "/api/set_all",             HTTP_POST,  set_all_post_handler, NULL);
    reg(server, "/api/toggle",              HTTP_POST,  toggle_post_handler, NULL);      // ЭТАП 4

    // ЭТАП 4: MQTT-настройки для формы, перезагрузка
    reg(server, "/api/mqtt",                HTTP_GET,   mqtt_api_get_handler, NULL);
    reg(server, "/api/system/reboot",       HTTP_POST,  reboot_post_handler, NULL);

    // ЭТАП 2: кнопки
    reg(server, "/api/buttons",             HTTP_GET,   buttons_api_get_handler, NULL);
    reg(server, "/api/buttons",             HTTP_POST,  buttons_api_post_handler, NULL);
    reg(server, "/api/buttons/reset",       HTTP_POST,  buttons_api_reset_handler, NULL);

    // ЭТАП 3: аналоговые входы
    reg(server, "/api/analog",              HTTP_GET,   analog_api_get_handler, NULL);
    reg(server, "/api/analog",              HTTP_POST,  analog_api_post_handler, NULL);
    reg(server, "/api/analog/calibrate",    HTTP_POST,  analog_api_calibrate_handler, NULL);

    // Fix2: модули, Wi-Fi, MQTT-иконки, 1-Wire
    reg(server, "/api/modules",             HTTP_GET,   modules_api_get_handler, NULL);
    reg(server, "/api/modules",             HTTP_POST,  modules_api_post_handler, NULL);
    reg(server, "/api/wifi",                HTTP_GET,   wifi_api_get_handler, NULL);
    reg(server, "/api/channel_mqtt",        HTTP_POST,  channel_mqtt_post_handler, NULL);
    reg(server, "/api/button_mqtt",         HTTP_POST,  button_mqtt_post_handler, NULL);
    reg(server, "/api/onewire",             HTTP_GET,   onewire_api_get_handler, NULL);
    reg(server, "/api/onewire/scan",        HTTP_POST,  onewire_api_scan_handler, NULL);

    reg(server, "/*",                       HTTP_OPTIONS, options_handler, NULL);

    ESP_LOGI(TAG, "Webserver started (SPA интерфейс, этап 4), порт %d", config.server_port);
}

void webserver_update_status(dm4_status_t *status) {
    g_status = status;
}

bool webserver_is_running(void) {
    return server != NULL;
}
