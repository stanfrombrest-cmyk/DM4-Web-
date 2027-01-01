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
#include <stdint.h>          // Fix10: intptr_t (ядро для CPU-зонда)
#include <sys/time.h>        // Fix24: settimeofday (запись RTC в системное время)
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "sdkconfig.h"      // Fix31: CONFIG_LWIP_MAX_SOCKETS (страховка пула сокетов)
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_heap_caps.h"   // Fix10: heap_caps_get_largest_free_block/total_size
#include "nvs.h"             // Fix10: nvs_get_stats (занято/свободно в NVS)
#include "esp_wifi.h"        // Fix10: esp_wifi_sta_get_ap_info (RSSI)
#include "driver/temperature_sensor.h"  // Fix10: температура чипа ESP32-S3
#include "esp_ota_ops.h"     // Fix34: OTA-обновление прошивки из веб-интерфейса
#include "esp_partition.h"   // Fix34: разделы flash (текущий/целевой OTA)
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
#include "autoblock.h"        // Fix22: функциональные блоки (/api/autoblock)
#include "rs485_manager.h"
#include "modules.h"          // <-- Fix2: флаги модулей RS485/1-WIRE + MQTT-иконки
#include "log_capture.h"      // <-- Fix5: веб-вкладка Log (перехват ESP_LOG)
#include "onewire_manager.h"  // <-- Fix2: 1-Wire DS18B20
#include "gpio_outputs.h"     // <-- Fix7: GPIO13/14/21 (выходы-реле)
#include "gpio_diag.h"        // <-- Fix43: самопроверка GPIO 13/14/21 + 47/48/17/40
#include "snapshot_manager.h" // <-- Fix8: вкладка «Сохранить» — образы NVS
#include "mdns_manager.h"    // <-- Fix11: mDNS (вкладка "mDNS", поиск устройств)
#include "net_sync.h"        // <-- Fix11: сетевые объекты (обмен между устройствами)
#include "time_manager.h"    // <-- Fix24: время (NTP / RTC DS3231), /api/time
#include "notify_manager.h"  // <-- Fix45: оповещения Telegram (/api/notify)

static const char *TAG = "WEBSERVER";
static httpd_handle_t server = NULL;
static dm4_status_t *g_status = NULL;

// DM4_FW_VERSION перенесена в webserver.h (Fix11) — используется и в mDNS TXT-записях.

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
/* Fix16: если форма сохранена через аварийный AP-портал (кнопка DL),
   после ответа устройство перезагружается — чтобы Ethernet/Wi-Fi/MQTT
   поднялись в правильном порядке и устройство вошло в настроенную сеть. */
static void portal_reboot_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(1500));
    esp_restart();
}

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
    if (wifi_portal_active()) {
        /* Fix16: сохранение через AP-портал — перезагрузка после ответа */
        httpd_resp_sendstr(req, "{\"status\":\"ok\",\"reboot\":true}");
        ESP_LOGW(TAG, "Fix16: Wi-Fi сохранён через AP-портал — перезагрузка через 1.5 с");
        if (xTaskCreate(portal_reboot_task, "portal_rbt", 2048, NULL, 1, NULL) != pdPASS) {
            vTaskDelay(pdMS_TO_TICKS(1500));
            esp_restart();
        }
    } else {
        httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    }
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
// Fix39: POST /api/ch_conf — настройки канала/выхода (окно шестерёнки):
//   {"kind":"ch","index":0,"ton":1.0,"toff":1.0,"boot":0}   — 4 канала ЦАП;
//   {"kind":"gpio","index":0,"ton":0,"toff":0,"boot":1}     — GPIO 13/14/21.
// ton/toff — время ПОЛНОГО хода 0->100 / 100->0, секунды (0..10, 0 = мгновенно;
// для «сухого контакта» не применяется — реле не умеет плавно);
// boot — что с выходом после перезагрузки: 0 = выключен, 1 = как до перезагрузки.
// ============================================
static esp_err_t ch_conf_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[160] = {0};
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

    cJSON *kind_j  = cJSON_GetObjectItem(root, "kind");
    cJSON *idx_j   = cJSON_GetObjectItem(root, "index");
    cJSON *ton_j   = cJSON_GetObjectItem(root, "ton");
    cJSON *toff_j  = cJSON_GetObjectItem(root, "toff");
    cJSON *boot_j  = cJSON_GetObjectItem(root, "boot");

    if (!cJSON_IsString(kind_j) || !cJSON_IsNumber(idx_j)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fields");
        return ESP_FAIL;
    }

    float ton  = (float)(cJSON_IsNumber(ton_j)  ? ton_j->valuedouble  : 0.0);
    float toff = (float)(cJSON_IsNumber(toff_j) ? toff_j->valuedouble : 0.0);
    int   boot = cJSON_IsNumber(boot_j) ? boot_j->valueint : 0;
    int   idx  = idx_j->valueint;

    esp_err_t err;
    if (strcmp(kind_j->valuestring, "ch") == 0) {
        if (idx < 0 || idx > 3) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad index");
            return ESP_FAIL;
        }
        err = channel_conf_set(idx, ton, toff, boot);
    } else if (strcmp(kind_j->valuestring, "gpio") == 0) {
        if (idx < 0 || idx >= GPIO_OUT_COUNT) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad index");
            return ESP_FAIL;
        }
        err = gpio_outputs_conf_set(idx, ton, toff, boot);
    } else {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad kind");
        return ESP_FAIL;
    }

    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    if (err != ESP_OK) {
        char msg[96];
        snprintf(msg, sizeof(msg), "{\"status\":\"error\",\"error\":\"%s\"}", esp_err_to_name(err));
        httpd_resp_sendstr(req, msg);
        return ESP_OK;
    }
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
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
            /* Fix17: публикуем «авторитетное» состояние ПО ЦЕЛИ канала —
               для движущегося (фейд) промежуточные значения в HA не уходят */
            if (g_status) {
                mqtt_manager_publish_channel_target(ch, channel_target_get(ch));
            }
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

    // Fix3: протокол шины (0=Modbus, 1=XYE/Midea). Поле может отсутствовать
    // (старые клиенты) — тогда сохраняем текущий протокол.
    form_field(buf, "proto", tmp, sizeof(tmp));
    if (tmp[0]) {
        cfg.proto = (atoi(tmp) == 1) ? RS485_PROTO_XYE : RS485_PROTO_MODBUS;
    }

    if (cfg.slave_address == 0 || cfg.slave_address > 247) {
        cfg.slave_address = 1;
    }
    if (cfg.timeout_ms < 10) cfg.timeout_ms = 10;

    esp_err_t err = rs485_set_config(&cfg);
    if (err != ESP_OK) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    /* Fix15: зелёная кнопка «Сохранить» (форма настроек сверху) сохраняет и
       список заданий «Master Modbus» + флаг автопродолжения чтения —
       после перезагрузки всё восстанавливается на свои места. */
    rs485_poll_cfg_save();
    rs485_entities_save();

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix34: СТАТУС ЗАГРУЗКИ КОНТРОЛЛЕРА
// app_main отмечает этапы (webserver_boot_stage), задача статуса раз в 500 мс
// вызывает webserver_boot_tick(): «инициализация завершена + есть IP» -> Готов.
// Бейдж в шапке интерфейса читает поля boot_ready / boot_stage из /api/status.
// (Блок объявлен ДО status_get_handler — обработчик использует переменные.)
// ============================================
static volatile bool s_boot_init_done = false;
static volatile bool s_boot_ready = false;
static char s_boot_stage[64] = "Инициализация...";

void webserver_boot_stage(const char *stage)
{
    if (!stage) return;
    strncpy(s_boot_stage, stage, sizeof(s_boot_stage) - 1);
    s_boot_stage[sizeof(s_boot_stage) - 1] = '\0';
    ESP_LOGI(TAG, "Загрузка: %s", stage);
}

void webserver_boot_init_done(void)
{
    s_boot_init_done = true;
    strncpy(s_boot_stage, "Инициализация завершена — жду IP (Wi-Fi/Ethernet)", sizeof(s_boot_stage) - 1);
    s_boot_stage[sizeof(s_boot_stage) - 1] = '\0';
}

void webserver_boot_tick(bool network_up)
{
    if (s_boot_ready || !s_boot_init_done) return;
    if (network_up) {
        s_boot_ready = true;
        strncpy(s_boot_stage, "Готов к работе", sizeof(s_boot_stage) - 1);
        s_boot_stage[sizeof(s_boot_stage) - 1] = '\0';
        ESP_LOGI(TAG, "Контроллер полностью загрузился и готов выполнять команды");
    }
}

bool webserver_is_boot_ready(void)
{
    return s_boot_ready;
}

// ============================================
// ОБРАБОТЧИК GET /api/status (ЭТАП 4: + eth/mqtt/uptime/heap/name/ver)
// ============================================
static esp_err_t status_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   /* HOTFIX: опрос раз в секунду — не заваливаем лог */

    if (g_status == NULL) {
        const char *json = "{\"brightness\":[0,0,0,0],\"analog\":[0,0,0,0],\"digital\":[false,false,false,false],\"ip\":\"0.0.0.0\",\"wifi\":false,\"eth\":false,\"mqtt\":false,\"uptime\":0,\"heap\":0,\"name\":\"DM4\",\"ver\":\"" DM4_FW_VERSION "\",\"boot_ready\":false,\"boot_stage\":\"Старт\"}";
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
    // Fix11: NET-иконки (публикация объектов в локальную сеть)
    cJSON *net_ch = cJSON_AddArrayToObject(root, "net_ch");
    for (int i = 0; i < 4; i++) {
        cJSON_AddItemToArray(net_ch, cJSON_CreateBool(modules_ch_net_enabled(i)));
    }
    cJSON *gpio_net = cJSON_AddArrayToObject(root, "gpio_net");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        cJSON_AddItemToArray(gpio_net, cJSON_CreateBool(modules_gpio_net_enabled(i)));
    }
    cJSON *ain_net = cJSON_AddArrayToObject(root, "ain_net");
    for (int i = 0; i < 4; i++) {
        cJSON_AddItemToArray(ain_net, cJSON_CreateBool(modules_ain_net_enabled(i)));
    }
    cJSON *btn_net = cJSON_AddArrayToObject(root, "btn_net");
    for (int i = 0; i < 4; i++) {
        cJSON_AddItemToArray(btn_net, cJSON_CreateBool(modules_btn_net_enabled(i)));
    }
    // Fix14: значки RS485 (строки в «Карте slave-регистров DM4»)
    cJSON *rs485_ch = cJSON_AddArrayToObject(root, "rs485_ch");
    for (int i = 0; i < 4; i++) {
        cJSON_AddItemToArray(rs485_ch, cJSON_CreateBool(modules_ch_rs_enabled(i)));
    }
    cJSON *rs485_gpio = cJSON_AddArrayToObject(root, "rs485_gpio");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        cJSON_AddItemToArray(rs485_gpio, cJSON_CreateBool(modules_gpio_rs_enabled(i)));
    }
    // Fix7: имена выходов (для вкладки "Выходы")
    cJSON *ch_names = cJSON_AddArrayToObject(root, "ch_names");
    for (int i = 0; i < 4; i++) {
        char nm[CH_NAME_MAX_LEN];
        modules_ch_name_get(i, nm, sizeof(nm));
        cJSON_AddItemToArray(ch_names, cJSON_CreateString(nm));
    }
    // Fix8: комментарии выходов (значок-блокнотик; пустая строка = серый значок)
    cJSON *ch_comments = cJSON_AddArrayToObject(root, "ch_comments");
    for (int i = 0; i < 4; i++) {
        char cm[MODULES_COMMENT_MAX_LEN];
        modules_ch_comment_get(i, cm, sizeof(cm));
        cJSON_AddItemToArray(ch_comments, cJSON_CreateString(cm));
    }
    // Fix9: комментарии GPIO-выходов (значок-блокнотик у GPIO13/14/21)
    cJSON *gpio_comments = cJSON_AddArrayToObject(root, "gpio_comments");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        char cm[MODULES_COMMENT_MAX_LEN];
        modules_gpio_comment_get(i, cm, sizeof(cm));
        cJSON_AddItemToArray(gpio_comments, cJSON_CreateString(cm));
    }
    // Fix7: GPIO-выходы 13/14/21 (состояние + флаг MQTT)
    cJSON *gpio_arr = cJSON_AddArrayToObject(root, "gpio");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        cJSON_AddItemToArray(gpio_arr, cJSON_CreateBool(gpio_outputs_get(i)));
    }
    // Fix26: канал на месте или удалён (для карточек «Выходы»)
    cJSON *gpio_pr = cJSON_AddArrayToObject(root, "gpio_present");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        cJSON_AddItemToArray(gpio_pr, cJSON_CreateBool(gpio_outputs_present(i)));
    }
    // Fix44: номера пинов выходов по индексам (для карточек «Выходы»):
    // [13,14,21,47,48,17,40]; для idx 3..6 present=false = пин у 1-Wire
    cJSON *gpio_pins = cJSON_AddArrayToObject(root, "gpio_pins");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        cJSON_AddItemToArray(gpio_pins, cJSON_CreateNumber(gpio_outputs_pin(i)));
    }
    // Fix25: режимы и настройки ШИМ GPIO-выходов (для вкладки «Выходы»)
    cJSON *gpio_mode_arr = cJSON_AddArrayToObject(root, "gpio_mode");
    cJSON *gpio_freq_arr = cJSON_AddArrayToObject(root, "gpio_freq");
    cJSON *gpio_bits_arr = cJSON_AddArrayToObject(root, "gpio_bits");
    cJSON *gpio_duty_arr = cJSON_AddArrayToObject(root, "gpio_duty");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        cJSON_AddItemToArray(gpio_mode_arr, cJSON_CreateNumber((int)gpio_outputs_mode(i)));
        cJSON_AddItemToArray(gpio_freq_arr, cJSON_CreateNumber(gpio_outputs_freq(i)));
        cJSON_AddItemToArray(gpio_bits_arr, cJSON_CreateNumber(gpio_outputs_bits(i)));
        cJSON_AddItemToArray(gpio_duty_arr, cJSON_CreateNumber(gpio_outputs_duty(i)));
    }
    cJSON *gpio_mq = cJSON_AddArrayToObject(root, "gpio_mqtt");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        cJSON_AddItemToArray(gpio_mq, cJSON_CreateBool(modules_gpio_mqtt_enabled(i)));
    }
    /* Fix39: переходы и поведение при перезагрузке — 4 канала ЦАП */
    cJSON *ch_ton = cJSON_AddArrayToObject(root, "ch_ton");
    cJSON *ch_toff = cJSON_AddArrayToObject(root, "ch_toff");
    cJSON *ch_boot = cJSON_AddArrayToObject(root, "ch_boot");
    for (int i = 0; i < 4; i++) {
        float ton = 0, toff = 0;
        int boot = 0;
        channel_conf_get(i, &ton, &toff, &boot);
        cJSON_AddItemToArray(ch_ton, cJSON_CreateNumber((double)ton));
        cJSON_AddItemToArray(ch_toff, cJSON_CreateNumber((double)toff));
        cJSON_AddItemToArray(ch_boot, cJSON_CreateNumber(boot));
    }
    /* Fix39: переходы и поведение при перезагрузке — GPIO-выходы */
    cJSON *gpio_ton = cJSON_AddArrayToObject(root, "gpio_ton");
    cJSON *gpio_toff = cJSON_AddArrayToObject(root, "gpio_toff");
    cJSON *gpio_boot = cJSON_AddArrayToObject(root, "gpio_boot");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        float ton = 0, toff = 0;
        int boot = 0;
        gpio_outputs_conf_get(i, &ton, &toff, &boot);
        cJSON_AddItemToArray(gpio_ton, cJSON_CreateNumber((double)ton));
        cJSON_AddItemToArray(gpio_toff, cJSON_CreateNumber((double)toff));
        cJSON_AddItemToArray(gpio_boot, cJSON_CreateNumber(boot));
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

    /* Fix34: индикатор готовности контроллера — бейдж «Загрузка…/Готов» в шапке.
       boot_ready = инициализация завершена И есть IP (Wi-Fi/Ethernet). */
    cJSON_AddBoolToObject(root, "boot_ready", s_boot_ready);
    cJSON_AddStringToObject(root, "boot_stage", s_boot_stage);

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
            /* Fix25: «Выключить всё» гасит и GPIO-выходы 13/14/21
               (в том числе ШИМ — яркость 0) */
            if (value == 0) {
                for (int i = 0; i < GPIO_OUT_COUNT; i++) {
                    gpio_outputs_set(i, false);
                    mqtt_manager_publish_gpio_state(i);
                }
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
            cJSON_AddNumberToObject(r, "on_delay", rule.on_delay);
            cJSON_AddNumberToObject(r, "off_delay", rule.off_delay);
            cJSON_AddNumberToObject(r, "branch_count", rule.branch_count);

            /* Fix13: ветки «ЕСЛИ→ТО» */
            cJSON *brs = cJSON_AddArrayToObject(r, "branches");
            uint8_t nb = rule.branch_count;
            if (nb < 1) nb = 1;
            if (nb > MAX_RULE_BRANCHES) nb = MAX_RULE_BRANCHES;
            for (uint8_t b = 0; b < nb; b++) {
                const automation_branch_t *br = &rule.branches[b];
                cJSON *o = cJSON_CreateObject();
                cJSON_AddNumberToObject(o, "sensor_type", br->sensor_type);
                cJSON_AddNumberToObject(o, "input_channel", br->input_channel);
                cJSON_AddNumberToObject(o, "btn_event", br->btn_event);
                cJSON_AddNumberToObject(o, "condition_type", br->condition_type);
                cJSON_AddNumberToObject(o, "min_value", br->min_value);
                cJSON_AddNumberToObject(o, "max_value", br->max_value);
                cJSON_AddNumberToObject(o, "hysteresis", br->hysteresis);
                cJSON_AddNumberToObject(o, "output_channel", br->output_channel);
                cJSON_AddNumberToObject(o, "action", br->action);
                cJSON_AddNumberToObject(o, "brightness", br->brightness);
                cJSON_AddNumberToObject(o, "pulse_ms", br->pulse_ms);   // Fix15
                cJSON_AddNumberToObject(o, "off_behavior", br->off_behavior);
                cJSON_AddNumberToObject(o, "days_mask", br->days_mask);       // Fix27
                cJSON_AddNumberToObject(o, "date_ymd", (double)br->date_ymd); // Fix27
                cJSON_AddNumberToObject(o, "target_kind", br->target_kind);   // Fix27
                cJSON_AddStringToObject(o, "out_id", br->out_id);             // Fix27
                cJSON_AddStringToObject(o, "net_id", br->net_id);
                cJSON_AddItemToArray(brs, o);
            }

            /* плоские поля ветки 0 — для совместимости со старыми клиентами */
            cJSON_AddNumberToObject(r, "sensor_type", rule.branches[0].sensor_type);
            cJSON_AddNumberToObject(r, "input_channel", rule.branches[0].input_channel);
            cJSON_AddNumberToObject(r, "condition_type", rule.branches[0].condition_type);
            cJSON_AddNumberToObject(r, "min_value", rule.branches[0].min_value);
            cJSON_AddNumberToObject(r, "max_value", rule.branches[0].max_value);
            cJSON_AddNumberToObject(r, "hysteresis", rule.branches[0].hysteresis);
            cJSON_AddNumberToObject(r, "output_channel", rule.branches[0].output_channel);
            cJSON_AddNumberToObject(r, "action", rule.branches[0].action);
            cJSON_AddNumberToObject(r, "brightness", rule.branches[0].brightness);
            cJSON_AddNumberToObject(r, "btn_event", rule.branches[0].btn_event);
            cJSON_AddStringToObject(r, "net_id", rule.branches[0].net_id);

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

    /* Fix13: правило с ветками может превышать 512 байт — читаем до 3 КБ
       (Fix27: + дни/дата/цель «ТО» в каждой ветке) */
    int total = (int)req->content_len;
    if (total <= 0 || total > 3072) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body size");
        return ESP_FAIL;
    }
    char buf[3072];
    int received = 0;
    while (received < total) {
        int ret = httpd_req_recv(req, buf + received, total - received);
        if (ret <= 0) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
            return ESP_FAIL;
        }
        received += ret;
    }
    buf[received] = '\0';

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
    item = cJSON_GetObjectItem(root, "off_delay"); if (item && cJSON_IsNumber(item)) rule.off_delay = (uint16_t)item->valueint;
    item = cJSON_GetObjectItem(root, "on_delay");  if (item && cJSON_IsNumber(item)) rule.on_delay = (uint16_t)item->valueint;

    /* Fix13: ветки «ЕСЛИ→ТО». Если веток нет — собрать ветку 0 из плоских
       полей (обратная совместимость со старыми клиентами). */
    cJSON *brs = cJSON_GetObjectItem(root, "branches");
    if (brs && cJSON_IsArray(brs)) {
        int nb = cJSON_GetArraySize(brs);
        if (nb > MAX_RULE_BRANCHES) nb = MAX_RULE_BRANCHES;
        if (nb < 1) nb = 1;
        rule.branch_count = (uint8_t)nb;
        for (int b = 0; b < nb; b++) {
            cJSON *bi = cJSON_GetArrayItem(brs, b);
            if (!bi) continue;
            automation_branch_t *br = &rule.branches[b];
            memset(br, 0, sizeof(*br));
            item = cJSON_GetObjectItem(bi, "sensor_type");    if (item && cJSON_IsNumber(item)) br->sensor_type = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(bi, "input_channel");  if (item && cJSON_IsNumber(item)) br->input_channel = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(bi, "btn_event");      if (item && cJSON_IsNumber(item)) br->btn_event = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(bi, "condition_type"); if (item && cJSON_IsNumber(item)) br->condition_type = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(bi, "min_value");      if (item && cJSON_IsNumber(item)) br->min_value = (float)item->valuedouble;
            item = cJSON_GetObjectItem(bi, "max_value");      if (item && cJSON_IsNumber(item)) br->max_value = (float)item->valuedouble;
            item = cJSON_GetObjectItem(bi, "hysteresis");     if (item && cJSON_IsNumber(item)) br->hysteresis = (float)item->valuedouble;
            item = cJSON_GetObjectItem(bi, "output_channel"); if (item && cJSON_IsNumber(item)) br->output_channel = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(bi, "action");         if (item && cJSON_IsNumber(item)) br->action = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(bi, "brightness");     if (item && cJSON_IsNumber(item)) br->brightness = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(bi, "pulse_ms");       if (item && cJSON_IsNumber(item)) br->pulse_ms = (uint16_t)item->valueint;   // Fix15: импульс
            item = cJSON_GetObjectItem(bi, "off_behavior");   if (item && cJSON_IsNumber(item)) {
                br->off_behavior = (item->valueint == 1) ? RULE_OFF_NOTHING : RULE_OFF_TURN_OFF;
            }
            /* Fix27: дни недели, дата «Точного времени» и цель «ТО» */
            item = cJSON_GetObjectItem(bi, "days_mask");
            if (item && cJSON_IsNumber(item)) br->days_mask = (uint8_t)(item->valueint & 0x7F);
            item = cJSON_GetObjectItem(bi, "date_ymd");
            if (item && cJSON_IsNumber(item) && item->valuedouble > 0) br->date_ymd = (uint32_t)item->valuedouble;
            item = cJSON_GetObjectItem(bi, "target_kind");
            if (item && cJSON_IsNumber(item)) {
                int tk = item->valueint;
                br->target_kind = (tk == TARGET_NET || tk == TARGET_LOCAL_GPIO) ? (uint8_t)tk : TARGET_LOCAL_CH;
            }
            item = cJSON_GetObjectItem(bi, "out_id");
            if (item && cJSON_IsString(item) && item->valuestring) {
                strncpy(br->out_id, item->valuestring, sizeof(br->out_id) - 1);
                br->out_id[sizeof(br->out_id) - 1] = '\0';
            }
            /* сетевая цель без ID — откат на локальный канал */
            if (br->target_kind == TARGET_NET && br->out_id[0] == '\0') br->target_kind = TARGET_LOCAL_CH;
            item = cJSON_GetObjectItem(bi, "net_id");
            if (item && cJSON_IsString(item) && item->valuestring) {
                strncpy(br->net_id, item->valuestring, sizeof(br->net_id) - 1);
                br->net_id[sizeof(br->net_id) - 1] = '\0';
            }
        }
    } else {
        cJSON *flat = root;
        automation_branch_t *br = &rule.branches[0];
        item = cJSON_GetObjectItem(flat, "sensor_type"); if (item && cJSON_IsNumber(item)) br->sensor_type = item->valueint;
        item = cJSON_GetObjectItem(flat, "input_channel"); if (item && cJSON_IsNumber(item)) br->input_channel = item->valueint;
        item = cJSON_GetObjectItem(flat, "condition_type"); if (item && cJSON_IsNumber(item)) br->condition_type = item->valueint;
        item = cJSON_GetObjectItem(flat, "min_value"); if (item && cJSON_IsNumber(item)) br->min_value = item->valuedouble;
        item = cJSON_GetObjectItem(flat, "max_value"); if (item && cJSON_IsNumber(item)) br->max_value = item->valuedouble;
        item = cJSON_GetObjectItem(flat, "hysteresis"); if (item && cJSON_IsNumber(item)) br->hysteresis = item->valuedouble;
        item = cJSON_GetObjectItem(flat, "output_channel"); if (item && cJSON_IsNumber(item)) br->output_channel = item->valueint;
        item = cJSON_GetObjectItem(flat, "action"); if (item && cJSON_IsNumber(item)) br->action = item->valueint;
        item = cJSON_GetObjectItem(flat, "brightness"); if (item && cJSON_IsNumber(item)) br->brightness = item->valueint;
        item = cJSON_GetObjectItem(flat, "pulse_ms"); if (item && cJSON_IsNumber(item)) br->pulse_ms = (uint16_t)item->valueint;   // Fix15
        item = cJSON_GetObjectItem(flat, "btn_event"); if (item && cJSON_IsNumber(item)) br->btn_event = item->valueint;
        item = cJSON_GetObjectItem(flat, "net_id");
        if (item && cJSON_IsString(item) && item->valuestring) {
            strncpy(br->net_id, item->valuestring, sizeof(br->net_id) - 1);
            br->net_id[sizeof(br->net_id) - 1] = '\0';
        }
        br->off_behavior = RULE_OFF_TURN_OFF;
        rule.branch_count = 1;
    }

    // Fix9: допустимые типы источника: 0=AIN, 1=Temp, 2=кнопка, 3=Modbus-объект
    // Fix11: 4=сетевой объект (свои NET + объекты соседей по mDNS)
    // Fix22: 5=функциональный блок (индекс блока в input_channel)
    // Fix24: 6=время суток (минуты от 00:00 в min/max)
    for (int b = 0; b < rule.branch_count; b++) {
        if (rule.branches[b].sensor_type < 0 || rule.branches[b].sensor_type > 6) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad sensor_type");
            return ESP_FAIL;
        }
    }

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
// Fix22: ФУНКЦИОНАЛЬНЫЕ БЛОКИ (UDFB)
// GET    /api/autoblock          — список блоков + состояние каждого
// POST   /api/autoblock          — добавить (id=-1) / обновить (id>=0)
// DELETE /api/autoblock/delete   — удалить блок по индексу
// ============================================
static esp_err_t autoblock_api_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   /* периодический опрос */

    cJSON *root = cJSON_CreateObject();
    cJSON *arr = cJSON_AddArrayToObject(root, "blocks");

    uint8_t count = autoblock_get_count();
    for (uint8_t i = 0; i < count; i++) {
        autoblock_t b;
        autoblock_state_t st;
        if (!autoblock_get(i, &b)) continue;
        autoblock_get_state(i, &st);

        cJSON *o = cJSON_CreateObject();
        /* id = индекс в массиве (как у правил automation: GET возвращает
           позицию, POST принимает её же; стабильный b.id остаётся внутри) */
        cJSON_AddNumberToObject(o, "id", i);
        cJSON_AddStringToObject(o, "name", b.name);
        cJSON_AddBoolToObject(o, "enabled", b.enabled);
        cJSON_AddNumberToObject(o, "logic", b.logic);
        cJSON_AddNumberToObject(o, "min_on_s", b.min_on_s);
        cJSON_AddNumberToObject(o, "param_count", b.param_count);

        /* Fix23: «ТОГДА» — действие блока (для редактора и списка) */
        cJSON_AddNumberToObject(o, "action_type", b.action_type);
        cJSON_AddNumberToObject(o, "action_target", b.action_target);      // Fix27
        cJSON_AddStringToObject(o, "action_out_id", b.action_out_id);      // Fix27
        cJSON_AddNumberToObject(o, "action_channel", b.action_channel);
        cJSON_AddNumberToObject(o, "action_brightness", b.action_brightness);
        cJSON_AddNumberToObject(o, "action_pulse_ms", b.action_pulse_ms);
        cJSON_AddNumberToObject(o, "action_off_behavior", b.action_off_behavior);

        cJSON *ps = cJSON_AddArrayToObject(o, "params");
        for (uint8_t p = 0; p < b.param_count; p++) {
            const autoblock_param_t *pa = &b.params[p];
            cJSON *q = cJSON_CreateObject();
            cJSON_AddNumberToObject(q, "sensor_type", pa->sensor_type);
            cJSON_AddNumberToObject(q, "input_channel", pa->input_channel);
            cJSON_AddStringToObject(q, "net_id", pa->net_id);
            cJSON_AddNumberToObject(q, "condition_type", pa->condition_type);
            cJSON_AddNumberToObject(q, "min_value", pa->min_value);
            cJSON_AddNumberToObject(q, "max_value", pa->max_value);
            cJSON_AddNumberToObject(q, "hysteresis", pa->hysteresis);
            cJSON_AddNumberToObject(q, "days_mask", pa->days_mask);       // Fix27
            cJSON_AddNumberToObject(q, "date_ymd", (double)pa->date_ymd); // Fix27
            cJSON_AddItemToArray(ps, q);
        }

        /* состояние для UI */
        cJSON_AddBoolToObject(o, "result", st.result);
        cJSON *met = cJSON_AddArrayToObject(o, "param_met");
        cJSON *vals = cJSON_AddArrayToObject(o, "reading");
        for (uint8_t p = 0; p < b.param_count; p++) {
            cJSON_AddItemToArray(met, cJSON_CreateBool(st.param_met[p]));
            cJSON_AddItemToArray(vals, cJSON_CreateNumber(st.reading[p]));
        }
        cJSON_AddItemToArray(arr, o);
    }

    char *json = cJSON_Print(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    free(json);
    cJSON_Delete(root);
    return ESP_OK;
}

static esp_err_t autoblock_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    /* Fix27: + дни/дата в условиях и цель «ТОГДА» — запас до 3 КБ */
    if (req->content_len <= 0 || req->content_len > 3072) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body size");
        return ESP_FAIL;
    }
    char buf[3072];
    int received = 0;
    int total = (int)req->content_len;
    while (received < total) {
        int ret = httpd_req_recv(req, buf + received, total - received);
        if (ret <= 0) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
            return ESP_FAIL;
        }
        received += ret;
    }
    buf[received] = '\0';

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

    autoblock_t b = {0};
    cJSON *item;
    item = cJSON_GetObjectItem(root, "name");
    if (item && cJSON_IsString(item) && item->valuestring) {
        strncpy(b.name, item->valuestring, sizeof(b.name) - 1);
    }
    item = cJSON_GetObjectItem(root, "enabled"); if (item && cJSON_IsBool(item)) b.enabled = cJSON_IsTrue(item);
    item = cJSON_GetObjectItem(root, "logic");   if (item && cJSON_IsNumber(item)) b.logic = (item->valueint == 1) ? 1 : 0;
    item = cJSON_GetObjectItem(root, "min_on_s");if (item && cJSON_IsNumber(item)) b.min_on_s = (uint16_t)item->valueint;

    /* Fix23: «ТОГДА» — действие. По умолчанию (старый клиент / поле не
       передано) — действия нет, блок остаётся только источником КОГДА. */
    b.action_type = AUTOBLOCK_ACTION_NONE;
    item = cJSON_GetObjectItem(root, "action_type");
    if (item && cJSON_IsNumber(item)) {
        int at = item->valueint;
        if (at >= AUTOBLOCK_ACTION_NONE && at <= 4) b.action_type = (int8_t)at;
    }
    item = cJSON_GetObjectItem(root, "action_channel");      if (item && cJSON_IsNumber(item)) b.action_channel = (uint8_t)item->valueint;
    /* Fix27: цель действия «ТОГДА» (0=CH, 1=сетевой объект, 2=GPIO-реле) */
    b.action_target = TARGET_LOCAL_CH;
    item = cJSON_GetObjectItem(root, "action_target");
    if (item && cJSON_IsNumber(item)) {
        int tk = item->valueint;
        b.action_target = (tk == TARGET_NET || tk == TARGET_LOCAL_GPIO) ? (uint8_t)tk : TARGET_LOCAL_CH;
    }
    item = cJSON_GetObjectItem(root, "action_out_id");
    if (item && cJSON_IsString(item) && item->valuestring) {
        strncpy(b.action_out_id, item->valuestring, sizeof(b.action_out_id) - 1);
        b.action_out_id[sizeof(b.action_out_id) - 1] = '\0';
    }
    if (b.action_target == TARGET_NET && b.action_out_id[0] == '\0') b.action_target = TARGET_LOCAL_CH;
    item = cJSON_GetObjectItem(root, "action_brightness");   if (item && cJSON_IsNumber(item)) b.action_brightness = (uint8_t)item->valueint;
    item = cJSON_GetObjectItem(root, "action_pulse_ms");     if (item && cJSON_IsNumber(item)) b.action_pulse_ms = (uint16_t)item->valueint;
    item = cJSON_GetObjectItem(root, "action_off_behavior"); if (item && cJSON_IsNumber(item)) b.action_off_behavior = (item->valueint == 1) ? 1 : 0;
    /* валидация действия */
    if (b.action_type >= 0) {
        if (b.action_target == TARGET_LOCAL_CH && b.action_channel > 3) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad action_channel");
            return ESP_FAIL;
        }
        if (b.action_target == TARGET_LOCAL_GPIO && b.action_channel >= GPIO_OUT_COUNT) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad gpio index");
            return ESP_FAIL;
        }
        if (b.action_brightness > 100) b.action_brightness = 100;
        if (b.action_pulse_ms == 0) b.action_pulse_ms = 10;
        if (b.action_off_behavior > 1) b.action_off_behavior = 1;
    }

    cJSON *ps = cJSON_GetObjectItem(root, "params");
    if (ps && cJSON_IsArray(ps)) {
        int np = cJSON_GetArraySize(ps);
        if (np > MAX_BLOCK_PARAMS) np = MAX_BLOCK_PARAMS;
        b.param_count = (uint8_t)np;
        for (int p = 0; p < np; p++) {
            cJSON *pi = cJSON_GetArrayItem(ps, p);
            if (!pi) continue;
            autoblock_param_t *pa = &b.params[p];
            memset(pa, 0, sizeof(*pa));
            item = cJSON_GetObjectItem(pi, "sensor_type");    if (item && cJSON_IsNumber(item)) pa->sensor_type = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(pi, "input_channel");  if (item && cJSON_IsNumber(item)) pa->input_channel = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(pi, "condition_type"); if (item && cJSON_IsNumber(item)) pa->condition_type = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(pi, "min_value");      if (item && cJSON_IsNumber(item)) pa->min_value = (float)item->valuedouble;
            item = cJSON_GetObjectItem(pi, "max_value");      if (item && cJSON_IsNumber(item)) pa->max_value = (float)item->valuedouble;
            item = cJSON_GetObjectItem(pi, "hysteresis");     if (item && cJSON_IsNumber(item)) pa->hysteresis = (float)item->valuedouble;
            item = cJSON_GetObjectItem(pi, "net_id");
            if (item && cJSON_IsString(item) && item->valuestring) {
                strncpy(pa->net_id, item->valuestring, sizeof(pa->net_id) - 1);
                pa->net_id[sizeof(pa->net_id) - 1] = '\0';
            }
            /* Fix27: дни недели / дата «Точного времени» */
            item = cJSON_GetObjectItem(pi, "days_mask");
            if (item && cJSON_IsNumber(item)) pa->days_mask = (uint8_t)(item->valueint & 0x7F);
            item = cJSON_GetObjectItem(pi, "date_ymd");
            if (item && cJSON_IsNumber(item) && item->valuedouble > 0) pa->date_ymd = (uint32_t)item->valuedouble;
            /* Fix22: в блоках допускаются AIN(0)/Modbus(3)/сеть(4);
               Fix24: + время суток (6) */
            if (pa->sensor_type != SENSOR_TYPE_MOTION &&
                pa->sensor_type != SENSOR_TYPE_MODBUS &&
                pa->sensor_type != SENSOR_TYPE_NETOBJ &&
                pa->sensor_type != SENSOR_TYPE_TIME) {
                cJSON_Delete(root);
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad param sensor_type");
                return ESP_FAIL;
            }
            /* Fix27: для времени разрешено и «Точное время» (6) */
            if (pa->condition_type > CONDITION_EXACT_TIME ||
                (pa->sensor_type != SENSOR_TYPE_TIME && pa->condition_type > CONDITION_DELTA)) {
                cJSON_Delete(root);
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad param condition_type");
                return ESP_FAIL;
            }
        }
    } else {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing params");
        return ESP_FAIL;
    }
    if (b.param_count < 1) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty block");
        return ESP_FAIL;
    }

    if (id == -1) {
        uint8_t new_idx = 0;
        if (!autoblock_add(&b, &new_idx)) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Max blocks reached");
            return ESP_FAIL;
        }
    } else {
        if (id < 0 || id >= autoblock_get_count() || !autoblock_update((uint8_t)id, &b)) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid block id");
            return ESP_FAIL;
        }
    }

    cJSON_Delete(root);
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

static esp_err_t autoblock_api_delete_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> DELETE %s", req->uri);

    char query[64] = {0};
    httpd_req_get_url_query_str(req, query, sizeof(query));

    char id_str[8] = {0};
    if (httpd_query_key_value(query, "id", id_str, sizeof(id_str)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing id");
        return ESP_FAIL;
    }

    int id = atoi(id_str);
    if (id < 0 || id >= MAX_AUTO_BLOCKS) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid id");
        return ESP_FAIL;
    }

    if (!autoblock_delete((uint8_t)id)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Block not found");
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

    char json[320];
    snprintf(json, sizeof(json),
             "{\"enabled\":%s,\"mode\":%d,\"baud\":%lu,\"addr\":%u,\"timeout\":%u,\"proto\":%d,\"frames\":%lu,\"errors\":%lu"
             ",\"rx\":%lu,\"tx\":%lu}",
             rs485_is_initialized() ? "true" : "false",
             cfg.mode, (unsigned long)cfg.baud_rate, (unsigned)cfg.slave_address,
             (unsigned)cfg.timeout_ms, (int)cfg.proto,
             (unsigned long)rs485_get_frame_count(), (unsigned long)rs485_get_error_count(),
             (unsigned long)rs485_get_rx_total(), (unsigned long)rs485_get_tx_total());

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    return ESP_OK;
}

// Fix7: POST /api/rs485/read — чтение любого типа регистров.
// {"slave":1,"fc":3,"reg":0,"count":4}
// fc: 1=Coils, 2=Discrete Inputs, 3=Holding Registers, 4=Input Registers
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
    cJSON *fc_obj    = cJSON_GetObjectItem(root, "fc");

    if (!cJSON_IsNumber(slave_obj) || !cJSON_IsNumber(reg_obj) || !cJSON_IsNumber(count_obj)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing fields");
        return ESP_FAIL;
    }

    uint8_t slave = (uint8_t)slave_obj->valueint;
    uint16_t reg = (uint16_t)reg_obj->valueint;
    uint16_t count = (uint16_t)count_obj->valueint;
    uint8_t fc = (cJSON_IsNumber(fc_obj) && fc_obj->valueint >= 1 && fc_obj->valueint <= 4)
                 ? (uint8_t)fc_obj->valueint : 3;

    if (fc >= 3 && count > 125) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Count too high (max 125)");
        return ESP_FAIL;
    }
    if (fc < 3 && count > 2000) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Count too high (max 2000)");
        return ESP_FAIL;
    }

    uint16_t values[2000];
    esp_err_t err = rs485_master_read(slave, fc, reg, count, values);
    if (err != ESP_OK) {
        cJSON_Delete(root);
        httpd_resp_set_type(req, "application/json");
        if (err == ESP_ERR_TIMEOUT) {
            httpd_resp_sendstr(req, "{\"error\":\"timeout\",\"hint\":\"Устройство не ответило. Проверьте подключение A/B/GND, адрес и скорость устройства.\"}");
        } else if (err == ESP_ERR_INVALID_CRC) {
            httpd_resp_sendstr(req, "{\"error\":\"crc\",\"hint\":\"Ответ пришёл с битым CRC: помехи на линии или неверная скорость.\"}");
        } else {
            httpd_resp_sendstr(req, "{\"error\":\"read failed\",\"hint\":\"Некорректный ответ устройства (длина/функция).\"}");
        }
        return ESP_OK;
    }

    cJSON *resp = cJSON_CreateObject();
    cJSON *arr = cJSON_AddArrayToObject(resp, "values");
    for (uint16_t i = 0; i < count; i++) {
        cJSON_AddItemToArray(arr, cJSON_CreateNumber(values[i]));
    }
    cJSON_AddNumberToObject(resp, "fc", fc);
    cJSON_AddNumberToObject(resp, "reg", reg);

    char *json = cJSON_Print(resp);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    free(json);
    cJSON_Delete(resp);
    cJSON_Delete(root);
    return ESP_OK;
}

// POST /api/rs485/write — запись в Coil (fc=5) или Holding Register (fc=6)
// {"slave":1,"fc":6,"reg":0,"value":500}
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
    cJSON *fc_obj    = cJSON_GetObjectItem(root, "fc");

    if (!cJSON_IsNumber(slave_obj) || !cJSON_IsNumber(reg_obj) || !cJSON_IsNumber(value_obj)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing fields");
        return ESP_FAIL;
    }

    uint8_t slave = (uint8_t)slave_obj->valueint;
    uint16_t reg = (uint16_t)reg_obj->valueint;
    uint16_t value = (uint16_t)value_obj->valueint;
    uint8_t fc = (cJSON_IsNumber(fc_obj) && fc_obj->valueint == 5) ? 5 : 6;

    esp_err_t err = rs485_master_write(slave, fc, reg, value);
    if (err != ESP_OK) {
        cJSON_Delete(root);
        httpd_resp_set_type(req, "application/json");
        if (err == ESP_ERR_TIMEOUT) {
            httpd_resp_sendstr(req, "{\"error\":\"timeout\",\"hint\":\"Нет ответа устройства. Проверьте A/B/GND, адрес и скорость.\"}");
        } else {
            httpd_resp_sendstr(req, "{\"error\":\"write failed\",\"hint\":\"Некорректный ответ устройства.\"}");
        }
        return ESP_OK;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    cJSON_Delete(root);
    return ESP_OK;
}

// ============================================
// Fix7: POST /api/channel_name — переименование выхода
// {"channel":0,"name":"Кухня"} — имя попадает в Home Assistant (дискавери)
// ============================================
static esp_err_t channel_name_post_handler(httpd_req_t *req) {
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

    cJSON *ch_j = cJSON_GetObjectItem(root, "channel");
    cJSON *nm_j = cJSON_GetObjectItem(root, "name");
    if (!cJSON_IsNumber(ch_j) || ch_j->valueint < 0 || ch_j->valueint > 3 || !cJSON_IsString(nm_j)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fields");
        return ESP_FAIL;
    }

    int ch = ch_j->valueint;
    modules_ch_name_set(ch, nm_j->valuestring);

    // имя попадает в friendly_name дискавери — обновляем, если включено
    if (modules_ch_mqtt_enabled(ch) && mqtt_manager_is_connected()) {
        mqtt_manager_publish_channel_discovery(ch);
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix7: POST /api/gpio — GPIO13/14/21 (выходы-реле)
// Fix25: + режим «сухой контакт / ШИМ», частота, разрешение, яркость:
// {"pin":0,"state":true}                  — включить/выключить
// {"pin":0,"mqtt":true}                   — значок MQTT
// {"pin":0,"mode":1,"freq":1000,"bits":10} — режим и настройки ШИМ
// {"pin":0,"duty":50}                     — яркость ШИМ, % (0 = выкл)
// Ошибки конфигурации (несовместимая частота/разрешение) возвращаются
// как {"status":"error","error":"..."} — текст показывается в интерфейсе.
// ============================================
static esp_err_t gpio_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[256] = {0};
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

    cJSON *pin_j = cJSON_GetObjectItem(root, "pin");
    if (!cJSON_IsNumber(pin_j) || pin_j->valueint < 0 || pin_j->valueint >= GPIO_OUT_COUNT) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad pin");
        return ESP_FAIL;
    }
    int pin = pin_j->valueint;

    /* --- Fix26: удалить канал («Удалить») или вернуть («Вернуть выход») --- */
    cJSON *act_j = cJSON_GetObjectItem(root, "action");
    if (cJSON_IsString(act_j) && act_j->valuestring) {
        if (strcmp(act_j->valuestring, "delete") == 0) {
            gpio_outputs_remove(pin);
            /* сущность Home Assistant снимается с брокера независимо от
               текущего значка MQTT — publish шлёт пустой config (retain) */
            mqtt_manager_remove_gpio_discovery(pin);
            cJSON_Delete(root);
            httpd_resp_set_type(req, "application/json");
            httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
            return ESP_OK;
        }
        if (strcmp(act_j->valuestring, "restore") == 0) {
            gpio_outputs_restore(pin);
            if (modules_gpio_mqtt_enabled(pin) && mqtt_manager_is_connected()) {
                mqtt_manager_publish_gpio_discovery(pin);
                mqtt_manager_publish_gpio_state(pin);
            }
            cJSON_Delete(root);
            httpd_resp_set_type(req, "application/json");
            httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
            return ESP_OK;
        }
        cJSON_Delete(root);
        httpd_resp_set_type(req, "application/json");
        httpd_resp_sendstr(req, "{\"status\":\"error\",\"error\":\"Неизвестное действие\"}");
        return ESP_OK;
    }

    /* --- Fix25: режим / частота / разрешение ШИМ --- */
    cJSON *mode_j = cJSON_GetObjectItem(root, "mode");
    cJSON *freq_j = cJSON_GetObjectItem(root, "freq");
    cJSON *bits_j = cJSON_GetObjectItem(root, "bits");
    if (cJSON_IsNumber(mode_j) || cJSON_IsNumber(freq_j) || cJSON_IsNumber(bits_j)) {
        gpio_out_mode_t new_mode = gpio_outputs_mode(pin);
        int new_freq = gpio_outputs_freq(pin);
        int new_bits = gpio_outputs_bits(pin);
        if (cJSON_IsNumber(mode_j)) {
            int m = mode_j->valueint;
            if (m != GPIO_OUT_MODE_DRY && m != GPIO_OUT_MODE_PWM) m = GPIO_OUT_MODE_DRY;
            new_mode = (gpio_out_mode_t)m;
        }
        if (cJSON_IsNumber(freq_j) && freq_j->valueint > 0) new_freq = freq_j->valueint;
        if (cJSON_IsNumber(bits_j) && bits_j->valueint > 0) new_bits = bits_j->valueint;

        /* проверка пары «частота + разрешение» для LEDC до троганья железа */
        int max_freq = 0;
        if (!gpio_outputs_freq_bits_ok(new_freq, new_bits, &max_freq)) {
            char emsg[128];
            if (new_freq < 1 || new_freq > GPIO_PWM_FREQ_MAX_HZ) {
                snprintf(emsg, sizeof(emsg),
                         "Частота должна быть от 1 до %d Гц", GPIO_PWM_FREQ_MAX_HZ);
            } else if (new_bits < 1 || new_bits > GPIO_PWM_BITS_MAX) {
                snprintf(emsg, sizeof(emsg),
                         "Разрешение — от 1 до %d бит", GPIO_PWM_BITS_MAX);
            } else {
                snprintf(emsg, sizeof(emsg),
                         "Частота %d Гц несовместима с разрешением %d бит (максимум %d Гц)",
                         new_freq, new_bits, max_freq);
            }
            ESP_LOGW(TAG, "GPIO%d: %s", GPIO_OUT_PINS[pin], emsg);
            cJSON_Delete(root);
            httpd_resp_set_type(req, "application/json");
            char resp[192];
            snprintf(resp, sizeof(resp), "{\"status\":\"error\",\"error\":\"%s\"}", emsg);
            httpd_resp_sendstr(req, resp);
            return ESP_OK;
        }

        esp_err_t err = gpio_outputs_configure(pin, new_mode, new_freq, new_bits);
        if (err != ESP_OK) {
            cJSON_Delete(root);
            httpd_resp_set_type(req, "application/json");
            /* Fix44: понятная причина для пина, занятого 1-Wire (present=false) */
            if (err == ESP_ERR_INVALID_STATE && gpio_outputs_is_shared(pin) && !gpio_outputs_present(pin)) {
                httpd_resp_sendstr(req, "{\"status\":\"error\",\"error\":\"Пин занят шиной 1-Wire — сначала «Переделать в выход»\"}");
            } else if (err == ESP_ERR_NO_MEM) {
                httpd_resp_sendstr(req, "{\"status\":\"error\",\"error\":\"Не хватило LEDC-таймера: независимых частот ШИМ не больше 4\"}");
            } else {
                httpd_resp_sendstr(req, "{\"status\":\"error\",\"error\":\"Не удалось применить настройки ШИМ\"}");
            }
            return ESP_OK;
        }
        /* Fix25: сменился режим — меняем сущность MQTT (switch <-> light) */
        if (modules_gpio_mqtt_enabled(pin) && mqtt_manager_is_connected()) {
            mqtt_manager_publish_gpio_discovery(pin);
        }
        mqtt_manager_publish_gpio_state(pin);
    }

    /* --- Fix25: яркость ШИМ, % (0 = выключить) --- */
    cJSON *duty_j = cJSON_GetObjectItem(root, "duty");
    if (cJSON_IsNumber(duty_j)) {
        int pct = duty_j->valueint;
        if (pct < 0) pct = 0;
        if (pct > 100) pct = 100;
        gpio_outputs_set_duty(pin, pct);
        mqtt_manager_publish_gpio_state(pin);
    }

    cJSON *mqtt_j = cJSON_GetObjectItem(root, "mqtt");
    if (cJSON_IsBool(mqtt_j)) {
        bool en = cJSON_IsTrue(mqtt_j);
        modules_gpio_mqtt_set(pin, en);
        if (mqtt_manager_is_connected()) {
            if (en) {
                mqtt_manager_publish_gpio_discovery(pin);
                mqtt_manager_publish_gpio_state(pin);
            } else {
                mqtt_manager_remove_gpio_discovery(pin);
            }
        }
    }

    // Fix14: значок RS485 — строка регистра в «Карте slave-регистров DM4»
    cJSON *rs_j = cJSON_GetObjectItem(root, "rs485");
    if (cJSON_IsBool(rs_j)) {
        modules_gpio_rs_set(pin, cJSON_IsTrue(rs_j));
    }

    cJSON *state_j = cJSON_GetObjectItem(root, "state");
    if (cJSON_IsBool(state_j)) {
        gpio_outputs_set(pin, cJSON_IsTrue(state_j));
        mqtt_manager_publish_gpio_state(pin);
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix43: GET /api/gpio/diag — самопроверка свободных GPIO
// (выходы 13/14/21 + клеммы 1-Wire 47/48/17/40). Блокирующе ~0.5 с:
// прошивка выдаёт уровни и читает пады обратно, вердикт по каждому пину.
// Ответ: {"rows":[{"pin":13,"kind":0,"idx":0,"present":true,"mode":"сухой контакт",
//         "pu":1,"pd":0,"drv_hi":1,"drv_lo":0,"ok":true,"verdict":"..."}, ...]}
// ============================================
static esp_err_t gpio_diag_get_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> GET %s (самопроверка GPIO)", req->uri);

    gpio_diag_row_t rows[GPIO_DIAG_ROWS_MAX];
    int count = 0;
    esp_err_t err = gpio_diag_run_all(rows, GPIO_DIAG_ROWS_MAX, &count);
    if (err != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "diag failed");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_CreateObject();
    cJSON *arr  = cJSON_AddArrayToObject(root, "rows");
    for (int i = 0; i < count; i++) {
        cJSON *it = cJSON_CreateObject();
        cJSON_AddNumberToObject(it, "pin",     rows[i].pin);
        cJSON_AddNumberToObject(it, "kind",    rows[i].kind);
        cJSON_AddNumberToObject(it, "idx",     rows[i].idx);
        cJSON_AddBoolToObject(it, "present",   rows[i].present);
        cJSON_AddStringToObject(it, "mode",    rows[i].mode_str ? rows[i].mode_str : "");
        cJSON_AddNumberToObject(it, "pu",      rows[i].pu);
        cJSON_AddNumberToObject(it, "pd",      rows[i].pd);
        cJSON_AddNumberToObject(it, "drv_hi",  rows[i].drv_hi);
        cJSON_AddNumberToObject(it, "drv_lo",  rows[i].drv_lo);
        cJSON_AddBoolToObject(it, "ok",        rows[i].ok);
        cJSON_AddStringToObject(it, "verdict", rows[i].verdict);
        cJSON_AddItemToArray(arr, it);
    }
    cJSON_AddBoolToObject(root, "status", true);

    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!json) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "json failed");
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json);
    cJSON_free(json);
    return ESP_OK;
}

// ============================================
// Fix9: POST /api/gpio_comment — комментарий GPIO-выхода (значок-блокнотик)
// {"pin":0..2, "comment":"текст"}
// ============================================
static esp_err_t gpio_comment_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[256] = {0};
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

    cJSON *pin_j = cJSON_GetObjectItem(root, "pin");
    if (!cJSON_IsNumber(pin_j) || pin_j->valueint < 0 || pin_j->valueint >= GPIO_OUT_COUNT) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad pin");
        return ESP_FAIL;
    }

    char comment[MODULES_COMMENT_MAX_LEN] = "";
    cJSON *cm_j = cJSON_GetObjectItem(root, "comment");
    if (cJSON_IsString(cm_j) && cm_j->valuestring) {
        strncpy(comment, cm_j->valuestring, sizeof(comment) - 1);
    }
    modules_gpio_comment_set(pin_j->valueint, comment);

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix7: POST /api/ow_dev — имя/комментарий/флаг MQTT датчика DS18B20
// {"bus":0,"dev":0,"name":"Гостиная"} и/или {"mqtt":true} и/или {"comment":"..."}
// Fix10: буфер расширен до 512 байт и приём тела переделан на цикл —
// имя + комментарий в UTF-8 (по 2 байта на кириллический символ) могли
// обрезать прежний 160-байтовый буфер до конца JSON (HTTP 400 «Invalid JSON»).
// Имя датчика хранится в NVS по адресу (Fix10: ключи теперь реально влезают
// в NVS — 13 символов base32 вместо 16 hex, см. modules.c).
// ============================================
static esp_err_t ow_dev_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[512] = {0};
    int total = 0;
    while (total < (int)sizeof(buf) - 1) {
        int ret = httpd_req_recv(req, buf + total, sizeof(buf) - 1 - total);
        if (ret < 0) {
            if (ret == HTTPD_SOCK_ERR_TIMEOUT) continue;
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
            return ESP_FAIL;
        }
        if (ret == 0) break;
        total += ret;
    }
    buf[total] = '\0';
    if (total <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *bus_j = cJSON_GetObjectItem(root, "bus");
    cJSON *dev_j = cJSON_GetObjectItem(root, "dev");
    if (!cJSON_IsNumber(bus_j) || !cJSON_IsNumber(dev_j) ||
        bus_j->valueint < 0 || bus_j->valueint >= OW_BUS_COUNT ||
        dev_j->valueint < 0 || dev_j->valueint >= OW_MAX_DEVICES_PER_BUS) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fields");
        return ESP_FAIL;
    }

    uint64_t addr = 0;
    float temp;
    bool valid;
    if (!onewire_manager_get_device(bus_j->valueint, dev_j->valueint, &addr, &temp, &valid) || addr == 0) {
        cJSON_Delete(root);
        httpd_resp_set_type(req, "application/json");
        httpd_resp_sendstr(req, "{\"error\":\"device not found\"}");
        return ESP_OK;
    }

    bool need_refresh = false;

    cJSON *nm_j = cJSON_GetObjectItem(root, "name");
    if (cJSON_IsString(nm_j) && nm_j->valuestring) {
        char nm[32];   // та же длина, что и буфер имени в GET /api/onewire
        strncpy(nm, nm_j->valuestring, sizeof(nm) - 1);
        nm[sizeof(nm) - 1] = '\0';
        modules_ow_name_set(addr, nm);
        need_refresh = true;
    }
    // Fix10: комментарий датчика (значок-блокнотик рядом с MQTT)
    cJSON *cm_j = cJSON_GetObjectItem(root, "comment");
    if (cJSON_IsString(cm_j) && cm_j->valuestring) {
        char cm[MODULES_COMMENT_MAX_LEN];
        strncpy(cm, cm_j->valuestring, sizeof(cm) - 1);
        cm[sizeof(cm) - 1] = '\0';
        modules_ow_comment_set(addr, cm);
        need_refresh = true;
    }
    cJSON *mq_j = cJSON_GetObjectItem(root, "mqtt");
    if (cJSON_IsBool(mq_j)) {
        modules_ow_mqtt_set(addr, cJSON_IsTrue(mq_j));
        need_refresh = true;
    }
    // Fix14: значок RS485 — строка регистра в «Карте slave-регистров DM4»
    cJSON *rs_j = cJSON_GetObjectItem(root, "rs485");
    if (cJSON_IsBool(rs_j)) {
        modules_ow_rs_set(addr, cJSON_IsTrue(rs_j));
    }

    // обновляем дискавери этого датчика сразу
    if (need_refresh && mqtt_manager_is_connected()) {
        mqtt_manager_refresh_discovery();
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix8: POST /api/channel_comment — комментарий выхода (значок-блокнотик)
// {"channel":0..3, "comment":"текст"}
// ============================================
static esp_err_t channel_comment_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[256] = {0};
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
    if (!cJSON_IsNumber(ch_j) || ch_j->valueint < 0 || ch_j->valueint > 3) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad channel");
        return ESP_FAIL;
    }

    char comment[MODULES_COMMENT_MAX_LEN] = "";
    cJSON *cm_j = cJSON_GetObjectItem(root, "comment");
    if (cJSON_IsString(cm_j) && cm_j->valuestring) {
        strncpy(comment, cm_j->valuestring, sizeof(comment) - 1);
    }
    modules_ch_comment_set(ch_j->valueint, comment);

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix8: POST /api/ain_dev — имя / флаг MQTT / комментарий аналогового входа
// {"channel":0..3, "name":"Кухня", "mqtt":true, "comment":"..."}
// ============================================
static esp_err_t ain_dev_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[320] = {0};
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
    if (!cJSON_IsNumber(ch_j) || ch_j->valueint < 0 || ch_j->valueint > 3) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad channel");
        return ESP_FAIL;
    }
    int ch = ch_j->valueint;

    cJSON *nm_j = cJSON_GetObjectItem(root, "name");
    if (cJSON_IsString(nm_j)) {
        modules_ain_name_set(ch, nm_j->valuestring);
    }

    cJSON *mq_j = cJSON_GetObjectItem(root, "mqtt");
    if (cJSON_IsBool(mq_j)) {
        modules_ain_mqtt_set(ch, cJSON_IsTrue(mq_j));
        mqtt_manager_refresh_discovery();   // сразу добавить/убрать entity в HA
    }

    cJSON *cm_j = cJSON_GetObjectItem(root, "comment");
    if (cJSON_IsString(cm_j)) {
        modules_ain_comment_set(ch, cm_j->valuestring ? cm_j->valuestring : "");
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix8/14: GET /api/rs485/entities — Modbus-объекты + задания «Master Modbus»
// (несколько slave) + состояние постоянного опроса
// ============================================
static esp_err_t rs485_entities_get_handler(httpd_req_t *req) {
    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON *arr = cJSON_AddArrayToObject(root, "entities");
    for (int i = 0; i < RS485_ENTITY_MAX; i++) {
        rs485_entity_t e;
        if (!rs485_entity_get(i, &e)) continue;
        cJSON *je = cJSON_CreateObject();
        cJSON_AddNumberToObject(je, "index", i);
        cJSON_AddNumberToObject(je, "slave", e.slave);
        cJSON_AddNumberToObject(je, "fc", e.fc);
        cJSON_AddNumberToObject(je, "reg", e.reg);
        cJSON_AddStringToObject(je, "name", e.name);
        cJSON_AddBoolToObject(je, "mqtt", e.mqtt);
        cJSON_AddBoolToObject(je, "net", e.net);   // Fix11: публикация в сеть
        cJSON_AddNumberToObject(je, "value", e.value);
        cJSON_AddBoolToObject(je, "ok", e.ok);
        cJSON_AddNumberToObject(je, "age_ms", (double)(esp_timer_get_time() / 1000LL - e.last_ms));
        cJSON_AddItemToArray(arr, je);
    }

    // Fix14: задания «Master Modbus» (несколько slave) с живыми значениями
    cJSON_AddBoolToObject(root, "running", rs485_poll_is_running());
    rs485_poll_cfg_t pc;
    rs485_poll_get_cfg(&pc);
    cJSON_AddBoolToObject(root, "autostart", pc.autostart);

    cJSON *tasks = cJSON_AddArrayToObject(root, "tasks");
    uint16_t vals[RS485_DIAG_MAX_CNT];
    for (int i = 0; i < RS485_DIAG_MAX; i++) {
        rs485_diag_cfg_t tc;
        int n = rs485_diag_get(i, &tc, vals, RS485_DIAG_MAX_CNT);
        if (n < 0) continue;
        cJSON *jt = cJSON_CreateObject();
        cJSON_AddNumberToObject(jt, "idx", i);
        cJSON_AddNumberToObject(jt, "slave", tc.slave);
        cJSON_AddNumberToObject(jt, "fc", tc.fc);
        cJSON_AddNumberToObject(jt, "reg", tc.reg);
        cJSON_AddNumberToObject(jt, "count", tc.count);
        cJSON_AddNumberToObject(jt, "interval_ms", (double)tc.interval_ms);
        cJSON_AddBoolToObject(jt, "paused", tc.paused);
        cJSON_AddNumberToObject(jt, "req", (double)tc.req);
        cJSON_AddNumberToObject(jt, "resp", (double)tc.resp);
        cJSON_AddNumberToObject(jt, "err", (double)tc.err);
        cJSON_AddBoolToObject(jt, "ok", tc.ok);
        cJSON_AddNumberToObject(jt, "age_ms",
            tc.last_ms ? (double)(esp_timer_get_time() / 1000LL - tc.last_ms) : -1.0);
        cJSON *jvals = cJSON_AddArrayToObject(jt, "values");
        for (int k = 0; k < n; k++) cJSON_AddItemToArray(jvals, cJSON_CreateNumber(vals[k]));
        cJSON_AddItemToArray(tasks, jt);
    }

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

// ============================================
// Fix8: POST /api/rs485/entities — CRUD Modbus-объектов
//   {"action":"add", "slave":1,"fc":3,"reg":100,"name":"Датчик"}  -> создаёт
//   {"action":"set", "index":0, "name":"...", "mqtt":true}        -> правка
//   {"action":"del", "index":0}                                   -> удаление
// ============================================
static esp_err_t rs485_entities_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[320] = {0};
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

    cJSON *act_j = cJSON_GetObjectItem(root, "action");
    const char *action = (cJSON_IsString(act_j) && act_j->valuestring) ? act_j->valuestring : "";
    char resp[128];

    if (strcmp(action, "add") == 0) {
        cJSON *sl_j = cJSON_GetObjectItem(root, "slave");
        cJSON *fc_j = cJSON_GetObjectItem(root, "fc");
        cJSON *rg_j = cJSON_GetObjectItem(root, "reg");
        if (!cJSON_IsNumber(sl_j) || !cJSON_IsNumber(fc_j) || !cJSON_IsNumber(rg_j) ||
            sl_j->valueint < 1 || sl_j->valueint > 247 ||
            fc_j->valueint < 1 || fc_j->valueint > 4) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fields");
            return ESP_FAIL;
        }
        cJSON *nm_j = cJSON_GetObjectItem(root, "name");
        const char *nm = (cJSON_IsString(nm_j) && nm_j->valuestring) ? nm_j->valuestring : "";
        int idx = rs485_entity_add((uint8_t)sl_j->valueint, (uint8_t)fc_j->valueint,
                                   (uint16_t)rg_j->valueint, nm);
        if (idx < 0) {
            snprintf(resp, sizeof(resp), "{\"status\":\"error\",\"error\":\"no space\"}");
        } else {
            // обновляем дискавери HA для нового объекта
            rs485_entity_t e;
            if (rs485_entity_get(idx, &e)) {
                mqtt_manager_refresh_discovery();
            }
            snprintf(resp, sizeof(resp), "{\"status\":\"ok\",\"index\":%d}", idx);
        }
    } else if (strcmp(action, "set") == 0) {
        cJSON *ix_j = cJSON_GetObjectItem(root, "index");
        if (!cJSON_IsNumber(ix_j)) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad index");
            return ESP_FAIL;
        }
        int idx = ix_j->valueint;
        bool changed = false;
        cJSON *nm_j = cJSON_GetObjectItem(root, "name");
        if (cJSON_IsString(nm_j)) {
            changed |= rs485_entity_set_name(idx, nm_j->valuestring);
        }
        cJSON *mq_j = cJSON_GetObjectItem(root, "mqtt");
        if (cJSON_IsBool(mq_j)) {
            changed |= rs485_entity_set_mqtt(idx, cJSON_IsTrue(mq_j));
        }
        if (changed) {
            rs485_entity_t e;
            if (rs485_entity_get(idx, &e)) {
                mqtt_manager_refresh_discovery();
            }
        }
        snprintf(resp, sizeof(resp), "{\"status\":\"%s\"}", changed ? "ok" : "not_found");
    } else if (strcmp(action, "del") == 0) {
        cJSON *ix_j = cJSON_GetObjectItem(root, "index");
        if (!cJSON_IsNumber(ix_j)) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad index");
            return ESP_FAIL;
        }
        bool ok = rs485_entity_delete(ix_j->valueint);
        snprintf(resp, sizeof(resp), "{\"status\":\"%s\"}", ok ? "ok" : "not_found");
    } else {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad action");
        return ESP_FAIL;
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, resp);
    return ESP_OK;
}

// ============================================
// Fix8/14: POST /api/rs485/poll — управление постоянным опросом «Master Modbus».
// Действия (action):
//   "add"    — добавить задание {slave,fc,reg,count,interval_ms};
//   "del"    — удалить задание {idx};
//   "pause"  — пауза/продолжить задание {idx, paused};
//   "clear"  — удалить все задания;
//   "save"   — сохранить задания в NVS (опрос продолжится после перезагрузки);
// Fix15: КАЖДОЕ изменение (add/del/pause/clear/save) сразу пишется в NVS —
// после перезагрузки список восстанавливается «как был»; отдельная кнопка
// «Сохранить в NVS» больше не нужна.
// Совместимость с Fix8: {"running":true/false, "autostart":..., "save":true}
// без action — старт/стоп/сохранение опроса (список заданий не трогается).
// ============================================
static esp_err_t rs485_poll_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[256] = {0};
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

    cJSON *act_j = cJSON_GetObjectItem(root, "action");
    const char *action = (cJSON_IsString(act_j) && act_j->valuestring) ? act_j->valuestring : "";

    // постоянный опрос возможен только в режиме Master (шиной управляет
    // slave-задача в режиме Slave — конфликт за UART)
    rs485_config_t c;
    rs485_get_config(&c);
    bool master_mode = (c.mode == RS485_MODE_MASTER);
    const char *err_str = NULL;

    if (strcmp(action, "add") == 0) {
        cJSON *sl_j = cJSON_GetObjectItem(root, "slave");
        cJSON *fc_j = cJSON_GetObjectItem(root, "fc");
        cJSON *rg_j = cJSON_GetObjectItem(root, "reg");
        cJSON *cn_j = cJSON_GetObjectItem(root, "count");
        cJSON *iv_j = cJSON_GetObjectItem(root, "interval_ms");
        if (!cJSON_IsNumber(sl_j) || !cJSON_IsNumber(fc_j) || !cJSON_IsNumber(rg_j) ||
            !cJSON_IsNumber(cn_j) || sl_j->valueint < 1 || sl_j->valueint > 247 ||
            fc_j->valueint < 1 || fc_j->valueint > 4 || cn_j->valueint < 1 ||
            rg_j->valueint < 0 || rg_j->valueint > 65535) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fields");
            return ESP_FAIL;
        }
        uint32_t iv = (cJSON_IsNumber(iv_j) && iv_j->valueint >= 300) ? (uint32_t)iv_j->valueint : 1000;
        int idx = rs485_diag_add((uint8_t)sl_j->valueint, (uint8_t)fc_j->valueint,
                                 (uint16_t)rg_j->valueint, (uint16_t)cn_j->valueint, iv);
        if (idx < 0) {
            err_str = "no space (max 8)";
        } else {
            rs485_diag_save();   /* Fix15: задание сразу в NVS — переживает перезагрузку */
        }
    } else if (strcmp(action, "del") == 0) {
        cJSON *ix_j = cJSON_GetObjectItem(root, "idx");
        if (!cJSON_IsNumber(ix_j) || !rs485_diag_delete(ix_j->valueint)) {
            err_str = "bad idx";
        } else {
            rs485_diag_save();   /* Fix15 */
        }
    } else if (strcmp(action, "pause") == 0) {
        cJSON *ix_j = cJSON_GetObjectItem(root, "idx");
        cJSON *ps_j = cJSON_GetObjectItem(root, "paused");
        if (!cJSON_IsNumber(ix_j) || !cJSON_IsBool(ps_j) ||
            !rs485_diag_set_paused(ix_j->valueint, cJSON_IsTrue(ps_j))) {
            err_str = "bad idx";
        } else {
            rs485_diag_save();   /* Fix15: состояние паузы тоже восстанавливается после ребута */
        }
    } else if (strcmp(action, "clear") == 0) {
        rs485_diag_clear();
        rs485_diag_save();       /* Fix15 */
    } else if (strcmp(action, "save") == 0) {
        rs485_diag_save();
    } else {
        // Fix8-совместимость: running/autostart/save без action
        rs485_poll_cfg_t pc;
        rs485_poll_get_cfg(&pc);
        cJSON *j;
        j = cJSON_GetObjectItem(root, "autostart");   if (cJSON_IsBool(j)) pc.autostart = cJSON_IsTrue(j);
        j = cJSON_GetObjectItem(root, "running");     if (cJSON_IsBool(j)) pc.running = cJSON_IsTrue(j);
        /* Fix15: «Чтение»/«СТОП» сохраняются сразу — после перезагрузки чтение
           возобновляется, если было запущено (и остаётся остановленным, если
           было остановлено). Параметр "save" больше не обязателен. */
        bool save = true;
        if (pc.running && !master_mode) {
            cJSON_Delete(root);
            httpd_resp_set_type(req, "application/json");
            httpd_resp_sendstr(req, "{\"status\":\"error\",\"error\":\"Switch RS485 to Master mode\"}");
            return ESP_OK;
        }
        rs485_poll_apply(&pc, save);
        cJSON_Delete(root);
        httpd_resp_set_type(req, "application/json");
        httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
        return ESP_OK;
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    if (err_str) {
        char resp[128];
        snprintf(resp, sizeof(resp), "{\"status\":\"error\",\"error\":\"%s\"}", err_str);
        httpd_resp_sendstr(req, resp);
    } else {
        httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    }
    return ESP_OK;
}

// ============================================
// Fix21: Сканер slave-устройств.
// POST /api/rs485/scan — {"action":"start","from":1,"to":247,"timeout_ms":100}
//                        {"action":"stop"} | {"action":"clear"}
// GET  /api/rs485/scan  — состояние + найденные устройства:
//   {"active":bool,"finished":bool,"from":1,"to":247,"cur":N,"timeout_ms":100,
//    "found_n":M,"found":[{"slave":3,"fc":3,"exc":0,"value":123,"ms":45}]}
// Скан работает в режиме Master (в Slave шиной управляет slave-задача).
// ============================================
static esp_err_t rs485_scan_post_handler(httpd_req_t *req) {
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

    cJSON *act_j = cJSON_GetObjectItem(root, "action");
    const char *action = (cJSON_IsString(act_j) && act_j->valuestring) ? act_j->valuestring : "";
    const char *err_str = NULL;

    if (strcmp(action, "start") == 0) {
        cJSON *fr_j = cJSON_GetObjectItem(root, "from");
        cJSON *to_j = cJSON_GetObjectItem(root, "to");
        cJSON *tm_j = cJSON_GetObjectItem(root, "timeout_ms");
        int from = cJSON_IsNumber(fr_j) ? fr_j->valueint : 1;
        int to   = cJSON_IsNumber(to_j) ? to_j->valueint : 247;
        uint32_t tmo = cJSON_IsNumber(tm_j) ? (uint32_t)tm_j->valueint : 100;

        // диагностические сообщения — что именно мешает запуску
        rs485_config_t c;
        rs485_get_config(&c);
        if (c.proto != RS485_PROTO_MODBUS)      err_str = "Переключите протокол в Modbus RTU";
        else if (c.mode != RS485_MODE_MASTER)   err_str = "Переключите RS485 в режим Master";
        else if (from < 1 || to < from || to > 247) err_str = "Неверный диапазон (1..247, от <= до)";
        else if (!rs485_scan_start((uint8_t)from, (uint8_t)to, tmo))
                                                err_str = "Сканирование уже идёт";
    } else if (strcmp(action, "stop") == 0) {
        rs485_scan_stop();
    } else if (strcmp(action, "clear") == 0) {
        rs485_scan_clear();
    } else {
        err_str = "bad action";
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    if (err_str) {
        char resp[160];
        snprintf(resp, sizeof(resp), "{\"status\":\"error\",\"error\":\"%s\"}", err_str);
        httpd_resp_sendstr(req, resp);
    } else {
        httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    }
    return ESP_OK;
}

static esp_err_t rs485_scan_get_handler(httpd_req_t *req) {
    rs485_scan_state_t st;
    rs485_scan_item_t items[RS485_SCAN_MAX_FOUND];
    int n = rs485_scan_status(&st, items, RS485_SCAN_MAX_FOUND);

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    cJSON_AddBoolToObject(root, "active", st.active);
    cJSON_AddBoolToObject(root, "finished", st.finished);
    cJSON_AddNumberToObject(root, "from", st.from);
    cJSON_AddNumberToObject(root, "to", st.to);
    cJSON_AddNumberToObject(root, "cur", st.cur);
    cJSON_AddNumberToObject(root, "timeout_ms", (double)st.timeout_ms);
    cJSON_AddNumberToObject(root, "found_n", st.found_n);

    cJSON *arr = cJSON_AddArrayToObject(root, "found");
    for (int i = 0; i < n; i++) {
        cJSON *jf = cJSON_CreateObject();
        cJSON_AddNumberToObject(jf, "slave", items[i].slave);
        cJSON_AddNumberToObject(jf, "fc", items[i].fc);
        cJSON_AddBoolToObject(jf, "exc", items[i].exc != 0);
        cJSON_AddNumberToObject(jf, "value", items[i].value);
        cJSON_AddNumberToObject(jf, "ms", items[i].ms);
        cJSON_AddItemToArray(arr, jf);
    }

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

// ============================================
// Fix14: GET /api/rs485/map — «Карта slave-регистров DM4»:
// строки, созданные значком RS485, с живыми значениями внутренних регистров.
// ============================================
static esp_err_t rs485_map_get_handler(httpd_req_t *req) {
    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON *items = cJSON_AddArrayToObject(root, "items");
    rs485_map_item_t items_[RS485_MAP_MAX];
    int n = rs485_map_get(items_, RS485_MAP_MAX);
    int64_t now_ms = esp_timer_get_time() / 1000LL;
    for (int i = 0; i < n; i++) {
        rs485_map_item_t *it = &items_[i];
        cJSON *jo = cJSON_CreateObject();
        cJSON_AddNumberToObject(jo, "kind", it->kind);
        cJSON_AddNumberToObject(jo, "index", it->index);
        cJSON_AddNumberToObject(jo, "dev", it->dev);
        uint16_t addr = rs485_map_addr(it);
        cJSON_AddNumberToObject(jo, "addr", addr);
        char hex[16];
        snprintf(hex, sizeof(hex), "0x%04X", addr);
        cJSON_AddStringToObject(jo, "hex", hex);

        char desc[64] = "";
        char name[32] = "";
        int access = 0;   // 0 = R, 1 = R/W
        double value = 0;
        bool valid = true;
        switch (it->kind) {
            case RS485_MAP_KIND_CH:
                access = 1;
                snprintf(desc, sizeof(desc), "Яркость CH%d, x10 %% (500 = 50%%)", it->index + 1);
                if (g_status) value = g_status->brightness[it->index] * 10.0;
                modules_ch_name_get(it->index, name, sizeof(name));
                break;
            case RS485_MAP_KIND_AIN:
                snprintf(desc, sizeof(desc), "AIN%d, x1000 В", it->index + 1);
                if (g_status) value = g_status->analog_inputs[it->index] * 1000.0;
                modules_ain_name_get(it->index, name, sizeof(name));
                break;
            case RS485_MAP_KIND_BTN:
                snprintf(desc, sizeof(desc), "BTN%d (0/1)", it->index + 1);
                value = (g_status && g_status->button_state[it->index]) ? 1 : 0;
                button_manager_get_name((uint8_t)it->index, name, sizeof(name));
                break;
            case RS485_MAP_KIND_GPIO:
                access = 1;
                /* Fix25: описание зависит от режима выхода */
                if (gpio_outputs_mode(it->index) == GPIO_OUT_MODE_PWM) {
                    snprintf(desc, sizeof(desc), "GPIO%s (ШИМ, x10 %%)",
                             it->index == 0 ? "13" : (it->index == 1 ? "14" : "21"));
                    value = gpio_outputs_get(it->index) ? gpio_outputs_duty(it->index) * 10.0 : 0;
                } else {
                    snprintf(desc, sizeof(desc), "GPIO%s (реле, 0/1)",
                             it->index == 0 ? "13" : (it->index == 1 ? "14" : "21"));
                    value = gpio_outputs_get(it->index) ? 1 : 0;
                }
                break;
            case RS485_MAP_KIND_OW: {
                uint64_t ow_addr = 0;
                float temp = 0;
                bool ow_valid = false;
                if (onewire_manager_get_device(it->index, it->dev, &ow_addr, &temp, &ow_valid)) {
                    modules_ow_name_get(ow_addr, name, sizeof(name));
                }
                snprintf(desc, sizeof(desc), "1-Wire %d/%d, x10 °C (доп. код)", it->index + 1, it->dev + 1);
                if (ow_valid) value = (double)(int16_t)(temp * 10.0f);
                else valid = false;
                break;
            }
            default:
                valid = false;
                break;
        }
        cJSON_AddStringToObject(jo, "desc", desc);
        cJSON_AddStringToObject(jo, "name", name);
        cJSON_AddNumberToObject(jo, "access", access);
        cJSON_AddNumberToObject(jo, "value", value);
        cJSON_AddBoolToObject(jo, "valid", valid);
        cJSON_AddNumberToObject(jo, "age_ms", (double)now_ms);
        cJSON_AddItemToArray(items, jo);
    }
    cJSON_AddNumberToObject(root, "count", n);

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

// ============================================
// Fix14: POST /api/rs485/map — добавить/удалить строку карты
//   {"action":"add"|"del", "kind":"ch"|"gpi"|"ain"|"btn"|"ow",
//    "index":N, "bus":N, "dev":N}
// (значок RS485 у объекта; ow-флаги также ставятся через /api/ow_dev)
// ============================================
static esp_err_t rs485_map_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[160] = {0};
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

    cJSON *act_j = cJSON_GetObjectItem(root, "action");
    cJSON *kind_j = cJSON_GetObjectItem(root, "kind");
    if (!cJSON_IsString(act_j) || !cJSON_IsString(kind_j)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fields");
        return ESP_FAIL;
    }
    const char *action = act_j->valuestring;
    const char *kind = kind_j->valuestring;

    cJSON *ix_j  = cJSON_GetObjectItem(root, "index");
    cJSON *bus_j = cJSON_GetObjectItem(root, "bus");
    cJSON *dev_j = cJSON_GetObjectItem(root, "dev");

    uint8_t mk = 0, index = 0, dev = 0;
    bool ok = true;
    if      (strcmp(kind, "ch") == 0)  { mk = RS485_MAP_KIND_CH;   if (!cJSON_IsNumber(ix_j) || ix_j->valueint < 0 || ix_j->valueint > 3) ok = false; else index = (uint8_t)ix_j->valueint; }
    else if (strcmp(kind, "gpi") == 0) { mk = RS485_MAP_KIND_GPIO; if (!cJSON_IsNumber(ix_j) || ix_j->valueint < 0 || ix_j->valueint >= GPIO_OUT_COUNT) ok = false; else index = (uint8_t)ix_j->valueint; }
    else if (strcmp(kind, "ain") == 0) { mk = RS485_MAP_KIND_AIN;  if (!cJSON_IsNumber(ix_j) || ix_j->valueint < 0 || ix_j->valueint > 3) ok = false; else index = (uint8_t)ix_j->valueint; }
    else if (strcmp(kind, "btn") == 0) { mk = RS485_MAP_KIND_BTN;  if (!cJSON_IsNumber(ix_j) || ix_j->valueint < 0 || ix_j->valueint > 3) ok = false; else index = (uint8_t)ix_j->valueint; }
    else if (strcmp(kind, "ow") == 0)  { mk = RS485_MAP_KIND_OW;   if (!cJSON_IsNumber(bus_j) || !cJSON_IsNumber(dev_j) || bus_j->valueint < 0 || bus_j->valueint >= OW_BUS_COUNT || dev_j->valueint < 0 || dev_j->valueint >= OW_MAX_DEVICES_PER_BUS) ok = false; else { index = (uint8_t)bus_j->valueint; dev = (uint8_t)dev_j->valueint; } }
    else ok = false;

    bool done = false;
    bool en = false;
    if (ok) {
        if (strcmp(action, "add") == 0) {
            done = rs485_map_add(mk, index, dev);
            en = true;
        } else if (strcmp(action, "del") == 0) {
            done = rs485_map_del(mk, index, dev);
            en = false;
        } else {
            ok = false;
        }
    }

    // фиксируем соответствующий значок в modules (для подсветки кнопки после F5)
    if (done) {
        if (mk == RS485_MAP_KIND_CH)   modules_ch_rs_set(index, en);
        else if (mk == RS485_MAP_KIND_GPIO) modules_gpio_rs_set(index, en);
        else if (mk == RS485_MAP_KIND_AIN)  modules_ain_rs_set(index, en);
        else if (mk == RS485_MAP_KIND_BTN)  modules_btn_rs_set(index, en);
        else if (mk == RS485_MAP_KIND_OW) {
            uint64_t addr = 0;
            float temp; bool valid;
            if (onewire_manager_get_device(index, dev, &addr, &temp, &valid) && addr != 0) {
                modules_ow_rs_set(addr, en);
            }
        }
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, done ? "{\"status\":\"ok\"}" : "{\"status\":\"error\",\"error\":\"bad kind/index or map full\"}");
    return ESP_OK;
}

// ============================================
// Fix24: ВРЕМЯ УСТРОЙСТВА (вкладка «Настройки» → блок «Система»)
// GET  /api/time — конфиг (NTP-сервер, источник NTP/RTC, часовой пояс)
//                  + текущее время и состояние часов DS3231
// POST /api/time — сохранить и применить конфиг;
//                  rtc_ts (epoch браузера) — записать время в DS3231
// ============================================
static esp_err_t time_api_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   /* периодический опрос */

    char ntp[64];
    time_manager_get_ntp(ntp, sizeof(ntp));

    char time_str[64] = "—";
    time_manager_string(time_str, sizeof(time_str));
    char rtc_str[64] = "—";
    time_manager_rtc_string(rtc_str, sizeof(rtc_str));
    char sntp_str[64] = "—";   // Fix25: когда NTP последний раз отвечал
    time_manager_sntp_string(sntp_str, sizeof(sntp_str));

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    cJSON_AddStringToObject(root, "ntp", ntp);
    cJSON_AddNumberToObject(root, "src", (int)time_manager_get_source());
    cJSON_AddNumberToObject(root, "tz_min", time_manager_get_tz_min());
    cJSON_AddBoolToObject(root, "time_ok", time_manager_valid());
    cJSON_AddStringToObject(root, "time_str", time_str);
    cJSON_AddBoolToObject(root, "rtc_ok", time_manager_rtc_valid());
    cJSON_AddStringToObject(root, "rtc_str", rtc_str);
    cJSON_AddBoolToObject(root, "sntp_ok", time_manager_sntp_synced());   // Fix25
    cJSON_AddStringToObject(root, "sntp_str", sntp_str);                  // Fix25

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

static esp_err_t time_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    if (req->content_len <= 0 || req->content_len > 512) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body size");
        return ESP_FAIL;
    }
    char buf[512] = {0};
    int total = (int)req->content_len;
    int received = 0;
    while (received < total) {
        int ret = httpd_req_recv(req, buf + received, total - received);
        if (ret <= 0) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
            return ESP_FAIL;
        }
        received += ret;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *item;
    char ntp[64] = {0};
    item = cJSON_GetObjectItem(root, "ntp");
    if (item && cJSON_IsString(item) && item->valuestring) {
        strncpy(ntp, item->valuestring, sizeof(ntp) - 1);
    }
    bool use_rtc = false;
    item = cJSON_GetObjectItem(root, "src");
    if (item && cJSON_IsNumber(item)) use_rtc = (item->valueint == 1);

    int tz_min = time_manager_get_tz_min();
    item = cJSON_GetObjectItem(root, "tz_min");
    if (item && cJSON_IsNumber(item)) tz_min = item->valueint;

    /* применяем конфиг (NVS + SNTP/RTC + часовой пояс) */
    esp_err_t err = time_manager_set(ntp, use_rtc, (int16_t)tz_min);

    /* «Записать в RTC время браузера»: rtc_ts — epoch из браузера.
       Fix27: время ставится И на систему, и в DS3231 — сразу, независимо
       от источника (раньше системное время менялось только в RTC-режиме,
       из-за чего при недоступном NTP время на устройстве не устанавливалось
       вовсе и «Синхронизация NTP» оставалась в ожидании). */
    bool rtc_set = false;
    item = cJSON_GetObjectItem(root, "rtc_ts");
    if (err == ESP_OK && item && cJSON_IsNumber(item) && item->valuedouble > TIME_TS_MIN_REAL) {
        time_t bt = (time_t)item->valuedouble;
        struct tm tmv;
        localtime_r(&bt, &tmv);                       // в местном поясе устройства
        tmv.tm_isdst = 0;
        struct timeval stv = { .tv_sec = bt, .tv_usec = 0 };
        settimeofday(&stv, NULL);                     // Fix27: система — сразу
        if (time_manager_rtc_write(&tmv) == ESP_OK) {
            rtc_set = true;
            ESP_LOGI(TAG, "Время браузера установлено: система + RTC (DS3231): %04d-%02d-%02d %02d:%02d:%02d",
                     tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                     tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
        }
    }
    cJSON_Delete(root);

    char resp[96];
    if (err == ESP_OK) {
        snprintf(resp, sizeof(resp), "{\"status\":\"ok\",\"rtc_set\":%s}",
                 rtc_set ? "true" : "false");
    } else {
        snprintf(resp, sizeof(resp), "{\"status\":\"error\"}");
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, resp);
    return ESP_OK;
}

// ============================================
// Fix8: вкладка «Сохранить» — образы системы (NVS)
// ============================================
static esp_err_t snapshot_get_handler(httpd_req_t *req) {
    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON_AddBoolToObject(root, "ready", snapshot_ready());
    cJSON_AddNumberToObject(root, "nvs_size", (double)snapshot_nvs_bytes());
    cJSON_AddNumberToObject(root, "slot_size", (double)snapshot_slot_bytes());
    cJSON_AddNumberToObject(root, "next_slot", snapshot_next_slot());
    cJSON_AddNumberToObject(root, "uptime_s", (double)(esp_timer_get_time() / 1000000LL));

    /* Fix24: текущее время устройства — метка, которую получат новые
       сохранения (NTP/RTC); «время не синхронизировано», если time_ok=false */
    cJSON_AddBoolToObject(root, "time_ok", time_manager_valid());
    {
        char ts[24] = "—";
        time_manager_string(ts, sizeof(ts));
        cJSON_AddStringToObject(root, "time_str", ts);
        cJSON_AddStringToObject(root, "time_src",
                                (time_manager_get_source() == TIME_SRC_RTC) ? "RTC" : "NTP");
    }

    /* Fix15: сколько места осталось под настройки — записи NVS, в % */
    {
        nvs_stats_t nst;
        if (nvs_get_stats(NULL, &nst) == ESP_OK && nst.total_entries > 0) {
            cJSON_AddNumberToObject(root, "nvs_total", (double)nst.total_entries);
            cJSON_AddNumberToObject(root, "nvs_used", (double)nst.used_entries);
            cJSON_AddNumberToObject(root, "nvs_free", (double)nst.free_entries);
            cJSON_AddNumberToObject(root, "nvs_free_pct",
                                    (double)(100.0 * (double)nst.free_entries / (double)nst.total_entries));
        }
    }

    snapshot_slot_info_t info[SNAPSHOT_SLOTS];
    int valid = snapshot_info(info);
    cJSON *slots = cJSON_AddArrayToObject(root, "slots");
    for (int i = 0; i < SNAPSHOT_SLOTS; i++) {
        cJSON *js = cJSON_CreateObject();
        cJSON_AddNumberToObject(js, "slot", i + 1);
        cJSON_AddBoolToObject(js, "valid", info[i].valid);
        cJSON_AddNumberToObject(js, "unix_ts", (double)info[i].unix_ts);
        cJSON_AddNumberToObject(js, "uptime_s", (double)info[i].uptime_s);
        cJSON_AddNumberToObject(js, "size", (double)info[i].size);
        cJSON_AddBoolToObject(js, "crc_ok", info[i].crc_ok);
        cJSON_AddItemToArray(slots, js);
    }
    cJSON_AddNumberToObject(root, "valid_count", valid);

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

static esp_err_t snapshot_save_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[64] = {0};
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
    cJSON *slot_j = cJSON_GetObjectItem(root, "slot");
    int slot = (cJSON_IsNumber(slot_j) && slot_j->valueint >= 1 && slot_j->valueint <= SNAPSHOT_SLOTS)
               ? slot_j->valueint : snapshot_next_slot();
    cJSON_Delete(root);

    char resp[96];
    esp_err_t err = snapshot_save(slot);
    if (err == ESP_OK) {
        snprintf(resp, sizeof(resp), "{\"status\":\"ok\",\"slot\":%d}", slot);
    } else {
        snprintf(resp, sizeof(resp), "{\"status\":\"error\",\"error\":%d}", (int)err);
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, resp);
    return ESP_OK;
}

static esp_err_t snapshot_restore_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[64] = {0};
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
    cJSON *slot_j = cJSON_GetObjectItem(root, "slot");
    int slot = cJSON_IsNumber(slot_j) ? slot_j->valueint : -1;
    cJSON_Delete(root);

    esp_err_t err = snapshot_restore_async(slot);
    char resp[96];
    if (err == ESP_OK) {
        snprintf(resp, sizeof(resp), "{\"status\":\"ok\",\"slot\":%d,\"msg\":\"rebooting\"}", slot);
    } else {
        snprintf(resp, sizeof(resp), "{\"status\":\"error\",\"error\":%d}", (int)err);
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, resp);
    return ESP_OK;
}

// ============================================
// Fix3: XYE API (протокол Midea) — статус, журнал, задания, команды, эмулятор
// ============================================

// GET /api/rs485/xye — статистика, задания, эмулятор, статусы устройств
static esp_err_t rs485_xye_api_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);

    cJSON *root = cJSON_CreateObject();
    if (!root) { httpd_resp_send_500(req); return ESP_FAIL; }

    rs485_config_t cfg;
    rs485_get_config(&cfg);
    cJSON_AddBoolToObject(root, "xye", cfg.proto == RS485_PROTO_XYE);

    cJSON *stats = cJSON_AddObjectToObject(root, "stats");
    uint32_t fr, rq, rs, ce;
    xye_stats_get(&fr, &rq, &rs, &ce);
    cJSON_AddNumberToObject(stats, "frames", (double)fr);
    cJSON_AddNumberToObject(stats, "req", (double)rq);
    cJSON_AddNumberToObject(stats, "resp", (double)rs);
    cJSON_AddNumberToObject(stats, "crc", (double)ce);

    cJSON *tasks = cJSON_AddArrayToObject(root, "tasks");
    for (int i = 0; i < XYE_MAX_TASKS; i++) {
        xye_task_t t;
        if (!xye_task_get(i, &t)) continue;
        cJSON *o = cJSON_CreateObject();
        cJSON_AddNumberToObject(o, "idx", i);
        cJSON_AddNumberToObject(o, "id", t.id);
        cJSON_AddNumberToObject(o, "interval", (double)t.interval_ms);
        cJSON_AddNumberToObject(o, "timeout", (double)t.timeout_ms);
        cJSON_AddBoolToObject(o, "paused", t.paused);
        cJSON_AddNumberToObject(o, "req", (double)t.req);
        cJSON_AddNumberToObject(o, "resp", (double)t.resp);
        cJSON_AddNumberToObject(o, "err", (double)t.err);
        cJSON_AddItemToArray(tasks, o);
    }

    cJSON *emu = cJSON_AddObjectToObject(root, "emu");
    xye_emu_cfg_t ec;
    xye_emu_get_cfg(&ec);
    cJSON_AddBoolToObject(emu, "enabled", ec.enabled);
    cJSON_AddNumberToObject(emu, "first", ec.first_id);
    cJSON_AddNumberToObject(emu, "count", ec.count);
    cJSON *ids = cJSON_AddArrayToObject(emu, "ids");
    cJSON *mon = cJSON_AddArrayToObject(emu, "monitored");
    for (int i = 0; i < ec.count; i++) {
        uint8_t uid = (uint8_t)(ec.first_id + i);
        cJSON_AddItemToArray(ids, cJSON_CreateNumber(uid));
        cJSON_AddItemToArray(mon, cJSON_CreateBool(xye_emu_is_monitored(uid)));
    }

    // статус эмулируемых устройств (первый — для формы)
    xye_state_t st0;
    if (ec.enabled && xye_emu_get_state(ec.first_id, &st0)) {
        cJSON *st = cJSON_AddObjectToObject(emu, "state");
        cJSON_AddNumberToObject(st, "id", st0.id);
        cJSON_AddNumberToObject(st, "oper", st0.oper);
        cJSON_AddNumberToObject(st, "fan", st0.fan);
        cJSON_AddNumberToObject(st, "temp", st0.temp);
        cJSON_AddNumberToObject(st, "t1", st0.t1);
        cJSON_AddNumberToObject(st, "t2a", st0.t2a);
        cJSON_AddNumberToObject(st, "t2b", st0.t2b);
        cJSON_AddNumberToObject(st, "t3", st0.t3);
        cJSON_AddNumberToObject(st, "current", st0.current);
        cJSON_AddNumberToObject(st, "ff03", st0.ff03);
        cJSON_AddNumberToObject(st, "run", st0.run);
        cJSON_AddNumberToObject(st, "mode", st0.mode);
        cJSON_AddBoolToObject(st, "water", (st0.water & 0x04) != 0);
        cJSON_AddBoolToObject(st, "locked", st0.locked);
        cJSON_AddNumberToObject(st, "err", st0.err);
        cJSON_AddNumberToObject(st, "protect", st0.protect);
    }

    cJSON *devs = cJSON_AddArrayToObject(root, "devices");
    xye_dev_t dv[XYE_MAX_DEVICES];
    int n = xye_devices_get(dv, XYE_MAX_DEVICES);
    int64_t now = esp_timer_get_time();
    for (int i = 0; i < n; i++) {
        cJSON *o = cJSON_CreateObject();
        cJSON_AddNumberToObject(o, "id", dv[i].id);
        cJSON_AddNumberToObject(o, "count", (double)dv[i].count);
        cJSON_AddNumberToObject(o, "age", (double)((now - dv[i].updated_us) / 1000000LL));
        cJSON *st = cJSON_AddObjectToObject(o, "st");
        const xye_state_t *s = &dv[i].st;
        cJSON_AddNumberToObject(st, "oper", s->oper);
        cJSON_AddNumberToObject(st, "fan", s->fan);
        cJSON_AddNumberToObject(st, "temp", s->temp);
        cJSON_AddNumberToObject(st, "t1", s->t1);
        cJSON_AddNumberToObject(st, "t2a", s->t2a);
        cJSON_AddNumberToObject(st, "t2b", s->t2b);
        cJSON_AddNumberToObject(st, "t3", s->t3);
        cJSON_AddNumberToObject(st, "current", s->current);
        cJSON_AddNumberToObject(st, "ff03", s->ff03);
        cJSON_AddNumberToObject(st, "on", s->on);
        cJSON_AddNumberToObject(st, "off", s->off);
        cJSON_AddNumberToObject(st, "run", s->run);
        cJSON_AddNumberToObject(st, "mode", s->mode);
        cJSON_AddNumberToObject(st, "water", s->water);
        cJSON_AddBoolToObject(st, "locked", s->locked);
        cJSON_AddNumberToObject(st, "err", s->err);
        cJSON_AddNumberToObject(st, "protect", s->protect);
        cJSON_AddNumberToObject(st, "ccm", s->ccm);
        cJSON_AddNumberToObject(st, "cap1", s->cap1);
        cJSON_AddNumberToObject(st, "cap2", s->cap2);
        cJSON_AddNumberToObject(st, "l1", s->l1);
        cJSON_AddNumberToObject(st, "l2", s->l2);
        cJSON_AddNumberToObject(st, "l3", s->l3);
        cJSON_AddItemToArray(devs, o);
    }

    char *json = cJSON_Print(root);
    cJSON_Delete(root);
    if (!json) { httpd_resp_send_500(req); return ESP_FAIL; }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    free(json);
    return ESP_OK;
}

// GET /api/rs485/xye/frames — журнал кадров
static esp_err_t rs485_xye_frames_api_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);

    xye_log_t *entries = malloc(sizeof(xye_log_t) * XYE_LOG_MAX);
    if (!entries) { httpd_resp_send_500(req); return ESP_FAIL; }
    int n = xye_log_get(entries, XYE_LOG_MAX);

    cJSON *root = cJSON_CreateObject();
    cJSON *arr = cJSON_AddArrayToObject(root, "frames");
    for (int i = 0; i < n; i++) {
        cJSON *o = cJSON_CreateObject();
        cJSON_AddStringToObject(o, "ts", entries[i].ts);
        cJSON_AddStringToObject(o, "dir", entries[i].dir);
        cJSON_AddNumberToObject(o, "id", entries[i].id);
        cJSON_AddNumberToObject(o, "cmd", entries[i].cmd);
        cJSON_AddStringToObject(o, "info", entries[i].info);
        cJSON_AddStringToObject(o, "hex", entries[i].hex);
        cJSON_AddBoolToObject(o, "crc", entries[i].crc_ok);
        cJSON_AddItemToArray(arr, o);
    }
    free(entries);

    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!json) { httpd_resp_send_500(req); return ESP_FAIL; }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    free(json);
    return ESP_OK;
}

// POST /api/rs485/xye/task — управление заданиями опроса
static esp_err_t rs485_xye_task_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[256] = {0};
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body"); return ESP_FAIL; }
    buf[ret] = '\0';

    cJSON *root = cJSON_Parse(buf);
    if (!root) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON"); return ESP_FAIL; }

    cJSON *act = cJSON_GetObjectItem(root, "action");
    const char *action = cJSON_IsString(act) ? act->valuestring : "";
    cJSON *idx_obj = cJSON_GetObjectItem(root, "idx");
    cJSON *id_obj = cJSON_GetObjectItem(root, "id");
    cJSON *int_obj = cJSON_GetObjectItem(root, "interval");
    cJSON *to_obj = cJSON_GetObjectItem(root, "timeout");

    bool ok = false;
    if (!strcmp(action, "add") && cJSON_IsNumber(id_obj)) {
        uint8_t id = (uint8_t)(id_obj->valueint & 0xFF);
        uint32_t interval = cJSON_IsNumber(int_obj) ? (uint32_t)int_obj->valueint : 300;
        uint32_t timeout = cJSON_IsNumber(to_obj) ? (uint32_t)to_obj->valueint : 500;
        ok = xye_task_add(id, interval, timeout) >= 0;
    } else if (!strcmp(action, "del") && cJSON_IsNumber(idx_obj)) {
        ok = xye_task_delete(idx_obj->valueint);
    } else if (!strcmp(action, "pause") && cJSON_IsNumber(idx_obj)) {
        ok = xye_task_set_paused(idx_obj->valueint, true);
    } else if (!strcmp(action, "resume") && cJSON_IsNumber(idx_obj)) {
        ok = xye_task_set_paused(idx_obj->valueint, false);
    } else if (!strcmp(action, "clear")) {
        xye_task_clear();
        ok = true;
    }
    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, ok ? "{\"status\":\"ok\"}" : "{\"error\":\"failed\"}");
    return ESP_OK;
}

// POST /api/rs485/xye/cmd — однократные команды C0/C3/CC/CD (синхронно)
static esp_err_t rs485_xye_cmd_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[384] = {0};
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body"); return ESP_FAIL; }
    buf[ret] = '\0';

    cJSON *root = cJSON_Parse(buf);
    if (!root) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON"); return ESP_FAIL; }

    cJSON *cmd_obj = cJSON_GetObjectItem(root, "cmd");
    cJSON *id_obj = cJSON_GetObjectItem(root, "id");
    if (!cJSON_IsString(cmd_obj) || !cJSON_IsNumber(id_obj)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing fields");
        return ESP_FAIL;
    }

    uint8_t id = (uint8_t)(id_obj->valueint & 0xFF);
    uint8_t payload[7] = {0};
    uint8_t cmd;

    if (!strcmp(cmd_obj->valuestring, "poll")) {
        cmd = XYE_C_QUERY;
    } else if (!strcmp(cmd_obj->valuestring, "set")) {
        cmd = XYE_C_SET;
        cJSON *j;
        j = cJSON_GetObjectItem(root, "oper");  payload[0] = (uint8_t)(cJSON_IsNumber(j) ? j->valueint : 0x88);
        j = cJSON_GetObjectItem(root, "fan");   payload[1] = (uint8_t)(cJSON_IsNumber(j) ? j->valueint : 0x80);
        j = cJSON_GetObjectItem(root, "temp");  payload[2] = (uint8_t)(cJSON_IsNumber(j) ? j->valueint : 20);
        j = cJSON_GetObjectItem(root, "on");    payload[3] = (uint8_t)(cJSON_IsNumber(j) ? j->valueint : 0);
        j = cJSON_GetObjectItem(root, "off");   payload[4] = (uint8_t)(cJSON_IsNumber(j) ? j->valueint : 0);
        j = cJSON_GetObjectItem(root, "flags"); payload[5] = (uint8_t)(cJSON_IsNumber(j) ? j->valueint : 0);
    } else if (!strcmp(cmd_obj->valuestring, "lock")) {
        cmd = XYE_C_LOCK;
    } else if (!strcmp(cmd_obj->valuestring, "unlock")) {
        cmd = XYE_C_UNLOCK;
    } else {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Unknown cmd");
        return ESP_FAIL;
    }

    cJSON *to_obj = cJSON_GetObjectItem(root, "timeout");
    uint32_t timeout = cJSON_IsNumber(to_obj) ? (uint32_t)to_obj->valueint : 500;

    xye_state_t st;
    bool answered = false;
    esp_err_t err = xye_exchange(cmd, id, payload, timeout, &st, &answered);
    cJSON_Delete(root);

    cJSON *resp = cJSON_CreateObject();
    if (err == ESP_OK && answered) {
        cJSON_AddStringToObject(resp, "status", "ok");
        cJSON_AddBoolToObject(resp, "answered", true);
        cJSON *sj = cJSON_AddObjectToObject(resp, "state");
        cJSON_AddNumberToObject(sj, "oper", st.oper);
        cJSON_AddNumberToObject(sj, "fan", st.fan);
        cJSON_AddNumberToObject(sj, "temp", st.temp);
        cJSON_AddNumberToObject(sj, "t1", st.t1);
        cJSON_AddNumberToObject(sj, "current", st.current);
        cJSON_AddBoolToObject(sj, "locked", st.locked);
    } else if (err == ESP_OK || err == ESP_ERR_TIMEOUT) {
        cJSON_AddStringToObject(resp, "status", "ok");
        cJSON_AddBoolToObject(resp, "answered", false);
    } else {
        cJSON_AddStringToObject(resp, "error", "exchange failed");
    }

    char *json = cJSON_PrintUnformatted(resp);
    cJSON_Delete(resp);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    free(json);
    return ESP_OK;
}

// POST /api/rs485/xye/emu — включение/настройка эмулятора
static esp_err_t rs485_xye_emu_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[192] = {0};
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body"); return ESP_FAIL; }
    buf[ret] = '\0';

    cJSON *root = cJSON_Parse(buf);
    if (!root) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON"); return ESP_FAIL; }

    cJSON *en = cJSON_GetObjectItem(root, "enabled");
    cJSON *first = cJSON_GetObjectItem(root, "first");
    cJSON *count = cJSON_GetObjectItem(root, "count");

    bool enabled = cJSON_IsBool(en) ? cJSON_IsTrue(en) : false;
    uint8_t first_id = cJSON_IsNumber(first) ? (uint8_t)first->valueint : 2;
    uint8_t cnt = cJSON_IsNumber(count) ? (uint8_t)count->valueint : 1;

    esp_err_t err = xye_emu_configure(enabled, first_id, cnt);
    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, (err == ESP_OK) ? "{\"status\":\"ok\"}" : "{\"error\":\"invalid args\"}");
    return ESP_OK;
}

// POST /api/rs485/xye/emu/set — правка состояния эмулируемого устройства
static esp_err_t rs485_xye_emu_set_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[256] = {0};
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body"); return ESP_FAIL; }
    buf[ret] = '\0';

    cJSON *root = cJSON_Parse(buf);
    if (!root) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON"); return ESP_FAIL; }

    cJSON *field = cJSON_GetObjectItem(root, "field");
    cJSON *value = cJSON_GetObjectItem(root, "value");
    cJSON *id_obj = cJSON_GetObjectItem(root, "id");

    if (!cJSON_IsString(field) || !cJSON_IsNumber(value)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing fields");
        return ESP_FAIL;
    }

    uint8_t unit_id = cJSON_IsNumber(id_obj) ? (uint8_t)(id_obj->valueint & 0xFF) : 0xFF;
    esp_err_t err = xye_emu_set_field(unit_id, field->valuestring, value->valueint);
    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, (err == ESP_OK) ? "{\"status\":\"ok\"}" : "{\"error\":\"invalid field\"}");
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
        cJSON_AddBoolToObject(jb, "net", modules_btn_net_enabled(b));   // Fix11
        cJSON_AddBoolToObject(jb, "rs485", modules_btn_rs_enabled(b));  // Fix14
        // Fix42: режим входа (0 = звонкового типа, 1 = стандартный выключатель)
        cJSON_AddNumberToObject(jb, "mode", (int)button_manager_get_mode((uint8_t)b));

        btn_runtime_t rt;
        if (button_manager_get_runtime((uint8_t)b, &rt)) {
            uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
            cJSON_AddBoolToObject(jb, "pressed", rt.pressed);
            cJSON_AddStringToObject(jb, "last_event", rt.last_event);
            cJSON_AddNumberToObject(jb, "last_event_ms", (double)rt.last_event_ms);
            // Fix14: возраст события (мс назад) — считает устройство
            cJSON_AddNumberToObject(jb, "last_event_age_ms",
                rt.last_event_ms ? (double)((now_ms >= rt.last_event_ms) ? now_ms - rt.last_event_ms : 0) : -1);
            // Fix2: предыдущая сработка
            cJSON_AddStringToObject(jb, "prev_event", rt.prev_event);
            cJSON_AddNumberToObject(jb, "prev_event_ms", (double)rt.prev_event_ms);
            cJSON_AddNumberToObject(jb, "prev_event_age_ms",
                rt.prev_event_ms ? (double)((now_ms >= rt.prev_event_ms) ? now_ms - rt.prev_event_ms : 0) : -1);
            // Fix7: СОСТОЯНИЯ (нажата/отпущена) — последнее и предыдущее
            cJSON_AddStringToObject(jb, "last_state", rt.last_state);
            cJSON_AddNumberToObject(jb, "last_state_ms", (double)rt.last_state_ms);
            cJSON_AddNumberToObject(jb, "last_state_age_ms",
                rt.last_state_ms ? (double)((now_ms >= rt.last_state_ms) ? now_ms - rt.last_state_ms : 0) : -1);
            cJSON_AddStringToObject(jb, "prev_state", rt.prev_state);
            cJSON_AddNumberToObject(jb, "prev_state_ms", (double)rt.prev_state_ms);
            // Fix42: «Обновлено» для таблицы — что позже: событие или смена состояния
            uint32_t upd_ms = (rt.last_event_ms > rt.last_state_ms) ? rt.last_event_ms : rt.last_state_ms;
            cJSON_AddNumberToObject(jb, "updated_age_ms",
                upd_ms ? (double)((now_ms >= upd_ms) ? now_ms - upd_ms : 0) : -1);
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
            // Fix42: имя события (в т.ч. hold_release/on/off) берётся из button_manager
            cJSON_AddStringToObject(je, "event", button_manager_event_to_name((uint8_t)e));
            cJSON_AddItemToObject(acts, button_manager_event_to_name((uint8_t)e), je);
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

    // Fix42: смена режима входа (0 = звонкового типа, 1 = стандартный выключатель).
    // Может приходить вместе с переименованием или отдельно.
    cJSON *mode_j = cJSON_GetObjectItem(root, "mode");
    if (cJSON_IsNumber(mode_j) &&
        (mode_j->valueint == 0 || mode_j->valueint == 1) &&
        button_manager_get_mode((uint8_t)btn) != (btn_input_mode_t)mode_j->valueint) {
        button_manager_set_mode((uint8_t)btn, (btn_input_mode_t)mode_j->valueint);
        ESP_LOGI(TAG, "BTN%d: input mode -> %s", btn + 1,
                 mode_j->valueint ? "switch (on/off)" : "bell (click/hold)");
    }

    // Fix2: переименование кнопки (может приходить отдельно от события)
    cJSON *name_j = cJSON_GetObjectItem(root, "name");
    if (cJSON_IsString(name_j)) {
        button_manager_set_name((uint8_t)btn, name_j->valuestring);
        // топики кнопки зависят от имени — обновляем discovery (binary_sensor + Fix14 sensor события)
        if (modules_btn_mqtt_enabled(btn) && mqtt_manager_is_connected()) {
            mqtt_manager_publish_button_discovery(btn);
            mqtt_manager_publish_button_event_discovery(btn);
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
    // Fix42: все события через button_manager (click1..3, hold, hold_release, on, off)
    int ev_code = button_manager_event_from_name(ev_j->valuestring);
    if (ev_code < 0) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad event");
        return ESP_FAIL;
    }
    ev = (btn_event_t)ev_code;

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

        // Fix42: единицы отображения и значение в них
        cJSON_AddStringToObject(jc, "units", analog_input_units_to_name(cfg.units));
        cJSON_AddStringToObject(jc, "display_unit", analog_input_display_unit(ch));
        cJSON_AddNumberToObject(jc, "display_value",
            (double)((cfg.units == 1) ? rt.percent : rt.value));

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

        // Fix8: имя / флаг MQTT / комментарий аналогового входа
        char ain_name[AIN_NAME_MAX_LEN];
        modules_ain_name_get(ch, ain_name, sizeof(ain_name));
        cJSON_AddStringToObject(jc, "name", ain_name);
        cJSON_AddBoolToObject(jc, "mqtt", modules_ain_mqtt_enabled(ch));
        cJSON_AddBoolToObject(jc, "net", modules_ain_net_enabled(ch));   // Fix11
        cJSON_AddBoolToObject(jc, "rs485", modules_ain_rs_enabled(ch));  // Fix14
        char ain_comment[MODULES_COMMENT_MAX_LEN];
        modules_ain_comment_get(ch, ain_comment, sizeof(ain_comment));
        cJSON_AddStringToObject(jc, "comment", ain_comment);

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

    // Fix42: единицы отображения ("eng" — инженерные, "pct" — проценты)
    f = cJSON_GetObjectItem(root, "units");
    if (f && cJSON_IsString(f)) {
        int u = analog_input_units_from_name(f->valuestring);
        if (u >= 0) cfg.units = (uint8_t)u;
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
                cJSON_AddNumberToObject(jd, "index", d);   // Fix8: FIX HTTP400 — UI шлёт dev.index, раньше поля не было
                cJSON_AddStringToObject(jd, "addr", addr_str);
                cJSON_AddNumberToObject(jd, "temp", (double)temp);
                cJSON_AddBoolToObject(jd, "valid", valid);
                // Fix9: имя датчика и флаг MQTT (хранятся в NVS по адресу).
                // Fix10: ключи NVS исправлены (13 симв. base32 вместо 16 hex —
                // прежние НЕ влезали в NVS и записи молча терялись) + комментарий
                // для значка-блокнотика рядом с MQTT.
                char nm[32];
                modules_ow_name_get(addr, nm, sizeof(nm));
                cJSON_AddStringToObject(jd, "name", nm);
                char cm[MODULES_COMMENT_MAX_LEN];
                modules_ow_comment_get(addr, cm, sizeof(cm));
                cJSON_AddStringToObject(jd, "comment", cm);
                cJSON_AddBoolToObject(jd, "mqtt", modules_ow_mqtt_enabled(addr));
                cJSON_AddBoolToObject(jd, "net", modules_ow_net_enabled(addr));   // Fix11
                cJSON_AddBoolToObject(jd, "rs485", modules_ow_rs_enabled(addr));  // Fix14
            } else {
                cJSON_AddNumberToObject(jd, "index", d);
                cJSON_AddStringToObject(jd, "addr", "-");
                cJSON_AddNumberToObject(jd, "temp", 0);
                cJSON_AddBoolToObject(jd, "valid", false);
                cJSON_AddStringToObject(jd, "name", "");
                cJSON_AddStringToObject(jd, "comment", "");
                cJSON_AddBoolToObject(jd, "mqtt", false);
                cJSON_AddBoolToObject(jd, "net", false);   // Fix11
                cJSON_AddBoolToObject(jd, "rs485", false); // Fix14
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
// Fix5: веб-вкладка Log — GET /api/log (инкрементально) + POST /api/log/clear.
// ВАЖНО: обработчики БЕЗ ESP_LOG — иначе опрос вкладки сам заливал бы журнал.
// Ответ — text/plain (сырые строки лога), счётчик — в заголовке X-Log-Total.
// ============================================
#define LOG_API_CHUNK  (20u * 1024u)   // максимум байт журнала за один ответ

static esp_err_t log_api_get_handler(httpd_req_t *req) {
    // параметр ?since=<счётчик> — отдать только новые байты
    uint64_t since = 0;
    size_t ql = httpd_req_get_url_query_len(req);
    if (ql > 0 && ql < 128) {
        char q[128];
        if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
            char v[32] = {0};
            if (httpd_query_key_value(q, "since", v, sizeof(v)) == ESP_OK) {
                since = strtoull(v, NULL, 10);
            }
        }
    }

    bool gap = false;
    uint64_t next = 0;
    char *out = malloc(LOG_API_CHUNK);
    if (!out) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no mem");
        return ESP_FAIL;
    }
    size_t n = log_capture_get(since, out, LOG_API_CHUNK, &gap, &next);

    char total_str[24];
    snprintf(total_str, sizeof(total_str), "%llu", (unsigned long long)log_capture_total());
    char next_str[24];
    snprintf(next_str, sizeof(next_str), "%llu", (unsigned long long)next);
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_set_hdr(req, "X-Log-Total", total_str);
    httpd_resp_set_hdr(req, "X-Log-Next", next_str);
    httpd_resp_set_hdr(req, "X-Log-Gap", gap ? "1" : "0");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t rc = httpd_resp_send(req, out, (int)n);
    free(out);
    return rc;
}

static esp_err_t log_api_clear_handler(httpd_req_t *req) {
    log_capture_clear();
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix10: ИЗМЕРЕНИЕ ЗАГРУЗКИ CPU — зонд на приоритете простоя.
//
// CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS по умолчанию выключен, поэтому
// vTaskGetRunTimeStats недоступен. Зато FreeRTOS в ESP-IDF вращает
// равноприоритетные готовые задачи по кругу на каждом тике
// (configUSE_TIME_SLICING = 1). Зонд с приоритетом tskIDLE_PRIORITY
// крутится бандлайтом и меряет, какую долю окна он выполнялся сам:
// при реальной нагрузке L остаток (1-L) делится поровну между idle и
// зондом, т.е. p = (1-L)/2, откуда L = 1 - 2*p.
// Ядро занято на 100% — зонд «голодает», засекаем тайм-аут окна.
// Метод не требует ничего из sdkconfig и работает на любом ядре.
// ============================================
static volatile float s_cpu_load[2] = { 0.0f, 0.0f };   // % загрузки ядра 0/1

static void cpu_probe_task(void *pv)
{
    int core = (int)(intptr_t)pv;
    volatile float *out = &s_cpu_load[core];
    const int64_t WINDOW_US = 1000000;    // окно измерения — 1 с
    const int64_t STARVE_US = 3000000;    // не запустился за 3 с — ядро занято на 100%
    const int64_t STEP_MAX_US = 50;       // обычный шаг спин-цикла, мкс

    ESP_LOGI(TAG, "CPU probe started on core %d", core);
    while (1) {
        int64_t t0   = esp_timer_get_time();
        int64_t own  = 0;                 // сколько зонд выполнялся сам
        int64_t last = t0;
        int64_t now  = t0;
        while (now - t0 < STARVE_US) {
            now = esp_timer_get_time();
            int64_t d = now - last;
            last = now;
            if (d <= STEP_MAX_US) {
                own += d;                 // работали сами
            }                             // иначе вытеснили нас — время не наше
            if (now - t0 >= WINDOW_US) break;
        }
        int64_t wall = now - t0;
        float L;
        if (wall >= STARVE_US) {
            L = 100.0f;                   // зонд голодает — реальных задач хватает на всё ядро
        } else {
            float p = (float)own / (float)wall;
            L = (1.0f - 2.0f * p) * 100.0f;
            if (L < 0.0f)   L = 0.0f;
            if (L > 100.0f) L = 100.0f;
        }
        *out = L;
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// Fix10: строковое представление причины последнего рестарта
static const char *reset_reason_str(esp_reset_reason_t r)
{
    switch (r) {
        case ESP_RST_POWERON:   return "Включение питания";
        case ESP_RST_EXT:       return "Внешний сброс (кнопка)";
        case ESP_RST_SW:        return "Перезагрузка из веб/прошивки";
        case ESP_RST_PANIC:     return "Авария прошивки (panic)";
        case ESP_RST_INT_WDT:   return "Внутренний watchdog";
        case ESP_RST_TASK_WDT:  return "Task watchdog";
        case ESP_RST_WDT:       return "Другой watchdog";
        case ESP_RST_DEEPSLEEP: return "Выход из deep sleep";
        case ESP_RST_BROWNOUT:  return "Просадка питания (brownout)";
        case ESP_RST_SDIO:      return "Сброс по SDIO";
        case ESP_RST_USB:       return "Сброс по USB";
        case ESP_RST_JTAG:      return "Сброс по JTAG";
        case ESP_RST_EFUSE:     return "Ошибка efuse";
        case ESP_RST_PWR_GLITCH: return "Сбой питания (glitch)";
        case ESP_RST_CPU_LOCKUP: return "Блокировка CPU (double exception)";
        default:                return "Неизвестно";
    }
}

// Fix10: дескриптор датчика температуры чипа (ESP32-S3)
static temperature_sensor_handle_t s_tsens = NULL;

// ============================================
// Fix10: GET /api/system/stats — параметры системы для вкладки Log.
// Внизу журнала: загрузка CPU по ядрам, температура чипа, память
// (свободная/минимум/крупнейший блок/всего), число задач, RSSI Wi-Fi,
// занятость NVS, причина последнего рестарта, аптайм, версия прошивки.
// ============================================
static esp_err_t system_stats_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    // время работы
    cJSON_AddNumberToObject(root, "uptime_s", (double)(esp_timer_get_time() / 1000000ULL));

    // загрузка CPU (зонд на приоритете простоя, по ядрам)
    float c0 = s_cpu_load[0];
    float c1 = s_cpu_load[1];
    cJSON_AddNumberToObject(root, "cpu0", (double)c0);
    cJSON_AddNumberToObject(root, "cpu1", (double)c1);
    cJSON_AddNumberToObject(root, "cpu_avg", (double)((c0 + c1) / 2.0f));

    // температура чипа ESP32-S3
    float chip_temp = -127.0f;
    if (s_tsens != NULL) {
        float v = 0.0f;
        if (temperature_sensor_get_celsius(s_tsens, &v) == ESP_OK) chip_temp = v;
    }
    cJSON_AddNumberToObject(root, "chip_temp", (double)chip_temp);

    // память
    cJSON_AddNumberToObject(root, "heap_free",    (double)esp_get_free_heap_size());
    cJSON_AddNumberToObject(root, "heap_min",     (double)esp_get_minimum_free_heap_size());
    cJSON_AddNumberToObject(root, "heap_largest", (double)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    cJSON_AddNumberToObject(root, "heap_total",   (double)heap_caps_get_total_size(MALLOC_CAP_8BIT));

    // задачи FreeRTOS
    cJSON_AddNumberToObject(root, "tasks", (double)uxTaskGetNumberOfTasks());

    // сеть
    bool wifi_on = (g_status != NULL) ? g_status->wifi_connected : false;
    bool eth_on  = ethernet_is_connected();
    cJSON_AddBoolToObject(root, "wifi", wifi_on);
    cJSON_AddBoolToObject(root, "eth", eth_on);
    cJSON_AddBoolToObject(root, "mqtt", mqtt_manager_is_connected());
    if (g_status != NULL) {
        cJSON_AddStringToObject(root, "ip", g_status->ip_address);
    } else {
        cJSON_AddStringToObject(root, "ip", "0.0.0.0");
    }
    int rssi = 0;
    {
        wifi_ap_record_t ap;
        memset(&ap, 0, sizeof(ap));
        if (wifi_on && esp_wifi_sta_get_ap_info(&ap) == ESP_OK) rssi = ap.rssi;
    }
    cJSON_AddNumberToObject(root, "rssi", (double)rssi);

    // причина последнего рестарта
    cJSON_AddStringToObject(root, "reset_reason", reset_reason_str(esp_reset_reason()));

    // NVS: занято/доступно записей
    nvs_stats_t nst;
    if (nvs_get_stats(NULL, &nst) == ESP_OK) {
        cJSON_AddNumberToObject(root, "nvs_used", (double)nst.used_entries);
        cJSON_AddNumberToObject(root, "nvs_free", (double)nst.available_entries);
    }

    cJSON_AddStringToObject(root, "ver", DM4_FW_VERSION);

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!out) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

// ============================================
// Fix10: POST /api/save_all — «Сохранить всё» с любой страницы.
// Значок в конце ряда вкладок: записывает в NVS всё, что хранится
// буферизованно (правила автоматизации, конфиг RS485, таблица опроса,
// Modbus-объекты, конфигурации/калибровки аналоговых входов).
// Имена/флаги/комментарии, Wi-Fi, MQTT и модули пишутся в NVS
// немедленно при каждом изменении — отдельный вызов им не нужен.
// ============================================
static esp_err_t save_all_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST /api/save_all (значок «Сохранить всё»)");

    automation_save_all();      // правила автоматизации (JSON правил)
    rs485_config_save();        // конфиг RS485: mode/baud/addr/timeout/proto
    rs485_poll_cfg_save();      // таблица постоянного опроса
    rs485_entities_save();      // Modbus-объекты (имена + флаги MQTT)
    analog_input_save_all();    // конфигурации и калибровки AIN1..4

    ESP_LOGI(TAG, "save_all: automation + rs485(config/poll/entities) + analog — записано в NVS");

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix11: mDNS — вкладка "mDNS".
// GET  /api/mdns          — конфиг + состояние службы
// POST /api/mdns          — сохранить конфиг и применить сразу (без ребута)
// POST /api/mdns/discover — поиск устройств KinCony в локальной сети
// ============================================
static cJSON *mdns_status_json(void) {
    mdns_cfg_t cfg;
    mdns_manager_get_cfg(&cfg);

    cJSON *root = cJSON_CreateObject();
    if (!root) return NULL;
    cJSON_AddBoolToObject(root, "enabled", cfg.enabled);
    cJSON_AddBoolToObject(root, "running", mdns_manager_is_running());
    cJSON_AddStringToObject(root, "hostname", cfg.hostname);
    cJSON_AddStringToObject(root, "instance", cfg.instance);
    cJSON_AddStringToObject(root, "fw", DM4_FW_VERSION);

    char ip[16] = "0.0.0.0";
    if (g_status != NULL && g_status->ip_address[0] != '\0') {
        strncpy(ip, g_status->ip_address, sizeof(ip) - 1);
        ip[sizeof(ip) - 1] = '\0';
    }
    cJSON_AddStringToObject(root, "ip", ip);
    return root;
}

static esp_err_t mdns_send_json(httpd_req_t *req, cJSON *root) {
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!out) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

static esp_err_t mdns_api_get_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> GET /api/mdns");
    return mdns_send_json(req, mdns_status_json());
}

// человекочитаемая причина отказа по коду mdns_manager_hostname_check()
static const char *hostname_err_str(int rc) {
    switch (rc) {
        case 1: return "Имя хоста не может быть пустым";
        case 2: return "Имя хоста слишком длинное (максимум 63 символа)";
        case 3: return "Допускаются только латинские буквы, цифры и дефис";
        case 4: return "Имя не может начинаться или заканчиваться дефисом";
        default: return "Недопустимое имя хоста";
    }
}

static esp_err_t mdns_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST /api/mdns");

    char buf[512] = {0};
    int total = 0;
    while (total < (int)sizeof(buf) - 1) {
        int ret = httpd_req_recv(req, buf + total, sizeof(buf) - 1 - total);
        if (ret < 0) {
            if (ret == HTTPD_SOCK_ERR_TIMEOUT) continue;
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
            return ESP_FAIL;
        }
        if (ret == 0) break;
        total += ret;
    }
    buf[total] = '\0';
    if (total <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    // база — текущий конфиг; заменяем только переданные поля
    mdns_cfg_t next;
    mdns_manager_get_cfg(&next);

    cJSON *en_j = cJSON_GetObjectItem(root, "enabled");
    if (cJSON_IsBool(en_j)) next.enabled = cJSON_IsTrue(en_j);

    cJSON *host_j = cJSON_GetObjectItem(root, "hostname");
    if (cJSON_IsString(host_j) && host_j->valuestring) {
        strncpy(next.hostname, host_j->valuestring, sizeof(next.hostname) - 1);
        next.hostname[sizeof(next.hostname) - 1] = '\0';
    }

    cJSON *inst_j = cJSON_GetObjectItem(root, "instance");
    if (cJSON_IsString(inst_j) && inst_j->valuestring) {
        strncpy(next.instance, inst_j->valuestring, sizeof(next.instance) - 1);
        next.instance[sizeof(next.instance) - 1] = '\0';
    }
    cJSON_Delete(root);

    int rc = mdns_manager_hostname_check(next.hostname);
    if (rc != 0) {
        httpd_resp_set_type(req, "application/json");
        cJSON *e = cJSON_CreateObject();
        if (e) {
            cJSON_AddStringToObject(e, "error", hostname_err_str(rc));
            char *out = cJSON_PrintUnformatted(e);
            cJSON_Delete(e);
            if (out) {
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, out);
                free(out);
                return ESP_FAIL;
            }
        }
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad hostname");
        return ESP_FAIL;
    }

    esp_err_t err = mdns_manager_apply(&next);
    if (err != ESP_OK) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "mDNS конфиг применён: en=%d host='%s' inst='%s'",
             next.enabled ? 1 : 0, next.hostname, next.instance);
    return mdns_send_json(req, mdns_status_json());
}

static esp_err_t mdns_discover_post_handler(httpd_req_t *req) {
    // Fix33: поиск устройств теперь делает фоновая задача (mdns_manager.c) —
    // обработчик мгновенно отдаёт кэш и НЕ замораживает веб-сервер на 2.5 с.
    // Авто-поиск вкладки mDNS каждые 15 с больше не блокирует /api/net/cmd.
    ESP_LOGD(TAG, ">>> POST /api/mdns/discover (кэш фонового поиска)");

    cJSON *arr = mdns_manager_discover();
    if (!arr) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        cJSON_Delete(arr);
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    cJSON_AddItemToObject(root, "devices", arr);
    cJSON_AddNumberToObject(root, "count", cJSON_GetArraySize(arr));
    cJSON_AddBoolToObject(root, "running", mdns_manager_is_running());
    return mdns_send_json(req, root);
}

// ============================================
// Fix11 (этап 2): СЕТЕВЫЕ ОБЪЕКТЫ — обмен объектами между устройствами DM4.
//   GET  /api/net/objects?since=<rev> — ЧУЖИЕ устройства забирают наши
//        NET-объекты (rev — хеш набора; если совпал, ответ короткий);
//   GET  /api/net/list                — данные для вкладки «Сетевые объекты»;
//   POST /api/net/publish             — переключение значка NET у объекта
//        {"kind":"ch|gpi|ain|btn|ow|mb","index":N,"bus":0,"dev":0,
//         "addr":"16-ричный адрес (ow)","enabled":true}
// ============================================
static esp_err_t net_objects_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   // опрос соседями каждые 2 с — не логируем подробно

    // параметр ?since=<rev> — короткий ответ, если набор не менялся
    uint32_t since = 0;
    bool has_since = false;
    size_t ql = httpd_req_get_url_query_len(req);
    if (ql > 0 && ql < 128) {
        char q[128];
        if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
            char v[32] = {0};
            if (httpd_query_key_value(q, "since", v, sizeof(v)) == ESP_OK) {
                since = (uint32_t)strtoul(v, NULL, 10);
                has_since = true;
            }
        }
    }

    bool full = true;
    if (has_since && since == net_sync_local_rev()) full = false;

    cJSON *root = net_sync_build_local_json(full);
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!out) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

static esp_err_t net_list_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   /* периодический опрос вкладки */

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    mdns_cfg_t mc;
    mdns_manager_get_cfg(&mc);
    cJSON_AddStringToObject(root, "name", mc.instance);
    cJSON_AddStringToObject(root, "hostname", mc.hostname);
    cJSON_AddBoolToObject(root, "mdns_running", mdns_manager_is_running());
    cJSON_AddNumberToObject(root, "poll_ms", NET_POLL_MS);
    cJSON_AddNumberToObject(root, "uptime_s", (double)(esp_timer_get_time() / 1000000LL));

    // свои NET-объекты (кэш net_sync) — тоже показываются на вкладке:
    // «сетевые объекты должны быть видны и на устройстве, которое их отправляет»
    cJSON *local = cJSON_AddArrayToObject(root, "local");
    for (int i = 0; i < net_sync_total(); i++) {
        net_object_t o;
        if (!net_sync_get(i, &o)) break;
        if (!o.local) continue;
        cJSON *jo = cJSON_CreateObject();
        cJSON_AddStringToObject(jo, "id", o.id);
        cJSON_AddNumberToObject(jo, "kind", o.kind);
        cJSON_AddStringToObject(jo, "name", o.name);
        cJSON_AddStringToObject(jo, "unit", o.unit);
        cJSON_AddNumberToObject(jo, "value", (double)o.value);
        cJSON_AddBoolToObject(jo, "on", o.on);
        cJSON_AddBoolToObject(jo, "valid", o.valid);
        cJSON_AddBoolToObject(jo, "w", o.writable);   // Fix30: управляемый / только чтение
        cJSON_AddBoolToObject(jo, "local", true);   // Fix11: маркер для UI
        cJSON_AddStringToObject(jo, "peer_name", mc.instance);
        cJSON_AddStringToObject(jo, "peer_ip", "");
        cJSON_AddNumberToObject(jo, "updated_s", (double)o.updated_s);
        cJSON_AddItemToArray(local, jo);
    }

    // объекты соседей
    cJSON *remote = cJSON_AddArrayToObject(root, "remote");
    for (int i = 0; i < net_sync_total(); i++) {
        net_object_t o;
        if (!net_sync_get(i, &o)) break;
        if (o.local) continue;
        cJSON *jo = cJSON_CreateObject();
        cJSON_AddStringToObject(jo, "id", o.id);
        cJSON_AddNumberToObject(jo, "kind", o.kind);
        cJSON_AddStringToObject(jo, "name", o.name);
        cJSON_AddStringToObject(jo, "unit", o.unit);
        cJSON_AddNumberToObject(jo, "value", (double)o.value);
        cJSON_AddBoolToObject(jo, "on", o.on);
        cJSON_AddBoolToObject(jo, "valid", o.valid);
        cJSON_AddBoolToObject(jo, "w", o.writable);   // Fix30: управляемый / только чтение
        cJSON_AddBoolToObject(jo, "local", false);  // Fix11
        cJSON_AddStringToObject(jo, "peer_name", o.peer_name);
        cJSON_AddStringToObject(jo, "peer_ip", o.peer_ip);
        cJSON_AddNumberToObject(jo, "updated_s", (double)o.updated_s);
        cJSON_AddItemToArray(remote, jo);
    }

    // соседи: кто отвечает, сколько отдаёт объектов, когда видел
    cJSON *peers = cJSON_AddArrayToObject(root, "peers");
    for (int i = 0; i < net_sync_peer_count(); i++) {
        net_peer_t p;
        if (!net_sync_peer_get(i, &p)) break;
        cJSON *jp = cJSON_CreateObject();
        cJSON_AddStringToObject(jp, "name", p.name);
        cJSON_AddStringToObject(jp, "hostname", p.hostname);
        cJSON_AddStringToObject(jp, "ip", p.ip);
        uint32_t now_ms_v = (uint32_t)(esp_timer_get_time() / 1000LL);
        uint32_t seen = (now_ms_v >= p.last_seen_ms) ? (now_ms_v - p.last_seen_ms) / 1000u : 0;
        cJSON_AddNumberToObject(jp, "seen_s", (double)seen);
        cJSON_AddNumberToObject(jp, "objects", p.objects);
        cJSON_AddItemToArray(peers, jp);
    }

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!out) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

// ============================================
// Fix27: POST /api/net/cmd — команда «ТО» сетевому объекту ЭТОГО устройства
// от другого устройства DM4 (автоматизация/блоки соседа переключают
// наши реле/каналы/регистры RS485 по сети).
// Тело: {"id":"<hostname>:<вид><индекс>","value":N}
//   value >0 — уровень/ВКЛ (0..100), 0 — ВЫКЛ, <0 — переключить (toggle).
// Выполняется только для СВОИХ объектов (net_sync_execute) — чужие ID
// игнорируются, команда не пересылается дальше по цепочке.
// ============================================
static esp_err_t net_cmd_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    if (req->content_len <= 0 || req->content_len > 256) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body size");
        return ESP_FAIL;
    }
    char buf[256] = {0};
    int total = (int)req->content_len;
    int received = 0;
    while (received < total) {
        int ret = httpd_req_recv(req, buf + received, total - received);
        if (ret <= 0) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
            return ESP_FAIL;
        }
        received += ret;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *jid = cJSON_GetObjectItem(root, "id");
    cJSON *jval = cJSON_GetObjectItem(root, "value");
    if (!jid || !cJSON_IsString(jid) || !jid->valuestring[0] || !jval || !cJSON_IsNumber(jval)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Need id and value");
        return ESP_FAIL;
    }

    float value = (float)jval->valuedouble;
    if (value > 100.0f) value = 100.0f;
    if (value < -1.0f) value = -1.0f;   // ниже -1 нет смысла: -1 = toggle

    bool ok = net_sync_execute(jid->valuestring, value);
    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    if (ok) {
        httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    } else {
        // объект не найден/не является выходом — 404, чтобы сосед видел отказ
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Object not found or not writable");
    }
    return ESP_OK;
}

// ============================================
// Fix28: POST /api/net/toggle — ПЕРЕКЛЮЧИТЬ сетевой объект с вкладки
// «Сетевые объекты» (свой ИЛИ соседа). Тело: {"id":"<hostname>:<вид><индекс>"}
// Команда ставится в очередь net_sync_send_command(id, -1 = toggle):
//   - свой объект выполнится на этом устройстве (net_cmd_task);
//   - чужой уйдёт по HTTP владельцу (POST /api/net/cmd у соседа).
// Так реле другого устройства переключается прямо с этого устройства —
// без правил автоматизации.
// ============================================
static esp_err_t net_toggle_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    if (req->content_len <= 0 || req->content_len > 128) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body size");
        return ESP_FAIL;
    }
    char buf[128] = {0};
    int total = (int)req->content_len;
    int received = 0;
    while (received < total) {
        int ret = httpd_req_recv(req, buf + received, total - received);
        if (ret <= 0) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
            return ESP_FAIL;
        }
        received += ret;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }
    cJSON *jid = cJSON_GetObjectItem(root, "id");
    if (!jid || !cJSON_IsString(jid) || !jid->valuestring[0]) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Need id");
        return ESP_FAIL;
    }

    // -1 = «Переключить»: очередь сама разберёт, свой объект или соседа
    bool ok = net_sync_send_command(jid->valuestring, -1.0f);
    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    if (ok) {
        httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    } else {
        // объект неизвестен или очередь полна
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Object not found or command queue full");
    }
    return ESP_OK;
}

static esp_err_t net_publish_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[160] = {0};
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

    cJSON *kind_j = cJSON_GetObjectItem(root, "kind");
    cJSON *en_j   = cJSON_GetObjectItem(root, "enabled");
    if (!cJSON_IsString(kind_j) || !cJSON_IsBool(en_j)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fields");
        return ESP_FAIL;
    }
    const char *kind = kind_j->valuestring;
    bool en = cJSON_IsTrue(en_j);
    cJSON *ix_j = cJSON_GetObjectItem(root, "index");
    cJSON *bus_j = cJSON_GetObjectItem(root, "bus");
    cJSON *dev_j = cJSON_GetObjectItem(root, "dev");

    bool ok = false;
    if (strcmp(kind, "ch") == 0 && cJSON_IsNumber(ix_j) && ix_j->valueint >= 0 && ix_j->valueint < 4) {
        modules_ch_net_set(ix_j->valueint, en);
        ok = true;
    } else if (strcmp(kind, "gpi") == 0 && cJSON_IsNumber(ix_j) && ix_j->valueint >= 0 && ix_j->valueint < GPIO_OUT_COUNT) {
        modules_gpio_net_set(ix_j->valueint, en);
        ok = true;
    } else if (strcmp(kind, "ain") == 0 && cJSON_IsNumber(ix_j) && ix_j->valueint >= 0 && ix_j->valueint < 4) {
        modules_ain_net_set(ix_j->valueint, en);
        ok = true;
    } else if (strcmp(kind, "btn") == 0 && cJSON_IsNumber(ix_j) && ix_j->valueint >= 0 && ix_j->valueint < 4) {
        modules_btn_net_set(ix_j->valueint, en);
        ok = true;
    } else if (strcmp(kind, "ow") == 0 && cJSON_IsNumber(bus_j) && cJSON_IsNumber(dev_j) &&
               bus_j->valueint >= 0 && bus_j->valueint < OW_BUS_COUNT &&
               dev_j->valueint >= 0 && dev_j->valueint < OW_MAX_DEVICES_PER_BUS) {
        uint64_t addr = 0;
        float temp; bool valid;
        if (onewire_manager_get_device(bus_j->valueint, dev_j->valueint, &addr, &temp, &valid) && addr != 0) {
            modules_ow_net_set(addr, en);
            ok = true;
        }
    } else if (strcmp(kind, "mb") == 0 && cJSON_IsNumber(ix_j)) {
        ok = rs485_entity_set_net(ix_j->valueint, en);
    }

    if (ok) {
        net_sync_refresh_local();   // сосед увидит новый набор после следующего опроса
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    if (ok) {
        httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    } else {
        httpd_resp_sendstr(req, "{\"status\":\"error\",\"error\":\"bad kind/index\"}");
    }
    return ESP_OK;
}

// ============================================
// Fix45: ОПОВЕЩЕНИЯ (Telegram) — GET /api/notify,
// POST /api/notify (настройки и/или правила), POST /api/notify/test.
// ============================================
static esp_err_t notify_api_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    bool en = false, nv = false;
    char tok[NTF_TOKEN_MAX] = "", cid[NTF_CHAT_MAX] = "";
    notify_manager_get_config(&en, tok, sizeof(tok), cid, sizeof(cid), &nv);
    cJSON_AddBoolToObject(root, "enabled", en);
    cJSON_AddStringToObject(root, "token", tok);
    cJSON_AddStringToObject(root, "chat", cid);
    cJSON_AddBoolToObject(root, "no_ssl_verify", nv);   // Fix47

    cJSON *rules = cJSON_AddArrayToObject(root, "rules");
    int n = notify_manager_rule_count();
    for (int i = 0; i < n; i++) {
        ntf_rule_t r;
        if (!notify_manager_get_rule(i, &r)) break;
        cJSON *jr = cJSON_CreateObject();
        cJSON_AddBoolToObject(jr, "enabled", r.enabled);
        cJSON_AddNumberToObject(jr, "src", r.src);
        cJSON_AddNumberToObject(jr, "idx", r.idx);
        cJSON_AddNumberToObject(jr, "bus", r.bus);
        cJSON_AddNumberToObject(jr, "dev", r.dev);
        cJSON_AddStringToObject(jr, "net_id", r.net_id);
        cJSON_AddNumberToObject(jr, "cond", r.cond);
        cJSON_AddNumberToObject(jr, "thr", (double)r.thr);
        cJSON_AddNumberToObject(jr, "hys", (double)r.hys);
        cJSON_AddNumberToObject(jr, "repeat_min", r.repeat_min);
        cJSON_AddStringToObject(jr, "text", r.text);
        cJSON_AddBoolToObject(jr, "act", notify_manager_rule_active(i));
        cJSON_AddItemToArray(rules, jr);
    }

    // имена и единицы источников (для выпадающих списков и описаний)
    cJSON *ain = cJSON_AddArrayToObject(root, "ain");
    for (int i = 0; i < AI_COUNT; i++) {
        char nm[AIN_NAME_MAX_LEN];
        modules_ain_name_get(i, nm, sizeof(nm));
        ai_config_t ac;
        analog_input_get_config(i, &ac);
        cJSON *ja = cJSON_CreateObject();
        cJSON_AddStringToObject(ja, "name", nm);
        cJSON_AddStringToObject(ja, "unit", analog_input_unit(ac.mode));
        cJSON_AddNumberToObject(ja, "mode", ac.mode);
        cJSON_AddItemToArray(ain, ja);
    }
    cJSON *btn = cJSON_AddArrayToObject(root, "btn");
    for (int i = 0; i < BTN_COUNT; i++) {
        char nm[BTN_NAME_MAX_LEN];
        button_manager_get_name(i, nm, sizeof(nm));
        cJSON_AddItemToArray(btn, cJSON_CreateString(nm));
    }

    // последний результат отправки
    bool lv = false, ok = false;
    int http = 0;
    char st[192] = "";   // Fix46: длиннее — помещается описание ошибки Telegram
    notify_manager_get_last(&lv, &ok, &http, st, sizeof(st));
    if (lv) {
        cJSON_AddBoolToObject(root, "last_ok", ok);
        cJSON_AddNumberToObject(root, "last_http", http);
        cJSON_AddStringToObject(root, "last_status", st);
    }

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!out) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

static esp_err_t notify_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    // тело может быть крупным (до 10 правил с текстами) — читаем по content_len
    int clen = (int)req->content_len;
    if (clen <= 0 || clen > 8192) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad length");
        return ESP_FAIL;
    }
    char *buf = malloc(clen + 1);
    if (!buf) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    int total = 0;
    while (total < clen) {
        int r = httpd_req_recv(req, buf + total, clen - total);
        if (r <= 0) break;
        total += r;
    }
    buf[total] = '\0';

    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *en_j   = cJSON_GetObjectItem(root, "enabled");
    cJSON *tok_j  = cJSON_GetObjectItem(root, "token");
    cJSON *chat_j = cJSON_GetObjectItem(root, "chat");
    cJSON *nv_j   = cJSON_GetObjectItem(root, "no_ssl_verify");   // Fix47
    cJSON *rules_j = cJSON_GetObjectItem(root, "rules");

    if (cJSON_IsBool(en_j) || cJSON_IsString(tok_j) || cJSON_IsString(chat_j) ||
        cJSON_IsBool(nv_j)) {
        bool en = cJSON_IsBool(en_j) ? cJSON_IsTrue(en_j) : false;
        // при смене только токена/чата включение берём из текущего конфига
        bool cur_en = false, cur_nv = false;
        char cur_tok[NTF_TOKEN_MAX], cur_cid[NTF_CHAT_MAX];
        notify_manager_get_config(&cur_en, cur_tok, sizeof(cur_tok), cur_cid, sizeof(cur_cid), &cur_nv);
        if (!cJSON_IsBool(en_j)) en = cur_en;
        bool nv = cJSON_IsBool(nv_j) ? cJSON_IsTrue(nv_j) : cur_nv;
        const char *tok = cJSON_IsString(tok_j) && tok_j->valuestring ? tok_j->valuestring : cur_tok;
        const char *cid = cJSON_IsString(chat_j) && chat_j->valuestring ? chat_j->valuestring : cur_cid;
        if (strlen(tok) >= NTF_TOKEN_MAX || strlen(cid) >= NTF_CHAT_MAX) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Token/Chat too long");
            return ESP_FAIL;
        }
        // Fix47: set_config чистит пробелы/переносы и проверяет Chat ID —
        // при некорректном Chat ID настройки НЕ сохраняются, вернём ошибку
        if (!notify_manager_set_config(en, tok, cid, nv)) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                "Chat ID должен быть числом (для группы — со знаком минус)");
            return ESP_FAIL;
        }
    }

    if (rules_j && cJSON_IsArray(rules_j)) {
        int n = cJSON_GetArraySize(rules_j);
        if (n > NTF_MAX_RULES) n = NTF_MAX_RULES;
        ntf_rule_t rs[NTF_MAX_RULES];
        memset(rs, 0, sizeof(rs));
        int cnt = 0;
        cJSON *it = NULL;
        cJSON_ArrayForEach(it, rules_j) {
            if (!cJSON_IsObject(it) || cnt >= n) break;
            ntf_rule_t *r = &rs[cnt];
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
            cnt++;
        }
        notify_manager_set_rules(rs, cnt);
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

static esp_err_t notify_test_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);
    bool ok = notify_manager_send_test();
    httpd_resp_set_type(req, "application/json");
    if (ok) {
        httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    } else {
        httpd_resp_sendstr(req, "{\"status\":\"error\",\"error\":\"Задайте Bot Token и Chat ID\"}");
    }
    return ESP_OK;
}

// Fix46: ручная диагностика сети до api.telegram.org (кнопка во вкладке)
static esp_err_t notify_diag_get_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> GET %s", req->uri);
    char res[320];
    notify_manager_net_diag(res, sizeof(res));
    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    cJSON_AddStringToObject(root, "result", res);
    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!out) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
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

// Fix33: браузеры сами запрашивают /favicon.ico; раньше 404 пачкала журнал
// ("httpd_uri: URI '/favicon.ico' not found"). Отдаём пустой ответ 204.
static esp_err_t favicon_handler(httpd_req_t *req) {
    httpd_resp_set_status(req, "204 No Content");
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
}

// ============================================
// Fix34: OTA-ОБНОВЛЕНИЕ ПРОШИВКИ (вкладка «Настройки» → «Обновление устройства»)
// Файл .bin передаётся по HTTP прямо в свободный раздел OTA (ota_0/ota_1):
// esp_ota_begin -> httpd_req_recv по 8 КБ -> esp_ota_write -> esp_ota_end
// -> esp_ota_set_boot_partition -> ответ браузеру -> перезагрузка.
// Обработчик живёт в задаче httpd: стек webserver 16384/8192, буфер приёма
// статический (обновление всегда одно — s_ota_busy защищает от повтора).
// (Функции webserver_boot_* объявлены выше, перед status_get_handler.)
// ============================================
static volatile bool s_ota_busy = false;

static esp_err_t ota_json_err(httpd_req_t *req, const char *status_line, const char *msg)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_status(req, status_line);
    char buf[288];
    snprintf(buf, sizeof(buf), "{\"status\":\"error\",\"error\":\"%s\"}", msg);
    httpd_resp_send(req, buf, strlen(buf));
    return ESP_FAIL;
}

// GET /api/ota — что сейчас работает и куда запишется обновление
static esp_err_t ota_status_get_handler(httpd_req_t *req)
{
    const esp_partition_t *run  = esp_ota_get_running_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    cJSON_AddStringToObject(root, "ver", DM4_FW_VERSION);
    cJSON_AddStringToObject(root, "running", run ? run->label : "?");
    cJSON_AddBoolToObject(root, "ota_ok", next != NULL);
    cJSON_AddBoolToObject(root, "busy", s_ota_busy);
    if (next) {
        cJSON_AddStringToObject(root, "target", next->label);
        cJSON_AddNumberToObject(root, "target_size", (double)next->size);
    }
    httpd_resp_set_type(req, "application/json");
    char *out = cJSON_Print(root);
    cJSON_Delete(root);
    if (!out) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

// POST /api/ota/upload — тело запроса: сырой образ прошивки .bin
static esp_err_t ota_upload_post_handler(httpd_req_t *req)
{
    if (s_ota_busy) {
        return ota_json_err(req, "409 Conflict", "Обновление уже выполняется, подождите перезагрузки");
    }
    s_ota_busy = true;

    const esp_partition_t *target = esp_ota_get_next_update_partition(NULL);
    if (!target) {
        s_ota_busy = false;
        return ota_json_err(req, "500 Internal Server Error",
            "В таблице разделов нет раздела OTA — прошейте partitions.csv из Fix34 (idf.py partition-table-flash)");
    }

    size_t total = req->content_len;
    if (total == 0) {
        s_ota_busy = false;
        return ota_json_err(req, "400 Bad Request", "Пустой запрос: ожидается файл прошивки (.bin)");
    }
    if ((size_t)total > target->size) {
        s_ota_busy = false;
        ESP_LOGE(TAG, "OTA: образ %u байт не помещается в раздел %s (%u байт)",
                 (unsigned)total, target->label, (unsigned)target->size);
        return ota_json_err(req, "400 Bad Request", "Образ больше раздела OTA — файл не той прошивки?");
    }

    ESP_LOGI(TAG, "OTA: приём прошивки %u байт -> раздел %s", (unsigned)total, target->label);
    esp_ota_handle_t oh = 0;
    esp_err_t err = esp_ota_begin(target, total, &oh);
    if (err != ESP_OK) {
        s_ota_busy = false;
        ESP_LOGE(TAG, "OTA: esp_ota_begin failed: %s", esp_err_to_name(err));
        return ota_json_err(req, "500 Internal Server Error", "esp_ota_begin failed (flash busy?)");
    }

    static char buf[8192];
    size_t remaining = total;
    while (remaining > 0) {
        size_t want = (remaining < sizeof(buf)) ? remaining : sizeof(buf);
        int r = httpd_req_recv(req, buf, want);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;   /* ждём дальше */
        if (r <= 0) {
            esp_ota_abort(oh);
            s_ota_busy = false;
            ESP_LOGE(TAG, "OTA: соединение прервано, осталось %u байт", (unsigned)remaining);
            return ota_json_err(req, "400 Bad Request", "Соединение прервано во время передачи");
        }
        err = esp_ota_write(oh, buf, r);
        if (err != ESP_OK) {
            esp_ota_abort(oh);
            s_ota_busy = false;
            ESP_LOGE(TAG, "OTA: esp_ota_write failed: %s", esp_err_to_name(err));
            return ota_json_err(req, "500 Internal Server Error", "Ошибка записи во flash (esp_ota_write)");
        }
        remaining -= (size_t)r;
    }

    err = esp_ota_end(oh);   /* проверка целостности образа (SHA256) */
    if (err != ESP_OK) {
        s_ota_busy = false;
        ESP_LOGE(TAG, "OTA: esp_ota_end failed: %s", esp_err_to_name(err));
        if (err == ESP_ERR_OTA_VALIDATE_FAILED) {
            return ota_json_err(req, "400 Bad Request", "Образ не прошёл проверку — это точно файл прошивки ESP32 (.bin)?");
        }
        return ota_json_err(req, "500 Internal Server Error", "esp_ota_end failed");
    }

    err = esp_ota_set_boot_partition(target);
    if (err != ESP_OK) {
        s_ota_busy = false;
        ESP_LOGE(TAG, "OTA: esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
        return ota_json_err(req, "500 Internal Server Error", "Не удалось назначить загрузку с нового образа");
    }

    ESP_LOGI(TAG, "OTA: прошивка %u байт принята, загрузка с раздела %s, перезагрузка через 2 с",
             (unsigned)total, target->label);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\",\"reboot\":true}");
    vTaskDelay(pdMS_TO_TICKS(2000));   /* дать ответу уйти в сеть */
    esp_restart();
    return ESP_OK;   /* сюда не доходит */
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

    // Fix10: датчик температуры чипа ESP32-S3 (для вкладки Log)
    // Fix26: конфиг с явными границами (-20..85) на ESP32-S3 приводит к ошибке
    // «temperature_sensor: choose_best_range — Out of testing range» (валидные
    // диапазоны S3: -10..80, -30..50, 50..125), датчик не заводился и температура
    // чипа была n/a.
    // Fix33: temperature_sensor_install(NULL, ...) в IDF v6.0 НЕ поддерживается —
    // первый аргумент обязан быть непустым (ESP_RETURN_ON_FALSE(tsens_config &&
    // ret_tsens) в temperature_sensor.c:135) — отсюда «Invalid argument» и
    // «temperature sensor install failed» в логе загрузки Fix32. Передаём
    // TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80) — точное попадание в штатный
    // интервал S3 (тот же вариант, что на CH6 с Fix28).
    temperature_sensor_config_t tsens_cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
    if (temperature_sensor_install(&tsens_cfg, &s_tsens) == ESP_OK) {
        if (temperature_sensor_enable(s_tsens) != ESP_OK) {
            s_tsens = NULL;
        }
    } else {
        s_tsens = NULL;
        ESP_LOGW(TAG, "temperature sensor install failed — chip temp will be n/a");
    }

    // Fix10: CPU-зонды по одному на ядро (приоритет простоя, стек 2.5 КБ)
    if (xTaskCreatePinnedToCore(cpu_probe_task, "cpu0_probe", 2560,
                                (void *)(intptr_t)0, tskIDLE_PRIORITY, NULL, 0) != pdPASS) {
        ESP_LOGW(TAG, "cpu0 probe task create failed");
    }
    if (xTaskCreatePinnedToCore(cpu_probe_task, "cpu1_probe", 2560,
                                (void *)(intptr_t)1, tskIDLE_PRIORITY, NULL, 1) != pdPASS) {
        ESP_LOGW(TAG, "cpu1 probe task create failed");
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    /* Fix29: исчерпание сокетов lwIP ломало связь между устройствами.

       CONFIG_LWIP_MAX_SOCKETS был 10, а esp_http_server по умолчанию берёт
       себе max_open_sockets = LWIP-3 = 7 сессий: httpd занимал 7+3=10
       сокетов — ВЕСЬ пул. mDNS 2 (UDP) + SNTP 1 + DNS 1 уже не помещались,
       и исходящие соединения net_sync (команды /api/net/cmd соседу,
       опрос объектов) отваливались: в логе
         «esp-tls: Failed to create socket ...»
         «transport_base: Failed to open a new connection: 32770»
         «httpd_accept_conn: error in accept (23)» (EMFILE).
       Команда «ТО» при этом могла не уйти соседу даже при его доступности.

       Решение (то же, что на CH6 в его Fix28):
       1) CONFIG_LWIP_MAX_SOCKETS 10 -> 20 (sdkconfig);
       2) max_open_sockets = 8 явно (httpd 8+3=11; mDNS 2 + SNTP 1 + DNS 1
          + исходящие net_sync = 15..17 из 20 — есть запас);
       3) lru_purge_enable = false — при 8 сессиях (браузер держит максимум
          6 на хост) пурж не нужен; когда сессий нет, сервер просто не
          слушает accept (FD_SET listen_fd только при httpd_is_sess_available)
          — соединение подождёт и подключится позже, БЕЗ гонки закрытия. */
    config.lru_purge_enable = false;
    /* Fix30: 8 -> 10 сессий (симметрично CH6): браузер до 6 сессий + опросы
       соседей + команды — раньше приёмник отказывал в accept и опрос
       валился по таймауту. 10+3=13 из 20 — запас сохранён. */
    /* Fix31: страховка пула сокетов lwIP. Вся сетевая пара рассчитана на
       CONFIG_LWIP_MAX_SOCKETS >= 30: httpd до 11 сокетов (10 сессий +
       слушающий), mDNS 2, MQTT 1, SNTP/DNS 1, исходящие соединения net_sync
       2 (опрос соседа /api/net/objects каждые 2 с + команды /api/net/cmd).
       Прошивка DM4 до Fix31 собиралась со старым sdkconfig, где
       LWIP_MAX_SOCKETS оставался дефолтным (=10): пул был занят httpd и
       браузером, исходящие опросы соседа не помещались — net-объекты CH6
       в DM4 не появлялись вовсе. Теперь, если в сборке окажется «урезанный»
       sdkconfig, сессии httpd ограничиваются так, чтобы соседей опрашивать
       хватало, и в лог пишется явное требование заменить sdkconfig. */
    {
        int lwip_socks = CONFIG_LWIP_MAX_SOCKETS;
        int want_sessions = 10;
        if (lwip_socks < want_sessions + 8) {
            want_sessions = lwip_socks - 8;
            if (want_sessions < 4) want_sessions = 4;
            ESP_LOGE(TAG, "CONFIG_LWIP_MAX_SOCKETS=%d — МАЛО: исходящие опросы "
                          "соседей не помещались в пул сокетов, net-объекты "
                          "соседа не появлялись. Замените sdkconfig из архива "
                          "Fix32 (CONFIG_LWIP_MAX_SOCKETS=30) и пересоберите.",
                     lwip_socks);
        }
        config.max_open_sockets = want_sessions;
        ESP_LOGI(TAG, "Пул сокетов lwIP: %d | сессий httpd: %d | резерв: mDNS 2 + MQTT 1 + SNTP/DNS 1 + net_sync 2",
                 lwip_socks, config.max_open_sockets);
    }
    // Fix7: убран /api/rs485/echo_test; добавлены /api/channel_name, /api/gpio, /api/ow_dev
    // Fix8: + /api/channel_comment, /api/ain_dev, /api/rs485/entities(GET/POST),
    //         /api/rs485/poll, /api/snapshot(GET), /api/snapshot/save, /api/snapshot/restore
    // Fix22: обработчиков стало 69 — лимит 64 уже превышалcя (в логе
    //         «no slots left»: 2 последних handler'а не регистрировались),
    //         + 3 слота под /api/autoblock (GET/POST/DELETE).
    // Fix28: обработчиков 73 (+ /api/net/toggle) — лимит 80 сохранён.
    config.max_uri_handlers = 90;
    config.stack_size = 8192;
    config.core_id = 0;

    if (httpd_start(&server, &config) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start webserver");
        return;
    }

    reg(server, "/",                        HTTP_GET,   root_get_handler, NULL);
    reg(server, "/favicon.ico",             HTTP_GET,   favicon_handler,  NULL);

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

    // Fix22: функциональные блоки (UDFB) для автоматизации
    reg(server, "/api/autoblock",           HTTP_GET,   autoblock_api_get_handler, NULL);
    reg(server, "/api/autoblock",           HTTP_POST,  autoblock_api_post_handler, NULL);
    reg(server, "/api/autoblock/delete",    HTTP_DELETE, autoblock_api_delete_handler, NULL);

    // RS485 Modbus API (Fix7: эхо-тест убран; read/write принимают fc)
    reg(server, "/api/rs485/status",        HTTP_GET,   rs485_status_get_handler, NULL);
    reg(server, "/api/rs485/read",          HTTP_POST,  rs485_api_read_handler, NULL);
    reg(server, "/api/rs485/write",         HTTP_POST,  rs485_api_write_handler, NULL);

    // Fix3: RS485 XYE (Midea) API
    reg(server, "/api/rs485/xye",           HTTP_GET,   rs485_xye_api_get_handler, NULL);
    reg(server, "/api/rs485/xye/frames",    HTTP_GET,   rs485_xye_frames_api_get_handler, NULL);
    reg(server, "/api/rs485/xye/task",      HTTP_POST,  rs485_xye_task_api_post_handler, NULL);
    reg(server, "/api/rs485/xye/cmd",       HTTP_POST,  rs485_xye_cmd_api_post_handler, NULL);
    reg(server, "/api/rs485/xye/emu",       HTTP_POST,  rs485_xye_emu_api_post_handler, NULL);
    reg(server, "/api/rs485/xye/emu/set",   HTTP_POST,  rs485_xye_emu_set_api_post_handler, NULL);

    // каналы
    reg(server, "/api/status",              HTTP_GET,   status_get_handler, NULL);
    reg(server, "/api/set",                 HTTP_POST,  set_post_handler, NULL);
    reg(server, "/api/set_all",             HTTP_POST,  set_all_post_handler, NULL);
    reg(server, "/api/toggle",              HTTP_POST,  toggle_post_handler, NULL);      // ЭТАП 4

    // ЭТАП 4: MQTT-настройки для формы, перезагрузка
    reg(server, "/api/mqtt",                HTTP_GET,   mqtt_api_get_handler, NULL);
    reg(server, "/api/system/reboot",       HTTP_POST,  reboot_post_handler, NULL);

    // Fix34: OTA-обновление прошивки (вкладка «Настройки» → «Обновление устройства»)
    reg(server, "/api/ota",                 HTTP_GET,   ota_status_get_handler, NULL);
    reg(server, "/api/ota/upload",          HTTP_POST,  ota_upload_post_handler, NULL);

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
    reg(server, "/api/ch_conf",             HTTP_POST,  ch_conf_post_handler, NULL);
    reg(server, "/api/channel_mqtt",        HTTP_POST,  channel_mqtt_post_handler, NULL);
    reg(server, "/api/button_mqtt",         HTTP_POST,  button_mqtt_post_handler, NULL);
    reg(server, "/api/onewire",             HTTP_GET,   onewire_api_get_handler, NULL);
    reg(server, "/api/onewire/scan",        HTTP_POST,  onewire_api_scan_handler, NULL);

    // Fix7: переименование выходов, GPIO-реле 13/14/21, имена/флаги датчиков
    reg(server, "/api/channel_name",        HTTP_POST,  channel_name_post_handler, NULL);
    reg(server, "/api/gpio",                HTTP_POST,  gpio_post_handler, NULL);
    reg(server, "/api/gpio/diag",           HTTP_GET,   gpio_diag_get_handler, NULL);      // Fix43: самопроверка GPIO
    reg(server, "/api/ow_dev",              HTTP_POST,  ow_dev_post_handler, NULL);

    // Fix8: комментарии, AIN (имя/MQTT/комментарий), Modbus-объекты, опрос, образы
    reg(server, "/api/channel_comment",     HTTP_POST,  channel_comment_post_handler, NULL);
    reg(server, "/api/gpio_comment",        HTTP_POST,  gpio_comment_post_handler, NULL);   // Fix9
    reg(server, "/api/ain_dev",             HTTP_POST,  ain_dev_post_handler, NULL);
    reg(server, "/api/rs485/entities",      HTTP_GET,   rs485_entities_get_handler, NULL);
    reg(server, "/api/rs485/entities",      HTTP_POST,  rs485_entities_post_handler, NULL);
    reg(server, "/api/rs485/poll",          HTTP_POST,  rs485_poll_post_handler, NULL);
    reg(server, "/api/rs485/scan",          HTTP_GET,   rs485_scan_get_handler, NULL);   // Fix21: сканер slave
    reg(server, "/api/rs485/scan",          HTTP_POST,  rs485_scan_post_handler, NULL);  // Fix21: сканер slave
    reg(server, "/api/rs485/map",           HTTP_GET,   rs485_map_get_handler, NULL);    // Fix14
    reg(server, "/api/rs485/map",           HTTP_POST,  rs485_map_post_handler, NULL);   // Fix14
    reg(server, "/api/snapshot",            HTTP_GET,   snapshot_get_handler, NULL);
    reg(server, "/api/snapshot/save",       HTTP_POST,  snapshot_save_handler, NULL);
    reg(server, "/api/snapshot/restore",    HTTP_POST,  snapshot_restore_handler, NULL);

    // Fix5: веб-вкладка Log
    reg(server, "/api/log",                 HTTP_GET,   log_api_get_handler, NULL);
    reg(server, "/api/log/clear",           HTTP_POST,  log_api_clear_handler, NULL);
    // Fix10: параметры системы (вкладка Log) + «Сохранить всё» (значок в ряду вкладок)
    reg(server, "/api/system/stats",        HTTP_GET,   system_stats_get_handler, NULL);
    reg(server, "/api/save_all",            HTTP_POST,  save_all_post_handler, NULL);
    // Fix11: mDNS (вкладка "mDNS") — конфиг, применение и поиск устройств
    reg(server, "/api/mdns",                HTTP_GET,   mdns_api_get_handler, NULL);
    reg(server, "/api/mdns",                HTTP_POST,  mdns_api_post_handler, NULL);
    reg(server, "/api/mdns/discover",       HTTP_POST,  mdns_discover_post_handler, NULL);

    // Fix11 (этап 2): сетевые объекты (обмен между устройствами по mDNS)
    reg(server, "/api/net/objects",         HTTP_GET,   net_objects_get_handler, NULL);
    reg(server, "/api/net/list",            HTTP_GET,   net_list_get_handler, NULL);
    reg(server, "/api/net/publish",         HTTP_POST,  net_publish_post_handler, NULL);
    reg(server, "/api/net/cmd",             HTTP_POST,  net_cmd_post_handler, NULL);   // Fix27
    reg(server, "/api/net/toggle",          HTTP_POST,  net_toggle_post_handler, NULL); // Fix28: переключить объект со вкладки «Сетевые объекты»

    // Fix24: время устройства — NTP-сервер / RTC DS3231 / часовой пояс
    reg(server, "/api/time",                HTTP_GET,   time_api_get_handler, NULL);
    reg(server, "/api/time",                HTTP_POST,  time_api_post_handler, NULL);

    // Fix45: оповещения (Telegram)
    reg(server, "/api/notify",              HTTP_GET,   notify_api_get_handler, NULL);
    reg(server, "/api/notify",              HTTP_POST,  notify_api_post_handler, NULL);
    reg(server, "/api/notify/test",         HTTP_POST,  notify_test_post_handler, NULL);
    reg(server, "/api/notify/diag",         HTTP_GET,   notify_diag_get_handler, NULL);   // Fix46

    reg(server, "/*",                       HTTP_OPTIONS, options_handler, NULL);

    ESP_LOGI(TAG, "Webserver started (SPA интерфейс, этап 4), порт %d", config.server_port);
}

void webserver_update_status(dm4_status_t *status) {
    g_status = status;
}

bool webserver_is_running(void) {
    return server != NULL;
}
