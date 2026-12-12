#include "mqtt_manager.h"
#include "esp_log.h"
#include "mqtt_client.h"
#include "nvs.h"
#include "cJSON.h"
#include "mcp4728.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <strings.h>
#include <ctype.h>

static const char *TAG = "MQTT_MANAGER";

static char s_device_id[32] = "dm4_unknown";
static mqtt_settings_t s_settings = {
    .enabled = false,
    .host = "192.168.1.2",
    .port = 1883,
    .user = "",
    .pass = "",
    .device_name = "DM4"
};

static esp_mqtt_client_handle_t s_client = NULL;
static dm4_status_t *s_status = NULL;

/* HOTFIX: состояние подключения отслеживаем сами, по событиям.
   esp_mqtt_client_is_connected() в ESP-IDF v6 недоступна. */
static volatile bool s_mqtt_connected = false;

// ==============================
// NVS helpers
// ==============================
static void load_settings(void)
{
    nvs_handle_t handle;
    if (nvs_open("mqtt", NVS_READONLY, &handle) != ESP_OK) return;

    uint8_t enabled = 0;
    if (nvs_get_u8(handle, "enabled", &enabled) == ESP_OK) {
        s_settings.enabled = (enabled == 1);
    }

    size_t len = sizeof(s_settings.host);
    if (nvs_get_str(handle, "host", s_settings.host, &len) != ESP_OK) {
        strcpy(s_settings.host, "192.168.1.2");
    }

    uint16_t port = 1883;
    if (nvs_get_u16(handle, "port", &port) == ESP_OK) {
        s_settings.port = port;
    }

    len = sizeof(s_settings.user);
    if (nvs_get_str(handle, "user", s_settings.user, &len) != ESP_OK) {
        s_settings.user[0] = '\0';
    }

    len = sizeof(s_settings.pass);
    if (nvs_get_str(handle, "pass", s_settings.pass, &len) != ESP_OK) {
        s_settings.pass[0] = '\0';
    }

    len = sizeof(s_settings.device_name);
    if (nvs_get_str(handle, "device_name", s_settings.device_name, &len) != ESP_OK) {
        strcpy(s_settings.device_name, "DM4");
    }

    nvs_close(handle);
}

static void save_settings(const mqtt_settings_t *settings)
{
    nvs_handle_t handle;
    if (nvs_open("mqtt", NVS_READWRITE, &handle) != ESP_OK) return;

    nvs_set_u8(handle, "enabled", settings->enabled ? 1 : 0);
    nvs_set_str(handle, "host", settings->host);
    nvs_set_u16(handle, "port", settings->port);
    nvs_set_str(handle, "user", settings->user);
    nvs_set_str(handle, "pass", settings->pass);
    nvs_set_str(handle, "device_name", settings->device_name);
    nvs_commit(handle);
    nvs_close(handle);

    s_settings = *settings;
}

// ==============================
// Device ID generation
// ==============================
static void generate_device_id(const char *mac_str)
{
    char tmp[13] = {0};
    size_t j = 0;
    for (size_t i = 0; mac_str[i] && j < sizeof(tmp) - 1; i++) {
        if (mac_str[i] != ':' && mac_str[i] != ' ') {
            tmp[j++] = (char)tolower((unsigned char)mac_str[i]);
        }
    }
    tmp[j] = '\0';
    snprintf(s_device_id, sizeof(s_device_id), "dm4_%s", tmp);
}

// ==============================
// Publish helpers
// ==============================
static void publish_discovery(void)
{
    if (!s_client) return;

    // Светодиоды
    for (int i = 0; i < 4; i++) {
        char topic[128];
        snprintf(topic, sizeof(topic), "homeassistant/light/%s/ch%d/config", s_device_id, i + 1);

        cJSON *root = cJSON_CreateObject();
        char name[64];
        snprintf(name, sizeof(name), "DM4 Channel %c", 'A' + i);
        cJSON_AddStringToObject(root, "name", name);

        char unique[64];
        snprintf(unique, sizeof(unique), "%s_light_ch%d_v2", s_device_id, i + 1);
        cJSON_AddStringToObject(root, "unique_id", unique);

        char state_topic[128], command_topic[128];
        char brightness_state[128], brightness_command[128];

        snprintf(state_topic, sizeof(state_topic), "homeassistant/light/%s/ch%d/state", s_device_id, i + 1);
        snprintf(command_topic, sizeof(command_topic), "homeassistant/light/%s/ch%d/set", s_device_id, i + 1);
        snprintf(brightness_state, sizeof(brightness_state), "homeassistant/light/%s/ch%d/brightness", s_device_id, i + 1);
        snprintf(brightness_command, sizeof(brightness_command), "homeassistant/light/%s/ch%d/brightness_set", s_device_id, i + 1);

        cJSON_AddStringToObject(root, "state_topic", state_topic);
        cJSON_AddStringToObject(root, "command_topic", command_topic);
        cJSON_AddStringToObject(root, "brightness_topic", brightness_state);
        cJSON_AddStringToObject(root, "brightness_state_topic", brightness_state);   /* HOTFIX: стандартный ключ discovery HA */
        cJSON_AddStringToObject(root, "brightness_command_topic", brightness_command);
        cJSON_AddBoolToObject(root, "brightness", true);

        cJSON *dev = cJSON_CreateObject();
        cJSON_AddStringToObject(dev, "identifiers", s_device_id);
        cJSON_AddStringToObject(dev, "name", s_settings.device_name);
        cJSON_AddStringToObject(dev, "manufacturer", "KinCony");
        cJSON_AddStringToObject(dev, "model", "DM4");
        cJSON_AddItemToObject(root, "device", dev);

        char *json = cJSON_Print(root);
        if (json) {
            esp_mqtt_client_publish(s_client, topic, json, 0, 1, 1);   /* HOTFIX: retain */
            free(json);
        }
        cJSON_Delete(root);
    }

    // Аналоговые датчики
    for (int i = 0; i < 4; i++) {
        char topic[128];
        snprintf(topic, sizeof(topic), "homeassistant/sensor/%s/analog%d/config", s_device_id, i);

        cJSON *root = cJSON_CreateObject();
        char name[64];
        snprintf(name, sizeof(name), "DM4 Analog%d", i);
        cJSON_AddStringToObject(root, "name", name);

        char unique[64];
        snprintf(unique, sizeof(unique), "%s_sensor%d", s_device_id, i);
        cJSON_AddStringToObject(root, "unique_id", unique);

        char state_topic[128];
        snprintf(state_topic, sizeof(state_topic), "homeassistant/sensor/%s/analog%d/state", s_device_id, i);
        cJSON_AddStringToObject(root, "state_topic", state_topic);
        cJSON_AddStringToObject(root, "unit_of_measurement", "V");

        cJSON *dev = cJSON_CreateObject();
        cJSON_AddStringToObject(dev, "identifiers", s_device_id);
        cJSON_AddStringToObject(dev, "name", s_settings.device_name);
        cJSON_AddStringToObject(dev, "manufacturer", "KinCony");
        cJSON_AddStringToObject(dev, "model", "DM4");
        cJSON_AddItemToObject(root, "device", dev);

        char *json = cJSON_Print(root);
        if (json) {
            esp_mqtt_client_publish(s_client, topic, json, 0, 1, 1);   /* HOTFIX: retain */
            free(json);
        }
        cJSON_Delete(root);
    }

    // Кнопки
    for (int i = 0; i < 4; i++) {
        char topic[128];
        snprintf(topic, sizeof(topic), "homeassistant/binary_sensor/%s/button%d/config", s_device_id, i);

        cJSON *root = cJSON_CreateObject();
        char name[64];
        snprintf(name, sizeof(name), "DM4 Button%d", i + 1);
        cJSON_AddStringToObject(root, "name", name);

        char unique[64];
        snprintf(unique, sizeof(unique), "%s_button%d", s_device_id, i);
        cJSON_AddStringToObject(root, "unique_id", unique);

        char state_topic[128];
        snprintf(state_topic, sizeof(state_topic), "homeassistant/binary_sensor/%s/button%d/state", s_device_id, i);
        cJSON_AddStringToObject(root, "state_topic", state_topic);

        cJSON *dev = cJSON_CreateObject();
        cJSON_AddStringToObject(dev, "identifiers", s_device_id);
        cJSON_AddStringToObject(dev, "name", s_settings.device_name);
        cJSON_AddStringToObject(dev, "manufacturer", "KinCony");
        cJSON_AddStringToObject(dev, "model", "DM4");
        cJSON_AddItemToObject(root, "device", dev);

        char *json = cJSON_Print(root);
        if (json) {
            esp_mqtt_client_publish(s_client, topic, json, 0, 1, 1);   /* HOTFIX: retain */
            free(json);
        }
        cJSON_Delete(root);
    }
}

// Публикация discovery для автоматизации
static void mqtt_manager_publish_all_automation(void)
{
    uint8_t count = automation_get_rule_count();
    for (uint8_t i = 0; i < count; i++) {
        automation_rule_t rule;
        automation_state_t state;
        if (automation_get_rule(i, &rule)) {
            if (!rule.enabled) continue;
            automation_get_state(i, &state);
            mqtt_manager_publish_automation(&rule, &state);
            mqtt_manager_publish_automation_state(&rule, &state);
        }
    }
}

// ==============================
// MQTT event handler
// ==============================
static void mqtt_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t event = event_data;

    if (event_id == MQTT_EVENT_CONNECTED) {
        ESP_LOGI(TAG, "MQTT connected");
        s_mqtt_connected = true;
        publish_discovery();
        mqtt_manager_publish_all_automation();

        for (int i = 0; i < 4; i++) {
            char topic[128];
            snprintf(topic, sizeof(topic), "homeassistant/light/%s/ch%d/set", s_device_id, i + 1);
            esp_mqtt_client_subscribe(s_client, topic, 0);

            snprintf(topic, sizeof(topic), "homeassistant/light/%s/ch%d/brightness_set", s_device_id, i + 1);
            esp_mqtt_client_subscribe(s_client, topic, 0);
        }
    }
    else if (event_id == MQTT_EVENT_DISCONNECTED) {
        ESP_LOGW(TAG, "MQTT disconnected");
        s_mqtt_connected = false;
    }
    else if (event_id == MQTT_EVENT_ERROR) {
        ESP_LOGW(TAG, "MQTT error (MQTT_EVENT_ERROR)");
        s_mqtt_connected = false;
    }
    else if (event_id == MQTT_EVENT_DATA) {
        if (!event->topic || !event->data) return;

        char topic_buf[128];
        if (event->topic_len >= sizeof(topic_buf)) return;
        memcpy(topic_buf, event->topic, event->topic_len);
        topic_buf[event->topic_len] = '\0';

        char *payload = malloc(event->data_len + 1);
        if (!payload) return;
        memcpy(payload, event->data, event->data_len);
        payload[event->data_len] = '\0';

        ESP_LOGI(TAG, "MQTT DATA: topic=%s, data=%s", topic_buf, payload);

        int ch = -1;
        bool is_brightness = false;
        if (strstr(topic_buf, "/ch1/set")) ch = 0;
        else if (strstr(topic_buf, "/ch2/set")) ch = 1;
        else if (strstr(topic_buf, "/ch3/set")) ch = 2;
        else if (strstr(topic_buf, "/ch4/set")) ch = 3;
        else if (strstr(topic_buf, "/ch1/brightness_set")) { ch = 0; is_brightness = true; }
        else if (strstr(topic_buf, "/ch2/brightness_set")) { ch = 1; is_brightness = true; }
        else if (strstr(topic_buf, "/ch3/brightness_set")) { ch = 2; is_brightness = true; }
        else if (strstr(topic_buf, "/ch4/brightness_set")) { ch = 3; is_brightness = true; }

        if (ch < 0) {
            free(payload);
            return;
        }

        float new_brightness = -1.0f;

        if (is_brightness) {
            if (payload[0] != '{') {
                char *endptr = NULL;
                long val = strtol(payload, &endptr, 10);
                if (endptr != payload && *endptr == '\0') {
                    new_brightness = (float)(val * 100) / 255.0f;
                }
            } else {
                cJSON *root = cJSON_Parse(payload);
                if (root) {
                    cJSON *brightness = cJSON_GetObjectItem(root, "brightness");
                    if (brightness && cJSON_IsNumber(brightness)) {
                        new_brightness = (float)(brightness->valueint * 100) / 255.0f;
                    }
                    cJSON_Delete(root);
                }
            }
        } else {
            if (payload[0] != '{') {
                if (strcasecmp(payload, "ON") == 0) {
                    if (s_status && s_status->brightness[ch] > 0) {
                        new_brightness = s_status->brightness[ch];
                    } else {
                        new_brightness = 100.0f;
                    }
                }
                else if (strcasecmp(payload, "OFF") == 0) {
                    new_brightness = 0.0f;
                }
            } else {
                cJSON *root = cJSON_Parse(payload);
                if (root) {
                    cJSON *state = cJSON_GetObjectItem(root, "state");
                    if (state && cJSON_IsString(state)) {
                        if (strcasecmp(state->valuestring, "ON") == 0) {
                            if (s_status && s_status->brightness[ch] > 0) {
                                new_brightness = s_status->brightness[ch];
                            } else {
                                new_brightness = 100.0f;
                            }
                        }
                        else new_brightness = 0.0f;
                    }

                    cJSON *brightness = cJSON_GetObjectItem(root, "brightness");
                    if (brightness && cJSON_IsNumber(brightness)) {
                        new_brightness = (float)(brightness->valueint * 100) / 255.0f;
                    }
                    cJSON_Delete(root);
                }
            }
        }

        free(payload);

        if (new_brightness >= 0.0f) {
            if (new_brightness > 100.0f) new_brightness = 100.0f;
            esp_err_t err = mcp4728_set_voltage_percent(I2C_NUM_0, (mcp4728_channel_t)ch, new_brightness);
            ESP_LOGI(TAG, "Setting CH%d to %.1f%% (err=%s)", ch, new_brightness, esp_err_to_name(err));
            if (s_status) {
                s_status->brightness[ch] = new_brightness;
            }
            mqtt_manager_publish_status(s_status);
        }
    }
}

// ==============================
// Новые функции публикации автоматизации
// ==============================
void mqtt_manager_publish_automation(const automation_rule_t *rule, const automation_state_t *state)
{
    if (!s_client || !rule || !state) return;

    char topic[128];
    char unique[64];

    if (rule->sensor_type == SENSOR_TYPE_MOTION) {
        snprintf(topic, sizeof(topic), "homeassistant/binary_sensor/%s/rule_%d/config", s_device_id, rule->id);
        snprintf(unique, sizeof(unique), "%s_rule_%d_motion", s_device_id, rule->id);

        cJSON *root = cJSON_CreateObject();
        char name[64];
        const char *rule_name = rule->name[0] ? rule->name : "DM4 Motion Rule";
        snprintf(name, sizeof(name), "%s (Motion)", rule_name);
        cJSON_AddStringToObject(root, "name", name);
        cJSON_AddStringToObject(root, "unique_id", unique);

        char state_topic[128];
        snprintf(state_topic, sizeof(state_topic), "homeassistant/binary_sensor/%s/rule_%d/state", s_device_id, rule->id);
        cJSON_AddStringToObject(root, "state_topic", state_topic);

        cJSON *dev = cJSON_CreateObject();
        cJSON_AddStringToObject(dev, "identifiers", s_device_id);
        cJSON_AddStringToObject(dev, "name", s_settings.device_name);
        cJSON_AddStringToObject(dev, "manufacturer", "KinCony");
        cJSON_AddStringToObject(dev, "model", "DM4");
        cJSON_AddItemToObject(root, "device", dev);

        char *json = cJSON_Print(root);
        if (json) {
            esp_mqtt_client_publish(s_client, topic, json, 0, 1, 1);
            free(json);
        }
        cJSON_Delete(root);
    }
    else if (rule->sensor_type == SENSOR_TYPE_TEMPERATURE) {
        snprintf(topic, sizeof(topic), "homeassistant/sensor/%s/rule_%d/config", s_device_id, rule->id);
        snprintf(unique, sizeof(unique), "%s_rule_%d_temp", s_device_id, rule->id);

        cJSON *root = cJSON_CreateObject();
        char name[64];
        const char *rule_name = rule->name[0] ? rule->name : "DM4 Temp Rule";
        snprintf(name, sizeof(name), "%s (Temperature)", rule_name);
        cJSON_AddStringToObject(root, "name", name);
        cJSON_AddStringToObject(root, "unique_id", unique);

        char state_topic[128];
        snprintf(state_topic, sizeof(state_topic), "homeassistant/sensor/%s/rule_%d/state", s_device_id, rule->id);
        cJSON_AddStringToObject(root, "state_topic", state_topic);

        cJSON *dev = cJSON_CreateObject();
        cJSON_AddStringToObject(dev, "identifiers", s_device_id);
        cJSON_AddStringToObject(dev, "name", s_settings.device_name);
        cJSON_AddStringToObject(dev, "manufacturer", "KinCony");
        cJSON_AddStringToObject(dev, "model", "DM4");
        cJSON_AddItemToObject(root, "device", dev);

        char *json = cJSON_Print(root);
        if (json) {
            esp_mqtt_client_publish(s_client, topic, json, 0, 1, 1);
            free(json);
        }
        cJSON_Delete(root);
    }
}

void mqtt_manager_publish_automation_state(const automation_rule_t *rule, const automation_state_t *state)
{
    if (!s_client || !rule || !state) return;

    char topic[128];

    if (rule->sensor_type == SENSOR_TYPE_MOTION) {
        snprintf(topic, sizeof(topic), "homeassistant/binary_sensor/%s/rule_%d/state", s_device_id, rule->id);
        const char *payload = state->condition_met ? "ON" : "OFF";
        esp_mqtt_client_publish(s_client, topic, payload, 0, 0, 0);
    }
    else if (rule->sensor_type == SENSOR_TYPE_TEMPERATURE) {
        snprintf(topic, sizeof(topic), "homeassistant/sensor/%s/rule_%d/state", s_device_id, rule->id);
        char payload[32];
        snprintf(payload, sizeof(payload), "%.1f", state->last_reading);
        esp_mqtt_client_publish(s_client, topic, payload, 0, 0, 0);
    }
}

void mqtt_manager_remove_automation(const automation_rule_t *rule)
{
    if (!s_client || !rule) return;

    char topic[128];
    if (rule->sensor_type == SENSOR_TYPE_MOTION) {
        snprintf(topic, sizeof(topic), "homeassistant/binary_sensor/%s/rule_%d/config", s_device_id, rule->id);
    } else {
        snprintf(topic, sizeof(topic), "homeassistant/sensor/%s/rule_%d/config", s_device_id, rule->id);
    }

    esp_mqtt_client_publish(s_client, topic, "", 0, 1, 1);
}

// ==============================
// Public API
// ==============================
void mqtt_manager_init(const char *mac_str)
{
    load_settings();
    if (mac_str) generate_device_id(mac_str);
    ESP_LOGI(TAG, "MQTT device_id: %s", s_device_id);
}

void mqtt_manager_start(dm4_status_t *status)
{
    s_status = status;

    if (!s_settings.enabled) {
        ESP_LOGI(TAG, "MQTT disabled, not starting");
        return;
    }

    if (s_client) {
        ESP_LOGW(TAG, "MQTT client already exists");
        return;
    }

    char uri[128];
    snprintf(uri, sizeof(uri), "mqtt://%s:%d", s_settings.host, s_settings.port);

    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = uri,
        .credentials.username = (s_settings.user[0] != '\0') ? s_settings.user : NULL,
        .credentials.authentication.password = (s_settings.pass[0] != '\0') ? s_settings.pass : NULL,
    };

    s_client = esp_mqtt_client_init(&mqtt_cfg);
    if (!s_client) {
        ESP_LOGE(TAG, "Failed to init MQTT client");
        return;
    }

    esp_mqtt_client_register_event(s_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(s_client);
    ESP_LOGI(TAG, "MQTT client started to %s:%d", s_settings.host, s_settings.port);
}

void mqtt_manager_stop(void)
{
    if (s_client) {
        s_mqtt_connected = false;
        esp_mqtt_client_stop(s_client);
        esp_mqtt_client_destroy(s_client);
        s_client = NULL;
        ESP_LOGI(TAG, "MQTT client stopped");
    }
}

void mqtt_manager_apply_settings(const mqtt_settings_t *settings)
{
    save_settings(settings);

    mqtt_manager_stop();
    if (s_settings.enabled) {
        mqtt_manager_start(s_status);
    }
}

void mqtt_manager_get_settings(mqtt_settings_t *settings)
{
    *settings = s_settings;
}

void mqtt_manager_publish_status(const dm4_status_t *status)
{
    if (!s_client || !status) return;

    for (int i = 0; i < 4; i++) {
        char state_topic[128];
        char brightness_topic[128];

        snprintf(state_topic, sizeof(state_topic), "homeassistant/light/%s/ch%d/state", s_device_id, i + 1);
        snprintf(brightness_topic, sizeof(brightness_topic), "homeassistant/light/%s/ch%d/brightness", s_device_id, i + 1);

        const char *state = (status->brightness[i] > 0) ? "ON" : "OFF";
        esp_mqtt_client_publish(s_client, state_topic, state, 0, 0, 0);

        int brightness = (int)(status->brightness[i] * 2.55f);
        if (brightness > 255) brightness = 255;
        if (brightness < 0) brightness = 0;
        char brightness_str[8];
        snprintf(brightness_str, sizeof(brightness_str), "%d", brightness);
        esp_mqtt_client_publish(s_client, brightness_topic, brightness_str, 0, 0, 0);
    }

    for (int i = 0; i < 4; i++) {
        char topic[128];
        char value[32];
        snprintf(topic, sizeof(topic), "homeassistant/sensor/%s/analog%d/state", s_device_id, i);
        snprintf(value, sizeof(value), "%.3f", status->analog_inputs[i]);
        esp_mqtt_client_publish(s_client, topic, value, 0, 0, 0);
    }

    for (int i = 0; i < 4; i++) {
        char topic[128];
        snprintf(topic, sizeof(topic), "homeassistant/binary_sensor/%s/button%d/state", s_device_id, i);
        const char *value = status->button_state[i] ? "ON" : "OFF";
        esp_mqtt_client_publish(s_client, topic, value, 0, 0, 0);
    }
}

bool mqtt_manager_is_enabled(void)
{
    return s_settings.enabled;
}

bool mqtt_manager_is_connected(void)
{
    return (s_client != NULL) && s_mqtt_connected;
}

// ==============================================
// Публикация состояния ОДНОГО канала (не хватало)
// ==============================================
void mqtt_manager_publish_channel_state(int ch, float brightness)
{
    if (!s_client || ch < 0 || ch > 3) return;

    char topic[128];

    snprintf(topic, sizeof(topic), "homeassistant/light/%s/ch%d/state", s_device_id, ch + 1);
    const char *state = (brightness > 0) ? "ON" : "OFF";
    esp_mqtt_client_publish(s_client, topic, state, 0, 0, 1);

    snprintf(topic, sizeof(topic), "homeassistant/light/%s/ch%d/brightness", s_device_id, ch + 1);
    int b = (int)(brightness * 2.55f);
    if (b > 255) b = 255;
    if (b < 0) b = 0;
    char bs[8];
    snprintf(bs, sizeof(bs), "%d", b);
    esp_mqtt_client_publish(s_client, topic, bs, 0, 0, 1);
}