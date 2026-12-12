#include "modules.h"
#include "nvs.h"
#include <string.h>
#include <stdio.h>

// Значения кэшируются в RAM; NVS читается один раз при первом обращении.
static bool s_loaded = false;

static bool s_rs485_en   = false;   // модуль выключен по умолчанию
static bool s_onewire_en = false;   // модуль выключен по умолчанию

// MQTT-автодискавери: по умолчанию включено для всех выходов и кнопок
// (соответствует прежнему поведению прошивки, где всё публиковалось всегда).
static bool s_ch_mqtt[4]  = { true, true, true, true };
static bool s_btn_mqtt[4] = { true, true, true, true };

static void load_all(void)
{
    if (s_loaded) return;
    s_loaded = true;

    nvs_handle_t h;
    if (nvs_open("modules", NVS_READONLY, &h) == ESP_OK) {
        uint8_t v = 0;
        if (nvs_get_u8(h, "rs485", &v) == ESP_OK)   s_rs485_en   = (v == 1);
        if (nvs_get_u8(h, "onewire", &v) == ESP_OK) s_onewire_en = (v == 1);
        nvs_close(h);
    }

    if (nvs_open("mqttmap", NVS_READONLY, &h) == ESP_OK) {
        uint8_t v = 0;
        char key[8];
        for (int i = 0; i < 4; i++) {
            snprintf(key, sizeof(key), "ch%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_ch_mqtt[i] = (v == 1);
            snprintf(key, sizeof(key), "btn%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_btn_mqtt[i] = (v == 1);
        }
        nvs_close(h);
    }
}

// ---------------------------------------------------------
// Модули (RS485 / 1-WIRE)
// ---------------------------------------------------------
bool modules_rs485_enabled(void)   { load_all(); return s_rs485_en; }
bool modules_onewire_enabled(void) { load_all(); return s_onewire_en; }

static void save_module_flag(const char *key, bool en)
{
    nvs_handle_t h;
    if (nvs_open("modules", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, key, en ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
}

void modules_set_rs485(bool en)
{
    load_all();
    s_rs485_en = en;
    save_module_flag("rs485", en);
}

void modules_set_onewire(bool en)
{
    load_all();
    s_onewire_en = en;
    save_module_flag("onewire", en);
}

// ---------------------------------------------------------
// MQTT-автодискавери (выходы / кнопки)
// ---------------------------------------------------------
bool modules_ch_mqtt_enabled(int ch)
{
    if (ch < 0 || ch > 3) return false;
    load_all();
    return s_ch_mqtt[ch];
}

bool modules_btn_mqtt_enabled(int btn)
{
    if (btn < 0 || btn > 3) return false;
    load_all();
    return s_btn_mqtt[btn];
}

static void save_mqtt_flag(const char *key, bool en)
{
    nvs_handle_t h;
    if (nvs_open("mqttmap", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, key, en ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
}

void modules_set_ch_mqtt(int ch, bool en)
{
    if (ch < 0 || ch > 3) return;
    load_all();
    s_ch_mqtt[ch] = en;
    char key[8];
    snprintf(key, sizeof(key), "ch%d", ch);
    save_mqtt_flag(key, en);
}

void modules_set_btn_mqtt(int btn, bool en)
{
    if (btn < 0 || btn > 3) return;
    load_all();
    s_btn_mqtt[btn] = en;
    char key[8];
    snprintf(key, sizeof(key), "btn%d", btn);
    save_mqtt_flag(key, en);
}
