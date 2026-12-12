#include "modules.h"
#include "nvs.h"
#include <string.h>
#include <stdio.h>

// Значения кэшируются в RAM; NVS читается один раз при первом обращении.
static bool s_loaded = false;

static bool s_rs485_en   = false;   // модуль выключен по умолчанию
static bool s_onewire_en = false;   // модуль выключен по умолчанию

// Fix7: MQTT-автодискавери — по умолчанию ВЫКЛЮЧЕНО для всего.
// Публикация включается значком MQTT в веб-интерфейсе (per-объект).
static bool s_ch_mqtt[4]  = { false, false, false, false };
static bool s_btn_mqtt[4] = { false, false, false, false };
static bool s_gpiomq[GPIO_OUT_COUNT] = { false, false, false };

// Fix7: имена выходов (пустое = "Выход N" по умолчанию)
static char s_ch_names[4][CH_NAME_MAX_LEN];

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
        char key[16];
        for (int i = 0; i < 4; i++) {
            snprintf(key, sizeof(key), "ch%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_ch_mqtt[i] = (v == 1);
            snprintf(key, sizeof(key), "btn%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_btn_mqtt[i] = (v == 1);
        }
        for (int i = 0; i < GPIO_OUT_COUNT; i++) {
            snprintf(key, sizeof(key), "gpiomq%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_gpiomq[i] = (v == 1);
        }
        nvs_close(h);
    }

    // Fix7: имена выходов
    if (nvs_open("chnames", NVS_READONLY, &h) == ESP_OK) {
        char key[8];
        for (int i = 0; i < 4; i++) {
            snprintf(key, sizeof(key), "ch%d", i);
            size_t len = sizeof(s_ch_names[i]);
            if (nvs_get_str(h, key, s_ch_names[i], &len) != ESP_OK) {
                s_ch_names[i][0] = '\0';
            }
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
// MQTT-автодискавери (выходы / кнопки / GPIO)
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

// ---------------------------------------------------------
// Fix7: имена выходов
// ---------------------------------------------------------
void modules_ch_name_get(int ch, char *out, size_t out_len)
{
    if (ch < 0 || ch > 3 || !out || out_len == 0) return;
    load_all();
    snprintf(out, out_len, "%s", s_ch_names[ch]);
}

void modules_ch_name_set(int ch, const char *name)
{
    if (ch < 0 || ch > 3) return;
    load_all();
    if (name) {
        strncpy(s_ch_names[ch], name, CH_NAME_MAX_LEN - 1);
    } else {
        s_ch_names[ch][0] = '\0';
    }
    s_ch_names[ch][CH_NAME_MAX_LEN - 1] = '\0';

    nvs_handle_t h;
    if (nvs_open("chnames", NVS_READWRITE, &h) == ESP_OK) {
        char key[8];
        snprintf(key, sizeof(key), "ch%d", ch);
        nvs_set_str(h, key, s_ch_names[ch]);
        nvs_commit(h);
        nvs_close(h);
    }
}

// ---------------------------------------------------------
// Fix7: датчики 1-Wire — имя/флаг MQTT по адресу
// Ключ = 16 hex-символов адреса (ключи NVS до 15 символов — умещается)
// ---------------------------------------------------------
static void ow_addr_key(uint64_t addr, char *key, size_t sz)
{
    snprintf(key, sz, "%016llX", (unsigned long long)addr);
}

void modules_ow_name_get(uint64_t addr, char *out, size_t out_len)
{
    if (!out || out_len == 0) return;
    out[0] = '\0';
    char key[17];
    ow_addr_key(addr, key, sizeof(key));

    nvs_handle_t h;
    if (nvs_open("ownames", NVS_READONLY, &h) != ESP_OK) return;
    size_t len = out_len;
    if (nvs_get_str(h, key, out, &len) != ESP_OK) out[0] = '\0';
    nvs_close(h);
}

void modules_ow_name_set(uint64_t addr, const char *name)
{
    char key[17];
    ow_addr_key(addr, key, sizeof(key));

    nvs_handle_t h;
    if (nvs_open("ownames", NVS_READWRITE, &h) != ESP_OK) return;
    if (name && name[0]) {
        nvs_set_str(h, key, name);
    } else {
        nvs_erase_key(h, key);   // пустое имя = удалить
    }
    nvs_commit(h);
    nvs_close(h);
}

bool modules_ow_mqtt_enabled(uint64_t addr)
{
    char key[17];
    ow_addr_key(addr, key, sizeof(key));

    nvs_handle_t h;
    if (nvs_open("mqttmap", NVS_READONLY, &h) != ESP_OK) return false;
    uint8_t v = 0;
    bool en = (nvs_get_u8(h, key, &v) == ESP_OK && v == 1);
    nvs_close(h);
    return en;
}

void modules_ow_mqtt_set(uint64_t addr, bool en)
{
    char key[17];
    ow_addr_key(addr, key, sizeof(key));

    nvs_handle_t h;
    if (nvs_open("mqttmap", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, key, en ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
}

// ---------------------------------------------------------
// Fix7: GPIO-выходы 13/14/21 — флаг MQTT
// ---------------------------------------------------------
bool modules_gpio_mqtt_enabled(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return false;
    load_all();
    return s_gpiomq[idx];
}

void modules_gpio_mqtt_set(int idx, bool en)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    load_all();
    s_gpiomq[idx] = en;
    char key[16];
    snprintf(key, sizeof(key), "gpiomq%d", idx);
    save_mqtt_flag(key, en);
}
