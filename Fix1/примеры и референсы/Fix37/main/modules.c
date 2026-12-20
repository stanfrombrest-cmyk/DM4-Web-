#include "modules.h"
#include "nvs.h"
#include "esp_log.h"   // Fix10: лог ошибок NVS (имена/комментарии 1-Wire)
#include <string.h>
#include <stdio.h>

static const char *TAG = "MODULES";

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

// Fix8: AIN — имена, комментарии, флаги MQTT; выходы — комментарии
static char s_ain_names[4][AIN_NAME_MAX_LEN];
static char s_ain_comments[4][MODULES_COMMENT_MAX_LEN];
static char s_ch_comments[4][MODULES_COMMENT_MAX_LEN];
// Fix9: комментарии GPIO-выходов (блокнотик рядом с MQTT)
static char s_gpio_comments[GPIO_OUT_COUNT][MODULES_COMMENT_MAX_LEN];
static bool s_ain_mqtt[4] = { false, false, false, false };

// Fix11: NET-иконки (публикация объектов в локальную сеть, mDNS-соседи)
static bool s_ch_net[4]  = { false, false, false, false };
static bool s_btn_net[4] = { false, false, false, false };
static bool s_gpinet[GPIO_OUT_COUNT] = { false, false, false };
static bool s_ain_net[4] = { false, false, false, false };

// Fix14: значок RS485 — показывать регистр объекта в «Карте slave-регистров DM4»
static bool s_ch_rs[4]  = { false, false, false, false };
static bool s_btn_rs[4] = { false, false, false, false };
static bool s_gpirs[GPIO_OUT_COUNT] = { false, false, false };
static bool s_ain_rs[4] = { false, false, false, false };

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
        // Fix11: NET-флаги (публикация в локальную сеть)
        for (int i = 0; i < 4; i++) {
            snprintf(key, sizeof(key), "netch%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_ch_net[i] = (v == 1);
            snprintf(key, sizeof(key), "netbtn%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_btn_net[i] = (v == 1);
            snprintf(key, sizeof(key), "netain%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_ain_net[i] = (v == 1);
        }
        for (int i = 0; i < GPIO_OUT_COUNT; i++) {
            snprintf(key, sizeof(key), "netgpi%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_gpinet[i] = (v == 1);
        }
        // Fix14: RS485-флаги (строки в «Карте slave-регистров DM4»)
        for (int i = 0; i < 4; i++) {
            snprintf(key, sizeof(key), "rsch%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_ch_rs[i] = (v == 1);
            snprintf(key, sizeof(key), "rsbtn%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_btn_rs[i] = (v == 1);
            snprintf(key, sizeof(key), "rsain%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_ain_rs[i] = (v == 1);
        }
        for (int i = 0; i < GPIO_OUT_COUNT; i++) {
            snprintf(key, sizeof(key), "rsgpi%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_gpirs[i] = (v == 1);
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
            snprintf(key, sizeof(key), "chc%d", i);   // Fix8: комментарии выходов
            len = sizeof(s_ch_comments[i]);
            if (nvs_get_str(h, key, s_ch_comments[i], &len) != ESP_OK) {
                s_ch_comments[i][0] = '\0';
            }
        }
        for (int i = 0; i < GPIO_OUT_COUNT; i++) {
            snprintf(key, sizeof(key), "gpc%d", i);   // Fix9: комментарии GPIO
            size_t len = sizeof(s_gpio_comments[i]);
            if (nvs_get_str(h, key, s_gpio_comments[i], &len) != ESP_OK) {
                s_gpio_comments[i][0] = '\0';
            }
        }
        nvs_close(h);
    }

    // Fix8: AIN — имена и комментарии
    if (nvs_open("ainames", NVS_READONLY, &h) == ESP_OK) {
        char key[8];
        for (int i = 0; i < 4; i++) {
            snprintf(key, sizeof(key), "ain%d", i);
            size_t len = sizeof(s_ain_names[i]);
            if (nvs_get_str(h, key, s_ain_names[i], &len) != ESP_OK) {
                s_ain_names[i][0] = '\0';
            }
            snprintf(key, sizeof(key), "ainc%d", i);
            len = sizeof(s_ain_comments[i]);
            if (nvs_get_str(h, key, s_ain_comments[i], &len) != ESP_OK) {
                s_ain_comments[i][0] = '\0';
            }
        }
        nvs_close(h);
    }

    // Fix8: флаги MQTT аналоговых входов
    if (nvs_open("mqttmap", NVS_READONLY, &h) == ESP_OK) {
        uint8_t v = 0;
        char key[16];
        for (int i = 0; i < 4; i++) {
            snprintf(key, sizeof(key), "ainm%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_ain_mqtt[i] = (v == 1);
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
// Fix7: датчики 1-Wire — имя/комментарий/флаг MQTT по адресу
//
// Fix10 — ВАЖНО: ключ NVS максимум 15 символов (NVS_KEY_NAME_MAX_SIZE-1).
// Прежний ключ "%016llX" (16 hex-символов) НЕ помещался, каждая запись
// возвращала ESP_ERR_NVS_INVALID_NAME и молча игнорировалась — поэтому
// имена датчиков и их флаги MQTT вообще не сохранялись (в поле ввода
// после «сохранения» снова был номер датчика).
// Новый формат: base32-кодирование 64-битного адреса = 13 символов
// (биективно, алфавит без спецсимволов). Для комментария — тот же ключ
// с суффиксом 'c' (14 символов). Прежние записи в NVS не существовали
// (все падали), миграция не требуется.
// ---------------------------------------------------------
static const char OW_KEY_ALPHABET[] = "0123456789ABCDEFGHIJKLMNOPQRSTUV";

static void ow_addr_key(uint64_t addr, char *key, size_t sz)
{
    int i;
    for (i = 0; i < 13 && (size_t)(i + 1) < sz; i++) {
        key[i] = OW_KEY_ALPHABET[(addr >> (5 * i)) & 0x1FULL];
    }
    key[i] = '\0';
}

// ключ комментария = ключ адреса + 'c' (14 символов, влезает в NVS)
static void ow_addr_key_c(uint64_t addr, char *key, size_t sz)
{
    ow_addr_key(addr, key, sz - 1);
    size_t l = strlen(key);
    if (l + 1 < sz) key[l] = 'c';
    key[l + 1] = '\0';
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
    if (nvs_open("ownames", NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "ow name: nvs_open ownames failed");
        return;
    }
    esp_err_t err;
    if (name && name[0]) {
        err = nvs_set_str(h, key, name);
    } else {
        err = nvs_erase_key(h, key);   // пустое имя = удалить
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ow name: NVS write failed (key '%s'): %s",
                 key, esp_err_to_name(err));
    }
    if (nvs_commit(h) != ESP_OK) {
        ESP_LOGE(TAG, "ow name: nvs_commit failed");
    }
    nvs_close(h);
}

// Fix10: комментарий датчика 1-Wire (значок-блокнотик рядом с MQTT).
// namespace "ownames", ключ = base32-адрес + 'c'. Пустая строка = удалить.
void modules_ow_comment_get(uint64_t addr, char *out, size_t out_len)
{
    if (!out || out_len == 0) return;
    out[0] = '\0';
    char key[17];
    ow_addr_key_c(addr, key, sizeof(key));

    nvs_handle_t h;
    if (nvs_open("ownames", NVS_READONLY, &h) != ESP_OK) return;
    size_t len = out_len;
    if (nvs_get_str(h, key, out, &len) != ESP_OK) out[0] = '\0';
    nvs_close(h);
}

void modules_ow_comment_set(uint64_t addr, const char *comment)
{
    char key[17];
    ow_addr_key_c(addr, key, sizeof(key));

    nvs_handle_t h;
    if (nvs_open("ownames", NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "ow comment: nvs_open ownames failed");
        return;
    }
    esp_err_t err;
    if (comment && comment[0]) {
        err = nvs_set_str(h, key, comment);
    } else {
        err = nvs_erase_key(h, key);   // пустой комментарий = удалить
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ow comment: NVS write failed (key '%s'): %s",
                 key, esp_err_to_name(err));
    }
    if (nvs_commit(h) != ESP_OK) {
        ESP_LOGE(TAG, "ow comment: nvs_commit failed");
    }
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

// ---------------------------------------------------------
// Fix8: аналоговые входы AIN1..4 — имя / флаг MQTT / комментарий
// ---------------------------------------------------------
void modules_ain_name_get(int ch, char *out, size_t out_len)
{
    if (ch < 0 || ch > 3 || !out || out_len == 0) return;
    load_all();
    snprintf(out, out_len, "%s", s_ain_names[ch]);
}

void modules_ain_name_set(int ch, const char *name)
{
    if (ch < 0 || ch > 3) return;
    load_all();
    if (name) {
        strncpy(s_ain_names[ch], name, AIN_NAME_MAX_LEN - 1);
    } else {
        s_ain_names[ch][0] = '\0';
    }
    s_ain_names[ch][AIN_NAME_MAX_LEN - 1] = '\0';

    nvs_handle_t h;
    if (nvs_open("ainames", NVS_READWRITE, &h) == ESP_OK) {
        char key[8];
        snprintf(key, sizeof(key), "ain%d", ch);
        nvs_set_str(h, key, s_ain_names[ch]);
        nvs_commit(h);
        nvs_close(h);
    }
}

bool modules_ain_mqtt_enabled(int ch)
{
    if (ch < 0 || ch > 3) return false;
    load_all();
    return s_ain_mqtt[ch];
}

void modules_ain_mqtt_set(int ch, bool en)
{
    if (ch < 0 || ch > 3) return;
    load_all();
    s_ain_mqtt[ch] = en;
    char key[16];
    snprintf(key, sizeof(key), "ainm%d", ch);
    save_mqtt_flag(key, en);
}

// Общая запись/удаление комментария (пустая строка = удалить ключ)
static void comment_set(const char *ns, const char *key, const char *comment,
                        char *cache, size_t cache_sz)
{
    if (comment) {
        strncpy(cache, comment, cache_sz - 1);
    } else {
        cache[0] = '\0';
    }
    cache[cache_sz - 1] = '\0';

    nvs_handle_t h;
    if (nvs_open(ns, NVS_READWRITE, &h) == ESP_OK) {
        if (cache[0]) {
            nvs_set_str(h, key, cache);
        } else {
            nvs_erase_key(h, key);   // пустой комментарий = удалить
        }
        nvs_commit(h);
        nvs_close(h);
    }
}

static void comment_get(const char *ns, const char *key,
                        char *cache, size_t cache_sz, char *out, size_t out_len)
{
    if (!out || out_len == 0) return;
    out[0] = '\0';
    nvs_handle_t h;
    if (nvs_open(ns, NVS_READONLY, &h) != ESP_OK) return;
    size_t len = out_len;
    if (nvs_get_str(h, key, out, &len) != ESP_OK) out[0] = '\0';
    nvs_close(h);
    // синхронизируем кэш с фактическим значением
    if (cache) {
        strncpy(cache, out, cache_sz - 1);
        cache[cache_sz - 1] = '\0';
    }
}

void modules_ain_comment_get(int ch, char *out, size_t out_len)
{
    if (ch < 0 || ch > 3) return;
    char key[8];
    snprintf(key, sizeof(key), "ainc%d", ch);
    comment_get("ainames", key, s_ain_comments[ch], MODULES_COMMENT_MAX_LEN, out, out_len);
}

void modules_ain_comment_set(int ch, const char *comment)
{
    if (ch < 0 || ch > 3) return;
    char key[8];
    snprintf(key, sizeof(key), "ainc%d", ch);
    comment_set("ainames", key, comment, s_ain_comments[ch], MODULES_COMMENT_MAX_LEN);
}

void modules_ch_comment_get(int ch, char *out, size_t out_len)
{
    if (ch < 0 || ch > 3) return;
    char key[8];
    snprintf(key, sizeof(key), "chc%d", ch);
    comment_get("chnames", key, s_ch_comments[ch], MODULES_COMMENT_MAX_LEN, out, out_len);
}

void modules_ch_comment_set(int ch, const char *comment)
{
    if (ch < 0 || ch > 3) return;
    char key[8];
    snprintf(key, sizeof(key), "chc%d", ch);
    comment_set("chnames", key, comment, s_ch_comments[ch], MODULES_COMMENT_MAX_LEN);
}

// ---------------------------------------------------------
// Fix9: GPIO-выходы 13/14/21 — комментарии (значок-блокнотик)
// ---------------------------------------------------------
void modules_gpio_comment_get(int idx, char *out, size_t out_len)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    char key[8];
    snprintf(key, sizeof(key), "gpc%d", idx);
    comment_get("chnames", key, s_gpio_comments[idx], MODULES_COMMENT_MAX_LEN, out, out_len);
}

void modules_gpio_comment_set(int idx, const char *comment)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    char key[8];
    snprintf(key, sizeof(key), "gpc%d", idx);
    comment_set("chnames", key, comment, s_gpio_comments[idx], MODULES_COMMENT_MAX_LEN);
}

// ---------------------------------------------------------
// Fix11: NET-иконки — публикация объектов в локальную сеть
// (значок NET рядом со значком MQTT; объекты отдаются на
// GET /api/net/objects и забираются соседями по mDNS)
// ---------------------------------------------------------
bool modules_ch_net_enabled(int ch)
{
    if (ch < 0 || ch > 3) return false;
    load_all();
    return s_ch_net[ch];
}

void modules_ch_net_set(int ch, bool en)
{
    if (ch < 0 || ch > 3) return;
    load_all();
    s_ch_net[ch] = en;
    char key[16];
    snprintf(key, sizeof(key), "netch%d", ch);
    save_mqtt_flag(key, en);
}

bool modules_btn_net_enabled(int btn)
{
    if (btn < 0 || btn > 3) return false;
    load_all();
    return s_btn_net[btn];
}

void modules_btn_net_set(int btn, bool en)
{
    if (btn < 0 || btn > 3) return;
    load_all();
    s_btn_net[btn] = en;
    char key[16];
    snprintf(key, sizeof(key), "netbtn%d", btn);
    save_mqtt_flag(key, en);
}

bool modules_gpio_net_enabled(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return false;
    load_all();
    return s_gpinet[idx];
}

void modules_gpio_net_set(int idx, bool en)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    load_all();
    s_gpinet[idx] = en;
    char key[16];
    snprintf(key, sizeof(key), "netgpi%d", idx);
    save_mqtt_flag(key, en);
}

bool modules_ain_net_enabled(int ch)
{
    if (ch < 0 || ch > 3) return false;
    load_all();
    return s_ain_net[ch];
}

void modules_ain_net_set(int ch, bool en)
{
    if (ch < 0 || ch > 3) return;
    load_all();
    s_ain_net[ch] = en;
    char key[16];
    snprintf(key, sizeof(key), "netain%d", ch);
    save_mqtt_flag(key, en);
}

// 1-Wire датчик: ключ "N" + base32-адрес = 14 символов (лимит NVS — 15)
bool modules_ow_net_enabled(uint64_t addr)
{
    char key[17];
    ow_addr_key(addr, key + 1, sizeof(key) - 1);   // base32 в key[1..13]
    key[0] = 'N';

    nvs_handle_t h;
    if (nvs_open("mqttmap", NVS_READONLY, &h) != ESP_OK) return false;
    uint8_t v = 0;
    bool en = (nvs_get_u8(h, key, &v) == ESP_OK && v == 1);
    nvs_close(h);
    return en;
}

void modules_ow_net_set(uint64_t addr, bool en)
{
    char key[17];
    ow_addr_key(addr, key + 1, sizeof(key) - 1);
    key[0] = 'N';

    nvs_handle_t h;
    if (nvs_open("mqttmap", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, key, en ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
}

// ---------------------------------------------------------
// Fix14: значок RS485 — «Карта slave-регистров DM4»
// (показ строки регистра объекта в карте, вкладка RS485)
// ---------------------------------------------------------
bool modules_ch_rs_enabled(int ch)
{
    if (ch < 0 || ch > 3) return false;
    load_all();
    return s_ch_rs[ch];
}

void modules_ch_rs_set(int ch, bool en)
{
    if (ch < 0 || ch > 3) return;
    load_all();
    s_ch_rs[ch] = en;
    char key[16];
    snprintf(key, sizeof(key), "rsch%d", ch);
    save_mqtt_flag(key, en);
}

bool modules_btn_rs_enabled(int btn)
{
    if (btn < 0 || btn > 3) return false;
    load_all();
    return s_btn_rs[btn];
}

void modules_btn_rs_set(int btn, bool en)
{
    if (btn < 0 || btn > 3) return;
    load_all();
    s_btn_rs[btn] = en;
    char key[16];
    snprintf(key, sizeof(key), "rsbtn%d", btn);
    save_mqtt_flag(key, en);
}

bool modules_gpio_rs_enabled(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return false;
    load_all();
    return s_gpirs[idx];
}

void modules_gpio_rs_set(int idx, bool en)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    load_all();
    s_gpirs[idx] = en;
    char key[16];
    snprintf(key, sizeof(key), "rsgpi%d", idx);
    save_mqtt_flag(key, en);
}

bool modules_ain_rs_enabled(int ch)
{
    if (ch < 0 || ch > 3) return false;
    load_all();
    return s_ain_rs[ch];
}

void modules_ain_rs_set(int ch, bool en)
{
    if (ch < 0 || ch > 3) return;
    load_all();
    s_ain_rs[ch] = en;
    char key[16];
    snprintf(key, sizeof(key), "rsain%d", ch);
    save_mqtt_flag(key, en);
}

// 1-Wire датчик: ключ "R" + base32-адрес = 14 символов (лимит NVS — 15)
bool modules_ow_rs_enabled(uint64_t addr)
{
    char key[17];
    ow_addr_key(addr, key + 1, sizeof(key) - 1);
    key[0] = 'R';

    nvs_handle_t h;
    if (nvs_open("mqttmap", NVS_READONLY, &h) != ESP_OK) return false;
    uint8_t v = 0;
    bool en = (nvs_get_u8(h, key, &v) == ESP_OK && v == 1);
    nvs_close(h);
    return en;
}

void modules_ow_rs_set(uint64_t addr, bool en)
{
    char key[17];
    ow_addr_key(addr, key + 1, sizeof(key) - 1);
    key[0] = 'R';

    nvs_handle_t h;
    if (nvs_open("mqttmap", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, key, en ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
}
