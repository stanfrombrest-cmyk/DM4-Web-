#include "mqtt_manager.h"
#include "channel_manager.h"   // Fix13: команды выходов через единый менеджер каналов
#include "esp_log.h"
#include "esp_event.h"         // Fix15: подписка на IP-события
#include "esp_netif.h"          // Fix15: IP_EVENT_STA_GOT_IP / IP_EVENT_ETH_GOT_IP
#include "esp_timer.h"          // Fix15: троттлинг логов
#include "ethernet_manager.h"   // Fix15: проверка IP Ethernet
#include "wifi_manager.h"       // Fix15: проверка IP Wi-Fi
#include "mqtt_client.h"
#include "nvs.h"
#include "cJSON.h"
#include "mcp4728.h"
#include "modules.h"
#include "button_manager.h"
#include "onewire_manager.h"   // Fix7: per-device публикация датчиков
#include "gpio_outputs.h"      // Fix7: switch для GPIO13/14/21
#include "analog_input.h"      // Fix8: режим/единицы аналоговых входов для HA
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <strings.h>
#include <ctype.h>
#include "freertos/portmacro.h" // Fix19: portMUX для кэша публикаций

static const char *TAG = "MQTT_MANAGER";

static char s_device_id[32] = "dm4_unknown";
static mqtt_settings_t s_settings = {
    .enabled = false,
    .host = "192.168.1.2",
    .port = 1883,
    .user = "",
    .pass = "",
    .device_name = "DM4",
    .prefix = "homeassistant"
};

static esp_mqtt_client_handle_t s_client = NULL;
static dm4_status_t *s_status = NULL;

/* HOTFIX: состояние подключения отслеживаем сами, по событиям.
   esp_mqtt_client_is_connected() в ESP-IDF v6 недоступна. */
static volatile bool s_mqtt_connected = false;

/* ==============================================================
   Fix15: MQTT без тормозов и без спама в лог при обрыве связи.
   1) Старт клиента ТОЛЬКО после того, как устройство получит IP
      (Ethernet/Wi-Fi) — по событиям IP_EVENT_*_GOT_IP. Раньше MQTT
      запускался раньше Ethernet и сыпал ошибками соединения.
   2) Публикация — esp_mqtt_client_enqueue (неблокирующая):
      esp_mqtt_client_publish отправлял данные ИЗ вызывающей задачи,
      при «полуживом» TCP это блокировало задачу КНОПОК на сетевой
      таймаут — кнопка срабатывала с задержкой/пропускалась.
   3) Лог обрыва/ошибки — не чаще 1 раза в минуту; встроенные ошибки
      esp-mqtt глушатся (esp_log_level_set), reconnect каждые 30 с.
   Fix18: п.2 оказался с подводным камнем — esp_mqtt_client_enqueue
   С КОМБИНАЦИЕЙ qos=0 + store=false СООБЩЕНИЕ НЕ ОТПРАВЛЯЕТ ВООБЩЕ:
   в esp-mqtt 1.x пакет лишь формируется в исходящем буфере и никогда
   не пишется в сокет (причём возвращается положительный id — «успех»),
   в новых сборках esp-mqtt такой вызов сразу возвращает -1. Через
   enqueue реально уходят только сообщения qos>0 ИЛИ store=true.
   Поэтому с Fix15 молча пропали ВСЕ QoS0-публикации: кнопки,
   1-Wire, RS485-объекты, аналоговые входы, состояния автоматизаций
   (каналы/GPIO Fix17 перевёл на QoS1 — потому именно они ожили).
   Решение — см. mqtt_pub() ниже: QoS0 уходит через enqueue с
   store=true, что и неблокирующе (как требует п.2), и реально
   отправляется задачей MQTT-клиента.
   ============================================================== */
static bool s_ip_handlers_registered = false;

// Есть ли валидный IP на любом из интерфейсов
static bool mqtt_ip_available(void)
{
    const char *ip;
    if (ethernet_is_connected()) {
        ip = ethernet_get_ip();
        if (ip && ip[0] && strcmp(ip, "0.0.0.0") != 0) return true;
    }
    if (wifi_is_connected()) {
        ip = wifi_get_ip();
        if (ip && ip[0] && strcmp(ip, "0.0.0.0") != 0) return true;
    }
    return false;
}

// Лог обрыва/ошибки соединения — не чаще 1 раза в минуту
static void mqtt_log_throttled(const char *msg)
{
    static int64_t s_last_warn_us = -1;
    int64_t now = esp_timer_get_time();
    if (s_last_warn_us >= 0 && (now - s_last_warn_us) < 60000000LL) return;
    s_last_warn_us = now;
    ESP_LOGW(TAG, "%s", msg);
}

/* Fix19 — КЭШ «последнее опубликованное состояние» + принудительная
   полная перепубликация.

   Замер трафика Fix18 против скорости esp-mqtt (v1.1.0, проверено по
   исходникам): клиент-таск выкачивает outbox РОВНО ПО ОДНОМУ сообщению
   за итерацию главного цикла, а итерация в простое — это poll_read
   сокета с таймаутом (порядка 100 мс) => скорость отдачи ~10 сообщ/с.
   Fix18 при этом генерил больше: publish_status раз в 2 с публиковал
   ВСЕ состояния подряд (4 канала x2 QoS1 + 4 AIN + 4 кнопки + все
   1-Wire + GPIO = до ~25 сообщений за проход), плюс RS485-объекты
   публикуют значение на каждом опросе (по умолчанию раз в 1 с), плюс
   при каждом (ре)подключении — взрыв discovery (~30-40 конфигов).
   Поток 15-25 сообщ/с против отдачи ~10 сообщ/с => outbox рос без
   ограничений, QoS0-сообщения молча УДАЛЯЛИСЬ по таймауту устаревания
   (MQTT_EVENT_DELETED), задержка подтверждений каналов росла на глаза
   — это и есть «switch живёт своей жизнью», «кнопки не передаются»,
   «1-Wire идёт через раз».

   Решение (все требования сохранены: неблокирующе для вызывающей
   задачи — Fix15; QoS0 реально доставляется — Fix18):
   1. mqtt_pub() для «живых» состояний (store=false) хранит последний
      ОТПРАВЛЕННЫЙ payload по каждому топику и НЕ отправляет сообщение,
      если payload не изменился. HA получает значения только при
      фактическом изменении — как и должно быть для QoS0-сенсоров.
   2. Каждая запись кэша имеет TTL 30 с: если значение давно не менялось,
      оно раз в 30 с перепубликуется принудительно (медленный heartbeat
      — самовосстановление после потерянного сообщения, ~0.8 сообщ/с).
   3. mqtt_pub_force() — публикация ВСЕГДА (мимо кэша), используется:
      а) полная перепубликация состояний при MQTT_EVENT_CONNECTED
         (после обрыва часть подтверждений могла не дойти — HA должен
         сразу увидеть актуальные состояния);
      б) события кнопок («Событие»-сенсор): повтор того же события
         (два click1 подряд) — это ДВА разных события, пропускать нельзя;
   4. Взрыв discovery при каждом (ре)подключении ограничен: полная
      перепубликация конфигов — только если брокер НЕ подтвердил
      сессию (session_present==0: первый коннект или рестарт брокера,
      retained-конфиги могли потеряться). При session_present==1
      брокер гарантированно сохранил наши retained-конфиги — заново
      не шлём (снятый барьер из ~40 сообщений перед подтверждениями
      каналов в первые секунды после reconnect). Явное обновление
      конфигов из веб-UI (mqtt_manager_refresh_discovery) шлётся всегда.

   Итог по трафику: в установившемся режиме уходят только изменения
   (обычно 0-2 сообщ/с) + heartbeat 30 с + discovery один раз — outbox
   пуст, подтверждения каналов уходят мгновенно. */
#define PUB_CACHE_TTL_US   30000000LL  // heartbeat: перепубликовать значение раз в 30 с
                                         // (esp_timer_get_time() — МИКРОсекунды!)
#define PUB_CACHE_SIZE     48        // хватает с запасом: 4 канала x2 + 4 AIN + 4 кнопки +
                                   // GPIO3 + 1-Wire + Modbus + правила автоматизаций
typedef struct {
    bool    used;
    char    topic[96];    // самый длинный: .../binary_sensor/dm4_xx/<имя кнопки>/state
    char    payload[24];  // температуры/уровни/ON-OFF — короткие строки
    int64_t last_us;      // время последней отправки, мкс (esp_timer_get_time)
} pub_cache_t;
static pub_cache_t s_pub_cache[PUB_CACHE_SIZE];
static volatile bool s_force_publish = false;   // true в окне перепубликации при CONNECTED
/* кэш трогают ДВЕ задачи (esp_event: снимок при CONNECTED, события;
   status_update_task: периодический publish_status) — правки только
   под короткой критической секцией (строки ~100 байт, микросекунды) */
static portMUX_TYPE s_pub_mux = portMUX_INITIALIZER_UNLOCKED;

// Найти запись кэша по топику (линейный поиск — таблица маленькая).
// Возвращает указатель ВНУТРИ критической секции вызывающего — сам
// указатель используется только под той же секцией.
static pub_cache_t *pub_cache_find(const char *topic)
{
    for (int i = 0; i < PUB_CACHE_SIZE; i++) {
        if (s_pub_cache[i].used && strcmp(s_pub_cache[i].topic, topic) == 0) {
            return &s_pub_cache[i];
        }
    }
    return NULL;
}

// Запомнить отправленное значение; при заполнении таблицы вытесняем самую старую запись
static void pub_cache_put(const char *topic, const char *data)
{
    portENTER_CRITICAL(&s_pub_mux);
    pub_cache_t *e = pub_cache_find(topic);
    if (!e) {
        pub_cache_t *oldest = &s_pub_cache[0];
        for (int i = 0; i < PUB_CACHE_SIZE; i++) {
            if (!s_pub_cache[i].used) { oldest = &s_pub_cache[i]; break; }
            if (s_pub_cache[i].last_us < oldest->last_us) oldest = &s_pub_cache[i];
        }
        e = oldest;
        snprintf(e->topic, sizeof(e->topic), "%s", topic);
        e->used = true;
    }
    snprintf(e->payload, sizeof(e->payload), "%s", data);
    e->last_us = esp_timer_get_time();
    portEXIT_CRITICAL(&s_pub_mux);
}

// true — сообщение можно НЕ отправлять (payload не изменился и TTL не вышел)
static bool pub_cache_skip(const char *topic, const char *data)
{
    bool skip = false;
    portENTER_CRITICAL(&s_pub_mux);
    pub_cache_t *e = pub_cache_find(topic);
    if (e && strcmp(e->payload, data) == 0 &&
        (esp_timer_get_time() - e->last_us) < PUB_CACHE_TTL_US) {
        skip = true;
    }
    portEXIT_CRITICAL(&s_pub_mux);
    return skip;
}

static int mqtt_pub_impl(const char *topic, const char *data, int qos, int retain,
                         bool store, bool use_cache)
{
    if (!s_client || !topic || !data) return -1;
    if (!store && !s_mqtt_connected) return -1;

    bool force = use_cache ? s_force_publish : true;

    /* Fix19: не отправляем неизменившиеся «живые» состояния (кэш +
       TTL-heartbeat) — см. комментарий выше. */
    if (use_cache && !force && pub_cache_skip(topic, data)) {
        return 0;
    }

    /* Fix18: QoS0 нельзя отдавать enqueue-у с store=false — esp-mqtt
       такое сообщение НЕ отправляет. Отдаём с store=true: неблокирующе
       и с реальной отправкой из задачи клиента. */
    int rc;
    if (!store && qos == 0) {
        rc = esp_mqtt_client_enqueue(s_client, topic, data, 0, qos, retain, true);
    } else {
        rc = esp_mqtt_client_enqueue(s_client, topic, data, 0, qos, retain, store);
    }

    /* запоминаем ОТПРАВЛЕННОЕ значение как новую базу кэша */
    if (rc >= 0) pub_cache_put(topic, data);
    return rc;
}

// Обычная публикация: с кэшем (изменения + TTL-heartbeat) — для «живых» состояний
static int mqtt_pub(const char *topic, const char *data, int qos, int retain, bool store)
{
    return mqtt_pub_impl(topic, data, qos, retain, store, true);
}

// Принудительная публикация: мимо кэша (полный снимок при CONNECTED,
// события кнопок) — но с обновлением кэша
static int mqtt_pub_force(const char *topic, const char *data, int qos, int retain, bool store)
{
    return mqtt_pub_impl(topic, data, qos, retain, store, false);
}

static void mqtt_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data);

// Создание и запуск клиента (старт по IP-событию или по настройкам)
static void mqtt_client_start_locked(void)
{
    if (s_client) return;

    char uri[128];
    snprintf(uri, sizeof(uri), "mqtt://%s:%d", s_settings.host, s_settings.port);

    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = uri,
        .credentials.username = (s_settings.user[0] != '\0') ? s_settings.user : NULL,
        .credentials.authentication.password = (s_settings.pass[0] != '\0') ? s_settings.pass : NULL,
        /* Fix15: при недоступном брокере — переподключение раз в 30 с
           (по умолчанию esp-mqtt стучался каждые 10 с и тормозил устройство) */
        .session.reconnect_timeout_ms = 30000,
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

// Fix15: IP получен (Ethernet или Wi-Fi) — запускаем клиента, если включён
static void mqtt_ip_event_handler(void *arg, esp_event_base_t base,
                                  int32_t id, void *data)
{
    (void)arg; (void)base; (void)id; (void)data;
    if (!s_settings.enabled || s_client) return;
    ESP_LOGI(TAG, "Получен IP — запуск MQTT");
    mqtt_client_start_locked();
}

// ==============================
// Helpers
// ==============================
static const char *ha_prefix(void)
{
    return (s_settings.prefix[0] != '\0') ? s_settings.prefix : "homeassistant";
}

// Имя кнопки -> безопасное имя для MQTT-топика (без '/' '+' '#')
static void sanitize_topic_name(const char *in, char *out, size_t out_size)
{
    size_t j = 0;
    for (size_t i = 0; in && in[i] && j < out_size - 1; i++) {
        unsigned char c = (unsigned char)in[i];
        if (c >= 'A' && c <= 'Z') c = (unsigned char)(c - 'A' + 'a');
        if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
            c == '_' || c == '-' || c >= 0x80) {
            out[j++] = (char)c;
        } else {
            out[j++] = '_';
        }
    }
    out[j] = '\0';
}

// Fix7: имя выхода (из переименования) или "Выход N"
static void ch_display_name(int ch, char *out, size_t out_size)
{
    char nm[CH_NAME_MAX_LEN];
    modules_ch_name_get(ch, nm, sizeof(nm));
    if (nm[0]) {
        snprintf(out, out_size, "%s", nm);
    } else {
        snprintf(out, out_size, "%s Выход %d", s_settings.device_name, ch + 1);
    }
}

static void btn_display_name(int btn, char *out, size_t out_size)
{
    button_manager_get_name((uint8_t)btn, out, out_size);
    if (out[0] == '\0') {
        snprintf(out, out_size, "BTN%d", btn + 1);
    }
}

static void btn_state_topic(int btn, char *out, size_t sz)
{
    char name[BTN_NAME_MAX_LEN];
    char clean[BTN_NAME_MAX_LEN + 4];
    btn_display_name(btn, name, sizeof(name));
    sanitize_topic_name(name, clean, sizeof(clean));
    if (clean[0] == '\0') snprintf(clean, sizeof(clean), "btn%d", btn + 1);
    snprintf(out, sz, "%s/binary_sensor/%s/%s/state", ha_prefix(), s_device_id, clean);
}

// Fix14: топик событий кнопки (sensor в HA)
static void btn_event_topic(int btn, char *out, size_t sz)
{
    char name[BTN_NAME_MAX_LEN];
    char clean[BTN_NAME_MAX_LEN + 4];
    btn_display_name(btn, name, sizeof(name));
    sanitize_topic_name(name, clean, sizeof(clean));
    if (clean[0] == '\0') snprintf(clean, sizeof(clean), "btn%d", btn + 1);
    snprintf(out, sz, "%s/sensor/%s/%s/event", ha_prefix(), s_device_id, clean);
}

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

    len = sizeof(s_settings.prefix);
    if (nvs_get_str(handle, "prefix", s_settings.prefix, &len) != ESP_OK) {
        strcpy(s_settings.prefix, "homeassistant");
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
    nvs_set_str(handle, "prefix", settings->prefix);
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
// Общая "шапка" discovery (device)
// ==============================
static void add_device_block(cJSON *root)
{
    cJSON *dev = cJSON_CreateObject();
    cJSON_AddStringToObject(dev, "identifiers", s_device_id);
    cJSON_AddStringToObject(dev, "name", s_settings.device_name);
    cJSON_AddStringToObject(dev, "manufacturer", "KinCony");
    cJSON_AddStringToObject(dev, "model", "DM4");
    cJSON_AddItemToObject(root, "device", dev);
}

static void publish_retained_json(const char *topic, cJSON *root)
{
    char *json = cJSON_Print(root);
    if (json) {
        mqtt_pub(topic, json, 1, 1, true);  /* Fix15: enqueue */   /* retain */
        free(json);
    }
}

// ==============================
// Discovery ОДНОГО выхода — светильник с яркостью (диммер)
// ==============================
void mqtt_manager_publish_channel_discovery(int ch)
{
    if (!s_client || ch < 0 || ch > 3) return;

    char topic[160];
    snprintf(topic, sizeof(topic), "%s/light/%s/ch%d/config", ha_prefix(), s_device_id, ch + 1);

    cJSON *root = cJSON_CreateObject();
    char name[64];
    ch_display_name(ch, name, sizeof(name));   // Fix7: пользовательское имя выхода
    cJSON_AddStringToObject(root, "name", name);

    char unique[64];
    snprintf(unique, sizeof(unique), "%s_light_ch%d_v2", s_device_id, ch + 1);
    cJSON_AddStringToObject(root, "unique_id", unique);

    char state_topic[160], command_topic[160];
    char brightness_state[160], brightness_command[160];

    snprintf(state_topic, sizeof(state_topic), "%s/light/%s/ch%d/state", ha_prefix(), s_device_id, ch + 1);
    snprintf(command_topic, sizeof(command_topic), "%s/light/%s/ch%d/set", ha_prefix(), s_device_id, ch + 1);
    snprintf(brightness_state, sizeof(brightness_state), "%s/light/%s/ch%d/brightness", ha_prefix(), s_device_id, ch + 1);
    snprintf(brightness_command, sizeof(brightness_command), "%s/light/%s/ch%d/brightness_set", ha_prefix(), s_device_id, ch + 1);

    cJSON_AddStringToObject(root, "state_topic", state_topic);
    cJSON_AddStringToObject(root, "command_topic", command_topic);
    cJSON_AddStringToObject(root, "brightness_state_topic", brightness_state);
    cJSON_AddStringToObject(root, "brightness_command_topic", brightness_command);
    cJSON_AddBoolToObject(root, "brightness", true);

    // Fix13: явные payload'ы и режим команды.
    //   on_command_type "last": при включении HA сначала шлёт яркость,
    //   затем "ON"; при выключении — "OFF". Раньше ключ on_command_type
    //   не задавался, а ключ "brightness_topic" не существует в HA и
    //   игнорировался (мусор в конфиге дискавери).
    cJSON_AddStringToObject(root, "payload_on", "ON");
    cJSON_AddStringToObject(root, "payload_off", "OFF");
    cJSON_AddStringToObject(root, "on_command_type", "last");
    cJSON_AddBoolToObject(root, "optimistic", false);

    /* Fix17: QoS1 — и подписка на state_topic, и публикация команд HA.
     Команды не теряются при коротких разрывах (ретрай брокера),
     подтверждение состояния доставляется надёжно. */
    cJSON_AddNumberToObject(root, "qos", 1);

    add_device_block(root);
    publish_retained_json(topic, root);
    cJSON_Delete(root);
}

void mqtt_manager_remove_channel_discovery(int ch)
{
    if (!s_client || ch < 0 || ch > 3) return;
    char topic[160];
    snprintf(topic, sizeof(topic), "%s/light/%s/ch%d/config", ha_prefix(), s_device_id, ch + 1);
    mqtt_pub(topic, "", 1, 1, true);  /* Fix15: enqueue */   // пустой retained удаляет сущность
}

// ==============================
// Discovery ОДНОЙ кнопки — binary_sensor (нажата/отпущена)
// ==============================
void mqtt_manager_publish_button_discovery(int btn)
{
    if (!s_client || btn < 0 || btn > 3) return;

    char state_topic[192];
    btn_state_topic(btn, state_topic, sizeof(state_topic));

    char topic[160];
    snprintf(topic, sizeof(topic), "%s/binary_sensor/%s/btn%d/config", ha_prefix(), s_device_id, btn + 1);

    cJSON *root = cJSON_CreateObject();
    char name[BTN_NAME_MAX_LEN + 8];
    char raw_name[BTN_NAME_MAX_LEN];
    btn_display_name(btn, raw_name, sizeof(raw_name));
    snprintf(name, sizeof(name), "%s", raw_name);
    cJSON_AddStringToObject(root, "name", name);

    char unique[64];
    snprintf(unique, sizeof(unique), "%s_btn%d", s_device_id, btn + 1);
    cJSON_AddStringToObject(root, "unique_id", unique);

    cJSON_AddStringToObject(root, "state_topic", state_topic);
    cJSON_AddStringToObject(root, "payload_on", "ON");
    cJSON_AddStringToObject(root, "payload_off", "OFF");

    add_device_block(root);
    publish_retained_json(topic, root);
    cJSON_Delete(root);
}

void mqtt_manager_remove_button_discovery(int btn)
{
    if (!s_client || btn < 0 || btn > 3) return;
    char topic[160];
    snprintf(topic, sizeof(topic), "%s/binary_sensor/%s/btn%d/config", ha_prefix(), s_device_id, btn + 1);
    mqtt_pub(topic, "", 1, 1, true);  /* Fix15: enqueue */
}

void mqtt_manager_publish_button_state(int btn, bool pressed)
{
    if (!s_client || btn < 0 || btn > 3) return;
    char topic[192];
    btn_state_topic(btn, topic, sizeof(topic));
    mqtt_pub(topic, pressed ? "ON" : "OFF", 0, 0, false);
}

// ==============================
// Fix14: события кнопки (sensor "<имя> Событие" в Home Assistant)
// Значение state — строка события: click1/click2/click3/hold_start/hold_release.
// State не retained: HA фиксирует последнее событие и возвращает его.
// ==============================
void mqtt_manager_publish_button_event_discovery(int btn)
{
    if (!s_client || btn < 0 || btn > 3) return;

    char state_topic[192];
    btn_event_topic(btn, state_topic, sizeof(state_topic));

    char topic[160];
    snprintf(topic, sizeof(topic), "%s/sensor/%s/btn%d_event/config", ha_prefix(), s_device_id, btn + 1);

    cJSON *root = cJSON_CreateObject();
    char name[BTN_NAME_MAX_LEN + 12];
    char raw_name[BTN_NAME_MAX_LEN];
    btn_display_name(btn, raw_name, sizeof(raw_name));
    snprintf(name, sizeof(name), "%s Событие", raw_name);
    cJSON_AddStringToObject(root, "name", name);

    char unique[64];
    snprintf(unique, sizeof(unique), "%s_btn%d_ev", s_device_id, btn + 1);
    cJSON_AddStringToObject(root, "unique_id", unique);

    cJSON_AddStringToObject(root, "state_topic", state_topic);
    cJSON_AddStringToObject(root, "icon", "mdi:gesture-tap-button");

    add_device_block(root);
    publish_retained_json(topic, root);
    cJSON_Delete(root);
}

void mqtt_manager_remove_button_event_discovery(int btn)
{
    if (!s_client || btn < 0 || btn > 3) return;
    char topic[160];
    snprintf(topic, sizeof(topic), "%s/sensor/%s/btn%d_event/config", ha_prefix(), s_device_id, btn + 1);
    mqtt_pub(topic, "", 1, 1, true);  /* Fix15: enqueue */
}

void mqtt_manager_publish_button_event(int btn, const char *event)
{
    if (!s_client || btn < 0 || btn > 3 || !event || !event[0]) return;
    char topic[192];
    btn_event_topic(btn, topic, sizeof(topic));
    /* Fix19: мимо кэша изменений — повтор того же события (два click1
       подряд) это два РАЗНЫХ события, «неизменившийся» payload
       пропускать нельзя. */
    mqtt_pub_force(topic, event, 0, 0, false);
}

void mqtt_manager_publish_gpio_discovery(int idx);
void mqtt_manager_remove_gpio_discovery(int idx);

// ==============================
// Discovery всех сущностей (по флагам иконок MQTT)
// ==============================
static void publish_discovery(void)
{
    if (!s_client) return;

    // ---- Выходы (диммеры): только с включённой иконкой MQTT ----
    for (int i = 0; i < 4; i++) {
        if (modules_ch_mqtt_enabled(i)) {
            mqtt_manager_publish_channel_discovery(i);
        } else {
            mqtt_manager_remove_channel_discovery(i);
        }
    }

    // ---- Fix8: аналоговые входы AIN1..4 — per-channel: имя из modules,
    //      unit по режиму входа, публикация по флагу иконки MQTT ----
    for (int i = 0; i < 4; i++) {
        if (modules_ain_mqtt_enabled(i)) {
            mqtt_manager_publish_ain_discovery(i);
        } else {
            mqtt_manager_remove_ain_discovery(i);
        }
    }

    // ---- Fix8: Modbus-объекты RS485 (сохранённые регистры) — sensor в HA ----
    for (int i = 0; i < RS485_ENTITY_MAX; i++) {
        rs485_entity_t e;
        if (rs485_entity_get(i, &e) && e.mqtt) {
            mqtt_manager_publish_modbus_discovery(&e);
        }
    }

    // ---- Кнопки (binary_sensor + Fix14: sensor «Событие», имя из названия) ----
    for (int i = 0; i < 4; i++) {
        if (modules_btn_mqtt_enabled(i)) {
            mqtt_manager_publish_button_discovery(i);
            mqtt_manager_publish_button_event_discovery(i);
        } else {
            mqtt_manager_remove_button_discovery(i);
            mqtt_manager_remove_button_event_discovery(i);
        }
    }

    // ---- Fix7: датчики 1-Wire DS18B20 — по каждому устройству отдельно.
    // Имя датчика и флаг MQTT — из modules (ключ по адресу). ----
    if (onewire_manager_is_running()) {
        for (int b = 0; b < OW_BUS_COUNT; b++) {
            int n = onewire_manager_get_device_count(b);
            for (int d = 0; d < n; d++) {
                uint64_t addr = 0;
                float temp = 0;
                bool valid = false;
                if (!onewire_manager_get_device(b, d, &addr, &temp, &valid)) continue;

                char akey[17];
                snprintf(akey, sizeof(akey), "%016llX", (unsigned long long)addr);

                char topic[192];
                snprintf(topic, sizeof(topic), "%s/sensor/%s/ow_%s/config", ha_prefix(), s_device_id, akey);

                if (!modules_ow_mqtt_enabled(addr)) {
                    // значок MQTT выключен — убираем сущность из брокера
                    mqtt_pub(topic, "", 1, 1, true);  /* Fix15: enqueue */
                    continue;
                }

                char nm[32];
                modules_ow_name_get(addr, nm, sizeof(nm));
                char disp[64];
                if (nm[0]) {
                    snprintf(disp, sizeof(disp), "%s", nm);
                } else {
                    snprintf(disp, sizeof(disp), "DS18B20 %s", akey);
                }

                cJSON *root = cJSON_CreateObject();
                cJSON_AddStringToObject(root, "name", disp);

                char unique[96];
                snprintf(unique, sizeof(unique), "%s_ow_%s", s_device_id, akey);
                cJSON_AddStringToObject(root, "unique_id", unique);

                char state_topic[192];
                snprintf(state_topic, sizeof(state_topic), "%s/sensor/%s/ow_%s/state", ha_prefix(), s_device_id, akey);
                cJSON_AddStringToObject(root, "state_topic", state_topic);
                cJSON_AddStringToObject(root, "unit_of_measurement", "\u00B0C");
                cJSON_AddStringToObject(root, "device_class", "temperature");

                add_device_block(root);
                publish_retained_json(topic, root);
                cJSON_Delete(root);
            }
        }
    }

    // ---- Fix7: GPIO-выходы 13/14/21 (switch) ----
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        if (modules_gpio_mqtt_enabled(i)) {
            mqtt_manager_publish_gpio_discovery(i);
        } else {
            mqtt_manager_remove_gpio_discovery(i);
        }
    }
}

// ==============================
// Fix7: discovery/удаление/состояние switch GPIO13/14/21
// ==============================
static void gpio_switch_topics(int idx, char *state_topic, size_t st_sz,
                               char *cmd_topic, size_t cmd_sz)
{
    int pin = gpio_outputs_pin(idx);
    snprintf(state_topic, st_sz, "%s/switch/%s/gpio%d/state", ha_prefix(), s_device_id, pin);
    snprintf(cmd_topic, cmd_sz, "%s/switch/%s/gpio%d/set", ha_prefix(), s_device_id, pin);
}

void mqtt_manager_publish_gpio_discovery(int idx)
{
    if (!s_client || idx < 0 || idx >= GPIO_OUT_COUNT) return;

    int pin = gpio_outputs_pin(idx);
    char config_topic[160];
    snprintf(config_topic, sizeof(config_topic), "%s/switch/%s/gpio%d/config", ha_prefix(), s_device_id, pin);

    cJSON *root = cJSON_CreateObject();
    char name[48];
    snprintf(name, sizeof(name), "%s GPIO%d", s_settings.device_name, pin);
    cJSON_AddStringToObject(root, "name", name);

    char unique[64];
    snprintf(unique, sizeof(unique), "%s_gpio%d", s_device_id, pin);
    cJSON_AddStringToObject(root, "unique_id", unique);

    char state_topic[160], cmd_topic[160];
    gpio_switch_topics(idx, state_topic, sizeof(state_topic), cmd_topic, sizeof(cmd_topic));
    cJSON_AddStringToObject(root, "state_topic", state_topic);
    cJSON_AddStringToObject(root, "command_topic", cmd_topic);
    cJSON_AddStringToObject(root, "payload_on", "ON");
    cJSON_AddStringToObject(root, "payload_off", "OFF");

    /* Fix17: QoS1 — команды HA не теряются, доставка state надёжна */
    cJSON_AddNumberToObject(root, "qos", 1);

    add_device_block(root);
    publish_retained_json(config_topic, root);
    cJSON_Delete(root);
}

void mqtt_manager_remove_gpio_discovery(int idx)
{
    if (!s_client || idx < 0 || idx >= GPIO_OUT_COUNT) return;
    int pin = gpio_outputs_pin(idx);
    char config_topic[160];
    snprintf(config_topic, sizeof(config_topic), "%s/switch/%s/gpio%d/config", ha_prefix(), s_device_id, pin);
    mqtt_pub(config_topic, "", 1, 1, true);  /* Fix15: enqueue */
}

void mqtt_manager_publish_gpio_state(int idx)
{
    if (!s_client || idx < 0 || idx >= GPIO_OUT_COUNT) return;
    if (!modules_gpio_mqtt_enabled(idx)) return;
    int pin = gpio_outputs_pin(idx);
    char state_topic[160];
    snprintf(state_topic, sizeof(state_topic), "%s/switch/%s/gpio%d/state", ha_prefix(), s_device_id, pin);
    mqtt_pub(state_topic, gpio_outputs_get(idx) ? "ON" : "OFF", 1, 1, false);   /* Fix17: QoS1 + retain */
}

void mqtt_manager_refresh_discovery(void)
{
    if (s_client && s_mqtt_connected) {
        publish_discovery();
    }
}

// ==============================
// Fix8: аналоговые входы AIN1..4 (sensor, per-channel)
// ==============================
void mqtt_manager_publish_ain_discovery(int ch)
{
    if (!s_client || ch < 0 || ch > 3) return;

    char config_topic[160];
    snprintf(config_topic, sizeof(config_topic), "%s/sensor/%s/ain%d/config", ha_prefix(), s_device_id, ch);

    cJSON *root = cJSON_CreateObject();

    char name_in[AIN_NAME_MAX_LEN];
    modules_ain_name_get(ch, name_in, sizeof(name_in));
    char name[64];
    if (name_in[0]) {
        snprintf(name, sizeof(name), "%s", name_in);       // пользовательское имя
    } else {
        snprintf(name, sizeof(name), "AIN%d", ch + 1);     // по умолчанию
    }
    cJSON_AddStringToObject(root, "name", name);

    char unique[64];
    snprintf(unique, sizeof(unique), "%s_ain%d_v2", s_device_id, ch);
    cJSON_AddStringToObject(root, "unique_id", unique);

    char state_topic[160];
    snprintf(state_topic, sizeof(state_topic), "%s/sensor/%s/ain%d/state", ha_prefix(), s_device_id, ch);
    cJSON_AddStringToObject(root, "state_topic", state_topic);
    cJSON_AddStringToObject(root, "state_class", "measurement");

    // единицы измерения — по режиму входа (V / mA / kOhm)
    ai_config_t cfg;
    analog_input_get_config(ch, &cfg);
    const char *unit = analog_input_unit(cfg.mode);
    if (unit && unit[0]) {
        cJSON_AddStringToObject(root, "unit_of_measurement", unit);
    }

    add_device_block(root);
    publish_retained_json(config_topic, root);
    cJSON_Delete(root);
}

void mqtt_manager_remove_ain_discovery(int ch)
{
    if (!s_client || ch < 0 || ch > 3) return;
    char config_topic[160];
    snprintf(config_topic, sizeof(config_topic), "%s/sensor/%s/ain%d/config", ha_prefix(), s_device_id, ch);
    mqtt_pub(config_topic, "", 1, 1, true);  /* Fix15: enqueue */
}

void mqtt_manager_publish_ain_state(int ch, float value)
{
    if (!s_client || ch < 0 || ch > 3) return;
    if (!modules_ain_mqtt_enabled(ch)) return;   // публикуем только включённые
    char state_topic[160];
    snprintf(state_topic, sizeof(state_topic), "%s/sensor/%s/ain%d/state", ha_prefix(), s_device_id, ch);
    char value_str[32];
    snprintf(value_str, sizeof(value_str), "%.3f", value);
    mqtt_pub(state_topic, value_str, 0, 0, false);
}

// ==============================
// Fix8: Modbus-объекты RS485 (sensor, адрес = slave/fc/reg — стабилен при ребуте)
// ==============================
static void modbus_topics(const rs485_entity_t *e, char *cfg_topic, size_t cfg_sz,
                          char *state_topic, size_t state_sz)
{
    if (cfg_topic) {
        snprintf(cfg_topic, cfg_sz, "%s/sensor/%s/mb_s%u_f%u_r%u/config",
                 ha_prefix(), s_device_id, e->slave, e->fc, e->reg);
    }
    if (state_topic) {
        snprintf(state_topic, state_sz, "%s/sensor/%s/mb_s%u_f%u_r%u/state",
                 ha_prefix(), s_device_id, e->slave, e->fc, e->reg);
    }
}

void mqtt_manager_publish_modbus_discovery(const rs485_entity_t *e)
{
    if (!s_client || !e || !e->used) return;

    char config_topic[160], state_topic[160];
    modbus_topics(e, config_topic, sizeof(config_topic), state_topic, sizeof(state_topic));

    cJSON *root = cJSON_CreateObject();
    char name[64];
    if (e->name[0]) {
        snprintf(name, sizeof(name), "%s", e->name);
    } else {
        snprintf(name, sizeof(name), "MB S%u R%u", e->slave, e->reg);
    }
    cJSON_AddStringToObject(root, "name", name);

    char unique[80];
    snprintf(unique, sizeof(unique), "%s_mb_s%u_f%u_r%u", s_device_id, e->slave, e->fc, e->reg);
    cJSON_AddStringToObject(root, "unique_id", unique);

    cJSON_AddStringToObject(root, "state_topic", state_topic);
    cJSON_AddStringToObject(root, "state_class", "measurement");

    add_device_block(root);
    publish_retained_json(config_topic, root);
    cJSON_Delete(root);
}

void mqtt_manager_remove_modbus_discovery(const rs485_entity_t *e)
{
    if (!s_client || !e) return;
    char config_topic[160];
    modbus_topics(e, config_topic, sizeof(config_topic), NULL, 0);
    mqtt_pub(config_topic, "", 1, 1, true);  /* Fix15: enqueue */
}

void mqtt_manager_publish_modbus_state(const rs485_entity_t *e)
{
    if (!s_client || !e || !e->used) return;
    if (!e->mqtt) return;   // публикуем только включённые иконкой MQTT
    char state_topic[160];
    modbus_topics(e, NULL, 0, state_topic, sizeof(state_topic));
    char value_str[16];
    snprintf(value_str, sizeof(value_str), "%u", (unsigned)e->value);
    mqtt_pub(state_topic, value_str, 0, 0, false);
}

// Публикация discovery для автоматизации (Fix13: тип источника — ветка 0)
static uint8_t rule_sensor_type(const automation_rule_t *rule)
{
    if (rule->branch_count < 1) return SENSOR_TYPE_MOTION;
    return rule->branches[0].sensor_type;
}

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
        ESP_LOGI(TAG, "MQTT connected (session_present=%d)", event->session_present);
        s_mqtt_connected = true;

        /* 1) СНАЧАЛА подписки на команды — команды HA должны приниматься
              с первых мгновений после (ре)подключения. */
        for (int i = 0; i < 4; i++) {
            char topic[160];
            snprintf(topic, sizeof(topic), "%s/light/%s/ch%d/set", ha_prefix(), s_device_id, i + 1);
            esp_mqtt_client_subscribe(s_client, topic, 1);   /* Fix17: QoS1 */

            snprintf(topic, sizeof(topic), "%s/light/%s/ch%d/brightness_set", ha_prefix(), s_device_id, i + 1);
            esp_mqtt_client_subscribe(s_client, topic, 1);   /* Fix17: QoS1 */
        }

        // Fix7: подписки на команды GPIO-выходов (switch)
        for (int i = 0; i < GPIO_OUT_COUNT; i++) {
            char state_topic[160], cmd_topic[160];
            gpio_switch_topics(i, state_topic, sizeof(state_topic), cmd_topic, sizeof(cmd_topic));
            esp_mqtt_client_subscribe(s_client, cmd_topic, 1);   /* Fix17: QoS1 */
        }

        /* 2) Fix17/Fix19: сразу после (ре)подключения публикуем АКТУАЛЬНЫЕ
              состояния ВСЕХ сущностей ПЕРВЫМИ (до discovery-взрыва —
              подтверждения каналов должны уйти сразу, а не стоять в
              outbox за ~40 конфигами).
              Публикации state при обрыве отбрасывались (store=false),
              поэтому retained-значение в брокере могло остаться старым:
              HA после reconnect показывала состояние, которого нет
              (в т.ч. "ON" для выключенного выхода — тумблер «включается
              обратно»). Свежие публикации исправляют это немедленно.
              Fix19: всё это — принудительно (мимо кэша изменений,
              окно s_force_publish). */
        s_force_publish = true;
        for (int i = 0; i < 4; i++) {
            if (modules_ch_mqtt_enabled(i)) {
                mqtt_manager_publish_channel_target(i, channel_target_get(i));
            }
        }
        for (int i = 0; i < GPIO_OUT_COUNT; i++) {
            if (modules_gpio_mqtt_enabled(i)) {
                mqtt_manager_publish_gpio_state(i);
            }
        }
        /* Кнопки, 1-Wire, аналоговые входы, RS485-объекты (QoS0, не
           retained): без этого HA после рестарта брокера/разрыва связи
           до 2 с видит устаревшие/пустые значения сенсоров. Все
           публикации неблокирующие (enqueue в outbox), сокет пишет
           только задача MQTT-клиента. */
        if (s_status) {
            mqtt_manager_publish_status(s_status);
        }
        mqtt_manager_publish_all_automation();
        s_force_publish = false;

        /* 3) Fix19: discovery-конфиги — ПОЛНАЯ перепубликация только
              при session_present==0 (первый коннект или брокер
              перезапускался — retained-конфиги могли потеряться).
              При session_present==1 брокер сохранил сессию и наши
              retained-конфиги — повторный взрыв ~40 сообщений не нужен
              (в Fix18 он создавал очередь перед подтверждениями каналов
              в первые секунды после каждого reconnect). Явное обновление
              из веб-UI (mqtt_manager_refresh_discovery) не зависит от
              этого флага и шлётся всегда. */
        if (!event->session_present) {
            publish_discovery();
        }
    }
    else if (event_id == MQTT_EVENT_DISCONNECTED) {
        /* Fix15: без спама — предупреждение не чаще 1 раза в минуту */
        s_mqtt_connected = false;
        mqtt_log_throttled("MQTT отключён (сервер/связь) — переподключение автоматически");
    }
    else if (event_id == MQTT_EVENT_ERROR) {
        /* Fix17 — КЛЮЧЕВАЯ ПОЧИНКА «отскакивающего» выключателя.
           Раньше ERROR сбрасывал s_mqtt_connected, а esp-mqtt при некритичной
           ошибке МОЖЕТ остаться подключённым. Тогда s_mqtt_connected
           оставался false навсегда (до следующего CONNECTED), и mqtt_pub()
           МОЛЧА отбрасывал ВСЕ публикации state — HA шлёт команду, свет
           физически гаснет, а подтверждение в брокер не уходит: тумблер
           в HA возвращался во включённое состояние.
           Теперь флаг соединения точен только по CONNECTED/DISCONNECTED
           (ERROR — просто лог с троттлингом; если ошибка разорвала связь,
           придёт DISCONNECTED и флаг сбросится там). */
        mqtt_log_throttled("MQTT error — переподключение автоматически");
    }
    else if (event_id == MQTT_EVENT_DATA) {
        if (!event->topic || !event->data) return;

        char topic_buf[160];
        if (event->topic_len >= sizeof(topic_buf)) return;
        memcpy(topic_buf, event->topic, event->topic_len);
        topic_buf[event->topic_len] = '\0';

        char *payload = malloc(event->data_len + 1);
        if (!payload) return;
        memcpy(payload, event->data, event->data_len);
        payload[event->data_len] = '\0';

        ESP_LOGI(TAG, "MQTT DATA: topic=%s, data=%s", topic_buf, payload);

        // ---- Fix7: команды GPIO-выходов (switch из Home Assistant) ----
        do {
            int gidx = -1;
            for (int i = 0; i < GPIO_OUT_COUNT; i++) {
                char cmd_topic[160];
                char state_topic[160];
                gpio_switch_topics(i, state_topic, sizeof(state_topic), cmd_topic, sizeof(cmd_topic));
                if (strcmp(topic_buf, cmd_topic) == 0) { gidx = i; break; }
            }
            if (gidx >= 0) {
                bool on = (strcasecmp(payload, "ON") == 0 || strcmp(payload, "1") == 0 ||
                           strcasecmp(payload, "true") == 0);
                bool off = (strcasecmp(payload, "OFF") == 0 || strcmp(payload, "0") == 0 ||
                            strcasecmp(payload, "false") == 0);
                if (on || off) {
                    gpio_outputs_set(gidx, on);
                    mqtt_manager_publish_gpio_state(gidx);
                    ESP_LOGI(TAG, "GPIO switch idx %d -> %s", gidx, on ? "ON" : "OFF");
                }
                free(payload);
                return;
            }
        } while (0);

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

        /* Fix13: команды выходов идут ТОЛЬКО через channel_manager.
           Раньше здесь писали в MCP4728 напрямую, мимо менеджера:
           - менеджер не знал о команде (level/target/last_on оставались
             старыми), рассинхрон g_dm4_status.brightness;
           - любой фейд (веб/автоматизация/кнопка) продолжал писать ЦАП
             и затирал команду HA — свет «не выключался» из HA;
           - после прямой записи менеджер считал канал включённым и не
             записывал ЦАП при следующем channel_on (канал «умирал»). */
        /* Fix16: немедленную публикацию отсюда УБРАЛИ — channel_manager
           сам публикует «авторитетное» состояние (state по ЦЕЛИ движения,
           яркость — текущая) на первом же тике (20 мс). Раньше: при ON
           публиковался текущий уровень (0 -> "OFF", выключатель в HA
           отскакивал), при OFF фейд-задача публиковала промежуточные "ON"
           и выключатель возвращался во включённое состояние. */
        float new_brightness = -1.0f;
        bool  turn_on = false, turn_off = false;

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
                    turn_on = true;
                }
                else if (strcasecmp(payload, "OFF") == 0) {
                    turn_off = true;
                }
            } else {
                cJSON *root = cJSON_Parse(payload);
                if (root) {
                    cJSON *state = cJSON_GetObjectItem(root, "state");
                    if (state && cJSON_IsString(state)) {
                        if (strcasecmp(state->valuestring, "ON") == 0) {
                            turn_on = true;
                        }
                        else turn_off = true;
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
            // яркость 0 от HA == выключение; > 0 — включение с этим уровнем
            channel_set_level(ch, new_brightness, CH_SRC_MQTT);
            ESP_LOGI(TAG, "Setting CH%d to %.1f%% (mqtt, via channel_manager)", ch, new_brightness);
            /* Fix17: НЕМЕДЛЕННЫЙ «авторитетный» отклик HA — state+brightness
               ПО ЦЕЛИ (QoS1+retain). Раньше (Fix16) публикация ждала тика
               channel_task (20 мс + возможные паузы на I2C), а при
               недоступном флаге соединения терялась совсем — HA не видела
               подтверждения и возвращала тумблер/ползунок назад. */
            mqtt_manager_publish_channel_target(ch, new_brightness);
        } else if (turn_on) {
            channel_on(ch, CH_SRC_MQTT);      // восстановит последний уровень (или 100%)
            ESP_LOGI(TAG, "CH%d ON (mqtt, via channel_manager)", ch);
            /* Fix17: немедленный отклик — state=ON + яркость цели */
            mqtt_manager_publish_channel_target(ch, channel_target_get(ch));
        } else if (turn_off) {
            channel_off(ch, CH_SRC_MQTT);     // плавно к 0
            ESP_LOGI(TAG, "CH%d OFF (mqtt, via channel_manager)", ch);
            /* Fix17: немедленный отклик — state=OFF (цель 0) уходит в брокер
               сразу; фейд к 0 промежуточных публикаций не делает */
            mqtt_manager_publish_channel_target(ch, 0.0f);
        }
    }
}

// ==============================
// Функции публикации автоматизации
// ==============================
void mqtt_manager_publish_automation(const automation_rule_t *rule, const automation_state_t *state)
{
    if (!s_client || !rule || !state) return;

    char topic[160];
    char unique[64];

    // Fix9/Fix13: MOTION и MODBUS — binary_sensor (состояние условия ON/OFF);
    // тип источника берём из ветки 0 (Fix13: правило = несколько веток ЕСЛИ-ТО)
    uint8_t st = rule_sensor_type(rule);
    if (st == SENSOR_TYPE_MOTION || st == SENSOR_TYPE_MODBUS) {
        snprintf(topic, sizeof(topic), "%s/binary_sensor/%s/rule_%d/config", ha_prefix(), s_device_id, rule->id);
        snprintf(unique, sizeof(unique), "%s_rule_%d_%s", s_device_id, rule->id,
                 st == SENSOR_TYPE_MODBUS ? "modbus" : "motion");

        cJSON *root = cJSON_CreateObject();
        char name[64];
        const char *rule_name = rule->name[0] ? rule->name :
            (st == SENSOR_TYPE_MODBUS ? "DM4 Modbus Rule" : "DM4 Motion Rule");
        snprintf(name, sizeof(name), "%s (%s)", rule_name,
                 st == SENSOR_TYPE_MODBUS ? "Modbus" : "Motion");
        cJSON_AddStringToObject(root, "name", name);
        cJSON_AddStringToObject(root, "unique_id", unique);

        char state_topic[160];
        snprintf(state_topic, sizeof(state_topic), "%s/binary_sensor/%s/rule_%d/state", ha_prefix(), s_device_id, rule->id);
        cJSON_AddStringToObject(root, "state_topic", state_topic);

        add_device_block(root);
        publish_retained_json(topic, root);
        cJSON_Delete(root);
    }
    else if (st == SENSOR_TYPE_TEMPERATURE) {
        snprintf(topic, sizeof(topic), "%s/sensor/%s/rule_%d/config", ha_prefix(), s_device_id, rule->id);
        snprintf(unique, sizeof(unique), "%s_rule_%d_temp", s_device_id, rule->id);

        cJSON *root = cJSON_CreateObject();
        char name[64];
        const char *rule_name = rule->name[0] ? rule->name : "DM4 Temp Rule";
        snprintf(name, sizeof(name), "%s (Temperature)", rule_name);
        cJSON_AddStringToObject(root, "name", name);
        cJSON_AddStringToObject(root, "unique_id", unique);

        char state_topic[160];
        snprintf(state_topic, sizeof(state_topic), "%s/sensor/%s/rule_%d/state", ha_prefix(), s_device_id, rule->id);
        cJSON_AddStringToObject(root, "state_topic", state_topic);

        add_device_block(root);
        publish_retained_json(topic, root);
        cJSON_Delete(root);
    }
}

void mqtt_manager_publish_automation_state(const automation_rule_t *rule, const automation_state_t *state)
{
    if (!s_client || !rule || !state) return;

    char topic[160];

    // Fix9/Fix13: состояние правила = агрегат по всем веткам (condition_met)
    uint8_t st = rule_sensor_type(rule);
    if (st == SENSOR_TYPE_MOTION || st == SENSOR_TYPE_MODBUS) {
        snprintf(topic, sizeof(topic), "%s/binary_sensor/%s/rule_%d/state", ha_prefix(), s_device_id, rule->id);
        const char *payload = state->condition_met ? "ON" : "OFF";
        mqtt_pub(topic, payload, 0, 0, false);
    }
    else if (st == SENSOR_TYPE_TEMPERATURE) {
        snprintf(topic, sizeof(topic), "%s/sensor/%s/rule_%d/state", ha_prefix(), s_device_id, rule->id);
        char payload[32];
        snprintf(payload, sizeof(payload), "%.1f", state->last_reading);
        mqtt_pub(topic, payload, 0, 0, false);
    }
}

void mqtt_manager_remove_automation(const automation_rule_t *rule)
{
    if (!s_client || !rule) return;

    char topic[160];
    // Fix9/Fix13: MOTION и MODBUS живут в binary_sensor, остальные — в sensor
    uint8_t st = rule_sensor_type(rule);
    if (st == SENSOR_TYPE_MOTION || st == SENSOR_TYPE_MODBUS) {
        snprintf(topic, sizeof(topic), "%s/binary_sensor/%s/rule_%d/config", ha_prefix(), s_device_id, rule->id);
    } else {
        snprintf(topic, sizeof(topic), "%s/sensor/%s/rule_%d/config", ha_prefix(), s_device_id, rule->id);
    }

    mqtt_pub(topic, "", 1, 1, true);  /* Fix15: enqueue */
}

// ==============================
// Public API
// ==============================
void mqtt_manager_init(const char *mac_str)
{
    load_settings();
    if (mac_str) generate_device_id(mac_str);
    ESP_LOGI(TAG, "MQTT device_id: %s, HA prefix: %s", s_device_id, ha_prefix());

    /* Fix15: встроенные ошибки esp-mqtt (каждая попытка переподключения к
       недоступному брокеру) — в ноль; состояние соединения логируем сами,
       с троттлингом. Это убирает «лавину» ошибок, тормозившую устройство. */
    esp_log_level_set("mqtt_client", ESP_LOG_NONE);
    esp_log_level_set("transport", ESP_LOG_NONE);
    esp_log_level_set("transport_tcp", ESP_LOG_NONE);

    /* Fix15: старт MQTT только после получения IP — подписка на события
       сети (обработчики безвредны, если MQTT выключен). */
    if (!s_ip_handlers_registered) {
        esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, mqtt_ip_event_handler, NULL);
        esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, mqtt_ip_event_handler, NULL);
        s_ip_handlers_registered = true;
    }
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

    /* Fix15: клиент создаётся только когда устройство уже получило IP.
       Если сеть ещё не поднята (Ethernet/Wi-Fi получают адрес позже старта
       прошивки) — просто ждём события IP_EVENT_STA_GOT_IP /
       IP_EVENT_ETH_GOT_IP: как только IP есть, mqtt_ip_event_handler
       запустит клиента. До этого ни одной попытки соединения и ни одной
       ошибки в лог. */
    if (!mqtt_ip_available()) {
        ESP_LOGI(TAG, "MQTT: жду IP (Ethernet/Wi-Fi) — старт по событию IP");
        return;
    }

    mqtt_client_start_locked();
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
    bool prefix_changed = (strcmp(s_settings.prefix, settings->prefix) != 0);
    save_settings(settings);

    mqtt_manager_stop();
    if (s_settings.enabled) {
        mqtt_manager_start(s_status);
        // после смены префикса старые топики могли остаться в брокере
        (void)prefix_changed;
    }
}

void mqtt_manager_get_settings(mqtt_settings_t *settings)
{
    *settings = s_settings;
}

void mqtt_manager_publish_status(const dm4_status_t *status)
{
    if (!s_client || !status) return;

    // Выходы (только с включённой иконкой MQTT)
    for (int i = 0; i < 4; i++) {
        if (!modules_ch_mqtt_enabled(i)) continue;

        /* Fix16/Fix17: во время фейда канал пропускаем — состояние публикуют
           немедленный отклик на команду и channel_manager (по цели).
           Раньше publish_status раз в 2 с публиковал текущий уровень, и во
           время фейда к 0 из него уходило промежуточное "ON" с retain —
           выключатель в HA «отскакивал» обратно. */
        if (channel_is_moving(i)) continue;

        /* Fix17: уровень берём из менеджера каналов (channel_get_level),
           а не из кэша status->brightness, который мог быть устаревшим.
           Канал не движется => level == target => значение авторитетно. */
        float lvl = channel_get_level(i);
        const char *state = (lvl > 0.5f) ? "ON" : "OFF";

        char state_topic[160];
        char brightness_topic[160];
        snprintf(state_topic, sizeof(state_topic), "%s/light/%s/ch%d/state", ha_prefix(), s_device_id, i + 1);
        snprintf(brightness_topic, sizeof(brightness_topic), "%s/light/%s/ch%d/brightness", ha_prefix(), s_device_id, i + 1);

        mqtt_pub(state_topic, state, 1, 1, false);      /* Fix17: QoS1 + retain */

        int brightness = (int)(lvl * 2.55f + 0.5f);
        if (brightness > 255) brightness = 255;
        if (brightness < 0) brightness = 0;
        char brightness_str[8];
        snprintf(brightness_str, sizeof(brightness_str), "%d", brightness);
        mqtt_pub(brightness_topic, brightness_str, 1, 1, false);   /* Fix17: QoS1 + retain */
    }

    // Fix8: аналоговые входы — только с включённой иконкой MQTT (per-channel)
    for (int i = 0; i < 4; i++) {
        mqtt_manager_publish_ain_state(i, status->analog_inputs[i]);
    }

    // Кнопки (только с включённой иконкой MQTT).
    // Fix19: топик ОБЯЗАН совпадать с state_topic в discovery кнопки —
    // btn_state_topic() строится из имени кнопки. Раньше здесь
    // публиковали в .../btnN/state, который НИКТО не слушает
    // (discovery указывает на топик из имени) — HA не видел периодических
    // состояний кнопок (нажата/отпущена), бинарный сенсор «замирал».
    for (int i = 0; i < 4; i++) {
        if (!modules_btn_mqtt_enabled(i)) continue;
        char topic[192];
        btn_state_topic(i, topic, sizeof(topic));
        const char *value = status->button_state[i] ? "ON" : "OFF";
        mqtt_pub(topic, value, 0, 0, false);
    }

    // Fix7: 1-Wire — публикация по каждому ВКЛЮЧЁННОМУ датчику (ключ = адрес)
    if (onewire_manager_is_running()) {
        for (int b = 0; b < OW_BUS_COUNT; b++) {
            int n = onewire_manager_get_device_count(b);
            for (int d = 0; d < n; d++) {
                uint64_t addr = 0;
                float temp = 0;
                bool valid = false;
                if (!onewire_manager_get_device(b, d, &addr, &temp, &valid) || !valid) continue;
                if (!modules_ow_mqtt_enabled(addr)) continue;

                char topic[192];
                snprintf(topic, sizeof(topic), "%s/sensor/%s/ow_%016llX/state",
                         ha_prefix(), s_device_id, (unsigned long long)addr);
                char value[32];
                snprintf(value, sizeof(value), "%.2f", temp);
                mqtt_pub(topic, value, 0, 0, false);
            }
        }
    }

    // Fix7: GPIO-выходы (только с включённой иконкой MQTT)
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        if (!modules_gpio_mqtt_enabled(i)) continue;
        int pin = gpio_outputs_pin(i);
        char topic[160];
        snprintf(topic, sizeof(topic), "%s/switch/%s/gpio%d/state", ha_prefix(), s_device_id, pin);
        mqtt_pub(topic, gpio_outputs_get(i) ? "ON" : "OFF", 1, 1, false);   /* Fix17: QoS1 + retain */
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

const char *mqtt_manager_get_device_id(void)
{
    return s_device_id;
}

// ==============================================
// Публикация состояния ОДНОГО канала
// ==============================================
/* Fix17: «авторитетная» публикация состояния канала ПО ЦЕЛИ движения.
   - state_topic — ON/OFF из целевого уровня (target > 0.5 = ON, retain, QoS1):
     Home Assistant получает мгновенное и ОДНОЗНАЧНОЕ подтверждение
     команды; промежуточные уровни фейда в MQTT не уходят, поэтому
     выключатель не «отскакивает» обратно во включённое состояние;
   - brightness_state_topic — целевая яркость 0..255 (retain, QoS1):
     ползунок в HA подтверждается сразу и не дёргается.
   Один источник правды — цель; то же значение публикует channel_manager
   (pub_pending / конец движения) и периодический publish_status —
   все три пути дают согласованную картину в любой момент времени. */
void mqtt_manager_publish_channel_target(int ch, float target)
{
    if (!s_client || ch < 0 || ch > 3) return;
    if (!modules_ch_mqtt_enabled(ch)) return;

    if (target < 0.0f)   target = 0.0f;
    if (target > 100.0f) target = 100.0f;
    bool on = (target > 0.5f);

    char topic[160];

    snprintf(topic, sizeof(topic), "%s/light/%s/ch%d/state", ha_prefix(), s_device_id, ch + 1);
    mqtt_pub(topic, on ? "ON" : "OFF", 1, 1, false);

    snprintf(topic, sizeof(topic), "%s/light/%s/ch%d/brightness", ha_prefix(), s_device_id, ch + 1);
    int b = (int)(target * 2.55f + 0.5f);
    if (b > 255) b = 255;
    if (b < 0) b = 0;
    char bs[8];
    snprintf(bs, sizeof(bs), "%d", b);
    mqtt_pub(topic, bs, 1, 1, false);
}
