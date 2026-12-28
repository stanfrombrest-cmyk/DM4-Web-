#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_wifi_default.h"
#include "esp_mac.h"
#include "esp_log.h"
#include "esp_timer.h"          // <-- Fix39: uptime для индикатора ошибок на OLED
#include "nvs_flash.h"
#include "driver/i2c.h"

#include "wifi_manager.h"
#include "webserver.h"
#include "i2c_lock.h"
#include "mcp4728.h"
#include "ads1115.h"
#include "pcf8574.h"
#include "oled_display.h"
#include "ethernet_manager.h"
#include "mqtt_manager.h"
#include "automation.h"
#include "rs485_manager.h"
#include "channel_manager.h"    // <-- ЭТАП 2: единый менеджер каналов
#include "button_manager.h"     // <-- ЭТАП 2: кнопки/входы
#include "analog_input.h"       // <-- ЭТАП 3: аналоговые входы 0-5V / 4-20mA / R
#include "modules.h"            // <-- Fix2: флаги модулей RS485 / 1-WIRE
#include "onewire_manager.h"    // <-- Fix2: 1-Wire DS18B20 (GPIO47/48/17/40)
#include "gpio_outputs.h"       // <-- Fix7: GPIO13/14/21 как выходы-реле
#include "log_capture.h"        // <-- Fix5: перехват ESP_LOG для веб-вкладки Log
#include "mdns_manager.h"       // <-- Fix11: mDNS (вкладка "mDNS", обнаружение устройств)
#include "net_sync.h"           // <-- Fix11: сетевые объекты (обмен между устройствами)
#include "ap_portal.h"          // <-- Fix16: аварийный AP-портал по кнопке DL (GPIO0)
#include "time_manager.h"       // <-- Fix24: время (NTP / RTC DS3231), метки сохранений, триггер «Время»
#include "notify_manager.h"     // <-- Fix45: оповещения Telegram (вкладка «Оповещения»)

static const char *TAG = "DM4_MAIN";

static dm4_status_t g_dm4_status = {
    .brightness      = {0, 0, 0, 0},
    .button_state    = {false, false, false, false},
    .analog_inputs   = {0.0f, 0.0f, 0.0f, 0.0f},
    .analog_raw_mv   = {0.0f, 0.0f, 0.0f, 0.0f},   // ЭТАП 3
    .analog_percent  = {0.0f, 0.0f, 0.0f, 0.0f},   // ЭТАП 3
    .analog_fault    = {0, 0, 0, 0},               // ЭТАП 3
    .onewire_temp    = {0.0f, 0.0f, 0.0f, 0.0f},   // Fix2
    .onewire_valid   = {false, false, false, false}, // Fix2
    .onewire_count   = {0, 0, 0, 0},               // Fix2
    .gpio_out        = {false, false, false},       // Fix7: GPIO13/14/21
    .gpio_present    = {true, true, true},          // Fix26: каналы на месте (удаление — с вкладки «Выходы»)
    .wifi_connected  = false,
    .ip_address      = "0.0.0.0",
};

static bool wifi_paused_by_ethernet = false;

/* Fix37: счётчик тактов без Ethernet (1 такт = 500 мс задачи статуса).
   Нужен сторожу автозапуска AP-портала. */
static int s_eth_down_ticks = 0;

static void network_fallback_update(void)
{
    if (ethernet_is_connected()) {
        s_eth_down_ticks = 0;
        if (!wifi_paused_by_ethernet) {
            wifi_manager_stop();
            wifi_paused_by_ethernet = true;
            ESP_LOGI(TAG, "Ethernet active -> WiFi stopped");
        }
    } else {
        s_eth_down_ticks++;
        if (wifi_paused_by_ethernet) {
            // wifi_manager_start сам проверяет чекбокс "Включить Wi-Fi"
            wifi_manager_start();
            wifi_paused_by_ethernet = false;
            ESP_LOGI(TAG, "Ethernet inactive -> WiFi restarted");
        }

        /* Fix37: Ethernet не подключён, а радио Wi-Fi так и не поднялось
           (чекбокс «Включить Wi-Fi» снят или старт не удался) — через 10 с
           автоматически поднимаем AP-портал DM4_Setup, БЕЗ кнопки DL,
           чтобы устройство никогда не оставалось недоступным. Портал,
           поднятый кнопкой, как и раньше, не гасится до перезагрузки;
           автопортал погаснет сам, когда Ethernet снова подключится. */
        if (s_eth_down_ticks >= 20 &&   /* 20 * 500 мс = 10 с */
            !wifi_radio_started() && !wifi_portal_active()) {
            ESP_LOGW(TAG, "Ethernet не подключён, Wi-Fi не запущен -> автозапуск AP-портала '%s' (http://192.168.4.1)",
                     AP_SSID);
            wifi_auto_ap_start();
            s_eth_down_ticks = 0;
        }
    }
}

static void update_status_from_hardware(void)
{
    g_dm4_status.wifi_connected = wifi_is_connected();
    if (g_dm4_status.wifi_connected) {
        strncpy(g_dm4_status.ip_address, wifi_get_ip(), sizeof(g_dm4_status.ip_address) - 1);
        g_dm4_status.ip_address[sizeof(g_dm4_status.ip_address) - 1] = '\0';
    } else {
        strcpy(g_dm4_status.ip_address, "0.0.0.0");
    }

    if (ethernet_is_connected()) {
        strncpy(g_dm4_status.ip_address, ethernet_get_ip(), sizeof(g_dm4_status.ip_address) - 1);
        g_dm4_status.ip_address[sizeof(g_dm4_status.ip_address) - 1] = '\0';
        g_dm4_status.wifi_connected = false;
    }

    char wifi_ip[16] = "";
    char eth_ip[16]   = "";

    if (wifi_is_connected()) {
        strncpy(wifi_ip, wifi_get_ip(), sizeof(wifi_ip) - 1);
        wifi_ip[sizeof(wifi_ip) - 1] = '\0';
    }

    if (ethernet_is_connected()) {
        strncpy(eth_ip, ethernet_get_ip(), sizeof(eth_ip) - 1);
        eth_ip[sizeof(eth_ip) - 1] = '\0';
    }

    /* Fix39: экран «IP + ошибки» рисуется ПОСТОЯННО (экран яркости удалён).
       Нижняя строка — активные ошибки:
         RS485 — мастер Modbus не получает ответы (таймауты/CRC);
         MQTT  — модуль включён, но клиент не подключён (после минуты
                 работы — чтобы не мигать в момент загрузки);
         TIME  — источник времени NTP, но синхронизации ещё не было
                 (нет сети / DNS недоступен / сервер молчит).
       Если ошибок нет — на экране «OK». */
    char err_line[24] = "";
    if (rs485_master_errors_active()) {
        strncat(err_line, "RS485 ", sizeof(err_line) - strlen(err_line) - 1);
    }
    if (mqtt_manager_is_enabled() && !mqtt_manager_is_connected() &&
        (esp_timer_get_time() / 1000000LL) > 60) {
        strncat(err_line, "MQTT ", sizeof(err_line) - strlen(err_line) - 1);
    }
    if (time_manager_get_source() == TIME_SRC_NTP && !time_manager_sntp_synced()) {
        strncat(err_line, "TIME", sizeof(err_line) - strlen(err_line) - 1);
    }

    oled_show_ip(wifi_ip, eth_ip, err_line);
}

static void status_update_task(void *pv)
{
    uint32_t mqtt_counter = 0;
    while (1) {
        update_status_from_hardware();
        network_fallback_update();

        /* Fix34: бейдж «Готов» в шапке — инициализация завершена + есть IP.
           Липкий признак: сетевые обрывы после загрузки его не снимают. */
        webserver_boot_tick(wifi_is_connected() || ethernet_is_connected());

        // Обработка автоматизации на основе аналоговых входов
        automation_process(g_dm4_status.analog_inputs);

        mqtt_counter++;
        if (mqtt_counter >= 4) {
            mqtt_counter = 0;
            mqtt_manager_publish_status(&g_dm4_status);
        }

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void app_main(void)
{
    log_capture_init();   // Fix5: перехватчик лога ставим САМЫМ ПЕРВЫМ — чтобы поймать лог старта

    ESP_LOGI(TAG, "==========================================");
    ESP_LOGI(TAG, "KinCony DM4 - ESP-IDF");
    ESP_LOGI(TAG, "==========================================");

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    webserver_boot_stage("NVS и системные службы");   // Fix34: этапы загрузки для бейджа

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_create_default_wifi_sta();
    esp_netif_create_default_wifi_ap();

    // Fix16/Fix37: монитор кнопки DL (GPIO0) — удержание >= 5 с поднимает
    // AP-портал (DM4_Setup, http://192.168.4.1), если по Ethernet к
    // устройству не подключиться (раньше было 10 с). Запускаем до сети —
    // портал доступен всегда. Fix37: при отсутствии Ethernet портал
    // поднимается и БЕЗ кнопки — сторож в network_fallback_update().
    ap_portal_init();

    // 1. Инициализация шины I2C и мьютекса (до всех устройств)
    i2c_lock_init();

    // 2. ЦАП 0-10В — ПЕРВЫМ (Fix10): сразу после I2C все выходы приводятся к 0 В,
    //    чтобы подключённый свет не включался на время старта прошивки.
    //    Экран инициализируем следом.
    mcp4728_init(I2C_NUM_0);   // Fix10: внутри — все 4 канала = 0 В (без теста 4095/2048/1024)
    oled_init(I2C_NUM_0);
    oled_show_message("BOOTING..."); // Мгновенная визуальная проверка

    // 3. Остальные устройства на шине
    pcf8574_init(I2C_NUM_0);
    ads1115_init(I2C_NUM_0);

    // Fix24: источник времени — NTP (SNTP) или RTC DS3231 (0x68), выбор на
    // вкладке «Настройки» → «Время». При старте: если системного времени
    // ещё нет, а DS3231 жив — время берётся из RTC до старта сети; метки
    // времени сохранений и триггер «Время суток» в автоматизации получают
    // актуальные часы сразу. SNTP сам повторяет запросы до появления сети.
    time_manager_init(I2C_NUM_0);

    // 4. Сеть - после того, как экран уже запущен.
    //    Wi-Fi стартует ТОЛЬКО если включён чекбокс "Включить Wi-Fi"
    //    на странице "Настройки" (NVS wifi/enabled).
    wifi_manager_start();
    ethernet_init();
    webserver_boot_stage("Запуск Wi-Fi / Ethernet");   // Fix34

    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    char mac_str[18];
    snprintf(mac_str, sizeof(mac_str), "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    mqtt_manager_init(mac_str);

    // 5. Менеджеры (каналы, GPIO-выходы, автоматизация, кнопки, аналоговые входы)
    channel_manager_set_status_ptr(&g_dm4_status);
    channel_manager_init();

    // Fix7/Fix25: GPIO13/14/21 — выходы; режим каждого пина (сухой контакт
    // или ШИМ с частотой/разрешением/яркостью) и состояния восстанавливаются из NVS.
    // Fix44: выходов семь — сюда добавлены пины 1-Wire 47/48/17/40, по
    // умолчанию занятые шинами DS18B20; переделка в выход — на вкладке «Выходы».
    /* Fix41: gpio_outputs_init() ДОЛЖЕН идти ДО automation_init(): раньше
       автосброс правил без «восстанавливать состояние» выполнялся ещё ДО
       загрузки состояния GPIO из NVS и тут же записывал g=0 — сохранённое
       состояние «как до перезагрузки» уничтожалось каждую загрузку, и GPIO-
       выходы всегда стартовали выключенными.
       Fix44: gpio_outputs_init() также ДОЛЖЕН идти ДО onewire_manager_init():
       загрузив состав выходов из NVS, он сообщает 1-Wire, какие из пинов
       47/48/17/40 переделаны в выходы (на них шины не создаются). */
    gpio_outputs_init(&g_dm4_status);

    automation_set_status_ptr(&g_dm4_status);
    automation_init();

    button_manager_init(&g_dm4_status);
    analog_input_init(&g_dm4_status);

    // Fix2: RS485 запускается только если включён чекбокс "RS485"
    // на странице "Настройки" (NVS modules/rs485).
    if (modules_rs485_enabled()) {
        ESP_LOGI(TAG, "RS485 module enabled -> init");
        rs485_set_status_ptr(&g_dm4_status);
        rs485_init();
    } else {
        ESP_LOGI(TAG, "RS485 module disabled (enable on Settings page + reboot)");
    }

    // Fix2: 1-Wire (DS18B20) запускается только если включён чекбокс "1-WIRE".
    if (modules_onewire_enabled()) {
        ESP_LOGI(TAG, "1-WIRE module enabled -> init");
        onewire_manager_set_status_ptr(&g_dm4_status);
        onewire_manager_init();
    } else {
        ESP_LOGI(TAG, "1-WIRE module disabled (enable on Settings page + reboot)");
    }

    // 6. Веб-сервер (включен)
    webserver_start();
    webserver_update_status(&g_dm4_status);

    // Fix11: mDNS запускаем ПОСЛЕ веб-сервера — находим по имени уже
    // открытый порт 80 (http://имя.local). Конфиг из NVS; если служба
    // выключена на вкладке "mDNS", здесь ничего не стартует.
    mdns_manager_init();

    // Fix11 (этап 2): сетевые объекты — публикация своих NET-объектов и
    // приём объектов соседних устройств (mDNS + /api/net/objects).
    // После mdns_manager_init: нужны hostname и сервис _kincony._tcp.
    net_sync_init();

    // Fix45: оповещения (Telegram) — загрузка настроек/правил из NVS,
    // запуск задач оценки правил (раз в 1 с) и отправки (HTTPS Telegram).
    // Оценка читает аналоговые входы, датчики 1-Wire, кнопки и сетевые
    // объекты (включая соседей). После net_sync_init — нужны NET-объекты.
    notify_manager_init(&g_dm4_status);

    webserver_boot_stage("Веб-сервер, mDNS, NET запущены");   // Fix34

    // 7. MQTT (Fix15: клиент создаётся ТОЛЬКО после того, как устройство
    //    получит IP по Ethernet/Wi-Fi — до этого mqtt_manager_start просто
    //    ждёт событие IP_EVENT_*_GOT_IP; ошибок соединения в логе нет)
    mqtt_manager_start(&g_dm4_status);

    // 8. Задача обновления статуса (и экрана) — приоритет 6 (выше, чем у датчиков)
    /* Fix32: стек 4096 -> 8192. Задача раз в 2 с вызывает
       mqtt_manager_publish_status() — при (ре)подключении публикуется и
       discovery, с cJSON и форматированием лога; 4096 не хватало
       («A stack overflow in task status_update» в логе Fix32). */
    /* Fix34: задача привязана к ЯДРУ 1. Ядро 0 занято веб-сервером (core_id 0)
       и сетевыми задачами: раньше статуск-задача (OLED-кадр по I2C 100 кГц,
       снимок MQTT, автоматизация) без пининга могла исполняться на ядре 0 и
       периодически оттеснять httpd — сразу после перезагрузки это добавляло
       задержки отклику интерфейса. */
    /* Fix34: снимок MQTT при неподключённом клиенте больше не собирается
       (mqtt_manager_publish_status выходит сразу) — после перезагрузки
       задачи не упираются в api_lock esp-mqtt, который занят коннектом. */
    xTaskCreatePinnedToCore(status_update_task, "status_update", 8192, NULL, 6, NULL, 1);

    /* Fix34: вся инициализация завершена. Бейдж в шапке станет зелёным
       («Готов»), как только появится IP — webserver_boot_tick() в задаче
       статуса раз в 500 мс проверяет Wi-Fi/Ethernet. */
    webserver_boot_init_done();

    ESP_LOGI(TAG, "==========================================");
    ESP_LOGI(TAG, "DM4 ready!");
    ESP_LOGI(TAG, "==========================================");
}
