idf_component_register(
    SRCS 
         "main.c"
         "wifi_manager.c"
         "webserver.c"
         "i2c_lock.c"
         "mcp4728.c"
         "ads1115.c"
         "pcf8574.c"
         "oled_display.c"
         "ethernet_manager.c"
         "mqtt_manager.c"
         "automation.c"
         "autoblock.c"              # <-- Fix22: функциональные блоки для автоматизации
         "rs485_manager.c"          # <-- СТРОКА ОБЯЗАТЕЛЬНО
         "log_capture.c"            # <-- Fix5: перехват ESP_LOG для веб-вкладки Log
         "channel_manager.c"        # <-- ЭТАП 2: единый менеджер каналов
         "button_manager.c"         # <-- ЭТАП 2: кнопки/входы (PCF8574)
         "analog_input.c"           # <-- ЭТАП 3: аналоговые входы (ADS1115)
         "modules.c"                # <-- Fix2: флаги модулей RS485/1-WIRE и MQTT-иконок
         "onewire_manager.c"        # <-- Fix2: 1-Wire DS18B20 (GPIO47/48/17/40)
         "gpio_outputs.c"           # <-- Fix7: GPIO13/14/21 как выходы-реле
         "gpio_diag.c"              # <-- Fix43: самопроверка GPIO 13/14/21 + 47/48/17/40
         "snapshot_manager.c"       # <-- Fix8: вкладка «Сохранить» — 3 образа NVS
         "mdns_manager.c"           # <-- Fix11: mDNS (вкладка "mDNS", поиск устройств)
         "net_sync.c"               # <-- Fix11: сетевые объекты (обмен между устройствами)
         "ap_portal.c"              # <-- Fix16: аварийный AP-портал по кнопке DL (GPIO0)
         "time_manager.c"           # <-- Fix24: время NTP / RTC DS3231 (настройки, сохранения, автоматизация)
         "notify_manager.c"         # <-- Fix45: оповещения Telegram (вкладка «Оповещения»)
    INCLUDE_DIRS "."
   REQUIRES
    esp_eth
    esp_netif
    esp_event
    esp_wifi
    esp_http_server
    esp_http_client          # <-- Fix11: HTTP-клиент опроса соседей (сетевые объекты)
    app_update               # <-- Fix34: OTA-обновление прошивки (было esp_ota_ops)
    esp_partition            # <-- Fix34: разделы flash (текущий/целевой OTA)
    espressif__mqtt          # <-- MQTT как managed component (в IDF 6.0 вне дерева IDF)
    esp_driver_spi
    esp_driver_gpio
    esp_driver_uart
    esp_driver_i2c
    esp_driver_ledc          # <-- Fix25: ШИМ GPIO13/14/21 через LEDC (driver/ledc.h)
    esp_driver_tsens         # <-- Fix10: температура чипа ESP32-S3 (вкладка Log)
    esp_driver_rmt           # <-- Fix2: шина 1-Wire работает поверх RMT
    esp-tls                  # <-- Fix45: TLS для Telegram (esp_crt_bundle)
    driver
    spi_flash
    espressif__w5500
    espressif__cjson
    espressif__mdns          # <-- Fix11: mDNS (managed component, namespace espressif)
    espressif__onewire_bus   # <-- Fix2: шина 1-Wire
    espressif__ds18b20       # <-- Fix2: драйвер DS18B20
    nvs_flash
    lwip
)
