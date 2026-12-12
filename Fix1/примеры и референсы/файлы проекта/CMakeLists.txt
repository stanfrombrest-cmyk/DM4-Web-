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
         "rs485_manager.c"          # <-- СТРОКА ОБЯЗАТЕЛЬНО
         "channel_manager.c"        # <-- ЭТАП 2: единый менеджер каналов
         "button_manager.c"         # <-- ЭТАП 2: кнопки/входы (PCF8574)
         "analog_input.c"           # <-- ЭТАП 3: аналоговые входы (ADS1115)
    INCLUDE_DIRS "."
   REQUIRES
    esp_eth
    esp_netif
    esp_event
    esp_wifi
    esp_http_server
    mqtt
    esp_driver_spi
    esp_driver_gpio
    esp_driver_uart
    esp_driver_i2c
    driver
    spi_flash
    espressif__w5500
    espressif__cjson
    nvs_flash
    lwip
)
