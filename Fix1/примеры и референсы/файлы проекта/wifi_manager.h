#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include <stdbool.h>
#include <stddef.h>

#define AP_SSID        "DM4_Setup"
#define AP_PASSWORD    "12345678"
#define AP_MAX_CONN    4
#define WIFI_MAX_RETRY 5

// Главная функция запуска Wi-Fi (неблокирующая)
void wifi_manager_start(void);

// Управление режимом
void wifi_start_ap(void);
void wifi_start_sta(const char *ssid, const char *pass);
void wifi_apply_credentials(const char *ssid, const char *pass);

// Сохранение и загрузка
bool wifi_load_credentials(char *ssid, size_t ssid_len,
                           char *pass, size_t pass_len);
void wifi_save_credentials(const char *ssid, const char *pass);

// Остановка Wi-Fi (для переключения на Ethernet)
void wifi_manager_stop(void);

// Статус
bool wifi_is_connected(void);
const char *wifi_get_ip(void);

#endif