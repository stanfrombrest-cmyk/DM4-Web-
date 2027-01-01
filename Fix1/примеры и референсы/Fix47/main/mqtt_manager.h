#ifndef MQTT_MANAGER_H
#define MQTT_MANAGER_H

#include <stdbool.h>
#include <stdint.h>
#include "webserver.h"
#include "automation.h"   // для automation_rule_t, automation_state_t
#include "rs485_manager.h" // Fix8: rs485_entity_t для публикации Modbus-объектов

typedef struct {
    bool    enabled;
    char    host[64];
    uint16_t port;
    char    user[32];
    char    pass[64];
    char    device_name[32];
    char    prefix[32];        // префикс автодискавери Home Assistant ("homeassistant")
} mqtt_settings_t;

void mqtt_manager_init(const char *mac_str);
void mqtt_manager_start(dm4_status_t *status);
void mqtt_manager_stop(void);
void mqtt_manager_apply_settings(const mqtt_settings_t *settings);
void mqtt_manager_get_settings(mqtt_settings_t *settings);
void mqtt_manager_publish_status(const dm4_status_t *status);
bool mqtt_manager_is_enabled(void);
bool mqtt_manager_is_connected(void);

// device_id (dm4_<mac>) — для превью топиков в интерфейсе
const char *mqtt_manager_get_device_id(void);

// Fix17: «авторитетная» публикация состояния канала ПО ЦЕЛИ движения.
// state (ON/OFF) и brightness (0..255) вычисляются из целевого уровня:
// Home Assistant получает мгновенный правильный отклик после команды
// и не «отскакивает» — промежуточные уровни фейда в MQTT не уходят.
// QoS1 + retain: доставка надёжна, HA восстанавливает состояние после
// рестарта брокера.
void mqtt_manager_publish_channel_target(int ch, float target);

// Discovery конкретного выхода (иконка MQTT на странице "Выходы")
void mqtt_manager_publish_channel_discovery(int ch);
void mqtt_manager_remove_channel_discovery(int ch);

// Discovery конкретной кнопки (иконка MQTT на странице "Кнопки")
void mqtt_manager_publish_button_discovery(int btn);
void mqtt_manager_remove_button_discovery(int btn);

// Нажатие/отпускание физической кнопки -> Home Assistant (binary_sensor)
void mqtt_manager_publish_button_state(int btn, bool pressed);

// Fix14: ВСЕ события кнопки (click1/click2/click3/hold_start/hold_release)
// публикуются в топик события (sensor в Home Assistant). Дискавери sensor
// "<имя> Событие" создается вместе с binary_sensor при включённом значке MQTT.
void mqtt_manager_publish_button_event_discovery(int btn);
void mqtt_manager_remove_button_event_discovery(int btn);
void mqtt_manager_publish_button_event(int btn, const char *event);

// Fix7: GPIO-выходы 13/14/21 (switch в Home Assistant)
void mqtt_manager_publish_gpio_discovery(int idx);
void mqtt_manager_remove_gpio_discovery(int idx);
void mqtt_manager_publish_gpio_state(int idx);

// Fix8: аналоговые входы AIN1..4 — per-channel дискавери (имя из modules, unit по режиму)
void mqtt_manager_publish_ain_discovery(int ch);
void mqtt_manager_remove_ain_discovery(int ch);
void mqtt_manager_publish_ain_state(int ch, float value);

// Fix8: Modbus-объекты RS485 — sensor в HA (unique_id по slave/fc/reg — стабилен)
void mqtt_manager_publish_modbus_discovery(const rs485_entity_t *e);
void mqtt_manager_remove_modbus_discovery(const rs485_entity_t *e);
void mqtt_manager_publish_modbus_state(const rs485_entity_t *e);

// Полная переопубликация discovery (после смены префикса/флагов)
void mqtt_manager_refresh_discovery(void);

// Функции для автоматизации
void mqtt_manager_publish_automation(const automation_rule_t *rule, const automation_state_t *state);
void mqtt_manager_publish_automation_state(const automation_rule_t *rule, const automation_state_t *state);
void mqtt_manager_remove_automation(const automation_rule_t *rule);

#endif
