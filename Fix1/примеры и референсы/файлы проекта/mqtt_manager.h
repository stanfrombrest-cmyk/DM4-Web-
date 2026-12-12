#ifndef MQTT_MANAGER_H
#define MQTT_MANAGER_H

#include <stdbool.h>
#include <stdint.h>
#include "webserver.h"
#include "automation.h"   // для automation_rule_t, automation_state_t

typedef struct {
    bool    enabled;
    char    host[64];
    uint16_t port;
    char    user[32];
    char    pass[64];
    char    device_name[32];
} mqtt_settings_t;

void mqtt_manager_init(const char *mac_str);
void mqtt_manager_start(dm4_status_t *status);
void mqtt_manager_stop(void);
void mqtt_manager_apply_settings(const mqtt_settings_t *settings);
void mqtt_manager_get_settings(mqtt_settings_t *settings);
void mqtt_manager_publish_status(const dm4_status_t *status);
bool mqtt_manager_is_enabled(void);
bool mqtt_manager_is_connected(void);

// ЭТА СТРОКА БЫЛА ПРОПУЩЕНА:
void mqtt_manager_publish_channel_state(int ch, float brightness);

// Новые функции для автоматизации
void mqtt_manager_publish_automation(const automation_rule_t *rule, const automation_state_t *state);
void mqtt_manager_publish_automation_state(const automation_rule_t *rule, const automation_state_t *state);
void mqtt_manager_remove_automation(const automation_rule_t *rule);

#endif