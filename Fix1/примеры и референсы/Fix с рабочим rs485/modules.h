// ============================================
// modules.h — флаги подключаемых модулей и MQTT-автодискавери
//
// Хранится в NVS:
//   namespace "modules":  rs485, onewire          (0/1, по умолчанию 0)
//   namespace "mqttmap":  ch0..ch3, btn0..btn3    (0/1, по умолчанию 1)
//
// Флаги rs485/onewire задаются на странице "Настройки" и применяются
// ТОЛЬКО после перезагрузки (main.c читает их при старте и запускает
// соответствующие подсистемы + вкладки в интерфейсе).
//
// Флаги ch*/btn* — включение публикации конкретного выхода / кнопки
// в Home Assistant по автодискавери (иконки MQTT на страницах
// "Выходы" и "Кнопки"); применяются сразу, без перезагрузки.
// ============================================

#ifndef MODULES_H
#define MODULES_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// --- Модули (нужна перезагрузка) ---
bool modules_rs485_enabled(void);
bool modules_onewire_enabled(void);
void modules_set_rs485(bool en);
void modules_set_onewire(bool en);

// --- MQTT-автодискавери (применяется сразу) ---
bool modules_ch_mqtt_enabled(int ch);     // ch 0..3, по умолчанию включено
bool modules_btn_mqtt_enabled(int btn);   // btn 0..3, по умолчанию включено
void modules_set_ch_mqtt(int ch, bool en);
void modules_set_btn_mqtt(int btn, bool en);

#ifdef __cplusplus
}
#endif
#endif // MODULES_H
