// ============================================
// modules.h — флаги подключаемых модулей и MQTT-автодискавери
//
// Хранится в NVS:
//   namespace "modules":  rs485, onewire          (0/1, по умолчанию 0)
//   namespace "mqttmap":  ch0..ch3, btn0..btn3    (0/1, Fix7: по умолчанию 0)
//                         owm_<addr>              (Fix7: флаг MQTT датчика DS18B20)
//                         gpiomq0..gpiomq2        (Fix7: флаг MQTT GPIO-выходов)
//   namespace "chnames":  ch0..ch3                (Fix7: имена выходов)
//   namespace "ownames":  <base32-адрес>       (Fix7: имена датчиков)
//                                          <base32-адрес>c — комментарии (Fix10)
// Fix10: ключ NVS максимум 15 символов — прежний 16-hex-ключ адреса НЕ влезал
// в NVS (ESP_ERR_NVS_INVALID_NAME), поэтому имена/флаги датчиков 1-Wire
// молча не сохранялись. Теперь ключ — base32 64-битного адреса (13 символов).
//
// Флаги rs485/onewire задаются на странице "Настройки" и применяются
// ТОЛЬКО после перезагрузки (main.c читает их при старте и запускает
// соответствующие подсистемы + вкладки в интерфейсе).
//
// Флаги ch*/btn*/owm_*/gpiomq* — включение публикации конкретного
// выхода/кнопки/датчика/GPIO в Home Assistant по автодискавери
// (иконки MQTT на страницах); применяются сразу, без перезагрузки.
// Fix7: ВСЕ флаги по умолчанию ВЫКЛЮЧЕНЫ — публикация включается
// только нажатием значка MQTT.
// ============================================

#ifndef MODULES_H
#define MODULES_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CH_NAME_MAX_LEN 24   // Fix7: макс. длина имени выхода
#define AIN_NAME_MAX_LEN 24  // Fix8: макс. длина имени аналогового входа
#define MODULES_COMMENT_MAX_LEN 64  // Fix8: макс. длина комментария (блокнотик)

// --- Модули (нужна перезагрузка) ---
bool modules_rs485_enabled(void);
bool modules_onewire_enabled(void);
void modules_set_rs485(bool en);
void modules_set_onewire(bool en);

// --- MQTT-автодискавери (применяется сразу) ---
bool modules_ch_mqtt_enabled(int ch);     // ch 0..3, Fix7: по умолчанию ВЫКЛ
bool modules_btn_mqtt_enabled(int btn);   // btn 0..3, Fix7: по умолчанию ВЫКЛ
void modules_set_ch_mqtt(int ch, bool en);
void modules_set_btn_mqtt(int btn, bool en);

// Fix7: имена выходов (передаются в Home Assistant при дискавери)
void modules_ch_name_get(int ch, char *out, size_t out_len);
void modules_ch_name_set(int ch, const char *name);

// Fix7: датчики 1-Wire — имя и флаг MQTT по 64-битному адресу
void modules_ow_name_get(uint64_t addr, char *out, size_t out_len);
void modules_ow_name_set(uint64_t addr, const char *name);
bool modules_ow_mqtt_enabled(uint64_t addr);   // по умолчанию ВЫКЛ
void modules_ow_mqtt_set(uint64_t addr, bool en);

// Fix10: комментарий датчика 1-Wire (значок-блокнотик рядом с MQTT).
// namespace "ownames", ключ = base32-адрес + 'c'; пустая строка = удалить.
void modules_ow_comment_get(uint64_t addr, char *out, size_t out_len);
void modules_ow_comment_set(uint64_t addr, const char *comment);

// Fix11: NET-иконки — публикация объекта в локальную сеть (виден другим
// устройствам DM4 через mDNS + /api/net/objects). Флаги в namespace
// "mqttmap": netch0..3, netbtn0..3, netgpi0..2, netain0..3, "N"+base32 (ow).
bool modules_ch_net_enabled(int ch);    // ch 0..3, по умолчанию ВЫКЛ
void modules_ch_net_set(int ch, bool en);
bool modules_gpio_net_enabled(int idx); // idx 0..2 (GPIO13/14/21)
void modules_gpio_net_set(int idx, bool en);
bool modules_ain_net_enabled(int ch);   // ch 0..3
void modules_ain_net_set(int ch, bool en);
bool modules_btn_net_enabled(int btn);  // btn 0..3
void modules_btn_net_set(int btn, bool en);
bool modules_ow_net_enabled(uint64_t addr);
void modules_ow_net_set(uint64_t addr, bool en);

// Fix14: значок RS485 — показать регистр объекта в «Карте slave-регистров DM4».
// Ключи в namespace "mqttmap": rsch0..3, rsgpi0..2, rsain0..3, rsbtn0..3,
// "R"+base32 (1-Wire, префикс "R" — в отличие от "N" у NET).
// Флаг НЕ создаёт новый регистр в прошивке-slave: внутренние регистры
// 0..3 (яркость), 16..19 (AIN), 32..35 (кнопки), 64..66 (GPIO) и блок
// 1-Wire 128+ доступны всегда; флаг = «показать строку в карте веб-UI».
bool modules_ch_rs_enabled(int ch);      // ch 0..3, по умолчанию ВЫКЛ
void modules_ch_rs_set(int ch, bool en);
bool modules_gpio_rs_enabled(int idx);   // idx 0..2 (GPIO13/14/21)
void modules_gpio_rs_set(int idx, bool en);
bool modules_ain_rs_enabled(int ch);     // ch 0..3
void modules_ain_rs_set(int ch, bool en);
bool modules_btn_rs_enabled(int btn);    // btn 0..3
void modules_btn_rs_set(int btn, bool en);
bool modules_ow_rs_enabled(uint64_t addr);
void modules_ow_rs_set(uint64_t addr, bool en);

// Fix7: GPIO-выходы — флаг MQTT (по умолчанию ВЫКЛ).
// Fix44: выходов СЕМЬ — GPIO13/14/21 («свои» выходы, idx 0..2) и пины
// 1-Wire GPIO47/48/17/40 (idx 3..6), переделываемые в выходы на вкладке
// «Выходы» (по умолчанию эти 4 пина заняты шинами 1-Wire; при переделке
// шина на пине закрывается, на месте открывается выход). См. gpio_outputs.h.
#define GPIO_OUT_COUNT 7
bool modules_gpio_mqtt_enabled(int idx);       // idx 0..6
void modules_gpio_mqtt_set(int idx, bool en);

// Fix9: GPIO-выходы — комментарий (значок-блокнотик рядом с MQTT).
//   namespace "chnames": gpc0..gpc6 (комментарии GPIO13/14/21/47/48/17/40)
void modules_gpio_comment_get(int idx, char *out, size_t out_len); // idx 0..6
void modules_gpio_comment_set(int idx, const char *comment);

// ============================================
// Fix8: аналоговые входы AIN1..4 — имя, флаг MQTT, комментарий;
// выходы CH1..4 — комментарий (значок-блокнотик).
//   namespace "ainames": ain0..ain3  (имена),    ainc0..ainc3 (комментарии)
//   namespace "mqttmap": ainm0..ainm3 (флаги MQTT)
//   namespace "chnames": chc0..chc3  (комментарии выходов)
// Все флаги MQTT — по умолчанию ВЫКЛ (как в Fix7).
// ============================================
void modules_ain_name_get(int ch, char *out, size_t out_len);   // ch 0..3
void modules_ain_name_set(int ch, const char *name);            // имя -> friendly_name в HA
bool modules_ain_mqtt_enabled(int ch);                          // по умолчанию ВЫКЛ
void modules_ain_mqtt_set(int ch, bool en);

void modules_ain_comment_get(int ch, char *out, size_t out_len);
void modules_ain_comment_set(int ch, const char *comment);      // пустая строка = удалить

void modules_ch_comment_get(int ch, char *out, size_t out_len); // ch 0..3
void modules_ch_comment_set(int ch, const char *comment);       // пустая строка = удалить

#ifdef __cplusplus
}
#endif
#endif // MODULES_H
