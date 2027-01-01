#ifndef OLED_DISPLAY_H
#define OLED_DISPLAY_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "driver/i2c.h"

/*
 * oled_display — драйвер SSD1306 128x64 (KinCony DM4).
 *
 * HOTFIX (после сбоя "на экране точки, надписи нет"):
 *   - рисование идёт в фреймбуфер в RAM, на шину уходят только
 *     изменённые страницы (одна I2C-транзакция на страницу);
 *   - при 3 ошибках I2C подряд экран помечается "упавшим" и при
 *     следующем обращении автоматически переинициализируется,
 *     после чего восстановливает последний кадр;
 *   - если при старте экран не ответил, повторная попытка делается
 *     автоматически (не чаще раза в 5 с) при любом вызове отрисовки.
 *
 * Адрес 0x3C — стандартный для SSD1306. Если на вашей плате другой
 * (например, 0x3D) — поменяйте значение ниже.
 */
#define OLED_I2C_ADDR 0x3C

void oled_init(i2c_port_t i2c_num);
void oled_clear(void);
void oled_flush(void);          /* НОВОЕ: отправить изменённые страницы на экран */
void oled_reinit(void);         /* НОВОЕ: принудительная переинициализация с восстановлением кадра */
/* Fix39: постоянный экран «IP + ошибки» (вместо сменного экрана яркости).
 * err_line — строка с активными ошибками (например "RS485 MQTT TIME")
 * или NULL/"" — тогда в нижней строке рисуется "OK". */
void oled_show_ip(const char *wifi_ip, const char *eth_ip, const char *err_line);
void oled_show_status(const char *line1, const char *line2, const char *line3, const char *line4);
void oled_show_message(const char *msg);

#endif /* OLED_DISPLAY_H */
