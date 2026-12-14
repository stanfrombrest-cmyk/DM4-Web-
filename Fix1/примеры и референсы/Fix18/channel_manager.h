#ifndef CHANNEL_MANAGER_H
#define CHANNEL_MANAGER_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "webserver.h"   // dm4_status_t

#ifdef __cplusplus
extern "C" {
#endif

#define CHANNEL_COUNT 4

// Источник изменения уровня (для логов)
typedef enum {
    CH_SRC_BUTTON = 0,
    CH_SRC_MQTT,
    CH_SRC_WEB,
    CH_SRC_AUTOMATION,
    CH_SRC_ANALOG,      // ЭТАП 3: ведение канала за аналоговым входом
    CH_SRC_SYSTEM
} channel_src_t;

// Направление диммирования
typedef enum {
    DIM_DIR_UP = 0,
    DIM_DIR_DOWN,
    DIM_DIR_TOGGLE   // продолжить в последнюю сторону; у краёв разворот
} dim_dir_t;

// Скорость плавного изменения при channel_set_level(), %/с
#define CHANNEL_FADE_RATE_DEFAULT 100.0f   // 0 -> 100 за 1 с
// Скорость диммирования при удержании кнопки, %/с
#define CHANNEL_DIM_RATE_DEFAULT  25.0f    // 0 -> 100 за 4 с

void channel_manager_set_status_ptr(dm4_status_t *status);
void channel_manager_init(void);

// Плавно (с фейдом) привести канал к уровню 0..100.
// 0 = выключено (ЦАП уходит в Power Down через драйвер MCP4728).
esp_err_t channel_set_level(int ch, float level, channel_src_t src);
float     channel_get_level(int ch);
float     channel_target_get(int ch);   // Fix17: куда канал движется (0..100)
bool      channel_is_moving(int ch);

esp_err_t channel_toggle(int ch, channel_src_t src);
esp_err_t channel_on(int ch, channel_src_t src);    // вернуться на последний уровень > 0
esp_err_t channel_off(int ch, channel_src_t src);

// Диммирование "с удержанием": channel_dim_start запускает непрерывное
// движение к краю шкалы (с разворотом у 0/100), channel_dim_stop
// останавливает на текущем уровне.
esp_err_t channel_dim_start(int ch, dim_dir_t dir, channel_src_t src);
esp_err_t channel_dim_stop(int ch);

void  channel_manager_set_fade_rate(float pct_per_sec);
float channel_manager_get_fade_rate(void);

// true в течение ~3 с после последнего изменения яркости.
// main.c в это время не перерисовывает OLED экраном с IP-адресом.
bool channel_manager_oled_busy(void);

#ifdef __cplusplus
}
#endif
#endif // CHANNEL_MANAGER_H
