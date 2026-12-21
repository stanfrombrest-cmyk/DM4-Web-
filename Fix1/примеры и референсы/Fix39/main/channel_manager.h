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

/* Fix39: переходы и поведение при перезагрузке — НА КАЖДЫЙ канал.
 * ton_s / toff_s — время ПОЛНОГО хода 0->100 / 100->0, секунды:
 *   0.0 — мгновенно, диапазон 0..10 с (шаг 0.1 в интерфейсе).
 * boot_mode: 0 — после перезагрузки канал выключен (по умолчанию),
 *            1 — восстановить уровень, который был до перезагрузки.
 * Настройки хранятся в NVS и переживают перезагрузку. */
esp_err_t channel_conf_set(int ch, float ton_s, float toff_s, int boot_mode);
void     channel_conf_get(int ch, float *ton_s, float *toff_s, int *boot_mode);

#ifdef __cplusplus
}
#endif
#endif // CHANNEL_MANAGER_H
