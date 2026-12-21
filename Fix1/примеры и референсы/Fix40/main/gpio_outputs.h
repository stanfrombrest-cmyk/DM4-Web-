// ============================================
// gpio_outputs.h — Fix7/Fix25: свободные GPIO 13/14/21 как выходы
//
// На плате DM4 пины GPIO13, GPIO14, GPIO21 свободны (по данным владельца
// платы). Fix25: для каждого пина выбирается режим на вкладке «Выходы»:
//   - «Сухой контакт» — как раньше, обычный GPIO Вкл/Выкл (реле/SSR);
//   - «ШИМ (PWM)»     — аппаратный ШИМ периферии LEDC ESP32-S3: ползунок-
//     диммер 0..100 %, настройки частоты (1..100000 Гц) и разрешения
//     (1..14 бит). LEDC-каналы: GPIO13 -> ch0/timer0, GPIO14 -> ch1/timer1,
//     GPIO21 -> ch2/timer2 (low speed mode).
//
// Fix26: канал можно УДАЛИТЬ (кнопка «Удалить» на вкладке «Выходы») —
// пин освобождается (переводится в высокоимпедансный ввод), карточка
// исчезает с вкладки, сущность удаляется из Home Assistant, регистр
// Modbus читается как 0 и записи игнорируются. Настройки канала при этом
// сохраняются в NVS, поэтому «Вернуть выход» восстанавливает канал
// с прежними режимом/частотой/разрешением/яркостью. Удаление переживает
// перезагрузку.
//
// Состояние и настройки хранятся в NVS (namespace "gpioout", ключи
// e0..e2 — канал на месте (1) / удалён (0); g0..g2 — вкл/выкл; m0..m2 —
// режим; f0..f2 — частота Гц; r0..r2 — разрешение бит; d0..d2 — яркость %)
// и восстанавливаются при старте.
// Публикация в Home Assistant (switch «сухой контакт» / light «ШИМ» с
// яркостью) управляется значком MQTT (modules.h, по умолчанию ВЫКЛ).
// Регистры Modbus-slave: 64/65/66 (чтение и запись FC06; в ШИМ-режиме
// значение x10 %).
// ============================================

#ifndef GPIO_OUTPUTS_H
#define GPIO_OUTPUTS_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "webserver.h"   // dm4_status_t

#ifdef __cplusplus
extern "C" {
#endif

// GPIO-выходы: индекс -> пин
static const int GPIO_OUT_PINS[3] = { 13, 14, 21 };

// Fix25: режим выхода
typedef enum {
    GPIO_OUT_MODE_DRY = 0,      // сухой контакт (реле), обычный GPIO Вкл/Выкл
    GPIO_OUT_MODE_PWM = 1       // ШИМ (LEDC), диммер 0..100 %
} gpio_out_mode_t;

// Fix25: настройки ШИМ по умолчанию (частота/разрешение/яркость)
#define GPIO_PWM_FREQ_DEFAULT   1000   // Гц
#define GPIO_PWM_BITS_DEFAULT   10     // бит (при 1000 Гц максимум 12 бит)
#define GPIO_PWM_DUTY_DEFAULT   100    // % яркости при включении «Вкл»

// Пределы LEDC ESP32-S3: разрешение 1..14 бит; частота, Гц, не выше
// 80 МГц / 2^разрешение (аппаратный счётчик считает 2^бит тиков на период)
#define GPIO_PWM_BITS_MAX       14
#define GPIO_PWM_FREQ_MAX_HZ    100000

// idx 0..2 (GPIO13/14/21)
void     gpio_outputs_init(dm4_status_t *status);
void     gpio_outputs_set(int idx, bool on);
void     gpio_outputs_toggle(int idx);
bool     gpio_outputs_get(int idx);
int      gpio_outputs_pin(int idx);   // номер GPIO или -1

// --- Fix26: удаление канала (освобождение пина) и возврат ---
// Канал на месте? false — канал удалён, пин свободен.
bool     gpio_outputs_present(int idx);
// Удалить канал: LEDC останавливается, пин переводится в высоко-
// импедансный ввод (отдаётся для других целей), канал исчезает с
// вкладки «Выходы», сущность удаляется из Home Assistant. Настройки
// остаются в NVS — «Вернуть» восстанавливает канал как был.
void     gpio_outputs_remove(int idx);
// Вернуть удалённый канал: пин снова настраивается как выход
// (сухой контакт или ШИМ) с прежними сохранёнными настройками.
void     gpio_outputs_restore(int idx);

// --- Fix25: ШИМ ---
gpio_out_mode_t gpio_outputs_mode(int idx);   // текущий режим выхода
int      gpio_outputs_freq(int idx);          // частота ШИМ, Гц
int      gpio_outputs_bits(int idx);          // разрешение ШИМ, бит
int      gpio_outputs_duty(int idx);          // яркость при включении, % (0..100)

// Проверка пары «частота + разрешение» для LEDC; max_freq — допустимый
// максимум для этого разрешения. false — пара несовместима.
bool     gpio_outputs_freq_bits_ok(int freq, int bits, int *max_freq);

// Применить и сохранить режим/частоту/разрешение канала. Железо
// перенастраивается сразу: сухой контакт — LEDC останавливается и пин
// снова работает как обычный GPIO; ШИМ — LEDC-таймер и канал с текущей
// яркостью (если выход включён).
esp_err_t gpio_outputs_configure(int idx, gpio_out_mode_t mode,
                                 int freq, int bits);

// Задать яркость ШИМ-канала, % (0..100). 0 = выключить выход,
// больше 0 = включить с этой яркостью (для «сухого контакта» игнорируется).
void     gpio_outputs_set_duty(int idx, int pct);

// --- Fix39: переходы и поведение при перезагрузке (на канал) ---
// ton_s / toff_s — время ПОЛНОГО хода яркости 0->100 / 100->0, секунды:
// 0.0 — мгновенно, диапазон 0..10 с (шаг 0.1 в интерфейсе).
// Применимо к ШИМ; «сухой контакт» переключается всегда мгновенно.
// boot_mode: 0 — после перезагрузки канал выключен,
//            1 — восстановить состояние до перезагрузки (по умолчанию).
// Настройки хранятся в NVS и переживают перезагрузку.
esp_err_t gpio_outputs_conf_set(int idx, float ton_s, float toff_s, int boot_mode);
void      gpio_outputs_conf_get(int idx, float *ton_s, float *toff_s, int *boot_mode);

#ifdef __cplusplus
}
#endif
#endif // GPIO_OUTPUTS_H
