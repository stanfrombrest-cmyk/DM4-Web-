// ============================================
// gpio_diag.c — Fix43: самопроверка свободных GPIO (13/14/21, 47/48/17/40)
//
// Сценарий: на плате умер ОДИН пин GPIO13 (замыкание убило выходной
// транзистор пада — 1.6 Ом на GND, при выдаче 3.3 В пин тянет только
// ~0.5 В), остальной чип работает. Проверка позволяет увидеть такой
// пад прямо из веб-интерфейса: прошивка выдаёт уровни и читает пад
// обратно через входной буфер.
//
// Порядок теста выходов (13/14/21, канал на месте):
//   1. gpio_outputs_diag_detach — погасить фейд, остановить LEDC (ШИМ),
//      запретить сторонние команды на время теста;
//   2. gpio_reset_pin — вернуть пад в «чистый GPIO» (матрица LEDC
//      отсоединяется);
//   3. вход с подтяжкой вверх (45 кОм) -> должно читаться 1;
//   4. вход с подтяжкой вниз -> должно читаться 0;
//   5. выход: выдать 0 В -> прочитать 0; выдать 3.3 В -> прочитать 1
//      (чтение через входной буфер пада);
//   6. gpio_outputs_diag_attach — восстановить рабочий режим канала
//      (сухой контакт с прежним уровнем / LEDC с прежней яркостью).
// Удалённый канал (Fix26) проверяется как обычный вход (пп. 3-4).
//
// Линии 1-Wire (47/48/17/40) НЕ перенастраиваем: направление не трогаем
// (при включённом модуле пин принадлежит RMT в open-drain), работаем
// только регистрами подтяжек и чтением входа, подтяжки в конце
// возвращаем в плавающее состояние. На плате постоянная подтяжка 4.7 кОм.
// ============================================

#include "gpio_diag.h"
#include "gpio_outputs.h"
#include "modules.h"         // Fix44: GPIO_OUT_COUNT (7 выходов)
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <stdio.h>

#define TAG "GPIO_DIAG"

// --------------------------------------------
// helpers
// --------------------------------------------

// настроить пад как вход с заданными подтяжками (матрица: GPIO-функция
// должна быть выбрана заранее — gpio_reset_pin или gpio_config)
static void cfg_input(gpio_num_t pin, bool pull_up, bool pull_down)
{
    gpio_config_t io = {
        .pin_bit_mask  = (1ULL << (int)pin),
        .mode          = GPIO_MODE_INPUT,
        .pull_up_en    = pull_up  ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en  = pull_down ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE,
        .intr_type     = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
}

// настроить пад как выход без подтяжек
static void cfg_output(gpio_num_t pin)
{
    gpio_config_t io = {
        .pin_bit_mask  = (1ULL << (int)pin),
        .mode          = GPIO_MODE_OUTPUT,
        .pull_up_en    = GPIO_PULLUP_DISABLE,
        .pull_down_en  = GPIO_PULLDOWN_DISABLE,
        .intr_type     = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT);   // + входной буфер для чтения пада
}

// чтение с голосованием: N чтений через 2 мс, большинство.
// Шина 1-Wire при активном обмене коротко прижимает линию RMT-импульсом —
// голосование отсекает такие случайные срезы.
static int read_majority(gpio_num_t pin, int tries)
{
    int ones = 0;
    for (int i = 0; i < tries; i++) {
        if (gpio_get_level(pin) == 1) ones++;
        if (i + 1 < tries) vTaskDelay(pdMS_TO_TICKS(2));
    }
    return (ones * 2 > tries) ? 1 : 0;
}

// --------------------------------------------
// тест GPIO-выхода (13/14/21)
// --------------------------------------------
static void diag_output(gpio_diag_row_t *r)
{
    int idx = r->idx;
    gpio_num_t pin = (gpio_num_t)GPIO_OUT_PINS[idx];

    r->present = gpio_outputs_present(idx);
    if (!r->present) {
        // канал удалён (Fix26) — пин уже gpio_reset_pin, проверяем как вход
        r->mode_str = "удалён";
        r->drv_hi = r->drv_lo = -1;
        cfg_input(pin, true, false);
        vTaskDelay(pdMS_TO_TICKS(3));
        r->pu = read_majority(pin, 5);
        cfg_input(pin, false, true);
        vTaskDelay(pdMS_TO_TICKS(3));
        r->pd = read_majority(pin, 5);
        if (r->pu == 1 && r->pd == 0) {
            r->ok = true;
            snprintf(r->verdict, sizeof(r->verdict),
                     "исправен (пин свободен): подтяжки вверх/вниз работают");
        } else if (r->pu == 0 && r->pd == 0) {
            r->ok = false;
            snprintf(r->verdict, sizeof(r->verdict),
                     "ПИН ПРИЖАТ К GND: подтяжка вверх не поднимает — пад повреждён или КЗ в проводке");
        } else {
            r->ok = false;
            snprintf(r->verdict, sizeof(r->verdict),
                     "неоднозначный результат подтяжек — проверьте проводку и повторите");
        }
        return;
    }

    r->mode_str = (gpio_outputs_mode(idx) == GPIO_OUT_MODE_PWM) ? "ШИМ" : "сухой контакт";

    // 1. вывести канал из штатного управления (стоп LEDC/фейда, блок команд)
    if (!gpio_outputs_diag_detach(idx)) {
        r->pu = r->pd = r->drv_hi = r->drv_lo = -1;
        r->ok = false;
        snprintf(r->verdict, sizeof(r->verdict), "не удалось освободить пин — повторите");
        return;
    }

    // 2. чистый GPIO: отсоединить матрицу LEDC
    gpio_reset_pin(pin);

    // 3. подтяжка вверх
    cfg_input(pin, true, false);
    vTaskDelay(pdMS_TO_TICKS(3));
    r->pu = read_majority(pin, 5);

    // 4. подтяжка вниз
    cfg_input(pin, false, true);
    vTaskDelay(pdMS_TO_TICKS(3));
    r->pd = read_majority(pin, 5);

    // 5. драйв-тест: 0 В -> читаем 0; 3.3 В -> читаем 1
    cfg_output(pin);
    gpio_set_level(pin, 0);
    vTaskDelay(pdMS_TO_TICKS(5));
    r->drv_lo = gpio_get_level(pin);
    gpio_set_level(pin, 1);
    vTaskDelay(pdMS_TO_TICKS(5));
    r->drv_hi = gpio_get_level(pin);

    // 6. вернуть канал в рабочий режим (уровень/ШИМ восстанавливаются)
    gpio_outputs_diag_attach(idx);

    // вердикт
    if (r->drv_hi == 1 && r->drv_lo == 0 && r->pu == 1 && r->pd == 0) {
        r->ok = true;
        snprintf(r->verdict, sizeof(r->verdict),
                 "исправен: поднимается до 3.3 В, опускается до 0 В, подтяжки в норме");
    } else if (r->drv_hi == 0) {
        r->ok = false;
        snprintf(r->verdict, sizeof(r->verdict),
                 "НЕ ИСПРАВЕН: при выдаче 3.3 В на пине ~0 В — выходной каскад повреждён (КЗ на GND) или пин придавлен нагрузкой. Отключите нагрузку и повторите");
    } else if (r->drv_lo == 1) {
        r->ok = false;
        snprintf(r->verdict, sizeof(r->verdict),
                 "НЕ ИСПРАВЕН: пин не опускается до 0 В — возможен пробой к 3.3 В или КЗ в проводке");
    } else if (r->pu == 0 && r->pd == 0) {
        r->ok = false;
        snprintf(r->verdict, sizeof(r->verdict),
                 "ПИН ПРИЖАТ К GND: подтяжка вверх не поднимает — пад повреждён или КЗ в проводке");
    } else if (r->pd == 1) {
        r->ok = false;
        snprintf(r->verdict, sizeof(r->verdict),
                 "пин прижат к 3.3 В (подтяжка вниз не опускает) — проверьте проводку");
    } else {
        r->ok = false;
        snprintf(r->verdict, sizeof(r->verdict),
                 "неоднозначный результат — отключите нагрузку и повторите проверку");
    }
}

// --------------------------------------------
// тест линии 1-Wire (47/48/17/40)
// --------------------------------------------
static void diag_1wire(gpio_diag_row_t *r)
{
    gpio_num_t pin = (gpio_num_t)r->pin;
    r->present = true;
    r->mode_str = "1-Wire";
    r->drv_hi = r->drv_lo = -1;

    // направление пина НЕ трогаем (при включённом модуле пин принадлежит
    // RMT 1-Wire в open-drain, там вход включён всегда; у выключенного
    // модуля пин по умолчанию — вход). Работаем только подтяжками.
    gpio_pullup_dis(pin);
    gpio_pulldown_dis(pin);
    vTaskDelay(pdMS_TO_TICKS(3));
    // (а) уровень линии с платной подтяжкой 4.7 кОм
    r->pu = read_majority(pin, 7);

    // (б) + внутренняя подтяжка вверх — уровень должен остаться высоким
    gpio_pullup_en(pin);
    vTaskDelay(pdMS_TO_TICKS(3));
    r->pd = read_majority(pin, 5);
    gpio_pullup_dis(pin);
    gpio_pulldown_dis(pin);   // вернуть плавающее состояние (как по умолчанию)

    if (r->pu == 1 && r->pd == 1) {
        r->ok = true;
        snprintf(r->verdict, sizeof(r->verdict),
                 "исправен: платная подтяжка 4.7 кОм держит высокий уровень");
    } else if (r->pu == 0) {
        r->ok = false;
        snprintf(r->verdict, sizeof(r->verdict),
                 "ПИН ПРИЖАТ К GND: платная подтяжка не поднимает — пад повреждён или КЗ в проводке/датчике. Отключите оборудование и повторите");
    } else {
        r->ok = false;
        snprintf(r->verdict, sizeof(r->verdict),
                 "нестабильное чтение — шина была активна во время проверки, повторите");
    }
}

// --------------------------------------------
// полный прогон.
// Fix44: один список по ВСЕМ выходам (idx 0..6): пины 47/48/17/40,
// переделанные в выход, тестируются как выходы (драйв-тест с выпуском
// уровней), а не переделанные — как линии 1-Wire (только подтяжки).
// =================================------------
esp_err_t gpio_diag_run_all(gpio_diag_row_t *rows, int max, int *count)
{
    if (!rows || max < GPIO_DIAG_ROWS_MAX || !count) return ESP_ERR_INVALID_ARG;
    int n = 0;

    for (int idx = 0; idx < GPIO_OUT_COUNT && n < max; idx++) {
        gpio_diag_row_t *r = &rows[n++];
        memset(r, 0, sizeof(*r));
        r->pin = GPIO_OUT_PINS[idx];
        r->idx = idx;
        r->pu = r->pd = r->drv_hi = r->drv_lo = -1;

        if (gpio_outputs_is_shared(idx) && !gpio_outputs_present(idx)) {
            // пин 47/48/17/40 не переделен в выход — тестируем как линию 1-Wire
            r->kind = GPIO_DIAG_KIND_1W;
            diag_1wire(r);
            ESP_LOGI(TAG, "GPIO%d (1-Wire): платная подтяжка=%d внутренняя=%d — %s",
                     r->pin, r->pu, r->pd, r->ok ? "OK" : r->verdict);
        } else {
            // «свой» выход 13/14/21 или переделанный в выход пин 1-Wire
            r->kind = GPIO_DIAG_KIND_OUT;
            diag_output(r);
            ESP_LOGI(TAG, "GPIO%d (%s): подтяжка↑=%d подтяжка↓=%d 3.3В→%d 0В→%d — %s",
                     r->pin, r->mode_str, r->pu, r->pd, r->drv_hi, r->drv_lo,
                     r->ok ? "OK" : r->verdict);
        }
    }

    *count = n;
    return ESP_OK;
}
