// ============================================
// gpio_outputs.c — Fix7: GPIO 13/14/21 как переключаемые выходы (реле)
// ============================================

#include "gpio_outputs.h"
#include "modules.h"
#include "driver/gpio.h"
#include "nvs.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <string.h>
#include <stdio.h>

#define TAG "GPIO_OUT"

#define GPIO_NVS_NAMESPACE "gpioout"

static bool s_on[GPIO_OUT_COUNT] = { false, false, false };
static dm4_status_t *s_status = NULL;
static SemaphoreHandle_t s_lock = NULL;

// Отразить состояние в общий статус (для /api/status и slave-регистров)
static void reflect(int idx)
{
    if (s_status) s_status->gpio_out[idx] = s_on[idx];
}

void gpio_outputs_init(dm4_status_t *status)
{
    s_status = status;
    if (s_lock == NULL) s_lock = xSemaphoreCreateMutex();

    // Восстановление последнего состояния из NVS
    nvs_handle_t h;
    if (nvs_open(GPIO_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        for (int i = 0; i < GPIO_OUT_COUNT; i++) {
            uint8_t v = 0;
            char key[8];
            snprintf(key, sizeof(key), "g%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_on[i] = (v == 1);
        }
        nvs_close(h);
    }

    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        gpio_config_t io = {
            .pin_bit_mask = (1ULL << GPIO_OUT_PINS[i]),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        esp_err_t err = gpio_config(&io);
        gpio_set_level((gpio_num_t)GPIO_OUT_PINS[i], s_on[i] ? 1 : 0);
        reflect(i);
        ESP_LOGI(TAG, "GPIO%d (idx %d): %s, init %s",
                 GPIO_OUT_PINS[i], i, s_on[i] ? "ON" : "OFF", esp_err_to_name(err));
    }
}

void gpio_outputs_set(int idx, bool on)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    s_on[idx] = on;
    gpio_set_level((gpio_num_t)GPIO_OUT_PINS[idx], on ? 1 : 0);
    reflect(idx);
    if (s_lock) xSemaphoreGive(s_lock);

    // Состояние в NVS
    nvs_handle_t h;
    if (nvs_open(GPIO_NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        char key[8];
        snprintf(key, sizeof(key), "g%d", idx);
        nvs_set_u8(h, key, on ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }

    ESP_LOGI(TAG, "GPIO%d -> %s", GPIO_OUT_PINS[idx], on ? "ON" : "OFF");
}

void gpio_outputs_toggle(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    gpio_outputs_set(idx, !gpio_outputs_get(idx));
}

bool gpio_outputs_get(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return false;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    bool v = s_on[idx];
    if (s_lock) xSemaphoreGive(s_lock);
    return v;
}

int gpio_outputs_pin(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return -1;
    return GPIO_OUT_PINS[idx];
}
