// ============================================
// onewire_manager.c — 1-Wire DS18B20 для KinCony DM4
//
// Использует компоненты из ESP Component Registry:
//   espressif/onewire_bus  (шина 1-Wire на базе RMT)
//   espressif/ds18b20      (драйвер DS18B20)
// Зависимости подключены в idf_component.yml.
//
// Шины (по схеме DM4, подтяжка на плате): GPIO47, GPIO48, GPIO17, GPIO40.
// ============================================

#include "onewire_manager.h"
#include "gpio_outputs.h"    // Fix44: пин занят выходом? (переделка 1-Wire в выход)
#include "onewire_bus.h"
#include "ds18b20.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include <string.h>
#include <stdio.h>

#define TAG "ONEWIRE"

#define OW_POLL_PERIOD_MS       2000   // период опроса температур
#define OW_CONVERT_WAIT_MS      800    // время преобразования 12 бит (~750 мс) + запас

// Пины шин 1-Wire по схеме DM4
static const gpio_num_t s_ow_gpio[OW_BUS_COUNT] = {
    GPIO_NUM_47,   // 1-Wire 1
    GPIO_NUM_48,   // 1-Wire 2
    GPIO_NUM_17,   // 1-Wire 3
    GPIO_NUM_40,   // 1-Wire 4
};

typedef struct {
    onewire_bus_handle_t    bus;        // NULL — шина не создана
    ds18b20_device_handle_t dev[OW_MAX_DEVICES_PER_BUS];
    uint64_t                addr[OW_MAX_DEVICES_PER_BUS];
    int                     dev_count;
    float                   temp[OW_MAX_DEVICES_PER_BUS];
    bool                    temp_valid[OW_MAX_DEVICES_PER_BUS];
} ow_bus_t;

static ow_bus_t s_ow[OW_BUS_COUNT];
static dm4_status_t *s_status = NULL;
static SemaphoreHandle_t s_lock = NULL;
static volatile bool s_running = false;
static volatile bool s_rescan_req = false;
static TaskHandle_t s_task_handle = NULL;

// =============================================
// Поиск датчиков на одной шине
// =============================================
static void bus_scan_devices(int b)
{
    ow_bus_t *ob = &s_ow[b];

    // удаляем старые дескрипторы датчиков (пересканирование)
    for (int d = 0; d < ob->dev_count; d++) {
        if (ob->dev[d]) {
            ds18b20_del_device(ob->dev[d]);
            ob->dev[d] = NULL;
        }
    }
    ob->dev_count = 0;
    memset(ob->temp_valid, 0, sizeof(ob->temp_valid));

    if (!ob->bus) return;   // Fix44: шины может не быть (пин переделан в выход)

    onewire_device_iter_handle_t iter = NULL;
    if (onewire_new_device_iter(ob->bus, &iter) != ESP_OK) {
        ESP_LOGE(TAG, "bus %d: iterator create failed", b);
        return;
    }

    onewire_device_t next_dev;
    esp_err_t search_result = ESP_OK;
    do {
        search_result = onewire_device_iter_get_next(iter, &next_dev);
        if (search_result == ESP_OK) {
            if (ob->dev_count >= OW_MAX_DEVICES_PER_BUS) {
                ESP_LOGW(TAG, "bus %d: max %d devices reached", b, OW_MAX_DEVICES_PER_BUS);
                break;
            }
            ds18b20_config_t ds_cfg = {};
            ds18b20_device_handle_t ds = NULL;
            if (ds18b20_new_device_from_enumeration(&next_dev, &ds_cfg, &ds) == ESP_OK) {
                onewire_device_address_t address = 0;
                ds18b20_get_device_address(ds, &address);
                ds18b20_set_resolution(ds, DS18B20_RESOLUTION_12B);
                ob->dev[ob->dev_count] = ds;
                ob->addr[ob->dev_count] = (uint64_t)address;
                ob->dev_count++;
                ESP_LOGI(TAG, "bus %d (GPIO%d): DS18B20[%d] addr %016llX",
                         b, s_ow_gpio[b], ob->dev_count - 1, (unsigned long long)address);
            } else {
                ESP_LOGW(TAG, "bus %d (GPIO%d): unknown 1-Wire device %016llX",
                         b, s_ow_gpio[b], (unsigned long long)next_dev.address);
            }
        }
    } while (search_result == ESP_OK);   // ESP_OK = найдено устройство; NOT_FOUND/ошибка = конец поиска

    onewire_del_device_iter(iter);
    ESP_LOGI(TAG, "bus %d (GPIO%d): %d DS18B20 found", b, s_ow_gpio[b], ob->dev_count);
}

// =============================================
// Fix44: создание шины на GPIO (общий код init и bus_attach).
// Возвращает true, если шина создана. Вызывается под s_lock.
// =============================================
static bool bus_create_locked(int b)
{
    ow_bus_t *ob = &s_ow[b];
    if (ob->bus) return true;    // шина уже есть

    onewire_bus_config_t bus_config = {
        .bus_gpio_num = s_ow_gpio[b],
        .flags = {
            // подтяжка есть на плате; внутренняя включается как резерв
            .en_pull_up = true,
        }
    };
    onewire_bus_rmt_config_t rmt_config = {
        .max_rx_bytes = 10,   // 1 байт ROM-команда + 8 байт адрес + 1 байт команды
    };

    esp_err_t err = onewire_new_bus_rmt(&bus_config, &rmt_config, &ob->bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "bus %d: onewire_new_bus_rmt on GPIO%d failed: %s",
                 b, s_ow_gpio[b], esp_err_to_name(err));
        ob->bus = NULL;
        return false;
    }
    return true;
}

// =============================================
// Обновление общего статуса (для web и MQTT)
// =============================================
static void update_status(void)
{
    if (!s_status) return;
    for (int b = 0; b < OW_BUS_COUNT; b++) {
        s_status->onewire_count[b] = (uint8_t)s_ow[b].dev_count;
        s_status->onewire_valid[b] = (s_ow[b].dev_count > 0 && s_ow[b].temp_valid[0]);
        if (s_status->onewire_valid[b]) {
            s_status->onewire_temp[b] = s_ow[b].temp[0];
        }
    }
}

// =============================================
// Задача опроса
// =============================================
static void onewire_task(void *pv)
{
    ESP_LOGI(TAG, "1-Wire task started (%d buses)", OW_BUS_COUNT);

    while (s_running) {
        if (s_rescan_req) {
            s_rescan_req = false;
            ESP_LOGI(TAG, "Rescan requested from web");
            /* Fix44: шины могут закрываться/открываться на ходу — доступ
               под локом (bus_detach удаляет дескрипторы датчиков) */
            xSemaphoreTake(s_lock, portMAX_DELAY);
            for (int b = 0; b < OW_BUS_COUNT; b++) {
                if (s_ow[b].bus) bus_scan_devices(b);
            }
            xSemaphoreGive(s_lock);
        }

        // Запуск преобразования на всех шинах с датчиками
        /* Fix44: доступ к дескрипторам шин под локом (bus_detach/bus_attach
           с веб-потока могут закрыть шину прямо между проверкой и вызовом) */
        bool any = false;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        for (int b = 0; b < OW_BUS_COUNT; b++) {
            if (s_ow[b].bus && s_ow[b].dev_count > 0) {
                if (ds18b20_trigger_temperature_conversion_for_all(s_ow[b].bus) == ESP_OK) {
                    any = true;
                }
            }
        }
        xSemaphoreGive(s_lock);

        if (any) {
            vTaskDelay(pdMS_TO_TICKS(OW_CONVERT_WAIT_MS));

            xSemaphoreTake(s_lock, portMAX_DELAY);
            for (int b = 0; b < OW_BUS_COUNT; b++) {
                for (int d = 0; d < s_ow[b].dev_count; d++) {
                    float t = 0.0f;
                    if (ds18b20_get_temperature(s_ow[b].dev[d], &t) == ESP_OK) {
                        s_ow[b].temp[d] = t;
                        s_ow[b].temp_valid[d] = true;
                    } else {
                        s_ow[b].temp_valid[d] = false;
                    }
                }
            }
            xSemaphoreGive(s_lock);
            update_status();

            vTaskDelay(pdMS_TO_TICKS(OW_POLL_PERIOD_MS));
        } else {
            vTaskDelay(pdMS_TO_TICKS(OW_POLL_PERIOD_MS));
        }
    }
    vTaskDelete(NULL);
}

// =============================================
// Публичный API
// =============================================
void onewire_manager_set_status_ptr(dm4_status_t *status)
{
    s_status = status;
}

void onewire_manager_init(void)
{
    if (s_running) return;

    if (s_lock == NULL) s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        /* Fix22: без мьютекса API-функции не защищены — не стартуем вовсе
           (иначе фон задача/веб упали бы на xSemaphoreTake(NULL)). */
        ESP_LOGE(TAG, "lock create failed, 1-Wire not started");
        return;
    }

    memset(s_ow, 0, sizeof(s_ow));

    for (int b = 0; b < OW_BUS_COUNT; b++) {
        /* Fix44: пин переделен в выход (вкладка «Выходы», gpio_outputs_init
           уже отработал в main.c раньше) — шину на пине НЕ создаём */
        if (gpio_outputs_pin_is_output_gpio((int)s_ow_gpio[b])) {
            ESP_LOGW(TAG, "bus %d (GPIO%d) пропущена: пин переделен в выход (вкладка «Выходы»)",
                     b, s_ow_gpio[b]);
            s_ow[b].bus = NULL;
            continue;
        }
        if (!bus_create_locked(b)) continue;
        bus_scan_devices(b);
    }

    s_running = true;
    BaseType_t ok = xTaskCreate(onewire_task, "ow_task", 4096, NULL, 4, &s_task_handle);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "Failed to create onewire task");
        s_running = false;
        return;
    }

    ESP_LOGI(TAG, "1-Wire manager started (GPIO47/48/17/40)");
}

bool onewire_manager_is_running(void)
{
    return s_running;
}

void onewire_manager_rescan(void)
{
    if (s_running) s_rescan_req = true;
}

// =============================================
// Fix44: закрыть шину (пин отдаётся GPIO-выходу).
// Дескрипторы датчиков удаляются ДО удаления шины; всё под локом —
// задача опроса не сможет тронуть шину посреди удаления.
// =============================================
void onewire_manager_bus_detach(int bus)
{
    if (bus < 0 || bus >= OW_BUS_COUNT) return;
    if (!s_running || s_lock == NULL) return;    // модуль выключен — шин нет

    xSemaphoreTake(s_lock, portMAX_DELAY);
    ow_bus_t *ob = &s_ow[bus];
    if (!ob->bus) {
        xSemaphoreGive(s_lock);
        return;                                   // шины и так нет
    }
    for (int d = 0; d < ob->dev_count; d++) {
        if (ob->dev[d]) {
            ds18b20_del_device(ob->dev[d]);
            ob->dev[d] = NULL;
        }
    }
    ob->dev_count = 0;
    memset(ob->temp_valid, 0, sizeof(ob->temp_valid));
    onewire_bus_del(ob->bus);
    ob->bus = NULL;
    xSemaphoreGive(s_lock);

    update_status();
    ESP_LOGW(TAG, "bus %d (GPIO%d): шина ЗАКРЫТА — пин переделен в выход (вкладка «Выходы»)",
             bus, s_ow_gpio[bus]);
}

// =============================================
// Fix44: открыть шину заново (пин возвращён 1-Wire).
// =============================================
void onewire_manager_bus_attach(int bus)
{
    if (bus < 0 || bus >= OW_BUS_COUNT) return;
    if (!s_running || s_lock == NULL) {
        ESP_LOGI(TAG, "bus %d (GPIO%d): модуль 1-WIRE выключен — шина не открывается "
                      "(пин свободен; включите модуль на Настройках)", bus, s_ow_gpio[bus]);
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    ow_bus_t *ob = &s_ow[bus];
    if (ob->bus) {
        xSemaphoreGive(s_lock);
        return;                                   // шина уже работает
    }
    bool ok = bus_create_locked(bus);
    if (ok) bus_scan_devices(bus);
    xSemaphoreGive(s_lock);

    if (ok) {
        ESP_LOGI(TAG, "bus %d (GPIO%d): шина ОТКРЫТА заново, поиск датчиков завершён",
                 bus, s_ow_gpio[bus]);
        update_status();
    }
}

int onewire_manager_get_gpio(int bus)
{
    if (bus < 0 || bus >= OW_BUS_COUNT) return -1;
    return (int)s_ow_gpio[bus];
}

int onewire_manager_get_device_count(int bus)
{
    if (bus < 0 || bus >= OW_BUS_COUNT) return 0;
    /* Fix22: модуль выключен (onewire_manager_init не вызывался) — мьютекса
       нет; раньше xSemaphoreTake(NULL) ронял устройство assert'ом
       xQueueSemaphoreTake (net_sync_init -> local_build -> этот вызов
       сразу после старта при выключенном 1-Wire). Выключенный модуль
       корректно означает «датчиков нет». */
    if (s_lock == NULL) return 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int n = s_ow[bus].dev_count;
    xSemaphoreGive(s_lock);
    return n;
}

bool onewire_manager_get_device(int bus, int dev, uint64_t *addr, float *temp, bool *valid)
{
    if (bus < 0 || bus >= OW_BUS_COUNT || dev < 0 || addr == NULL || temp == NULL || valid == NULL) {
        return false;
    }
    /* Fix22: см. комментарий в get_device_count — модуль выключен -> false. */
    if (s_lock == NULL) return false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool ok = (dev < s_ow[bus].dev_count);
    if (ok) {
        *addr = s_ow[bus].addr[dev];
        *temp = s_ow[bus].temp[dev];
        *valid = s_ow[bus].temp_valid[dev];
    }
    xSemaphoreGive(s_lock);
    return ok;
}
