// ============================================
// mcp4728.c — 4-канальный ЦАП 0-10В (KinCony DM4) — HOTFIX
//
// Почему диммирование «езжало» рывками и медленно:
//   1. Каждая запись в ЦАП логировалась двумя ESP_LOGI — во время
//      плавного фейда (десятки записей в секунду) UART 115200
//      превращался в узкое место и тормозил задачу диммирования.
//   2. При ошибке I2C делалось 3 повтора с таймаутом 100 мс — худший
//      случай ~330 мс на одну запись, в очереди за остальными
//      пользователями шины фейд растягивался до «2 % в секунду».
//   3. Повторные записи того же значения (например, когда вход AIN
//      «ведёт» канал диммера и посылает цель каждый цикл) зря
//      занимали общую шину I2C.
//
// Что сделано:
//   - кэш последнего значения и режима Power Down: одинаковая запись
//     не отправляется на шину вовсе (0 мс вместо 2-4 мс);
//   - ESP_LOGI -> ESP_LOGD (в лог попадают только ошибки и редкие события);
//   - таймаут 50 мс и 2 повтора: худший случай ~110 мс вместо ~330 мс;
//   - ФОРМАТ КОМАНД НЕ МЕНЯЛСЯ — проверен на железе (этапы 1-3).
// ============================================

#include "mcp4728.h"
#include "esp_log.h"
#include "esp_err.h"
#include "i2c_lock.h"

static const char *TAG = "MCP4728";

// Кэш последнего записанного состояния каждого канала.
// 0xFFFF = значение неизвестно (после старта или ошибки записи).
static uint16_t s_last_value[4]    = {0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF};
static bool     s_pd_active[4]     = {false, false, false, false};
static uint8_t  s_last_pd_mode[4]  = {0xFF, 0xFF, 0xFF, 0xFF};

static void mcp4728_cache_reset(void) {
    for (int i = 0; i < 4; i++) {
        s_last_value[i]   = 0xFFFF;
        s_pd_active[i]    = false;
        s_last_pd_mode[i] = 0xFF;
    }
}

// ============================================
// ПРАВИЛЬНОЕ ФОРМИРОВАНИЕ КОМАНДЫ (КАК В ADAFRUIT)
// ============================================
static uint8_t mcp4728_make_single_command(mcp4728_channel_t channel, uint8_t pd_mode) {
    // Команда: 01 DAC1 DAC0 UDAC PD1 PD0 0
    // 0x40 = 0100 0000
    // Сдвиг на 1 бит для канала, затем добавляем power down биты (PD1 PD0)
    uint8_t cmd = MCP4728_CMD_SINGLE_WRITE;  // 0x40
    cmd |= (channel & 0x03) << 1;            // биты канала
    cmd |= pd_mode;                          // биты PD1 PD0

    return cmd;
}

esp_err_t mcp4728_check(i2c_port_t i2c_num) {
    if (i2c_mutex) xSemaphoreTake(i2c_mutex, portMAX_DELAY);

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MCP4728_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_stop(cmd);

    esp_err_t err = i2c_master_cmd_begin(i2c_num, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);

    if (i2c_mutex) xSemaphoreGive(i2c_mutex);
    return err;
}

esp_err_t mcp4728_set_voltage(i2c_port_t i2c_num, mcp4728_channel_t channel, uint16_t value) {
    if (value > 4095) value = 4095;
    int ch = channel & 0x03;

    // HOTFIX: это значение уже записано (канал не в Power Down) —
    // не занимаем общую шину I2C повторной записью
    if (!s_pd_active[ch] && s_last_value[ch] == value) {
        return ESP_OK;
    }

    for (int retry = 0; retry < 2; retry++) {
        if (i2c_mutex) xSemaphoreTake(i2c_mutex, portMAX_DELAY);

        uint8_t tx_buffer[3];
        tx_buffer[0] = mcp4728_make_single_command(channel, MCP4728_PD_NORMAL);
        tx_buffer[1] = (value >> 8) & 0x0F;  // 4 бита
        tx_buffer[2] = value & 0xFF;          // 8 бит

        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (MCP4728_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
        i2c_master_write(cmd, tx_buffer, 3, true);
        i2c_master_stop(cmd);

        esp_err_t err = i2c_master_cmd_begin(i2c_num, cmd, pdMS_TO_TICKS(50));
        i2c_cmd_link_delete(cmd);

        if (i2c_mutex) xSemaphoreGive(i2c_mutex);

        if (err == ESP_OK) {
            s_last_value[ch] = value;
            s_pd_active[ch]  = false;
            ESP_LOGD(TAG, "CH%d -> %d/4095", ch, value);
            return ESP_OK;
        }

        ESP_LOGW(TAG, "CH%d: ошибка I2C (%s), повтор %d/2",
                 ch, esp_err_to_name(err), retry + 1);
        vTaskDelay(pdMS_TO_TICKS(5) ? pdMS_TO_TICKS(5) : 1);   /* FIX: при FREERTOS_HZ=100 pdMS_TO_TICKS(5)==0, был busy-цикл */
    }

    ESP_LOGE(TAG, "CH%d: запись не удалась после повторов", ch);
    s_last_value[ch] = 0xFFFF;   // кэш недействителен
    s_pd_active[ch]  = false;
    return ESP_FAIL;
}

esp_err_t mcp4728_set_power_down(i2c_port_t i2c_num, mcp4728_channel_t channel, uint8_t pd_mode) {
    if (pd_mode > MCP4728_PD_500K) pd_mode = MCP4728_PD_500K;
    int ch = channel & 0x03;

    // HOTFIX: канал уже в этом режиме — шину не трогаем
    if (s_pd_active[ch] && s_last_pd_mode[ch] == pd_mode) {
        return ESP_OK;
    }

    for (int retry = 0; retry < 2; retry++) {
        if (i2c_mutex) xSemaphoreTake(i2c_mutex, portMAX_DELAY);

        uint8_t tx_buffer[3];
        tx_buffer[0] = mcp4728_make_single_command(channel, pd_mode);
        tx_buffer[1] = 0x00;
        tx_buffer[2] = 0x00;

        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (MCP4728_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
        i2c_master_write(cmd, tx_buffer, 3, true);
        i2c_master_stop(cmd);

        esp_err_t err = i2c_master_cmd_begin(i2c_num, cmd, pdMS_TO_TICKS(50));
        i2c_cmd_link_delete(cmd);

        if (i2c_mutex) xSemaphoreGive(i2c_mutex);

        if (err == ESP_OK) {
            s_pd_active[ch]    = true;
            s_last_pd_mode[ch] = pd_mode;
            s_last_value[ch]   = 0xFFFF;   // предыдущее значение больше не актуально
            ESP_LOGD(TAG, "CH%d -> Power Down (mode 0x%02X)", ch, pd_mode);
            return ESP_OK;
        }

        ESP_LOGW(TAG, "CH%d: ошибка I2C при Power Down (%s), повтор %d/2",
                 ch, esp_err_to_name(err), retry + 1);
        vTaskDelay(pdMS_TO_TICKS(5) ? pdMS_TO_TICKS(5) : 1);   /* FIX: при FREERTOS_HZ=100 pdMS_TO_TICKS(5)==0, был busy-цикл */
    }

    ESP_LOGE(TAG, "CH%d: Power Down не удался", ch);
    s_pd_active[ch]    = false;
    s_last_pd_mode[ch] = 0xFF;
    return ESP_FAIL;
}

esp_err_t mcp4728_set_voltage_percent(i2c_port_t i2c_num,
                                      mcp4728_channel_t channel,
                                      float percent) {
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;

    // ВАЖНО: для 0-10В выходов при 0% переводим ЦАП в Power Down,
    // чтобы не было остаточного напряжения (~0.458В)
    if (percent < 1.0f) {
        return mcp4728_set_power_down(i2c_num, channel, MCP4728_PD_1K);
    }

    uint16_t value = (uint16_t)((percent / 100.0f) * 4095);
    return mcp4728_set_voltage(i2c_num, channel, value);
}

esp_err_t mcp4728_set_all_percent(i2c_port_t i2c_num,
                                  float pct_a, float pct_b,
                                  float pct_c, float pct_d) {
    // Вызываем по одной, чтобы Power Down работал для каждого канала
    esp_err_t err_a = mcp4728_set_voltage_percent(i2c_num, MCP4728_CHANNEL_A, pct_a);
    esp_err_t err_b = mcp4728_set_voltage_percent(i2c_num, MCP4728_CHANNEL_B, pct_b);
    esp_err_t err_c = mcp4728_set_voltage_percent(i2c_num, MCP4728_CHANNEL_C, pct_c);
    esp_err_t err_d = mcp4728_set_voltage_percent(i2c_num, MCP4728_CHANNEL_D, pct_d);

    if (err_a == ESP_OK && err_b == ESP_OK && err_c == ESP_OK && err_d == ESP_OK) {
        return ESP_OK;
    }
    return ESP_FAIL;
}

esp_err_t mcp4728_set_all_voltages(i2c_port_t i2c_num,
                                   uint16_t val_a, uint16_t val_b,
                                   uint16_t val_c, uint16_t val_d) {
    ESP_LOGD(TAG, "Запись всех каналов: A=%d B=%d C=%d D=%d", val_a, val_b, val_c, val_d);

    esp_err_t err_a = mcp4728_set_voltage(i2c_num, MCP4728_CHANNEL_A, val_a);
    esp_err_t err_b = mcp4728_set_voltage(i2c_num, MCP4728_CHANNEL_B, val_b);
    esp_err_t err_c = mcp4728_set_voltage(i2c_num, MCP4728_CHANNEL_C, val_c);
    esp_err_t err_d = mcp4728_set_voltage(i2c_num, MCP4728_CHANNEL_D, val_d);

    if (err_a == ESP_OK && err_b == ESP_OK && err_c == ESP_OK && err_d == ESP_OK) {
        return ESP_OK;
    }
    ESP_LOGE(TAG, "Ошибка записи одного из каналов");
    return ESP_FAIL;
}

esp_err_t mcp4728_init(i2c_port_t i2c_num) {
    ESP_LOGI(TAG, "Поиск MCP4728 по адресу 0x%02X...", MCP4728_I2C_ADDR);

    // HOTFIX: сбрасываем кэш — после старта состояние ЦАП неизвестно
    mcp4728_cache_reset();

    esp_err_t err = mcp4728_check(i2c_num);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MCP4728 не найден!");
        return err;
    }
    ESP_LOGI(TAG, "MCP4728 найден");

    // Fix10: при старте ВСЕ выходы 0-10В приводим к 0 В.
    // Раньше здесь оставался тест из Arduino-примера
    // mcp4728_set_all_voltages(i2c_num, 4095, 2048, 1024, 0) — канал A
    // на каждую перезагрузку получал 10 В (4095), B — 5 В, C — 2.5 В:
    // подключённый к выходу свет включался при каждом старте устройства.
    for (int ch = 0; ch < 4; ch++) {
        esp_err_t e = mcp4728_set_voltage_percent(i2c_num, (mcp4728_channel_t)ch, 0.0f);
        if (e != ESP_OK) {
            ESP_LOGW(TAG, "CH%d: сброс в 0 В не удался (%s)", ch, esp_err_to_name(e));
        }
    }
    ESP_LOGI(TAG, "MCP4728: все 4 канала выведены в 0 В (Fix10: старт без включения выходов)");
    return ESP_OK;
}

void mcp4728_diagnose(i2c_port_t i2c_num) {
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "Диагностика каналов MCP4728...");
    ESP_LOGI(TAG, "========================================");

    // Выключаем все
    mcp4728_set_all_percent(i2c_num, 0, 0, 0, 0);
    vTaskDelay(pdMS_TO_TICKS(100));

    uint16_t test_values[] = {4095, 2048, 1024, 0};
    const char* names[] = {"A", "B", "C", "D"};

    for (int ch = 0; ch < 4; ch++) {
        ESP_LOGI(TAG, "Тест CH%s, команда 0x%02X...",
                 names[ch], mcp4728_make_single_command((mcp4728_channel_t)ch, MCP4728_PD_NORMAL));
        esp_err_t err = mcp4728_set_voltage(i2c_num, (mcp4728_channel_t)ch, test_values[ch]);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "  CH%s: OK (значение=%d)", names[ch], test_values[ch]);
        } else {
            ESP_LOGE(TAG, "  CH%s: ОШИБКА", names[ch]);
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    // Выключаем все
    mcp4728_set_all_percent(i2c_num, 0, 0, 0, 0);
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "Проверьте напряжение на VOUTA, B, C, D");
    ESP_LOGI(TAG, "   Ожидается после OFF: 0В на всех каналах");
    ESP_LOGI(TAG, "   Power Down включен для всех каналов при 0%%");
    ESP_LOGI(TAG, "========================================");
}

esp_err_t mcp4728_fast_write_all(i2c_port_t i2c_num, uint16_t v0, uint16_t v1, uint16_t v2, uint16_t v3) {
    // Эта функция не используется, оставлена для совместимости
    return mcp4728_set_all_voltages(i2c_num, v0, v1, v2, v3);
}
