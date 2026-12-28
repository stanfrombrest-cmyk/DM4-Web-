#include <stdio.h>
#include <string.h>
#include "rs485_manager.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "mcp4728.h"
#include "webserver.h"
#include "automation.h"

#define TAG "RS485"

#define RS485_UART_PORT        UART_NUM_1
#define RS485_BUF_SIZE         512
#define RS485_MAX_RESPONSE     256

#define NVS_NAMESPACE          "rs485"
#define NVS_KEY_MODE           "mode"
#define NVS_KEY_BAUD           "baud"
#define NVS_KEY_ADDR           "addr"
#define NVS_KEY_TIMEOUT        "timeout"

// Базовые регистры
enum {
    REG_BRIGHTNESS_0   = 0x0000,
    REG_BRIGHTNESS_1   = 0x0001,
    REG_BRIGHTNESS_2   = 0x0002,
    REG_BRIGHTNESS_3   = 0x0003,
    
    REG_ANALOG_IN_0    = 0x0010,
    REG_ANALOG_IN_1    = 0x0011,
    REG_ANALOG_IN_2    = 0x0012,
    REG_ANALOG_IN_3    = 0x0013,
    
    REG_BUTTON_P0      = 0x0020,
    REG_BUTTON_P1      = 0x0021,
    REG_BUTTON_P2      = 0x0022,
    REG_BUTTON_P3      = 0x0023,
    
    REG_WIFI_STATUS    = 0x0030,
    
    REG_RULE_COUNT     = 0x00F0,
    
    // Блок автоматизации: 0x1000 + rule_idx * 0x10
    REG_AUTOMATION_BASE = 0x1000,
};

static rs485_config_t s_config = {
    .mode = RS485_MODE_SLAVE,
    .baud_rate = RS485_DEFAULT_BAUD,
    .slave_address = RS485_DEFAULT_ADDR,
    .timeout_ms = RS485_DEFAULT_TIMEOUT,
};

static dm4_status_t *s_status = NULL;
static TaskHandle_t s_slave_task_handle = NULL;
static bool s_initialized = false;

static uint32_t s_frame_count = 0;
static uint32_t s_error_count = 0;

// =============================================
// CRC16 Modbus
// =============================================
static uint16_t crc16_modbus(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

// =============================================
// NVS
// =============================================
static void save_config_to_nvs(void)
{
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
        ESP_LOGW(TAG, "NVS open failed");
        return;
    }

    nvs_set_u8(handle, NVS_KEY_MODE, (uint8_t)s_config.mode);
    nvs_set_u32(handle, NVS_KEY_BAUD, s_config.baud_rate);
    nvs_set_u8(handle, NVS_KEY_ADDR, s_config.slave_address);
    nvs_set_u16(handle, NVS_KEY_TIMEOUT, s_config.timeout_ms);

    nvs_commit(handle);
    nvs_close(handle);

    ESP_LOGI(TAG, "NVS saved: mode=%d baud=%u addr=%u timeout=%u",
             s_config.mode, s_config.baud_rate, s_config.slave_address, s_config.timeout_ms);
}

static void load_config_from_nvs(void)
{
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        save_config_to_nvs();
        return;
    }

    uint8_t val_u8 = 0;
    uint32_t val_u32 = 0;
    uint16_t val_u16 = 0;

    if (nvs_get_u8(handle, NVS_KEY_MODE, &val_u8) == ESP_OK) {
        s_config.mode = (rs485_mode_t)val_u8;
    }
    if (nvs_get_u32(handle, NVS_KEY_BAUD, &val_u32) == ESP_OK) {
        s_config.baud_rate = val_u32;
    }
    if (nvs_get_u8(handle, NVS_KEY_ADDR, &val_u8) == ESP_OK) {
        s_config.slave_address = val_u8;
    }
    if (nvs_get_u16(handle, NVS_KEY_TIMEOUT, &val_u16) == ESP_OK) {
        s_config.timeout_ms = val_u16;
    }

    nvs_close(handle);
    ESP_LOGI(TAG, "NVS loaded: mode=%d baud=%u addr=%u timeout=%u",
             s_config.mode, s_config.baud_rate, s_config.slave_address, s_config.timeout_ms);
}

// =============================================
// UART init
// =============================================
static void rs485_uart_init(void)
{
    uart_config_t uart_cfg = {
        .baud_rate = s_config.baud_rate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(RS485_UART_PORT, RS485_BUF_SIZE * 2, RS485_BUF_SIZE * 2, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(RS485_UART_PORT, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(RS485_UART_PORT, RS485_TX_GPIO, RS485_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    uart_flush_input(RS485_UART_PORT);
    ESP_LOGI(TAG, "UART init: %u baud, 8N1", s_config.baud_rate);
}

// =============================================
// Вспомогательные функции для автоматизации
// =============================================
static int automation_rule_index_from_reg(uint16_t reg, uint16_t *offset)
{
    if (reg < REG_AUTOMATION_BASE) return -1;
    uint16_t rel = reg - REG_AUTOMATION_BASE;
    uint8_t idx = rel / 0x10;
    uint16_t off = rel % 0x10;
    if (idx >= MAX_AUTOMATION_RULES) return -1;
    if (off > 12) return -1; // только до off_delay, остальное reserved
    *offset = off;
    return idx;
}

// =============================================
// Slave: чтение регистра
// =============================================
static void slave_read_holding_reg(uint16_t reg, uint16_t *value)
{
    // Базовые регистры
    if (!s_status) {
        *value = 0;
        return;
    }

    switch (reg) {
        case REG_BRIGHTNESS_0: *value = (uint16_t)(s_status->brightness[0] * 10); return;
        case REG_BRIGHTNESS_1: *value = (uint16_t)(s_status->brightness[1] * 10); return;
        case REG_BRIGHTNESS_2: *value = (uint16_t)(s_status->brightness[2] * 10); return;
        case REG_BRIGHTNESS_3: *value = (uint16_t)(s_status->brightness[3] * 10); return;

        case REG_ANALOG_IN_0: *value = (uint16_t)(s_status->analog_inputs[0] * 1000); return;
        case REG_ANALOG_IN_1: *value = (uint16_t)(s_status->analog_inputs[1] * 1000); return;
        case REG_ANALOG_IN_2: *value = (uint16_t)(s_status->analog_inputs[2] * 1000); return;
        case REG_ANALOG_IN_3: *value = (uint16_t)(s_status->analog_inputs[3] * 1000); return;

        case REG_BUTTON_P0: *value = s_status->button_state[0] ? 1 : 0; return;
        case REG_BUTTON_P1: *value = s_status->button_state[1] ? 1 : 0; return;
        case REG_BUTTON_P2: *value = s_status->button_state[2] ? 1 : 0; return;
        case REG_BUTTON_P3: *value = s_status->button_state[3] ? 1 : 0; return;

        case REG_WIFI_STATUS: *value = s_status->wifi_connected ? 1 : 0; return;

        case REG_RULE_COUNT:
            *value = automation_get_rule_count();
            return;
    }

    // Блок автоматизации
    uint16_t offset = 0;
    int idx = automation_rule_index_from_reg(reg, &offset);
    if (idx >= 0) {
        automation_rule_t rule;
        if (!automation_get_rule(idx, &rule)) {
            *value = 0xFFFF; // правило не существует
            return;
        }

        switch (offset) {
            case 0:  *value = rule.id;                       return;
            case 1:  *value = rule.enabled ? 1 : 0;          return;
            case 2:  *value = rule.resume_state ? 1 : 0;     return;
            case 3:  *value = rule.sensor_type;              return;
            case 4:  *value = rule.input_channel;            return;
            case 5:  *value = rule.condition_type;           return;
            case 6:  *value = (uint16_t)(rule.min_value * 100);  return;
            case 7:  *value = (uint16_t)(rule.max_value * 100);  return;
            case 8:  *value = (uint16_t)(rule.hysteresis * 100); return;
            case 9:  *value = rule.output_channel;           return;
            case 10: *value = rule.action;                   return;
            case 11: *value = rule.brightness;               return;
            case 12: *value = rule.off_delay;                return;
            default: *value = 0;                             return;
        }
    }

    *value = 0;
}

// =============================================
// Slave: запись регистра
// =============================================
static void slave_write_holding_reg(uint16_t reg, uint16_t value)
{
    // Базовые регистры — управление яркостью
    if (s_status) {
        switch (reg) {
            case REG_BRIGHTNESS_0:
                mcp4728_set_voltage_percent(I2C_NUM_0, MCP4728_CHANNEL_A, value / 10.0f);  // ✅ исправлено
                s_status->brightness[0] = value / 10.0f;
                return;
            case REG_BRIGHTNESS_1:
                mcp4728_set_voltage_percent(I2C_NUM_0, MCP4728_CHANNEL_B, value / 10.0f);  // ✅ исправлено
                s_status->brightness[1] = value / 10.0f;
                return;
            case REG_BRIGHTNESS_2:
                mcp4728_set_voltage_percent(I2C_NUM_0, MCP4728_CHANNEL_C, value / 10.0f);  // ✅ исправлено
                s_status->brightness[2] = value / 10.0f;
                return;
            case REG_BRIGHTNESS_3:
                mcp4728_set_voltage_percent(I2C_NUM_0, MCP4728_CHANNEL_D, value / 10.0f);  // ✅ исправлено
                s_status->brightness[3] = value / 10.0f;
                return;
        }
    }

    // Блок автоматизации
    uint16_t offset = 0;
    int idx = automation_rule_index_from_reg(reg, &offset);
    if (idx >= 0) {
        automation_rule_t rule;
        if (!automation_get_rule(idx, &rule)) {
            ESP_LOGW(TAG, "Automation rule %d does not exist", idx);
            return;
        }

        switch (offset) {
            case 1:  rule.enabled = (value != 0); break;
            case 2:  rule.resume_state = (value != 0); break;
            case 3:  rule.sensor_type = (uint8_t)value; break;
            case 4:  rule.input_channel = (uint8_t)value; break;
            case 5:  rule.condition_type = (uint8_t)value; break;
            case 6:  rule.min_value = value / 100.0f; break;
            case 7:  rule.max_value = value / 100.0f; break;
            case 8:  rule.hysteresis = value / 100.0f; break;
            case 9:  rule.output_channel = (uint8_t)value; break;
            case 10: rule.action = (uint8_t)value; break;
            case 11: rule.brightness = (uint8_t)value; break;
            case 12: rule.off_delay = value; break;
            default:
                ESP_LOGW(TAG, "Unsupported automation write reg offset %u", offset);
                return;
        }

        automation_update_rule(idx, &rule);
        ESP_LOGI(TAG, "Automation rule %d updated (offset %u, val %u)", idx, offset, value);
        return;
    }

    ESP_LOGW(TAG, "Unsupported write reg 0x%04X", reg);
}

// =============================================
// Slave: Frame processing
// =============================================
static void slave_send_exception(uint8_t addr, uint8_t func, uint8_t code)
{
    uint8_t resp[5];
    resp[0] = addr;
    resp[1] = func | 0x80;
    resp[2] = code;

    uint16_t crc = crc16_modbus(resp, 3);
    resp[3] = crc & 0xFF;
    resp[4] = (crc >> 8) & 0xFF;

    uart_write_bytes(RS485_UART_PORT, (const char*)resp, 5);
}

static void slave_handle_read_holding(uint8_t *frame, size_t len)
{
    uint16_t start_reg = (frame[2] << 8) | frame[3];
    uint16_t count = (frame[4] << 8) | frame[5];

    if (count == 0 || count > 125) {
        slave_send_exception(frame[0], frame[1], 0x03);
        return;
    }

    uint8_t response[3 + 2 * 125];
    response[0] = frame[0];
    response[1] = frame[1];
    response[2] = count * 2;

    for (uint16_t i = 0; i < count; i++) {
        uint16_t val = 0;
        slave_read_holding_reg(start_reg + i, &val);
        response[3 + i * 2] = (val >> 8) & 0xFF;
        response[4 + i * 2] = val & 0xFF;
    }

    size_t resp_len = 3 + count * 2;
    uint16_t crc = crc16_modbus(response, resp_len);
    response[resp_len] = crc & 0xFF;
    response[resp_len + 1] = (crc >> 8) & 0xFF;

    uart_write_bytes(RS485_UART_PORT, (const char*)response, resp_len + 2);
}

static void slave_handle_write_single(uint8_t *frame, size_t len)
{
    uint16_t reg = (frame[2] << 8) | frame[3];
    uint16_t value = (frame[4] << 8) | frame[5];

    slave_write_holding_reg(reg, value);

    uint16_t crc = crc16_modbus(frame, 6);
    uint8_t resp[8];
    memcpy(resp, frame, 6);
    resp[6] = crc & 0xFF;
    resp[7] = (crc >> 8) & 0xFF;

    uart_write_bytes(RS485_UART_PORT, (const char*)resp, 8);
}

static void slave_handle_write_multiple(uint8_t *frame, size_t len)
{
    uint16_t start_reg = (frame[2] << 8) | frame[3];
    uint16_t count = (frame[4] << 8) | frame[5];
    uint8_t byte_count = frame[6];

    if (byte_count != count * 2) {
        slave_send_exception(frame[0], frame[1], 0x03);
        return;
    }

    for (uint16_t i = 0; i < count; i++) {
        uint16_t value = (frame[7 + i * 2] << 8) | frame[8 + i * 2];
        slave_write_holding_reg(start_reg + i, value);
    }

    uint8_t resp[8];
    resp[0] = frame[0];
    resp[1] = frame[1];
    resp[2] = frame[2];
    resp[3] = frame[3];
    resp[4] = frame[4];
    resp[5] = frame[5];

    uint16_t crc = crc16_modbus(resp, 6);
    resp[6] = crc & 0xFF;
    resp[7] = (crc >> 8) & 0xFF;

    uart_write_bytes(RS485_UART_PORT, (const char*)resp, 8);
}

static size_t slave_process_frame(uint8_t *frame, size_t len)
{
    if (len < 4) return 0;

    if (frame[0] != s_config.slave_address && frame[0] != 0) {
        return len;
    }

    uint8_t func = frame[1];
    size_t expected_len = 0;

    switch (func) {
        case 0x03: expected_len = 8; break;
        case 0x06: expected_len = 8; break;
        case 0x10:
            if (len < 9) return 0;
            expected_len = 9 + frame[6] + 2;
            break;
        default:
            slave_send_exception(frame[0], func, 0x01);
            return len;
    }

    if (len < expected_len) {
        return 0;
    }

    uint16_t crc_calc = crc16_modbus(frame, expected_len - 2);
    uint16_t crc_recv = frame[expected_len - 2] | (frame[expected_len - 1] << 8);

    if (crc_calc != crc_recv) {
        ESP_LOGW(TAG, "CRC error");
        s_error_count++;
        return expected_len;
    }

    switch (func) {
        case 0x03: slave_handle_read_holding(frame, expected_len); break;
        case 0x06: slave_handle_write_single(frame, expected_len); break;
        case 0x10: slave_handle_write_multiple(frame, expected_len); break;
    }

    s_frame_count++;
    return expected_len;
}

// =============================================
// Slave task
// =============================================
static void rs485_slave_task(void *arg)
{
    uint8_t rx_buf[64];
    uint8_t frame_buf[512];
    size_t frame_len = 0;

    ESP_LOGI(TAG, "Slave task started (addr=%u, baud=%u)", s_config.slave_address, s_config.baud_rate);

    while (1) {
        int len = uart_read_bytes(RS485_UART_PORT, rx_buf, sizeof(rx_buf), pdMS_TO_TICKS(10));

        if (len > 0) {
            if (frame_len + len <= sizeof(frame_buf)) {
                memcpy(frame_buf + frame_len, rx_buf, len);
                frame_len += len;
            } else {
                ESP_LOGW(TAG, "Frame buffer overflow");
                frame_len = 0;
                s_error_count++;
            }
        } else {
            if (frame_len > 0) {
                size_t processed = slave_process_frame(frame_buf, frame_len);

                if (processed > 0) {
                    if (processed < frame_len) {
                        memmove(frame_buf, frame_buf + processed, frame_len - processed);
                        frame_len -= processed;
                    } else {
                        frame_len = 0;
                    }
                } else {
                    if (frame_len > 64) {
                        frame_len = 0;
                    }
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

// =============================================
// Публичный API
// =============================================
void rs485_init(void)
{
    if (s_initialized) return;

    load_config_from_nvs();
    rs485_uart_init();

    s_initialized = true;

    if (s_config.mode == RS485_MODE_SLAVE) {
        xTaskCreate(rs485_slave_task, "rs485_slave", 4096, NULL, 4, &s_slave_task_handle);
    }

    ESP_LOGI(TAG, "RS485 initialized: mode=%s, baud=%u, addr=%u",
             s_config.mode == RS485_MODE_MASTER ? "MASTER" : "SLAVE",
             s_config.baud_rate, s_config.slave_address);
}

void rs485_get_config(rs485_config_t *config)
{
    *config = s_config;
}

esp_err_t rs485_set_config(const rs485_config_t *config)
{
    if (config->baud_rate == 0 || config->baud_rate > 115200) {
        return ESP_ERR_INVALID_ARG;
    }

    if (config->mode == s_config.mode &&
        config->baud_rate == s_config.baud_rate &&
        config->slave_address == s_config.slave_address &&
        config->timeout_ms == s_config.timeout_ms) {
        return ESP_OK;
    }

    if (s_slave_task_handle) {
        vTaskDelete(s_slave_task_handle);
        s_slave_task_handle = NULL;
    }

    s_config = *config;

    uart_driver_delete(RS485_UART_PORT);
    rs485_uart_init();

    if (s_config.mode == RS485_MODE_SLAVE) {
        xTaskCreate(rs485_slave_task, "rs485_slave", 4096, NULL, 4, &s_slave_task_handle);
    }

    save_config_to_nvs();
    ESP_LOGI(TAG, "Config applied: mode=%s, baud=%u, addr=%u",
             s_config.mode == RS485_MODE_MASTER ? "MASTER" : "SLAVE",
             s_config.baud_rate, s_config.slave_address);

    return ESP_OK;
}

bool rs485_is_initialized(void)
{
    return s_initialized;
}

void rs485_set_status_ptr(dm4_status_t *status)
{
    s_status = status;
}

// =============================================
// Master API
// =============================================
esp_err_t rs485_master_send_and_wait(uint8_t *request, size_t req_len,
                                     uint8_t *response, size_t resp_max, size_t *resp_len)
{
    if (!s_initialized || s_config.mode != RS485_MODE_MASTER) {
        ESP_LOGE(TAG, "Master mode not active");
        return ESP_ERR_INVALID_STATE;
    }

    uart_flush_input(RS485_UART_PORT);
    int written = uart_write_bytes(RS485_UART_PORT, (const char*)request, req_len);
    if (written != req_len) {
        ESP_LOGE(TAG, "UART write failed");
        return ESP_FAIL;            // <-- ИСПРАВЛЕНО
    }

    int len = uart_read_bytes(RS485_UART_PORT, response, resp_max,
                              pdMS_TO_TICKS(s_config.timeout_ms));

    if (len <= 0) {
        ESP_LOGW(TAG, "Master timeout");
        s_error_count++;
        return ESP_ERR_TIMEOUT;
    }

    *resp_len = len;

    if (len < 5) {
        s_error_count++;
        return ESP_ERR_INVALID_RESPONSE;
    }

    uint16_t crc_calc = crc16_modbus(response, len - 2);
    uint16_t crc_recv = response[len - 2] | (response[len - 1] << 8);

    if (crc_calc != crc_recv) {
        ESP_LOGE(TAG, "Master CRC mismatch");
        s_error_count++;
        return ESP_ERR_INVALID_CRC;
    }

    if (response[0] != request[0]) {
        ESP_LOGE(TAG, "Master response addr mismatch");
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (response[1] & 0x80) {
        ESP_LOGE(TAG, "Modbus exception: code=0x%02X", response[2]);
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (response[1] != request[1]) {
        ESP_LOGE(TAG, "Function mismatch");
        return ESP_ERR_INVALID_RESPONSE;
    }

    s_frame_count++;
    return ESP_OK;
}

esp_err_t rs485_master_read_holding(uint8_t slave_addr, uint16_t reg_addr,
                                    uint16_t count, uint16_t *values)
{
    if (count == 0 || count > 125) return ESP_ERR_INVALID_ARG;

    uint8_t request[8];
    request[0] = slave_addr;
    request[1] = 0x03;
    request[2] = (reg_addr >> 8) & 0xFF;
    request[3] = reg_addr & 0xFF;
    request[4] = (count >> 8) & 0xFF;
    request[5] = count & 0xFF;

    uint16_t crc = crc16_modbus(request, 6);
    request[6] = crc & 0xFF;
    request[7] = (crc >> 8) & 0xFF;

    uint8_t response[256];
    size_t resp_len = 0;

    esp_err_t err = rs485_master_send_and_wait(request, 8, response,
                                               sizeof(response), &resp_len);
    if (err != ESP_OK) return err;

    size_t expected = 5 + count * 2;
    if (resp_len != expected) {
        ESP_LOGE(TAG, "Unexpected response length");
        return ESP_ERR_INVALID_RESPONSE;
    }

    uint8_t byte_count = response[2];
    if (byte_count != count * 2) {
        ESP_LOGE(TAG, "Unexpected byte count");
        return ESP_ERR_INVALID_RESPONSE;
    }

    for (uint16_t i = 0; i < count; i++) {
        values[i] = (response[3 + i * 2] << 8) | response[4 + i * 2];
    }

    return ESP_OK;
}

esp_err_t rs485_master_write_holding(uint8_t slave_addr, uint16_t reg_addr, uint16_t value)
{
    uint8_t request[8];
    request[0] = slave_addr;
    request[1] = 0x06;
    request[2] = (reg_addr >> 8) & 0xFF;
    request[3] = reg_addr & 0xFF;
    request[4] = (value >> 8) & 0xFF;
    request[5] = value & 0xFF;

    uint16_t crc = crc16_modbus(request, 6);
    request[6] = crc & 0xFF;
    request[7] = (crc >> 8) & 0xFF;

    uint8_t response[8];
    size_t resp_len = 0;

    esp_err_t err = rs485_master_send_and_wait(request, 8, response,
                                               sizeof(response), &resp_len);
    if (err != ESP_OK) return err;

    if (resp_len != 8) {
        ESP_LOGE(TAG, "Unexpected write response length");
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (memcmp(response, request, 6) != 0) {
        ESP_LOGE(TAG, "Write response mismatch");
        return ESP_ERR_INVALID_RESPONSE;
    }

    return ESP_OK;
}

uint32_t rs485_get_frame_count(void) { return s_frame_count; }
uint32_t rs485_get_error_count(void) { return s_error_count; }