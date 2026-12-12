#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include "rs485_manager.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_rom_gpio.h"      // Fix5: внутренняя петля UART для эхо-теста
#include "hal/uart_periph.h"   // Fix5: UART_PERIPH_SIGNAL / SOC_UART_PERIPH_SIGNAL_RX
#include "esp_log.h"
#include "esp_timer.h"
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
#define NVS_KEY_PROTO          "proto"     // Fix3: протокол шины (0=Modbus, 1=XYE)

// Базовые регистры (Modbus slave) — Fix3: карта НЕ расширяется (по ТЗ)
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
    .proto = RS485_PROTO_MODBUS,     // Fix3
};

static dm4_status_t *s_status = NULL;
static TaskHandle_t s_slave_task_handle = NULL;
static TaskHandle_t s_xye_task_handle = NULL;    // Fix3
static bool s_initialized = false;

static uint32_t s_frame_count = 0;
static uint32_t s_error_count = 0;

// Fix4: диагностика шины
static uint32_t s_rx_total = 0;             // всего байт, услышанных UART
static uint32_t s_tx_total = 0;             // всего байт отправлено UART
static bool     s_last_master_echo = false; // было ли эхо при последнем master-обмене
static uint8_t  s_slave_last_tx[8];         // последний ответ слейва (для отбрасывания эха)
static size_t   s_slave_last_tx_len = 0;
static uint16_t s_test_regs[RS485_TEST_REG_COUNT] = {0};   // RW-тестовые регистры
static bool     s_uart_inited_once = false;
static volatile bool s_bus_test = false;   // Fix5: эхо-тест владеет UART (задачи-потребители ждут)

// Fix3: предварительные объявления XYE-частей (используются до определения)
static void rs485_xye_task(void *arg);
static void rs485_stop_tasks(void);
void xye_runtime_ensure(void);
void xye_runtime_reset(void);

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
    nvs_set_u8(handle, NVS_KEY_PROTO, (uint8_t)s_config.proto);   // Fix3

    nvs_commit(handle);
    nvs_close(handle);

    ESP_LOGI(TAG, "NVS saved: mode=%d baud=%u addr=%u timeout=%u proto=%d",
             s_config.mode, s_config.baud_rate, s_config.slave_address, s_config.timeout_ms,
             (int)s_config.proto);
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
    if (nvs_get_u8(handle, NVS_KEY_PROTO, &val_u8) == ESP_OK && val_u8 <= 1) {
        s_config.proto = (rs485_proto_t)val_u8;                    // Fix3
    }

    nvs_close(handle);
    ESP_LOGI(TAG, "NVS loaded: mode=%d baud=%u addr=%u timeout=%u proto=%d",
             s_config.mode, s_config.baud_rate, s_config.slave_address, s_config.timeout_ms,
             (int)s_config.proto);
}

// =============================================
// UART init
// =============================================
static uint32_t rs485_effective_baud(void)
{
    return (s_config.proto == RS485_PROTO_XYE) ? 4800u : s_config.baud_rate;
}

static void rs485_uart_init(void)
{
    // 1. Если драйвер уже был установлен (при смене настроек), удаляем его
    if (s_uart_inited_once) {
        uart_driver_delete(RS485_UART_PORT);
    }

    // 2. Принудительно сбрасываем конфигурацию пинов.
    // Это отвязывает их от USB/JTAG и убирает ошибку "GPIO is not usable".
    gpio_reset_pin(RS485_TX_GPIO);
    gpio_reset_pin(RS485_RX_GPIO);

    uart_config_t uart_cfg = {
        .baud_rate = (int)rs485_effective_baud(),
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    // 3. Устанавливаем драйвер, конфиг и пины
    ESP_ERROR_CHECK(uart_driver_install(RS485_UART_PORT, RS485_BUF_SIZE * 2, RS485_BUF_SIZE * 2, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(RS485_UART_PORT, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(RS485_UART_PORT, RS485_TX_GPIO, RS485_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    uart_flush_input(RS485_UART_PORT);
    ESP_LOGI(TAG, "UART init: TX=GPIO%d RX=GPIO%d, %u baud 8N1 (%s)",
             RS485_TX_GPIO, RS485_RX_GPIO, rs485_effective_baud(),
             s_config.proto == RS485_PROTO_XYE ? "XYE/Midea" : "Modbus");
    
    s_uart_inited_once = true;

    if (s_config.proto == RS485_PROTO_XYE) {
        ESP_LOGI(TAG, "UART init: 4800 baud, 8N1 (XYE/Midea)");
    } else {
        ESP_LOGI(TAG, "UART init: %u baud, 8N1 (Modbus)", s_config.baud_rate);
    }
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
// Fix4: тестовые регистры (для проверки шины Modbus Poll)
// =============================================
static uint16_t rs485_test_reg_value(uint16_t off)
{
    int64_t ms = esp_timer_get_time() / 1000LL;
    switch (off) {
        case 0: return (uint16_t)((ms / 500) & 0xFFFF);          // пульс, меняется каждые 0.5 с
        case 1: return (uint16_t)((ms / 1000) & 0xFFFF);         // uptime, с
        case 2: return 0xD34B;                                   // magic-подпись прошивки
        case 3: return s_config.slave_address;                   // наш адрес
        case 4: return (uint16_t)(rs485_effective_baud() / 100); // скорость / 100
        case 5: return (uint16_t)(s_frame_count & 0xFFFF);       // кадров обработано
        case 6: return (uint16_t)(s_error_count & 0xFFFF);       // ошибок
        case 7: return s_test_regs[7];                           // RW: что записали — то читаем
        default: return 0;
    }
}

// =============================================
// Slave: чтение регистра
// =============================================
static void slave_read_holding_reg(uint16_t reg, uint16_t *value)
{
    // Базовые регистры
    if (!s_status) {
        // Fix4: тестовые регистры доступны и без dm4_status
        if (reg >= RS485_TEST_REG_BASE && reg < RS485_TEST_REG_BASE + RS485_TEST_REG_COUNT) {
            *value = rs485_test_reg_value(reg - RS485_TEST_REG_BASE);
            return;
        }
        *value = 0;
        return;
    }

    // Fix4: тестовые регистры 0x0100..0x0107
    if (reg >= RS485_TEST_REG_BASE && reg < RS485_TEST_REG_BASE + RS485_TEST_REG_COUNT) {
        *value = rs485_test_reg_value(reg - RS485_TEST_REG_BASE);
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
                mcp4728_set_voltage_percent(I2C_NUM_0, MCP4728_CHANNEL_A, value / 10.0f);
                s_status->brightness[0] = value / 10.0f;
                return;
            case REG_BRIGHTNESS_1:
                mcp4728_set_voltage_percent(I2C_NUM_0, MCP4728_CHANNEL_B, value / 10.0f);
                s_status->brightness[1] = value / 10.0f;
                return;
            case REG_BRIGHTNESS_2:
                mcp4728_set_voltage_percent(I2C_NUM_0, MCP4728_CHANNEL_C, value / 10.0f);
                s_status->brightness[2] = value / 10.0f;
                return;
            case REG_BRIGHTNESS_3:
                mcp4728_set_voltage_percent(I2C_NUM_0, MCP4728_CHANNEL_D, value / 10.0f);
                s_status->brightness[3] = value / 10.0f;
                return;
        }
    }

    // Fix4: тестовые регистры — 0x0107 RW (эхо-регистр), остальные только чтение
    if (reg >= RS485_TEST_REG_BASE && reg < RS485_TEST_REG_BASE + RS485_TEST_REG_COUNT) {
        uint16_t t = (uint16_t)(reg - RS485_TEST_REG_BASE);
        if (t == 7) {
            s_test_regs[7] = value;
            ESP_LOGI(TAG, "Test reg 0x0107 <- %u", value);
            return;
        }
        ESP_LOGW(TAG, "Test reg 0x%04X is read-only", reg);
        return;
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

// Fix4: учёт и запоминание отправленного ответа (для отбрасывания эха)
static void slave_after_send(const uint8_t *data, size_t len)
{
    s_tx_total += (uint32_t)len;
    if (len <= sizeof(s_slave_last_tx)) {
        memcpy(s_slave_last_tx, data, len);
        s_slave_last_tx_len = len;
    }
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
    slave_after_send(resp, 5);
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
    slave_after_send(response, resp_len + 2);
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
    slave_after_send(resp, 8);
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
    slave_after_send(resp, 8);
}

static size_t slave_process_frame(uint8_t *frame, size_t len)
{
    if (len < 4) return 0;

    // Fix4/5: если трансивер возвращает эхо нашего ответа (зависит от чипа),
    // вырезаем его, чтобы он не приклеился к следующему запросу.
    if (s_slave_last_tx_len > 0 && len >= s_slave_last_tx_len &&
        memcmp(frame, s_slave_last_tx, s_slave_last_tx_len) == 0) {
        return s_slave_last_tx_len;
    }

    // Fix5: широковещательный адрес 0 — записи FC06/FC10 выполняем БЕЗ ответа
    // (по стандарту Modbus на broadcast не отвечают), чтение игнорируем.
    if (frame[0] == 0) {
        if (len < 8) return 0;
        uint16_t bc_crc_calc = crc16_modbus(frame, 6);
        uint16_t bc_crc_recv = frame[6] | (frame[7] << 8);
        if (bc_crc_calc != bc_crc_recv) return 8;
        if (frame[1] == 0x06) {
            slave_write_holding_reg((frame[2] << 8) | frame[3], (frame[4] << 8) | frame[5]);
            s_frame_count++;
            return 8;
        }
        if (frame[1] == 0x10 && len >= 9) {
            uint8_t bc = frame[6];
            size_t need = 9u + (size_t)bc;   /* Fix5: 7 байт заголовка + данные + 2 CRC (было 9+bc+2 — CRC никогда не сходился) */
            if ((size_t)len < need) return 0;   // ждём хвост кадра
            for (uint16_t i = 0; i < bc / 2u; i++) {
                slave_write_holding_reg(((frame[2] << 8) | frame[3]) + i,
                                        (frame[7 + i * 2] << 8) | frame[8 + i * 2]);
            }
            s_frame_count++;
            return need;
        }
        return 8;   // FC03 и прочее по broadcast — игнорируем
    }

    if (frame[0] != s_config.slave_address) {
        return len;
    }

    uint8_t func = frame[1];
    size_t expected_len = 0;

    switch (func) {
        case 0x03: expected_len = 8; break;
        case 0x06: expected_len = 8; break;
        case 0x10:
            if (len < 9) return 0;
            expected_len = 9 + frame[6];   /* Fix5: 7 байт заголовка + данные + 2 CRC (было 9+bc+2 — ошибка на 2 байта) */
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
        // Fix5: во время эхо-теста задачи-потребители UART уступают шину
        if (s_bus_test) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }

        int len = uart_read_bytes(RS485_UART_PORT, rx_buf, sizeof(rx_buf), pdMS_TO_TICKS(10));

        if (len > 0) {
            s_rx_total += (uint32_t)len;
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
    xye_runtime_ensure();            // Fix3: мьютекс + очередь команд XYE
    rs485_uart_init();

    s_initialized = true;

    if (s_config.proto == RS485_PROTO_XYE) {
        // Fix3: единая задача XYE — приём, эмулятор, мастер, однократные команды
        xTaskCreate(rs485_xye_task, "rs485_xye", 6144, NULL, 4, &s_xye_task_handle);
    } else if (s_config.mode == RS485_MODE_SLAVE) {
        xTaskCreate(rs485_slave_task, "rs485_slave", 4096, NULL, 4, &s_slave_task_handle);
    }

    ESP_LOGI(TAG, "RS485 initialized: proto=%s, mode=%s, baud=%u, addr=%u",
             s_config.proto == RS485_PROTO_XYE ? "XYE" : "MODBUS",
             s_config.mode == RS485_MODE_MASTER ? "MASTER" : "SLAVE",
             rs485_effective_baud(), s_config.slave_address);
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
        config->timeout_ms == s_config.timeout_ms &&
        config->proto == s_config.proto) {
        return ESP_OK;
    }

    bool proto_changed = (config->proto != s_config.proto);

    rs485_stop_tasks();

    if (proto_changed) {
        xye_runtime_reset();         // Fix3: свежие журнал/статистика/декодер
    }

    s_config = *config;

    uart_driver_delete(RS485_UART_PORT);
    rs485_uart_init();

    if (s_config.proto == RS485_PROTO_XYE) {
        xye_runtime_ensure();
        xTaskCreate(rs485_xye_task, "rs485_xye", 6144, NULL, 4, &s_xye_task_handle);
    } else if (s_config.mode == RS485_MODE_SLAVE) {
        xTaskCreate(rs485_slave_task, "rs485_slave", 4096, NULL, 4, &s_slave_task_handle);
    }

    save_config_to_nvs();
    ESP_LOGI(TAG, "Config applied: proto=%s, mode=%s, baud=%u, addr=%u",
             s_config.proto == RS485_PROTO_XYE ? "XYE" : "MODBUS",
             s_config.mode == RS485_MODE_MASTER ? "MASTER" : "SLAVE",
             rs485_effective_baud(), s_config.slave_address);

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
// Master API (Modbus)
// =============================================
esp_err_t rs485_master_send_and_wait(uint8_t *request, size_t req_len,
                                     uint8_t *response, size_t resp_max, size_t *resp_len)
{
    if (!s_initialized || s_config.proto != RS485_PROTO_MODBUS) {
        ESP_LOGE(TAG, "Modbus master mode not active");
        return ESP_ERR_INVALID_STATE;
    }

    s_last_master_echo = false;

    uart_flush_input(RS485_UART_PORT);
    int written = uart_write_bytes(RS485_UART_PORT, (const char*)request, req_len);
    if (written != req_len) {
        ESP_LOGE(TAG, "UART write failed");
        return ESP_FAIL;            // <-- ИСПРАВЛЕНО
    }
    s_tx_total += (uint32_t)written;

    // Fix4/5: читаем с накоплением (кадр может прийти порциями). Если трансивер
    // возвращает эхо собственного запроса — вырезаем его из начала буфера,
    // чтобы эхо не разбиралось как «ответ».
    uint8_t acc[256];
    size_t acc_len = 0;
    if (resp_max > sizeof(acc)) resp_max = sizeof(acc);

    int64_t deadline = esp_timer_get_time() + (int64_t)s_config.timeout_ms * 1000LL;
    for (;;) {
        int n;
        if (acc_len == 0) {
            // первый блок: ждём в пределах всего таймаута
            int64_t remain_ms = (deadline - esp_timer_get_time()) / 1000LL;
            if (remain_ms <= 0) break;
            n = uart_read_bytes(RS485_UART_PORT, acc, resp_max,
                                pdMS_TO_TICKS((uint32_t)remain_ms));
            if (n <= 0) break;                    // за весь таймаут ничего не пришло
        } else {
            // добор «хвоста» кадра: короткая пауза тишины 30 мс
            n = uart_read_bytes(RS485_UART_PORT, acc + acc_len, resp_max - acc_len,
                                pdMS_TO_TICKS(30));
            if (n <= 0) break;                    // кадр закончился
        }
        acc_len += (size_t)n;
        s_rx_total += (uint32_t)n;
        if (acc_len >= resp_max) break;
    }

    // эхо нашего запроса в начале накопленного буфера — отрезаем
    if (acc_len >= req_len && memcmp(acc, request, req_len) == 0) {
        s_last_master_echo = true;
        memmove(acc, acc + req_len, acc_len - req_len);
        acc_len -= req_len;
        ESP_LOGI(TAG, "Master: request echo discarded");
    }

    if (acc_len == 0) {
        if (s_last_master_echo) {
            ESP_LOGW(TAG, "Master: echo present (bus alive), but device did not answer");
        } else {
            ESP_LOGW(TAG, "Master timeout");
        }
        s_error_count++;
        return ESP_ERR_TIMEOUT;
    }

    memcpy(response, acc, acc_len);
    *resp_len = acc_len;

    if (acc_len < 5) {
        s_error_count++;
        return ESP_ERR_INVALID_RESPONSE;
    }

    uint16_t crc_calc = crc16_modbus(response, acc_len - 2);
    uint16_t crc_recv = response[acc_len - 2] | (response[acc_len - 1] << 8);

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

// ============================================================== 
// ==============================================================
// Fix3: ПРОТОКОЛ XYE (Midea, VRF-системы) — адаптация программы
// modbus_sniffer.py v1.5 (сниффер + активный мастер + эмулятор
// устройства, прототип Erlang vl4d/xye).
//
// Шина RS-485 (X=A, Y=B, E=GND), 4800 бод, 8N1, модель master/slave.
// Кадр мастера = 16 байт, кадр устройства = 32 байта.
// Формат: 0xAA <поля> CRC 0x55.  CRC = 255 - (сумма байтов тела) % 256,
// тело - кадр БЕЗ байта CRC (включая 0xAA и 0x55); проверка целого
// кадра: сумма ВСЕХ его байт % 256 == 255.
//
// Кадр мастера:  AA cmd id src 0x80 dst payload(7) (255-cmd) CRC 55
// Кадр устройства: AA cmd 0x80 dst id src статус(24) CRC 55
// Команды: 0xC0 опрос, 0xC3 запись, 0xCC блокировка, 0xCD разблокировка.
// Широковещательный адрес устройства: 0xFF (запись без ответа).
// ==============================================================
// ==============================================================

#define XYE_QLEN            16
#define XYE_ALEN            32
#define XYE_PREAMBLE        0xAA
#define XYE_PROLOGUE        0x55
#define XYE_SLICE_MS        130     // слайс на устройство (справочно)
#define XYE_DEFAULT_SRC     0x0E    // типичный id мастера/CCM
#define XYE_RX_CHUNK        64
#define XYE_ECHO_WINDOW_US  300000  // подавление эха собственной передачи
#define XYE_MONITOR_US      2000000 // 2 с — порог "реальное устройство"

// Задача XYE: единая точка приёма/передачи. HTTP-обработчики ставят
// однократные команды в очередь и ждут результата (см. xye_exchange).

typedef struct {
    uint8_t cmd;
    uint8_t id;
    uint8_t payload[7];
    uint32_t timeout_ms;
    EventGroupHandle_t ev;
    volatile bool       answered;
    volatile esp_err_t  err;
    xye_state_t         state;
} xye_req_t;

typedef struct {
    uint8_t data[XYE_ALEN];
    size_t  len;
} xye_frame_t;

typedef struct {
    xye_state_t st;
    bool        monitored;       // на шине слышно реальное устройство — не отвечаем
    int64_t     last_answer_us;  // время последнего СВОЕГО ответа
} xye_emu_unit_t;

static SemaphoreHandle_t s_xye_lock = NULL;      // защита таблиц/журнала
static QueueHandle_t     s_req_q = NULL;         // очередь указателей xye_req_t

static xye_emu_cfg_t   s_emu_cfg = { .enabled = false, .first_id = 2, .count = 1 };
static xye_emu_unit_t  s_emu_units[XYE_EMU_MAX];
static xye_task_t      s_tasks[XYE_MAX_TASKS];
static xye_dev_t       s_devs[XYE_MAX_DEVICES];
static xye_log_t       s_log[XYE_LOG_MAX];
static int             s_log_head = 0;
static int             s_log_count = 0;
static uint32_t        s_log_seq = 0;

static uint32_t s_x_frames = 0;
static uint32_t s_x_req = 0;
static uint32_t s_x_resp = 0;
static uint32_t s_x_crc_err = 0;

// подавление эха
static uint8_t  s_last_tx[XYE_ALEN];
static size_t   s_last_tx_len = 0;
static int64_t  s_last_tx_us = 0;

// буфер декодера (синхронизация по 0xAA, без пауз тишины)
static uint8_t  s_dec[XYE_ALEN * 2];
static size_t   s_dec_len = 0;

static bool xye_cmd_known(uint8_t c)
{
    return c == XYE_C_QUERY || c == XYE_C_SET || c == XYE_C_LOCK || c == XYE_C_UNLOCK;
}

// ---------------------------------------------
// Формирование/проверка кадров
// ---------------------------------------------
static uint8_t xye_crc_from_parts(const uint8_t *head, size_t head_len)
{
    // CRC = 255 - (сумма байтов тела % 256), тело = кадр без CRC-байта
    // (включая 0xAA ... 0x55)
    uint8_t sum = 0;
    for (size_t i = 0; i < head_len; i++) sum += head[i];
    sum += XYE_PROLOGUE;
    return (uint8_t)(255 - sum);
}

static size_t xye_build_frame(uint8_t cmd, uint8_t id, uint8_t src, uint8_t dst,
                              const uint8_t payload[7], uint8_t out[XYE_QLEN])
{
    out[0] = XYE_PREAMBLE;
    out[1] = cmd;
    out[2] = id & 0xFF;
    out[3] = src & 0xFF;
    out[4] = 0x80;
    out[5] = dst & 0xFF;
    for (int i = 0; i < 7; i++) out[6 + i] = payload ? payload[i] : 0x00;
    out[13] = (uint8_t)(255 - (cmd & 0xFF));      // command check
    out[15] = XYE_PROLOGUE;
    out[14] = xye_crc_from_parts(out, 14);        // байты 0..13 + пролог 0x55
    return XYE_QLEN;
}

static bool xye_frame_crc_ok(const uint8_t *f, size_t len)
{
    if (len != XYE_QLEN && len != XYE_ALEN) return false;
    if (f[0] != XYE_PREAMBLE || f[len - 1] != XYE_PROLOGUE) return false;
    uint8_t sum = 0;
    for (size_t i = 0; i < len; i++) sum += f[i];
    return sum == 255;    // сумма всех байт % 256 == 255
}

static bool xye_valid_query(const uint8_t *f)
{
    return f[0] == XYE_PREAMBLE && f[4] == 0x80 && xye_cmd_known(f[1])
           && f[13] == (uint8_t)(255 - f[1])
           && (f[2] <= XYE_MAX_IDS || f[2] == XYE_BROADCAST)
           && f[3] <= XYE_MAX_IDS && f[5] <= XYE_MAX_IDS
           && xye_frame_crc_ok(f, XYE_QLEN);
}

static bool xye_valid_answer(const uint8_t *f)
{
    return f[0] == XYE_PREAMBLE && f[2] == 0x80 && xye_cmd_known(f[1])
           && f[3] <= XYE_MAX_IDS && f[4] <= XYE_MAX_IDS && f[5] <= XYE_MAX_IDS
           && xye_frame_crc_ok(f, XYE_ALEN);
}

// ---------------------------------------------
// Текстовые расшифровки (как в сниффере)
// ---------------------------------------------
static const char *xye_oper_name(uint8_t v)
{
    switch (v) {
        case 0x00: return "выкл";
        case 0x80: return "авто";
        case 0x88: return "охлаждение";
        case 0x82: return "осушение";
        case 0x84: return "нагрев";
        case 0x81: return "вентиляция";
        default:   return NULL;
    }
}

static const char *xye_fan_name(uint8_t v)
{
    switch (v) {
        case 0x80: return "авто";
        case 0x01: return "высокий";
        case 0x02: return "средний";
        case 0x03: return "низкий";
        case 0x04: return "низкий";
        default:   return NULL;
    }
}

static const char *xye_cmd_name(uint8_t cmd)
{
    switch (cmd) {
        case XYE_C_QUERY:  return "опрос статуса";
        case XYE_C_SET:    return "запись настроек";
        case XYE_C_LOCK:   return "блокировка";
        case XYE_C_UNLOCK: return "разблокировка";
        default:           return "XYE команда";
    }
}

static void xye_flags_str(uint8_t v, char *out, size_t n)
{
    v &= 0xFF;
    if (!v) { out[0] = 0; return; }
    int len = 0;
    if (v & 0x01) len += snprintf(out + len, n - len, "%sECO",   len ? "+" : "");
    if (v & 0x02) len += snprintf(out + len, n - len, "%sturbo", len ? "+" : "");
    if (v & 0x04) len += snprintf(out + len, n - len, "%sswing", len ? "+" : "");
    if ((v & 0x88) == 0x88) len += snprintf(out + len, n - len, "%svent", len ? "+" : "");
    else if (v & 0x80)      len += snprintf(out + len, n - len, "%s0x%02X", len ? "+" : "", v);
    if (!len) snprintf(out, n, "0x%02X", v);
}

static void xye_timer_str(uint8_t v, char *out, size_t n)
{
    static const struct { uint8_t bit; const char *nm; } tb[] = {
        { 0x01, "15мин" }, { 0x02, "30мин" }, { 0x04, "1ч"  }, { 0x08, "2ч" },
        { 0x10, "4ч"   }, { 0x20, "8ч"   }, { 0x40, "16ч" },
    };
    v &= 0xFF;
    if (v & 0x80) { snprintf(out, n, "недейств."); return; }
    if (!v) { out[0] = 0; return; }
    int len = 0;
    for (size_t i = 0; i < sizeof(tb) / sizeof(tb[0]); i++) {
        if (v & tb[i].bit) len += snprintf(out + len, n - len, "%s%s", len ? "+" : "", tb[i].nm);
    }
    if (!len) snprintf(out, n, "0x%02X", v);
}

// Температуры T1/T2A/T2B/T3: 0.5°C - 0x30 (по Erlang: (x-40)/2), 40..238
static void xye_half_temp_str(uint8_t raw, char *out, size_t n)
{
    if (raw < 40 || raw > 238) { snprintf(out, n, "—"); return; }
    int tenths = (raw - 40) * 5;    // десятые доли градуса, без float
    snprintf(out, n, "%d.%d", tenths / 10, tenths % 10);
}

static void xye_bits_codes_str(char prefix, uint16_t val, char *out, size_t n)
{
    int len = 0;
    for (int i = 0; i < 16; i++) {
        if (val & (1u << i)) len += snprintf(out + len, n - len, "%s%c%d", len ? "," : "", prefix, i);
    }
    if (!len) out[0] = 0;
}

// Расшифровка полезной нагрузки команды записи 0xC3 (7 байт)
static void xye_decode_set_str(const uint8_t *p, char *out, size_t n)
{
    char b[32];
    int len = 0;
    const char *on = xye_oper_name(p[0]);
    if (on) len += snprintf(out + len, n - len, "режим=%s", on);
    else    len += snprintf(out + len, n - len, "режим=0x%02X", p[0]);
    const char *fn = xye_fan_name(p[1]);
    if (fn) len += snprintf(out + len, n - len, ", вент.=%s", fn);
    else    len += snprintf(out + len, n - len, ", вент.=0x%02X", p[1]);
    if (p[2] == 0xFF) len += snprintf(out + len, n - len, ", уставка=—");
    else              len += snprintf(out + len, n - len, ", уставка=%u °C", p[2]);
    xye_flags_str(p[5], b, sizeof(b));
    if (b[0]) len += snprintf(out + len, n - len, ", флаги=%s", b);
    if (p[3]) { xye_timer_str(p[3], b, sizeof(b)); len += snprintf(out + len, n - len, ", таймер вкл=%s", b[0] ? b : "—"); }
    if (p[4]) { xye_timer_str(p[4], b, sizeof(b)); len += snprintf(out + len, n - len, ", таймер выкл=%s", b[0] ? b : "—"); }
}

// Краткая строка статуса устройства (для журнала/таблицы кадров)
static void xye_status_summary(const xye_state_t *st, char *out, size_t n)
{
    char b[40];
    int len = 0;
    const char *on = xye_oper_name(st->oper);
    if (on) len += snprintf(out + len, n - len, "%s", on);
    else    len += snprintf(out + len, n - len, "0x%02X", st->oper);
    xye_flags_str(st->mode, b, sizeof(b));
    if (b[0]) len += snprintf(out + len, n - len, ", %s", b);
    const char *fn = xye_fan_name(st->fan);
    if (fn) len += snprintf(out + len, n - len, ", вент. %s", fn);
    else    len += snprintf(out + len, n - len, ", вент. 0x%02X", st->fan);
    if (st->temp == 0xFF) len += snprintf(out + len, n - len, ", уставка —");
    else                  len += snprintf(out + len, n - len, ", уставка %u °C", st->temp);
    xye_half_temp_str(st->t1, b, sizeof(b));
    len += snprintf(out + len, n - len, ", T1 %s °C", b);
    if (st->current != 0xFF) len += snprintf(out + len, n - len, ", ток %u А", st->current);
    xye_bits_codes_str('E', st->err, b, sizeof(b));
    if (b[0]) len += snprintf(out + len, n - len, ", ошибки %s", b);
    xye_bits_codes_str('P', st->protect, b, sizeof(b));
    if (b[0]) len += snprintf(out + len, n - len, ", защиты %s", b);
    if (st->locked) len += snprintf(out + len, n - len, ", замок");
}

static void xye_ts_str(char *out, size_t n)
{
    int64_t ms = esp_timer_get_time() / 1000;
    int h = (int)(ms / 3600000LL); ms %= 3600000LL;
    int m = (int)(ms / 60000LL);   ms %= 60000LL;
    int s = (int)(ms / 1000LL);
    int msm = (int)(ms % 1000LL);
    snprintf(out, n, "%02d:%02d:%02d.%03d", h, m, s, msm);
}

static void xye_hex_str(const uint8_t *f, size_t len, char *out, size_t n)
{
    int w = 0;
    for (size_t i = 0; i < len && w < (int)n - 4; i++) {
        w += snprintf(out + w, n - w, "%s%02X", i ? " " : "", f[i]);
    }
}

// ---------------------------------------------
// Сериализация статуса (24 байта, порядок Erlang serialize_state/1)
// ---------------------------------------------
static void xye_serialize_state(const xye_state_t *st, uint8_t *b)
{
    b[0]  = st->cap1;      b[1]  = st->cap2;    b[2]  = st->oper;
    b[3]  = st->fan;       b[4]  = st->temp;    b[5]  = st->t1;
    b[6]  = st->t2a;       b[7]  = st->t2b;     b[8]  = st->t3;
    b[9]  = st->current;   b[10] = st->ff03;    b[11] = st->on;
    b[12] = st->off;       b[13] = st->run;     b[14] = st->mode;
    b[15] = (uint8_t)((st->water & 0x7F) | (st->locked ? 0x80 : 0x00));
    b[16] = (uint8_t)(st->err & 0xFF);      b[17] = (uint8_t)((st->err >> 8) & 0xFF);
    b[18] = (uint8_t)(st->protect & 0xFF);  b[19] = (uint8_t)((st->protect >> 8) & 0xFF);
    b[20] = st->ccm;       b[21] = st->l1;     b[22] = st->l2;     b[23] = st->l3;
}

static void xye_parse_state(uint8_t id, const uint8_t *r, xye_state_t *st)
{
    memset(st, 0, sizeof(*st));
    st->id = id;
    st->cap1 = r[0];  st->cap2 = r[1];   st->oper = r[2];   st->fan = r[3];
    st->temp = r[4];  st->t1 = r[5];     st->t2a = r[6];    st->t2b = r[7];
    st->t3 = r[8];    st->current = r[9]; st->ff03 = r[10]; st->on = r[11];
    st->off = r[12];  st->run = r[13];   st->mode = r[14];
    st->water = (uint8_t)(r[15] & 0x7F);
    st->locked = (r[15] & 0x80) != 0;
    st->err = (uint16_t)(r[16] | (r[17] << 8));
    st->protect = (uint16_t)(r[18] | (r[19] << 8));
    st->ccm = r[20];  st->l1 = r[21];   st->l2 = r[22];    st->l3 = r[23];
}

// Значения по умолчанию — как в XyeState.DEFAULTS оригинала
static void xye_state_defaults(xye_state_t *st, uint8_t id)
{
    memset(st, 0, sizeof(*st));
    st->id = id;
    st->cap1 = 0x30; st->cap2 = 0x10;
    st->oper = 0x88; st->fan = 0x80; st->temp = 20;
    st->t1 = 0x5F; st->t2a = 0x4C; st->t2b = 0xFF; st->t3 = 0x64;
    st->current = 0xFF; st->ff03 = 0xFF;
    st->on = 0; st->off = 0; st->run = 1; st->mode = 0x00;
    st->water = 0x04; st->err = 0; st->protect = 0; st->ccm = 0;
    st->l1 = 0; st->l2 = 0; st->l3 = 0; st->locked = false;
}

static void xye_apply_set(xye_state_t *st, const uint8_t *p)
{
    st->oper = p[0];
    st->fan = p[1];
    st->temp = p[2];
    st->on = p[3];
    st->off = p[4];
    st->mode = p[5];
}

// ---------------------------------------------
// Журнал кадров (кольцевой буфер для веб-интерфейса)
// ---------------------------------------------
static void xye_log_push(const char *dir, int id, uint8_t cmd, const char *info,
                         const uint8_t *f, size_t len, bool crc_ok)
{
    if (!s_xye_lock) return;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(50)) != pdTRUE) return;

    xye_log_t *e = &s_log[s_log_head];
    e->seq = ++s_log_seq;
    xye_ts_str(e->ts, sizeof(e->ts));
    snprintf(e->dir, sizeof(e->dir), "%s", dir);
    e->id = id;
    e->cmd = cmd;
    snprintf(e->info, sizeof(e->info), "%s", info ? info : "");
    xye_hex_str(f, len, e->hex, sizeof(e->hex));
    e->crc_ok = crc_ok;

    s_log_head = (s_log_head + 1) % XYE_LOG_MAX;
    if (s_log_count < XYE_LOG_MAX) s_log_count++;

    xSemaphoreGive(s_xye_lock);
}

static void xye_store_device(uint8_t id, const xye_state_t *st)
{
    if (!s_xye_lock) return;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(50)) != pdTRUE) return;
    xye_dev_t *d = &s_devs[id];
    d->used = true;
    d->id = id;
    d->st = *st;
    d->updated_us = esp_timer_get_time();
    d->count++;
    xSemaphoreGive(s_xye_lock);
}

// ---------------------------------------------
// Эмулятор устройства XYE
// ---------------------------------------------
static int xye_emu_slot(uint8_t id)
{
    if (!s_emu_cfg.enabled) return -1;
    if (id < s_emu_cfg.first_id) return -1;
    if (id >= (uint8_t)(s_emu_cfg.first_id + s_emu_cfg.count)) return -1;
    int i = (int)id - (int)s_emu_cfg.first_id;
    return (i >= 0 && i < XYE_EMU_MAX) ? i : -1;
}

static void xye_emu_send_answer(uint8_t cmd, uint8_t unit_id, uint8_t master_id, xye_emu_unit_t *u)
{
    uint8_t f[XYE_ALEN];
    // AA cmd 0x80 dst(master) id src статус(24) CRC 55
    f[0] = XYE_PREAMBLE;
    f[1] = cmd;
    f[2] = 0x80;
    f[3] = master_id;
    f[4] = unit_id;
    f[5] = XYE_DEFAULT_SRC;
    xye_serialize_state(&u->st, &f[6]);
    f[30] = xye_crc_from_parts(f, 30);   // байты 0..29 + пролог 0x55
    f[31] = XYE_PROLOGUE;

    uart_write_bytes(RS485_UART_PORT, (const char*)f, XYE_ALEN);
    s_tx_total += XYE_ALEN;
    s_last_tx_len = XYE_ALEN;
    memcpy(s_last_tx, f, XYE_ALEN);
    s_last_tx_us = esp_timer_get_time();
    u->last_answer_us = s_last_tx_us;

    char info[100];
    xye_status_summary(&u->st, info, sizeof(info));
    xye_log_push("ОТВЕТ", unit_id, cmd, info, f, XYE_ALEN, true);

    s_x_frames++;
    s_x_resp++;
    xye_store_device(unit_id, &u->st);
}

// Обработка ВАЛИДНОГО запроса мастера (не эхо)
static void xye_emu_dispatch(const uint8_t *f)
{
    if (!s_emu_cfg.enabled) return;

    uint8_t cmd = f[1];
    uint8_t dst_unit = f[2];
    uint8_t master_id = f[3];

    if (dst_unit == XYE_BROADCAST) {
        if (cmd == XYE_C_SET) {
            // строка журнала уже записана в xye_handle_frame — здесь только применяем
            for (int i = 0; i < s_emu_cfg.count && i < XYE_EMU_MAX; i++) {
                xye_emu_unit_t *u = &s_emu_units[i];
                if (!u->monitored) {
                    xye_apply_set(&u->st, &f[6]);
                }
            }
        }
        return;
    }

    int slot = xye_emu_slot(dst_unit);
    if (slot < 0) return;
    xye_emu_unit_t *u = &s_emu_units[slot];
    if (u->monitored) return;

    const uint8_t *payload = &f[6];

    switch (cmd) {
        case XYE_C_QUERY:
            xye_emu_send_answer(XYE_C_QUERY, dst_unit, master_id, u);
            break;
        case XYE_C_SET: {
            xye_apply_set(&u->st, payload);
            char info[110];
            snprintf(info, sizeof(info), "id %u: запись применена (", dst_unit);
            int w = strlen(info);
            xye_decode_set_str(payload, info + w, sizeof(info) - w);
            w = strlen(info);
            snprintf(info + w, sizeof(info) - w, ")");
            xye_log_push("ЗАПИСЬ", dst_unit, cmd, info, f, XYE_QLEN, true);
            xye_emu_send_answer(XYE_C_SET, dst_unit, master_id, u);
            break;
        }
        case XYE_C_LOCK:
            u->st.locked = true;
            xye_log_push("ЗАПИСЬ", dst_unit, cmd, "пульт заблокирован (замок)", f, XYE_QLEN, true);
            xye_emu_send_answer(XYE_C_LOCK, dst_unit, master_id, u);
            break;
        case XYE_C_UNLOCK:
            u->st.locked = false;
            xye_log_push("ЗАПИСЬ", dst_unit, cmd, "замок снят (разблокировка)", f, XYE_QLEN, true);
            xye_emu_send_answer(XYE_C_UNLOCK, dst_unit, master_id, u);
            break;
    }
}

// ---------------------------------------------
// Обработка кадра: журнал, статистика, хранилище, эмулятор
// ---------------------------------------------
static void xye_handle_frame(const uint8_t *f, size_t len)
{
    s_x_frames++;

    // Эхо собственной передачи (некоторые адаптеры/обвязка слышат себя)
    int64_t now = esp_timer_get_time();
    if (s_last_tx_len && len == s_last_tx_len &&
        memcmp(f, s_last_tx, len) == 0 &&
        now - s_last_tx_us < XYE_ECHO_WINDOW_US) {
        xye_log_push("ЭХО", -1, len > 1 ? f[1] : 0, "собственная передача", f, len, xye_frame_crc_ok(f, len));
        return;
    }

    if (!xye_frame_crc_ok(f, len)) {
        s_x_crc_err++;
        xye_log_push("КАДР ?", -1, len > 1 ? f[1] : 0, "битый/чужой кадр", f, len, false);
        return;
    }

    if (len == XYE_QLEN && xye_valid_query(f)) {
        uint8_t id = f[2];
        char info[100];
        snprintf(info, sizeof(info), "%s | мастер 0x%02X", xye_cmd_name(f[1]), f[3]);
        if (f[1] == XYE_C_SET) {
            int w = strlen(info);
            xye_decode_set_str(&f[6], info + w, sizeof(info) - w);
        }
        xye_log_push(id == XYE_BROADCAST ? "ЗАПРОС (ШИР)" : "ЗАПРОС",
                     (id <= XYE_MAX_IDS) ? (int)id : -1, f[1], info, f, len, true);
        s_x_req++;
        xye_emu_dispatch(f);
        return;
    }

    if (len == XYE_ALEN && xye_valid_answer(f)) {
        uint8_t id = f[4];
        xye_state_t st;
        xye_parse_state(id, &f[6], &st);
        char info[100];
        xye_status_summary(&st, info, sizeof(info));
        xye_log_push("ОТВЕТ", id, f[1], info, f, len, true);
        s_x_resp++;
        xye_store_device(id, &st);

        // Режим наблюдения: за нашим id отвечает РЕАЛЬНОЕ устройство
        int slot = xye_emu_slot(id);
        if (slot >= 0) {
            xye_emu_unit_t *u = &s_emu_units[slot];
            if (now - u->last_answer_us > XYE_MONITOR_US) {
                if (!u->monitored) {
                    u->monitored = true;
                    char info2[200];
                    snprintf(info2, sizeof(info2),
                             "id %u: слышен ответ реального устройства — перехожу в наблюдение (не отвечаю)", id);
                    xye_log_push("ОТВЕТ", id, f[1], info2, f, len, true);
                }
            }
        }
        return;
    }

    xye_log_push("КАДР ?", -1, f[1], "неопознанный кадр", f, len, true);
}

// ---------------------------------------------
// Декодер потока: синхронизация по 0xAA, распознавание 16/32 байт.
// Порт Python-класса XyeDecoder (без пауз тишины).
// ---------------------------------------------
static int xye_scan_frames(const uint8_t *data, size_t n, xye_frame_t *out, int max_out)
{
    int found = 0;
    for (size_t k = 0; k < n; k++) {
        uint8_t b = data[k];
        if (s_dec_len >= sizeof(s_dec)) {
            memmove(s_dec, s_dec + 1, s_dec_len - 1);
            s_dec_len--;
        }
        s_dec[s_dec_len++] = b;

        for (;;) {
            if (found >= max_out) break;   // буфер вывода полон — доберём в следующем чтении
            if (s_dec_len && s_dec[0] != XYE_PREAMBLE) {
                size_t i = 1;
                while (i < s_dec_len && s_dec[i] != XYE_PREAMBLE) i++;
                memmove(s_dec, s_dec + i, s_dec_len - i);
                s_dec_len -= i;
                if (!s_dec_len) break;
                continue;
            }
            if (s_dec_len < XYE_QLEN) break;
            if (s_dec_len >= XYE_ALEN && xye_valid_answer(s_dec)) {
                if (found < max_out) {
                    memcpy(out[found].data, s_dec, XYE_ALEN);
                    out[found].len = XYE_ALEN;
                }
                found++;
                memmove(s_dec, s_dec + XYE_ALEN, s_dec_len - XYE_ALEN);
                s_dec_len -= XYE_ALEN;
                continue;
            }
            if (xye_valid_query(s_dec)) {
                if (found < max_out) {
                    memcpy(out[found].data, s_dec, XYE_QLEN);
                    out[found].len = XYE_QLEN;
                }
                found++;
                memmove(s_dec, s_dec + XYE_QLEN, s_dec_len - XYE_QLEN);
                s_dec_len -= XYE_QLEN;
                continue;
            }
            if (s_dec_len >= XYE_ALEN) {
                memmove(s_dec, s_dec + 1, s_dec_len - 1);
                s_dec_len--;
                continue;
            }
            break;   // 16..31 байт — ждём продолжение
        }
    }
    return found;
}

// ---------------------------------------------
// Fix4: ВИРТУАЛЬНЫЙ обмен мастер <-> СВОЙ эмулятор (без выхода в шину).
// Раньше задание/команда на id эмулируемого устройства пропускались
// («нельзя опрашивать сами себя»), а эхо-подавление глушило собственный
// запрос — эмулятор был недостижим с того же DM4. Теперь обмен идёт
// внутри прошивки, журнал помечается «(ВИРТ)».
// ---------------------------------------------
static esp_err_t xye_virtual_exchange(uint8_t cmd, uint8_t id, const uint8_t payload[7],
                                      xye_state_t *out, volatile bool *answered)
{
    uint8_t f[XYE_QLEN];
    xye_build_frame(cmd, id, XYE_DEFAULT_SRC, XYE_DEFAULT_SRC, payload, f);

    char info[100];
    snprintf(info, sizeof(info), "%s | мастер 0x%02X", xye_cmd_name(cmd), (uint8_t)XYE_DEFAULT_SRC);
    if (cmd == XYE_C_SET && payload) {
        int w = strlen(info);
        xye_decode_set_str(payload, info + w, sizeof(info) - w);
    }
    xye_log_push("ЗАПРОС (ВИРТ)", (id <= XYE_MAX_IDS) ? (int)id : -1, cmd, info, f, XYE_QLEN, true);
    s_x_req++;

    int slot = xye_emu_slot(id);
    if (slot < 0 || !s_xye_lock ||
        xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) {
        *answered = false;
        return ESP_ERR_INVALID_STATE;
    }

    xye_emu_unit_t *u = &s_emu_units[slot];
    switch (cmd) {
        case XYE_C_SET:    xye_apply_set(&u->st, payload); break;
        case XYE_C_LOCK:   u->st.locked = true;  break;
        case XYE_C_UNLOCK: u->st.locked = false; break;
        default: break;   // 0xC0 — только опрос
    }
    xye_state_t st = u->st;
    xSemaphoreGive(s_xye_lock);

    // журнал: что применили
    if (cmd == XYE_C_SET) {
        char sinfo[110];
        snprintf(sinfo, sizeof(sinfo), "id %u: запись применена (", id);
        int w = strlen(sinfo);
        xye_decode_set_str(payload, sinfo + w, sizeof(sinfo) - w);
        w = strlen(sinfo);
        snprintf(sinfo + w, sizeof(sinfo) - w, ")");
        xye_log_push("ЗАПИСЬ (ВИРТ)", id, cmd, sinfo, f, XYE_QLEN, true);
    } else if (cmd == XYE_C_LOCK) {
        xye_log_push("ЗАПИСЬ (ВИРТ)", id, cmd, "пульт заблокирован (замок)", f, XYE_QLEN, true);
    } else if (cmd == XYE_C_UNLOCK) {
        xye_log_push("ЗАПИСЬ (ВИРТ)", id, cmd, "замок снят (разблокировка)", f, XYE_QLEN, true);
    }

    // журнал: ответ устройства (настоящий 32-байтный кадр статуса)
    uint8_t ans[XYE_ALEN];
    ans[0] = XYE_PREAMBLE; ans[1] = cmd; ans[2] = 0x80;
    ans[3] = XYE_DEFAULT_SRC; ans[4] = id; ans[5] = XYE_DEFAULT_SRC;
    xye_serialize_state(&st, &ans[6]);
    ans[30] = xye_crc_from_parts(ans, 30);
    ans[31] = XYE_PROLOGUE;

    xye_status_summary(&st, info, sizeof(info));
    xye_log_push("ОТВЕТ (ВИРТ)", id, cmd, info, ans, XYE_ALEN, true);
    s_x_resp++;
    s_x_frames += 2;
    xye_store_device(id, &st);

    if (out) *out = st;
    *answered = true;
    return ESP_OK;
}

// ---------------------------------------------
// Обмен мастер <-> устройство (в задаче XYE)
// ---------------------------------------------
static bool xye_is_pair_answer(const xye_frame_t *fr, uint8_t cmd, uint8_t id)
{
    return fr->len == XYE_ALEN && fr->data[2] == 0x80 && fr->data[1] == cmd
           && fr->data[4] == id && xye_frame_crc_ok(fr->data, fr->len);
}

static esp_err_t xye_do_exchange(uint8_t cmd, uint8_t id, const uint8_t payload[7],
                                 uint32_t timeout_ms, xye_state_t *out, volatile bool *answered)
{
    if (!s_initialized) return ESP_ERR_INVALID_STATE;

    // Fix4: опрос/запись СВОЕГО эмулятора — виртуально, без UART
    if (id != XYE_BROADCAST && xye_emu_slot(id) >= 0) {
        return xye_virtual_exchange(cmd, id, payload, out, answered);
    }

    uint8_t f[XYE_QLEN];
    xye_build_frame(cmd, id, XYE_DEFAULT_SRC, XYE_DEFAULT_SRC, payload, f);
    *answered = false;

    uart_flush_input(RS485_UART_PORT);
    s_dec_len = 0;                       // приём с чистого декодера
    int written = uart_write_bytes(RS485_UART_PORT, (const char*)f, XYE_QLEN);
    if (written != XYE_QLEN) return ESP_FAIL;

    s_last_tx_len = XYE_QLEN;
    memcpy(s_last_tx, f, XYE_QLEN);
    s_last_tx_us = esp_timer_get_time();
    s_tx_total += XYE_QLEN;

    // Fix4: широковещательную запись применяем и к СВОИМ эмулируемым устройствам
    // (эхо запроса подавляется, иначе они бы его не услышали)
    if (id == XYE_BROADCAST && cmd == XYE_C_SET && payload && s_xye_lock &&
        xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) == pdTRUE) {
        int applied = 0;
        for (int i = 0; i < s_emu_cfg.count && i < XYE_EMU_MAX; i++) {
            if (!s_emu_units[i].monitored) {
                xye_apply_set(&s_emu_units[i].st, payload);
                applied++;
            }
        }
        xSemaphoreGive(s_xye_lock);
        if (applied) ESP_LOGI(TAG, "Broadcast set applied to %d emulated units", applied);
    }

    char info[100];
    snprintf(info, sizeof(info), "%s | мастер 0x%02X", xye_cmd_name(cmd), (uint8_t)XYE_DEFAULT_SRC);
    if (cmd == XYE_C_SET && payload) {
        int w = strlen(info);
        xye_decode_set_str(payload, info + w, sizeof(info) - w);
    }
    xye_log_push(id == XYE_BROADCAST ? "ЗАПРОС (ШИР)" : "ЗАПРОС",
                 (id <= XYE_MAX_IDS) ? (int)id : -1, cmd, info, f, XYE_QLEN, true);
    s_x_req++;

    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000LL;
    uint8_t buf[XYE_RX_CHUNK];
    xye_frame_t frames[8];

    while (esp_timer_get_time() < deadline) {
        int n = uart_read_bytes(RS485_UART_PORT, buf, sizeof(buf), pdMS_TO_TICKS(10));
        if (n <= 0) continue;

        int cnt = xye_scan_frames(buf, (size_t)n, frames, 8);
        for (int i = 0; i < cnt; i++) {
            if (!*answered && xye_is_pair_answer(&frames[i], cmd, id)) {
                xye_state_t st;
                xye_parse_state(id, &frames[i].data[6], &st);
                char info2[100];
                xye_status_summary(&st, info2, sizeof(info2));
                xye_log_push("ОТВЕТ", id, cmd, info2, frames[i].data, frames[i].len, true);
                s_x_resp++;
                xye_store_device(id, &st);
                if (out) *out = st;
                *answered = true;
            } else {
                xye_handle_frame(frames[i].data, frames[i].len);
            }
        }
        if (*answered) return ESP_OK;
    }

    return ESP_ERR_TIMEOUT;
}

// ---------------------------------------------
// Однократные команды от HTTP: очередь + событие
// ---------------------------------------------
static void xye_req_exec(xye_req_t *r)
{
    r->err = xye_do_exchange(r->cmd, r->id, r->payload, r->timeout_ms, &r->state, &r->answered);
    if (r->ev) xEventGroupSetBits(r->ev, 0x01);
}

esp_err_t xye_exchange(uint8_t cmd, uint8_t unit_id, const uint8_t payload[7],
                       uint32_t timeout_ms, xye_state_t *out_state, bool *answered)
{
    if (!s_initialized || s_config.proto != RS485_PROTO_XYE) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!xye_cmd_known(cmd)) return ESP_ERR_INVALID_ARG;
    if (unit_id != XYE_BROADCAST && unit_id > XYE_MAX_IDS) return ESP_ERR_INVALID_ARG;
    if (timeout_ms < 50) timeout_ms = 50;
    if (timeout_ms > 5000) timeout_ms = 5000;
    if (answered) *answered = false;
    if (!s_req_q) return ESP_ERR_INVALID_STATE;

    xye_req_t *r = calloc(1, sizeof(*r));
    if (!r) return ESP_ERR_NO_MEM;
    r->cmd = cmd;
    r->id = unit_id;
    if (payload) memcpy(r->payload, payload, 7);
    r->timeout_ms = timeout_ms;
    r->ev = xEventGroupCreate();
    if (!r->ev) { free(r); return ESP_ERR_NO_MEM; }

    if (xQueueSend(s_req_q, &r, pdMS_TO_TICKS(300)) != pdTRUE) {
        vEventGroupDelete(r->ev);
        free(r);
        return ESP_ERR_TIMEOUT;
    }

    EventBits_t bits = xEventGroupWaitBits(r->ev, 0x01, pdTRUE, pdFALSE,
                                           pdMS_TO_TICKS(timeout_ms + 2000));
    esp_err_t err = ESP_ERR_TIMEOUT;
    bool ans = false;
    if (bits & 0x01) {
        err = r->err;
        ans = r->answered;
        if (out_state) *out_state = r->state;
    }
    vEventGroupDelete(r->ev);
    free(r);
    if (answered) *answered = ans;
    return err;
}

// ---------------------------------------------
// Задания активного опроса
// ---------------------------------------------
int xye_task_add(uint8_t id, uint32_t interval_ms, uint32_t timeout_ms)
{
    if (id > XYE_MAX_IDS) return -1;
    if (!s_xye_lock) return -1;
    if (interval_ms < 50) interval_ms = 50;
    if (timeout_ms < 50) timeout_ms = 50;
    if (timeout_ms > 3000) timeout_ms = 3000;

    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return -1;
    int idx = -1;
    for (int i = 0; i < XYE_MAX_TASKS; i++) {
        if (!s_tasks[i].used) { idx = i; break; }
    }
    if (idx >= 0) {
        xye_task_t *t = &s_tasks[idx];
        memset(t, 0, sizeof(*t));
        t->used = true;
        t->paused = false;
        t->id = id;
        t->interval_ms = interval_ms;
        t->timeout_ms = timeout_ms;
        t->next_us = esp_timer_get_time();
    }
    xSemaphoreGive(s_xye_lock);
    return idx;
}

bool xye_task_delete(int idx)
{
    if (idx < 0 || idx >= XYE_MAX_TASKS || !s_xye_lock) return false;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return false;
    bool ok = s_tasks[idx].used;
    if (ok) memset(&s_tasks[idx], 0, sizeof(xye_task_t));
    xSemaphoreGive(s_xye_lock);
    return ok;
}

bool xye_task_set_paused(int idx, bool paused)
{
    if (idx < 0 || idx >= XYE_MAX_TASKS || !s_xye_lock) return false;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return false;
    bool ok = s_tasks[idx].used;
    if (ok) {
        s_tasks[idx].paused = paused;
        if (!paused) s_tasks[idx].next_us = esp_timer_get_time();
    }
    xSemaphoreGive(s_xye_lock);
    return ok;
}

void xye_task_clear(void)
{
    if (!s_xye_lock) return;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return;
    memset(s_tasks, 0, sizeof(s_tasks));
    xSemaphoreGive(s_xye_lock);
}

int xye_task_count(void)
{
    if (!s_xye_lock) return 0;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return 0;
    int n = 0;
    for (int i = 0; i < XYE_MAX_TASKS; i++) if (s_tasks[i].used) n++;
    xSemaphoreGive(s_xye_lock);
    return n;
}

bool xye_task_get(int idx, xye_task_t *out)
{
    if (idx < 0 || idx >= XYE_MAX_TASKS || !out || !s_xye_lock) return false;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return false;
    bool ok = s_tasks[idx].used;
    if (ok) *out = s_tasks[idx];
    xSemaphoreGive(s_xye_lock);
    return ok;
}

static void xye_tasks_due(void)
{
    int idx = -1;
    uint8_t tid = 0;
    uint32_t tto = 500;
    int64_t now = esp_timer_get_time();

    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(20)) != pdTRUE) return;
    for (int i = 0; i < XYE_MAX_TASKS; i++) {
        xye_task_t *t = &s_tasks[i];
        if (!t->used || t->paused) continue;
        if (now < t->next_us) continue;
        t->next_us = now + (int64_t)t->interval_ms * 1000LL;   // планируем следующий
        // Fix4: id эмулятора больше не пропускается — xye_do_exchange сам
        // выполнит виртуальный обмен и обновит журнал/счётчики
        idx = i;
        tid = t->id;
        tto = t->timeout_ms;
        break;
    }
    xSemaphoreGive(s_xye_lock);

    if (idx < 0) return;

    xye_state_t st;
    bool ans = false;
    esp_err_t err = xye_do_exchange(XYE_C_QUERY, tid, NULL, tto, &st, &ans);

    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (s_tasks[idx].used) {   // задание могли удалить во время обмена
            s_tasks[idx].req++;
            if (err == ESP_OK && ans) s_tasks[idx].resp++;
            else s_tasks[idx].err++;
        }
        xSemaphoreGive(s_xye_lock);
    }
}

// ---------------------------------------------
// Эмулятор: конфигурация и правка состояния
// ---------------------------------------------
esp_err_t xye_emu_configure(bool enabled, uint8_t first_id, uint8_t count)
{
    if (first_id > XYE_MAX_IDS) return ESP_ERR_INVALID_ARG;
    if (count == 0) count = 1;
    if (count > XYE_EMU_MAX) count = XYE_EMU_MAX;
    if ((int)first_id + (int)count - 1 > XYE_MAX_IDS) return ESP_ERR_INVALID_ARG;
    if (!s_xye_lock) return ESP_ERR_INVALID_STATE;

    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return ESP_ERR_INVALID_STATE;
    bool reset = (!s_emu_cfg.enabled || first_id != s_emu_cfg.first_id || count != s_emu_cfg.count);
    s_emu_cfg.enabled = enabled;
    s_emu_cfg.first_id = first_id;
    s_emu_cfg.count = count;
    if (reset) {
        for (int i = 0; i < XYE_EMU_MAX; i++) {
            memset(&s_emu_units[i], 0, sizeof(xye_emu_unit_t));
            xye_state_defaults(&s_emu_units[i].st, (uint8_t)(first_id + i));
            s_emu_units[i].monitored = false;
            s_emu_units[i].last_answer_us = 0;
        }
    }
    xSemaphoreGive(s_xye_lock);

    ESP_LOGI(TAG, "XYE emulator %s: first_id=%u count=%u",
             enabled ? "ENABLED" : "disabled", first_id, count);
    return ESP_OK;
}

void xye_emu_get_cfg(xye_emu_cfg_t *cfg)
{
    if (!cfg) return;
    *cfg = s_emu_cfg;
}

bool xye_emu_get_state(uint8_t unit_id, xye_state_t *out)
{
    int slot = xye_emu_slot(unit_id);
    if (slot < 0 || !out) return false;
    *out = s_emu_units[slot].st;
    return true;
}

bool xye_emu_is_monitored(uint8_t unit_id)
{
    int slot = xye_emu_slot(unit_id);
    return slot >= 0 && s_emu_units[slot].monitored;
}

esp_err_t xye_emu_set_field(uint8_t unit_id, const char *field, int value)
{
    if (!s_emu_cfg.enabled || !field) return ESP_ERR_INVALID_STATE;
    if (value < 0) value = 0;
    if (value > 65535) value = 65535;

    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return ESP_ERR_INVALID_STATE;

    int from = 0, to = s_emu_cfg.count;
    if (unit_id != 0xFF) {
        int slot = xye_emu_slot(unit_id);
        if (slot < 0) { xSemaphoreGive(s_xye_lock); return ESP_ERR_NOT_FOUND; }
        from = slot;
        to = slot + 1;
    }

    bool ok = true;
    for (int i = from; i < to && i < XYE_EMU_MAX; i++) {
        xye_state_t *st = &s_emu_units[i].st;
        if      (!strcmp(field, "oper"))    st->oper = (uint8_t)value;
        else if (!strcmp(field, "fan"))     st->fan = (uint8_t)value;
        else if (!strcmp(field, "temp"))    st->temp = (uint8_t)value;
        else if (!strcmp(field, "t1"))      st->t1 = (uint8_t)value;
        else if (!strcmp(field, "t2a"))     st->t2a = (uint8_t)value;
        else if (!strcmp(field, "t2b"))     st->t2b = (uint8_t)value;
        else if (!strcmp(field, "t3"))      st->t3 = (uint8_t)value;
        else if (!strcmp(field, "current")) st->current = (uint8_t)value;
        else if (!strcmp(field, "ff03"))    st->ff03 = (uint8_t)value;
        else if (!strcmp(field, "run"))     st->run = (uint8_t)value;
        else if (!strcmp(field, "mode"))    st->mode = (uint8_t)value;
        else if (!strcmp(field, "water"))   st->water = (uint8_t)(value ? 0x04 : 0x00);
        else if (!strcmp(field, "err"))     st->err = (uint16_t)value;
        else if (!strcmp(field, "error"))   st->err = (uint16_t)value;
        else if (!strcmp(field, "protect")) st->protect = (uint16_t)value;
        else if (!strcmp(field, "ccm"))     st->ccm = (uint8_t)value;
        else if (!strcmp(field, "l1"))      st->l1 = (uint8_t)value;
        else if (!strcmp(field, "l2"))      st->l2 = (uint8_t)value;
        else if (!strcmp(field, "l3"))      st->l3 = (uint8_t)value;
        else if (!strcmp(field, "lock"))    st->locked = (value != 0);
        else ok = false;
    }

    xSemaphoreGive(s_xye_lock);
    return ok ? ESP_OK : ESP_ERR_INVALID_ARG;
}

// ---------------------------------------------
// Данные для веб-интерфейса
// ---------------------------------------------
void xye_stats_get(uint32_t *frames, uint32_t *req, uint32_t *resp, uint32_t *crc_err)
{
    if (frames)  *frames  = s_x_frames;
    if (req)     *req     = s_x_req;
    if (resp)    *resp    = s_x_resp;
    if (crc_err) *crc_err = s_x_crc_err;
}

int xye_log_get(xye_log_t *out, int max)
{
    if (!out || max <= 0 || !s_xye_lock) return 0;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return 0;
    int n = 0;
    for (int i = 0; i < s_log_count && n < max; i++) {
        int idx = (s_log_head + XYE_LOG_MAX - s_log_count + i) % XYE_LOG_MAX;
        out[n++] = s_log[idx];
    }
    xSemaphoreGive(s_xye_lock);
    return n;
}

int xye_devices_get(xye_dev_t *out, int max)
{
    if (!out || max <= 0 || !s_xye_lock) return 0;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return 0;
    int n = 0;
    for (int i = 0; i < XYE_MAX_DEVICES && n < max; i++) {
        if (s_devs[i].used) out[n++] = s_devs[i];
    }
    xSemaphoreGive(s_xye_lock);
    return n;
}

bool xye_device_state(uint8_t id, xye_state_t *out)
{
    if (id > XYE_MAX_IDS || !out || !s_xye_lock) return false;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return false;
    bool ok = s_devs[id].used;
    if (ok) *out = s_devs[id].st;
    xSemaphoreGive(s_xye_lock);
    return ok;
}

// ---------------------------------------------
// Задача XYE: приём + эмулятор + мастер + однократные команды
// ---------------------------------------------
void xye_runtime_ensure(void)
{
    if (!s_xye_lock) s_xye_lock = xSemaphoreCreateMutex();
    if (!s_req_q)    s_req_q = xQueueCreate(8, sizeof(xye_req_t*));
}

void xye_runtime_reset(void)
{
    if (s_req_q) xQueueReset(s_req_q);   // ждущие HTTP-запросы получат таймаут и освободят память сами
    if (!s_xye_lock) return;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return;
    s_dec_len = 0;
    s_log_head = 0;
    s_log_count = 0;
    s_log_seq = 0;
    s_x_frames = s_x_req = s_x_resp = s_x_crc_err = 0;
    memset(s_devs, 0, sizeof(s_devs));
    s_last_tx_len = 0;
    xSemaphoreGive(s_xye_lock);
}

static void rs485_xye_task(void *arg)
{
    uint8_t buf[XYE_RX_CHUNK];
    xye_frame_t frames[8];

    ESP_LOGI(TAG, "XYE task started: 4800 8N1, master=0x%02X, emulator=%s (first=%u count=%u)",
             (uint8_t)XYE_DEFAULT_SRC, s_emu_cfg.enabled ? "ON" : "off",
             s_emu_cfg.first_id, s_emu_cfg.count);

    for (;;) {
        // Fix5: во время эхо-теста задачи-потребители UART уступают шину
        if (s_bus_test) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }

        int n = uart_read_bytes(RS485_UART_PORT, buf, sizeof(buf), pdMS_TO_TICKS(8));
        if (n > 0) {
            s_rx_total += (uint32_t)n;
            int cnt = xye_scan_frames(buf, (size_t)n, frames, 8);
            for (int i = 0; i < cnt; i++) {
                xye_handle_frame(frames[i].data, frames[i].len);
            }
        }

        // однократные команды от веб-интерфейса
        xye_req_t *r = NULL;
        if (s_req_q && xQueueReceive(s_req_q, &r, 0) == pdTRUE && r) {
            xye_req_exec(r);
        }

        // задания активного опроса (не более одного обмена за итерацию)
        xye_tasks_due();

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// Остановка задач (при смене протокола/конфигурации)
static void rs485_stop_tasks(void)
{
    if (s_slave_task_handle) {
        vTaskDelete(s_slave_task_handle);
        s_slave_task_handle = NULL;
    }
    if (s_xye_task_handle) {
        vTaskDelete(s_xye_task_handle);
        s_xye_task_handle = NULL;
    }
}

// =============================================
// Fix5: диагностика шины — эхо-тест в ДВЕ ФАЗЫ
//
// ФАЗА 1 (внутренняя петля): вход RX UART1 временно заводится GPIO-matrix'ом
// на TX-пад GPIO38 — UART обязан услышать ровно то, что передал. Тест
// детерминированно проверяет uart_set_pin, маршрутизацию GPIO-matrix,
// передатчик и приёмник UART и НЕ зависит от трансивера.
//
// ФАЗА 2 (внешняя шина): паттерн уходит второй раз при нормальном приёме;
// слушаем, вернёт ли трансивер эхо или кто-то ответит на шине.
// ВАЖНО: авто-направленные трансиверы (как на KinCony DM4) во время передачи
// обычно ОТКЛЮЧАЮТ приёмник — внешнее эхо 0 это НОРМА, а не поломка.
// Прежний вариант теста («слушаем своё эхо») на такой плате всегда давал
// «RX пустой» и ложно указывал на неисправный передатчик.
// =============================================
esp_err_t rs485_echo_test(rs485_echo_t *out)
{
    if (!out) return ESP_ERR_INVALID_ARG;
    if (!s_initialized) {
        memset(out, 0, sizeof(*out));
        snprintf(out->verdict, sizeof(out->verdict), "RS485 не инициализирован (модуль выключен?)");
        return ESP_ERR_INVALID_STATE;
    }

    memset(out, 0, sizeof(*out));

    static const uint8_t pat[6] = {0x55, 0xA5, 0xC3, 0x3C, 0x96, 0x69};
    out->sent = sizeof(pat);

    // задачи-потребители UART уступают шину (флаг вместо suspend — без гонок)
    s_bus_test = true;
    vTaskDelay(pdMS_TO_TICKS(40));

    uint8_t acc[64];
    size_t acc_len = 0;

    // ---------------- ФАЗА 1: внутренняя петля UART ----------------
    uart_flush_input(RS485_UART_PORT);

    // включаем входной буфер TX-пада и заводим его в сигнал RX UART1
    gpio_set_direction(RS485_TX_GPIO, GPIO_MODE_INPUT_OUTPUT);
    esp_rom_gpio_connect_in_signal(RS485_TX_GPIO,
        UART_PERIPH_SIGNAL(RS485_UART_PORT, SOC_UART_PERIPH_SIGNAL_RX), false);

    int w = uart_write_bytes(RS485_UART_PORT, (const char*)pat, sizeof(pat));
    if (w > 0) s_tx_total += (uint32_t)w;
    uart_wait_tx_done(RS485_UART_PORT, pdMS_TO_TICKS(200));

    int64_t deadline = esp_timer_get_time() + 250000LL;   // 250 мс
    while (esp_timer_get_time() < deadline && acc_len < sizeof(acc)) {
        int n = uart_read_bytes(RS485_UART_PORT, acc + acc_len,
                                sizeof(acc) - acc_len, pdMS_TO_TICKS(25));
        if (n > 0) {
            acc_len += (size_t)n;
            s_rx_total += (uint32_t)n;
        }
    }

    out->recv = (int)acc_len;
    int wp = 0;
    for (size_t i = 0; i < acc_len && wp < (int)sizeof(out->hex) - 4; i++) {
        wp += snprintf(out->hex + wp, sizeof(out->hex) - wp, "%s%02X", i ? " " : "", acc[i]);
    }
    out->match = (acc_len >= sizeof(pat) && memcmp(acc, pat, sizeof(pat)) == 0);
    out->internal_ok = out->match;

    // возвращаем RX на свой пин GPIO39
    esp_rom_gpio_connect_in_signal(RS485_RX_GPIO,
        UART_PERIPH_SIGNAL(RS485_UART_PORT, SOC_UART_PERIPH_SIGNAL_RX), false);
    gpio_set_direction(RS485_TX_GPIO, GPIO_MODE_OUTPUT);
    uart_flush_input(RS485_UART_PORT);

    // ---------------- ФАЗА 2: внешняя шина ----------------
    vTaskDelay(pdMS_TO_TICKS(20));
    size_t ext_len = 0;
    memset(acc, 0, sizeof(acc));
    w = uart_write_bytes(RS485_UART_PORT, (const char*)pat, sizeof(pat));
    if (w > 0) s_tx_total += (uint32_t)w;
    uart_wait_tx_done(RS485_UART_PORT, pdMS_TO_TICKS(200));

    deadline = esp_timer_get_time() + 300000LL;           // 300 мс
    while (esp_timer_get_time() < deadline && ext_len < sizeof(acc)) {
        int n = uart_read_bytes(RS485_UART_PORT, acc + ext_len,
                                sizeof(acc) - ext_len, pdMS_TO_TICKS(30));
        if (n > 0) {
            ext_len += (size_t)n;
            s_rx_total += (uint32_t)n;
        }
    }
    out->ext_recv = (int)ext_len;
    wp = 0;
    for (size_t i = 0; i < ext_len && wp < (int)sizeof(out->ext_hex) - 4; i++) {
        wp += snprintf(out->ext_hex + wp, sizeof(out->ext_hex) - wp, "%s%02X", i ? " " : "", acc[i]);
    }

    s_bus_test = false;

    // ---------------- Вердикт ----------------
    if (!out->internal_ok) {
        snprintf(out->verdict, sizeof(out->verdict),
                 "Внутренняя петля UART НЕ пройдена (услышано %d из %d байт, hex: %s). Проблема внутри ESP32 (крайне редко): перепрошейте и повторите.",
                 out->recv, out->sent, out->hex);
    } else if (out->ext_recv == 0) {
        snprintf(out->verdict, sizeof(out->verdict),
                 "UART исправен: внутренняя петля TX->RX пройдена. Внешнее эхо 0 — НОРМА для авто-направленного трансивера DM4 (приёмник отключён при передаче). Живость шины проверяйте Modbus Poll: режим Slave, регистры 256..263.");
    } else if (out->ext_recv >= out->sent && memcmp(acc, pat, sizeof(pat)) == 0) {
        snprintf(out->verdict, sizeof(out->verdict),
                 "Всё исправно: внутренняя петля пройдена, трансивер возвращает эхо — сквозной тракт до клемм A/B жив.");
    } else {
        snprintf(out->verdict, sizeof(out->verdict),
                 "UART исправен (внутренняя петля пройдена). На шине услышаны посторонние байты (%d): эхо искажено или есть чужой трафик. Hex: %s",
                 out->ext_recv, out->ext_hex);
    }

    ESP_LOGI(TAG, "Echo test: sent=%d internal=%d/%d ext=%d",
             out->sent, out->recv, out->match ? 1 : 0, out->ext_recv);
    return ESP_OK;
}

uint32_t rs485_get_rx_total(void) { return s_rx_total; }
uint32_t rs485_get_tx_total(void) { return s_tx_total; }
bool     rs485_last_echo_seen(void) { return s_last_master_echo; }

void rs485_get_test_regs(uint16_t *out)
{
    if (!out) return;
    for (int i = 0; i < RS485_TEST_REG_COUNT; i++) {
        out[i] = rs485_test_reg_value((uint16_t)i);
    }
}

bool rs485_get_pin_levels(int *rx_level, int *tx_level)
{
    if (rx_level) *rx_level = gpio_get_level(RS485_RX_GPIO);
    if (tx_level) *tx_level = gpio_get_level(RS485_TX_GPIO);
    return true;
}
