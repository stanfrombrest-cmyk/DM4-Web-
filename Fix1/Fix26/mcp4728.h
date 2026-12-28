#ifndef MCP4728_H
#define MCP4728_H

#include <stdint.h>
#include <stdbool.h>
#include "driver/i2c.h"

#define MCP4728_I2C_ADDR    0x60

// Коды команд
#define MCP4728_CMD_FAST_WRITE       0x00
#define MCP4728_CMD_SINGLE_WRITE     0x40
#define MCP4728_CMD_SINGLE_EEPROM    0x60
#define MCP4728_CMD_SEQUENTIAL_WRITE 0x80
#define MCP4728_CMD_SEQUENTIAL_EEPROM 0xA0

// Источник опорного напряжения
#define MCP4728_VREF_VDD          0x00
#define MCP4728_VREF_INTERNAL     0x08

// Режим Power Down
#define MCP4728_PD_NORMAL         0x00
#define MCP4728_PD_1K             0x02
#define MCP4728_PD_100K           0x04
#define MCP4728_PD_500K           0x06

typedef enum {
    MCP4728_CHANNEL_A = 0,
    MCP4728_CHANNEL_B = 1,
    MCP4728_CHANNEL_C = 2,
    MCP4728_CHANNEL_D = 3
} mcp4728_channel_t;

esp_err_t mcp4728_init(i2c_port_t i2c_num);
esp_err_t mcp4728_set_voltage(i2c_port_t i2c_num, mcp4728_channel_t channel, uint16_t value);
esp_err_t mcp4728_set_voltage_percent(i2c_port_t i2c_num, mcp4728_channel_t channel, float percent);
esp_err_t mcp4728_set_all_voltages(i2c_port_t i2c_num, uint16_t val_a, uint16_t val_b, uint16_t val_c, uint16_t val_d);
esp_err_t mcp4728_set_all_percent(i2c_port_t i2c_num, float pct_a, float pct_b, float pct_c, float pct_d);
esp_err_t mcp4728_check(i2c_port_t i2c_num);
void mcp4728_diagnose(i2c_port_t i2c_num);
esp_err_t mcp4728_fast_write_all(i2c_port_t i2c_num, uint16_t v0, uint16_t v1, uint16_t v2, uint16_t v3);

// НОВОЕ: перевод канала в Power Down / Normal
esp_err_t mcp4728_set_power_down(i2c_port_t i2c_num, mcp4728_channel_t channel, uint8_t pd_mode);

#endif