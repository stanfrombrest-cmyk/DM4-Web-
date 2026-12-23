#ifndef MCP4728_H
#define MCP4728_H

#include <stdint.h>
#include <stdbool.h>
#include "driver/i2c.h"

/*
 * Fix40: формат команд приведён к datasheet MCP4728 (DS22187).
 *
 * Раньше (до Fix40) PD-биты писались в КОМАНДНЫЙ байт, хотя по datasheet
 * они находятся в ПЕРВОМ байте данных (VREF PD1 PD0 Gx D11..D8). Из-за
 * этого Power Down фактически не включался, а PD-значения 2/4/6 сдвигали
 * биты канала — «выключение» канала писало 0 в СОСЕДНИЙ канал ЦАП.
 *
 * Команды (C3 C2 C1 C0):
 *   0x40 | ch<<1        — запись регистра DAC одного канала (EEPROM не трогается);
 *   0x50                — регистры DAC + EEPROM ВСЕХ 4 каналов (от A до D);
 *   0x58 | ch<<1        — регистр DAC + EEPROM одного канала.
 * Первый байт данных: VREF(б7) PD1(б6) PD0(б5) Gx(б4) D11..D8; второй: D7..D0.
 *
 * При ПОДАЧЕ ПИТАНИЯ микросхема сама загружает EEPROM в регистры DAC —
 * поэтому EEPROM держит «состояние при включении питания»: 0 + Power Down
 * (тёмный старт) или восстановленный уровень канала. До Fix40 в EEPROM
 * лежали заводские значения (VDD/2 -> усилитель 0-10В давал ~100%) —
 * лента вспыхивала на полную при каждом включении/перезагрузке питания.
 */

#define MCP4728_I2C_ADDR    0x60

// Регистр DAC одного канала (EEPROM не трогается)
#define MCP4728_CMD_MULTI_IR         0x40
// Регистры DAC + EEPROM всех 4 каналов (от A до D), 8 байт данных
#define MCP4728_CMD_SEQ_EEPROM       0x50
// Регистр DAC + EEPROM одного канала
#define MCP4728_CMD_SINGLE_EEPROM    0x58

// Источник опорного напряжения (б7 первого байта данных)
#define MCP4728_VREF_VDD          0x00
#define MCP4728_VREF_INTERNAL     0x01

// Режим Power Down (биты 6:5 первого байта данных), значения 0..3:
//   0 — рабочий режим; 1 — VOUT через 1 кОм на GND; 2 — 100 кОм; 3 — 500 кОм
#define MCP4728_PD_NORMAL         0x00
#define MCP4728_PD_1K             0x01
#define MCP4728_PD_100K           0x02
#define MCP4728_PD_500K           0x03

typedef enum {
    MCP4728_CHANNEL_A = 0,
    MCP4728_CHANNEL_B = 1,
    MCP4728_CHANNEL_C = 2,
    MCP4728_CHANNEL_D = 3
} mcp4728_channel_t;

esp_err_t mcp4728_init(i2c_port_t i2c_num);
esp_err_t mcp4728_set_voltage(i2c_port_t i2c_num, mcp4728_channel_t channel, uint16_t value);
esp_err_t mcp4728_set_voltage_percent(i2c_port_t i2c_num, mcp4728_channel_t channel, float percent);
esp_err_t mcp4728_set_all_voltages(i2c_port_t i2c_num, uint16_t val_a, uint16_t val_b,
                                   uint16_t val_c, uint16_t val_d);
esp_err_t mcp4728_set_all_percent(i2c_port_t i2c_num, float pct_a, float pct_b,
                                  float pct_c, float pct_d);
esp_err_t mcp4728_check(i2c_port_t i2c_num);
void mcp4728_diagnose(i2c_port_t i2c_num);
esp_err_t mcp4728_fast_write_all(i2c_port_t i2c_num, uint16_t v0, uint16_t v1, uint16_t v2, uint16_t v3);

// Перевод канала в Power Down / Normal (pd_mode: MCP4728_PD_*)
esp_err_t mcp4728_set_power_down(i2c_port_t i2c_num, mcp4728_channel_t channel, uint8_t pd_mode);

/* Fix40: записать регистры DAC + EEPROM всех 4 каналов — задать
 * «состояние при подаче питания». pd[i] — режим PD (0..3),
 * value[i] — 12-битный код. Запись EEPROM ~10-15 мс (внутри пауза). */
esp_err_t mcp4728_eeprom_write_all(i2c_port_t i2c_num,
                                   const uint8_t pd[4], const uint16_t value[4]);

/* Fix40: регистр DAC + EEPROM ОДНОГО канала (для синхронизации «состояния
 * при подаче питания» отдельного канала). */
esp_err_t mcp4728_eeprom_write_one(i2c_port_t i2c_num, mcp4728_channel_t channel,
                                   uint8_t pd, uint16_t value);

#endif
