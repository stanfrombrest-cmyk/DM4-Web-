#ifndef PCF8574_H
#define PCF8574_H

#include <stdint.h>
#include "driver/i2c.h"

#define PCF8574_I2C_ADDR    0x24

// Пины PCF8574
#define P0  0
#define P1  1
#define P2  2
#define P3  3
#define P4  4
#define P5  5
#define P6  6
#define P7  7

esp_err_t pcf8574_init(i2c_port_t i2c_num);
uint8_t pcf8574_read_all(i2c_port_t i2c_num);
int pcf8574_read_pin(i2c_port_t i2c_num, uint8_t pin);
esp_err_t pcf8574_write_all(i2c_port_t i2c_num, uint8_t value);

#endif