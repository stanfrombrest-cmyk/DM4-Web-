#ifndef ADS1115_H
#define ADS1115_H

#include <stdint.h>
#include <stdbool.h>
#include "driver/i2c.h"

#define ADS1115_I2C_ADDR    0x48

// Каналы ADS1115
//   AIN0 -> клемма A1 (DC 0-5V)
//   AIN1 -> клемма A2 (DC 0-5V)
//   AIN2 -> клемма A3 (DC 4-20mA, шунт 150 Ом)
//   AIN3 -> клемма A4 (DC 4-20mA, шунт 150 Ом)
typedef enum {
    ADS1115_CHANNEL_0 = 0,
    ADS1115_CHANNEL_1 = 1,
    ADS1115_CHANNEL_2 = 2,
    ADS1115_CHANNEL_3 = 3
} ads1115_channel_t;

esp_err_t ads1115_init(i2c_port_t i2c_num);

/* Простое чтение: запуск преобразования -> пауза -> чтение CONVERSION.
 * Метод fix3, проверенный на этом железе. */
int16_t ads1115_read_mv(i2c_port_t i2c_num, ads1115_channel_t channel);

/* То же чтение, но с флагом валидности:
 *   *valid = true  — свежий результат именно этого канала;
 *   *valid = false — ошибка шины I2C (возвращён 0, использовать нельзя).
 * Опрос OS-бита удалён: он был источником «перекрёстных» показаний
 * (возврат результата предыдущего канала) и «залипших» каналов. */
int16_t ads1115_read_mv_ok(i2c_port_t i2c_num, ads1115_channel_t channel, bool *valid);

float ads1115_read_voltage(i2c_port_t i2c_num, ads1115_channel_t channel);

bool ads1115_check(i2c_port_t i2c_num);

#endif
