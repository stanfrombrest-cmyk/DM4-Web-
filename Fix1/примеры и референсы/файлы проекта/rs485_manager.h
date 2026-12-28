#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "webserver.h"   // <-- ДОБАВЛЕНО: определение dm4_status_t

#define RS485_TX_GPIO           39
#define RS485_RX_GPIO           38

#define RS485_DEFAULT_BAUD      9600
#define RS485_DEFAULT_ADDR      1
#define RS485_DEFAULT_TIMEOUT   100

typedef enum {
    RS485_MODE_SLAVE = 0,
    RS485_MODE_MASTER = 1
} rs485_mode_t;

typedef struct {
    rs485_mode_t mode;
    uint32_t     baud_rate;
    uint8_t      slave_address;
    uint16_t     timeout_ms;
} rs485_config_t;

// Инициализация и настройка
void         rs485_init(void);
void         rs485_get_config(rs485_config_t *config);
esp_err_t    rs485_set_config(const rs485_config_t *config);
bool         rs485_is_initialized(void);

// Это вызывается из main.c, чтобы модуль знал текущее состояние устройства
void         rs485_set_status_ptr(dm4_status_t *status);   // <-- ИСПРАВЛЕНО

// API для режима MASTER (синхронные вызовы)
esp_err_t    rs485_master_read_holding(uint8_t slave_addr, uint16_t reg_addr, uint16_t count, uint16_t *values);
esp_err_t    rs485_master_write_holding(uint8_t slave_addr, uint16_t reg_addr, uint16_t value);

// Статистика (для веба)
uint32_t     rs485_get_frame_count(void);
uint32_t     rs485_get_error_count(void);