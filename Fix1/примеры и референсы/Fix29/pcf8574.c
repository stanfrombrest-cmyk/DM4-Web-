#include "pcf8574.h"
#include "esp_log.h"
#include "i2c_lock.h"

static const char *TAG = "PCF8574";

esp_err_t pcf8574_init(i2c_port_t i2c_num) {
    ESP_LOGI(TAG, "PCF8574 initialized at address 0x%02X", PCF8574_I2C_ADDR);
    return ESP_OK;
}

uint8_t pcf8574_read_all(i2c_port_t i2c_num) {
    uint8_t data = 0xFF;
    
    for (int retry = 0; retry < 3; retry++) {
        if (i2c_mutex) xSemaphoreTake(i2c_mutex, portMAX_DELAY);
        
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (PCF8574_I2C_ADDR << 1) | I2C_MASTER_READ, true);
        i2c_master_read_byte(cmd, &data, I2C_MASTER_LAST_NACK);
        i2c_master_stop(cmd);
        
        esp_err_t err = i2c_master_cmd_begin(i2c_num, cmd, pdMS_TO_TICKS(100));
        i2c_cmd_link_delete(cmd);
        
        if (i2c_mutex) xSemaphoreGive(i2c_mutex);
        
        if (err == ESP_OK) {
            ESP_LOGD(TAG, "PCF8574 read: 0x%02X", data);
            return data;
        }
        
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    
    ESP_LOGE(TAG, "PCF8574 read failed after 3 retries");
    return 0xFF;
}

int pcf8574_read_pin(i2c_port_t i2c_num, uint8_t pin) {
    if (pin > 7) return -1;
    uint8_t data = pcf8574_read_all(i2c_num);
    if (data == 0xFF) return -1;
    return (data & (1 << pin)) ? 1 : 0;
}

esp_err_t pcf8574_write_all(i2c_port_t i2c_num, uint8_t value) {
    if (i2c_mutex) xSemaphoreTake(i2c_mutex, portMAX_DELAY);
    
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (PCF8574_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, value, true);
    i2c_master_stop(cmd);
    
    esp_err_t err = i2c_master_cmd_begin(i2c_num, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    
    if (i2c_mutex) xSemaphoreGive(i2c_mutex);
    return err;
}