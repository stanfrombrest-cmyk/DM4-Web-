#include "ads1115.h"
#include "esp_log.h"
#include "esp_err.h"
#include "i2c_lock.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ADS1115";

// Регистры ADS1115
#define ADS1115_REG_CONVERSION  0x00
#define ADS1115_REG_CONFIG      0x01
#define ADS1115_REG_THRESH_LO   0x02
#define ADS1115_REG_THRESH_HI   0x03

// Настройка конфигурационного регистра
#define ADS1115_CONFIG_OS_SINGLE  (0x01 << 15)
#define ADS1115_CONFIG_MUX_AIN0_GND  (0x04 << 12)
#define ADS1115_CONFIG_MUX_AIN1_GND  (0x05 << 12)
#define ADS1115_CONFIG_MUX_AIN2_GND  (0x06 << 12)
#define ADS1115_CONFIG_MUX_AIN3_GND  (0x07 << 12)
#define ADS1115_CONFIG_PGA_6_144V    (0x00 << 9)
#define ADS1115_CONFIG_MODE_SINGLE   (0x01 << 8)
#define ADS1115_CONFIG_DR_128SPS     (0x03 << 5)
#define ADS1115_CONFIG_COMP_QUE_DIS  (0x03 << 0)

// ============================================
// ПОЧЕМУ ТАК (слияние fix3 + fix6)
//
// В fix3 аналоговые входы работали, потому что чтение канала было
// ПРОСТЫМ И ДЕТЕРМИНИРОВАННЫМ:
//   записали конфиг (single-shot) -> подождали паузу, гарантированно
//   длиннее преобразования -> прочитали регистр CONVERSION.
//
// В fix5/fix6 драйвер опрашивал OS-бит конфига. При CONFIG_FREERTOS_HZ=100
// (ваш sdkconfig) pdMS_TO_TICKS(10) == 1 тик, а vTaskDelay(1) может выйти
// почти МГНОВЕННО (до ближайшей границы тика). Первый опрос OS попадал в
// окно, когда АЦП ещё не начал преобразование, OS читался как "1", и в
// фильтр уходил результат ПРЕДЫДУЩЕГО канала — «вход 1 показывался на
// AIN2», «1,5 В на входе 1 меняли входы 2 и 3». Если же наоборот все 3
// попытки опроса приходили на "конвертация идёт", канал навсегда оставался
// на старом значении (valid=false) — входы «умирали».
//
// Здесь гонка устранена по-другому: опроса OS-бита НЕТ ВООБЩЕ, а пауза
// после запуска преобразования гарантированно длиннее 7,9 мс (128 SPS)
// при ЛЮБОЙ частоте FreeRTOS (см. ads_conv_wait_ticks).
//
// Мьютекс шины и обработка ошибок I2C оставлены из fix6 — на шине
// одновременно работают OLED, MCP4728, PCF8574, DS3231, 24C02.
// ============================================

// Пауза ожидания преобразования.
//   128 SPS -> преобразование занимает до ~7.9 мс.
//   Минимум 2 тика FreeRTOS:
//     HZ=100  -> 2 тика = 20 мс (реальный выход из vTaskDelay >= 10 мс);
//     HZ=1000 -> 12 тиков = 12 мс.
// В обоих случаях пауза строго больше времени преобразования, поэтому
// регистр CONVERSION всегда содержит свежий результат ТЕКУЩЕГО канала.
static TickType_t ads_conv_wait_ticks(void)
{
    TickType_t t = pdMS_TO_TICKS(12);
    return (t < 2) ? 2 : t;
}

// Возвращаемое значение: 0xFFFF = ошибка шины
static uint16_t ads1115_read_register(i2c_port_t i2c_num, uint8_t reg) {
    uint8_t data[2] = {0, 0};
    esp_err_t err;

    if (i2c_mutex) xSemaphoreTake(i2c_mutex, portMAX_DELAY);

    // 1. Указываем регистр
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (ADS1115_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_stop(cmd);
    err = i2c_master_cmd_begin(i2c_num, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);

    // 2. Читаем 2 байта
    if (err == ESP_OK) {
        cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (ADS1115_I2C_ADDR << 1) | I2C_MASTER_READ, true);
        i2c_master_read_byte(cmd, &data[0], I2C_MASTER_ACK);
        i2c_master_read_byte(cmd, &data[1], I2C_MASTER_LAST_NACK);
        i2c_master_stop(cmd);
        err = i2c_master_cmd_begin(i2c_num, cmd, pdMS_TO_TICKS(100));
        i2c_cmd_link_delete(cmd);
    }

    if (i2c_mutex) xSemaphoreGive(i2c_mutex);

    if (err != ESP_OK) {
        ESP_LOGD(TAG, "read reg 0x%02X failed: %s", reg, esp_err_to_name(err));
        return 0xFFFF;
    }
    return (data[0] << 8) | data[1];
}

static esp_err_t ads1115_write_register(i2c_port_t i2c_num, uint8_t reg, uint16_t value) {
    uint8_t data[3];
    data[0] = reg;
    data[1] = (value >> 8) & 0xFF;
    data[2] = value & 0xFF;

    if (i2c_mutex) xSemaphoreTake(i2c_mutex, portMAX_DELAY);

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (ADS1115_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write(cmd, data, 3, true);
    i2c_master_stop(cmd);

    esp_err_t err = i2c_master_cmd_begin(i2c_num, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);

    if (i2c_mutex) xSemaphoreGive(i2c_mutex);

    if (err != ESP_OK) {
        ESP_LOGD(TAG, "write reg 0x%02X failed: %s", reg, esp_err_to_name(err));
    }
    return err;
}

esp_err_t ads1115_init(i2c_port_t i2c_num) {
    // Настройка конфигурации: AIN0-GND, PGA ±6.144V, Single-shot, 128SPS
    uint16_t config = ADS1115_CONFIG_OS_SINGLE |
                      ADS1115_CONFIG_MUX_AIN0_GND |
                      ADS1115_CONFIG_PGA_6_144V |
                      ADS1115_CONFIG_MODE_SINGLE |
                      ADS1115_CONFIG_DR_128SPS |
                      ADS1115_CONFIG_COMP_QUE_DIS;

    esp_err_t err = ads1115_write_register(i2c_num, ADS1115_REG_CONFIG, config);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "ADS1115 initialized at address 0x%02X", ADS1115_I2C_ADDR);
    } else {
        ESP_LOGE(TAG, "ADS1115 init failed: %s", esp_err_to_name(err));
    }
    return err;
}

bool ads1115_check(i2c_port_t i2c_num) {
    // Пытаемся прочитать конфигурационный регистр
    uint16_t config = ads1115_read_register(i2c_num, ADS1115_REG_CONFIG);
    return (config != 0xFFFF);
}

// ============================================
// Единая точка чтения канала.
//   valid=true  — свежий результат именно этого канала;
//   valid=false — ошибка шины (возвращён 0, использовать нельзя).
//
// Ошибка шины здесь — единственная причина valid=false: пауза после
// запуска преобразования всегда длиннее самого преобразования, так что
// «недождался» быть не может, а чужое (старое) значение из CONVERSION
// прочитать невозможно — мы не трогаем шину, пока оно не обновилось.
// ============================================
static int16_t ads1115_read_channel_mv(i2c_port_t i2c_num,
                                       ads1115_channel_t channel,
                                       bool *valid) {
    if (valid) *valid = false;

    // Выбираем мультиплексор для канала
    uint16_t mux;
    switch (channel) {
        case ADS1115_CHANNEL_0: mux = ADS1115_CONFIG_MUX_AIN0_GND; break;
        case ADS1115_CHANNEL_1: mux = ADS1115_CONFIG_MUX_AIN1_GND; break;
        case ADS1115_CHANNEL_2: mux = ADS1115_CONFIG_MUX_AIN2_GND; break;
        case ADS1115_CHANNEL_3: mux = ADS1115_CONFIG_MUX_AIN3_GND; break;
        default: return 0;
    }

    // Запускаем преобразование (single-shot, 128SPS = ~7.9 мс)
    uint16_t config = ADS1115_CONFIG_OS_SINGLE |
                      mux |
                      ADS1115_CONFIG_PGA_6_144V |
                      ADS1115_CONFIG_MODE_SINGLE |
                      ADS1115_CONFIG_DR_128SPS |
                      ADS1115_CONFIG_COMP_QUE_DIS;

    esp_err_t err = ads1115_write_register(i2c_num, ADS1115_REG_CONFIG, config);
    if (err != ESP_OK) {
        return 0;   // шина недоступна — не возвращаем мусор
    }

    // Ждём окончания преобразования (гарантированно дольше 7.9 мс)
    vTaskDelay(ads_conv_wait_ticks());

    // Читаем свежий результат
    uint16_t raw = ads1115_read_register(i2c_num, ADS1115_REG_CONVERSION);
    if (raw == 0xFFFF) return 0;   // ошибка шины

    if (valid) *valid = true;

    // Преобразуем в милливольты (для PGA ±6.144V)
    // Voltage = (ADC Value * 6.144) / 32768
    return (int16_t)((raw * 6144.0f) / 32768.0f);
}

int16_t ads1115_read_mv(i2c_port_t i2c_num, ads1115_channel_t channel) {
    bool valid;
    return ads1115_read_channel_mv(i2c_num, channel, &valid);
}

// Результат + признак того, что это реальное свежее измерение,
// а не ошибка шины.
int16_t ads1115_read_mv_ok(i2c_port_t i2c_num, ads1115_channel_t channel, bool *valid) {
    return ads1115_read_channel_mv(i2c_num, channel, valid);
}

float ads1115_read_voltage(i2c_port_t i2c_num, ads1115_channel_t channel) {
    return ads1115_read_mv(i2c_num, channel) / 1000.0f;
}
