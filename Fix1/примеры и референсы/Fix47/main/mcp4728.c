// ============================================
// mcp4728.c — 4-канальный ЦАП 0-10В (KinCony DM4) — Fix40
//
// Fix40: формат команд приведён к datasheet MCP4728 (DS22187):
//   1. PD-биты перенесены из командного байта в ПЕРВЫЙ байт данных
//      (VREF PD1 PD0 Gx D11..D8). Раньше «Power Down» не включался вовсе,
//      а PD-значения 2/4/6 в командном байте сдвигали канал — ноль писался
//      в СОСЕДНИЙ канал (именно поэтому оставалось остаточное напряжение
//      ~0.46В и лента могла чуть светиться при выключенном канале).
//   2. Добавлена запись EEPROM (0x50 все каналы / 0x58 один канал):
//      при подаче питания MCP4728 сам загружает EEPROM в выходы, поэтому
//      EEPROM синхронизируется с «состоянием при включении питания»:
//      0 + PD 1 кОм на GND (тёмный старт) или уровень канала («восстановить»).
//      Заводской EEPROM (VDD/2 -> ~100% через усилитель 0-10В) больше не
//      вспыхивает при включении/перезагрузке питания.
//   3. Кэш EEPROM-значений: повторная запись того же состояния не делается
//      (ресурс EEPROM 1 млн циклов, цикл записи ~10-15 мс).
//
// История (HOTFIX прошлого раунда — сохранена): кэш последнего значения
// и режима Power Down, ESP_LOGD вместо LOGI в горячем пути, таймаут 50 мс
// и 2 повтора.
// ============================================

#include "mcp4728.h"
#include "esp_log.h"
#include "esp_err.h"
#include "i2c_lock.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "MCP4728";

// Кэш последнего записанного состояния каждого канала.
// 0xFFFF = значение неизвестно (после старта или ошибки записи).
static uint16_t s_last_value[4]    = {0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF};
static bool     s_pd_active[4]     = {false, false, false, false};
static uint8_t  s_last_pd_mode[4]  = {0xFF, 0xFF, 0xFF, 0xFF};
/* Fix40: кэш EEPROM (состояние при подаче питания). 0xFF/0xFFFF = неизвестно */
static uint8_t  s_ee_pd[4]         = {0xFF, 0xFF, 0xFF, 0xFF};
static uint16_t s_ee_value[4]      = {0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF};

static void mcp4728_cache_reset(void) {
    for (int i = 0; i < 4; i++) {
        s_last_value[i]   = 0xFFFF;
        s_pd_active[i]    = false;
        s_last_pd_mode[i] = 0xFF;
        s_ee_pd[i]        = 0xFF;
        s_ee_value[i]     = 0xFFFF;
    }
}

// ============================================
// Команды (Fix40: PD — в байте данных, не в командном)
// ============================================

// Команда записи регистра DAC одного канала: 0100 0 DAC1 DAC0 UDAC
static uint8_t mcp4728_make_single_command(mcp4728_channel_t channel) {
    return (uint8_t)(MCP4728_CMD_MULTI_IR | ((channel & 0x03) << 1));
}

// Первый байт данных: VREF(б7) PD1(б6) PD0(б5) Gx(б4) D11..D8.
// VREF = VDD, Gx = x1 — как и раньше на этом железе.
static uint8_t mcp4728_data_high(uint8_t pd_mode, uint16_t value) {
    if (pd_mode > MCP4728_PD_500K) pd_mode = MCP4728_PD_500K;
    return (uint8_t)(((pd_mode & 0x03) << 5) | ((value >> 8) & 0x0F));
}

// Пауза после записи EEPROM (цикл записи ~10-15 мс). ВНЕ i2c_mutex.
static void eeprom_write_pause(void) {
    vTaskDelay(pdMS_TO_TICKS(15));
}

// ============================================
// ПРАВИЛЬНОЕ ФОРМИРОВАНИЕ КОМАНДЫ (КАК В ADAFRUIT)
// ============================================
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
        tx_buffer[0] = mcp4728_make_single_command(channel);       // Fix40: без PD в команде
        tx_buffer[1] = mcp4728_data_high(MCP4728_PD_NORMAL, value); // VREF=VDD, PD=normal, Gx=x1
        tx_buffer[2] = value & 0xFF;                               // 8 бит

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
        tx_buffer[0] = mcp4728_make_single_command(channel);        // Fix40: без PD в команде
        tx_buffer[1] = mcp4728_data_high(pd_mode, 0);               // Fix40: PD — здесь (биты 6:5)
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

    // ВАЖНО: для 0-10В выходов при 0% переводим ЦАП в Power Down (Fix40:
    // теперь настоящие PD-биты в байте данных, VOUT подтягивается к GND
    // через 1 кОм — остаточного напряжения больше нет)
    if (percent < 1.0f) {
        return mcp4728_set_power_down(i2c_num, channel, MCP4728_PD_1K);
    }

    uint16_t value = (uint16_t)((percent / 100.0f) * 4095);
    return mcp4728_set_voltage(i2c_num, channel, value);
}

// ============================================
// Fix40: запись «состояния при подаче питания» в EEPROM
// ============================================

esp_err_t mcp4728_eeprom_write_all(i2c_port_t i2c_num,
                                   const uint8_t pd[4], const uint16_t value[4]) {
    uint8_t tx[9];
    tx[0] = MCP4728_CMD_SEQ_EEPROM;   // 0101 0000 — все 4 канала от A, UDAC=0
    for (int i = 0; i < 4; i++) {
        uint16_t v = (value[i] > 4095) ? 4095 : value[i];
        uint8_t  p = (pd[i] > MCP4728_PD_500K) ? MCP4728_PD_500K : pd[i];
        tx[1 + i * 2] = mcp4728_data_high(p, v);
        tx[2 + i * 2] = (uint8_t)(v & 0xFF);
    }

    esp_err_t err = ESP_FAIL;
    for (int retry = 0; retry < 2 && err != ESP_OK; retry++) {
        if (i2c_mutex) xSemaphoreTake(i2c_mutex, portMAX_DELAY);
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (MCP4728_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
        i2c_master_write(cmd, tx, sizeof(tx), true);
        i2c_master_stop(cmd);
        err = i2c_master_cmd_begin(i2c_num, cmd, pdMS_TO_TICKS(100));
        i2c_cmd_link_delete(cmd);
        if (i2c_mutex) xSemaphoreGive(i2c_mutex);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "EEPROM write all: ошибка I2C (%s), повтор %d/2",
                     esp_err_to_name(err), retry + 1);
            vTaskDelay(pdMS_TO_TICKS(5) ? pdMS_TO_TICKS(5) : 1);
        }
    }

    if (err == ESP_OK) {
        for (int i = 0; i < 4; i++) {
            s_ee_pd[i]    = pd[i];
            s_ee_value[i] = (value[i] > 4095) ? 4095 : value[i];
            // EEPROM загружается в регистры DAC при подаче питания — RAM
            // тоже актуальна сразу после этой команды (UDAC=0: latch сразу)
            s_last_value[i]   = s_ee_value[i];
            s_last_pd_mode[i] = pd[i];
            s_pd_active[i]    = (pd[i] != MCP4728_PD_NORMAL);
        }
        eeprom_write_pause();   // дождаться завершения цикла записи EEPROM
        ESP_LOGI(TAG, "EEPROM: «состояние при подаче питания» записано (4 канала)");
    } else {
        ESP_LOGE(TAG, "EEPROM write all: не удалось (%s)", esp_err_to_name(err));
    }
    return err;
}

esp_err_t mcp4728_eeprom_write_one(i2c_port_t i2c_num, mcp4728_channel_t channel,
                                   uint8_t pd, uint16_t value) {
    int ch = channel & 0x03;
    if (pd > MCP4728_PD_500K) pd = MCP4728_PD_500K;
    if (value > 4095) value = 4095;

    // кэш: такое «состояние при подаче питания» уже записано
    if (s_ee_pd[ch] == pd && s_ee_value[ch] == value) return ESP_OK;

    uint8_t tx[3];
    tx[0] = (uint8_t)(MCP4728_CMD_SINGLE_EEPROM | ((ch & 0x03) << 1));  // 0101 1 DAC1 DAC0 UDAC
    tx[1] = mcp4728_data_high(pd, value);
    tx[2] = (uint8_t)(value & 0xFF);

    esp_err_t err = ESP_FAIL;
    for (int retry = 0; retry < 2 && err != ESP_OK; retry++) {
        if (i2c_mutex) xSemaphoreTake(i2c_mutex, portMAX_DELAY);
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (MCP4728_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
        i2c_master_write(cmd, tx, sizeof(tx), true);
        i2c_master_stop(cmd);
        err = i2c_master_cmd_begin(i2c_num, cmd, pdMS_TO_TICKS(100));
        i2c_cmd_link_delete(cmd);
        if (i2c_mutex) xSemaphoreGive(i2c_mutex);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "CH%d EEPROM: ошибка I2C (%s), повтор %d/2",
                     ch, esp_err_to_name(err), retry + 1);
            vTaskDelay(pdMS_TO_TICKS(5) ? pdMS_TO_TICKS(5) : 1);
        }
    }

    if (err == ESP_OK) {
        s_ee_pd[ch]    = pd;
        s_ee_value[ch] = value;
        s_last_value[ch]   = value;
        s_last_pd_mode[ch] = pd;
        s_pd_active[ch]    = (pd != MCP4728_PD_NORMAL);
        eeprom_write_pause();   // цикл записи EEPROM ~10-15 мс
        ESP_LOGD(TAG, "CH%d EEPROM <- pd=%u value=%u", ch, pd, value);
    } else {
        ESP_LOGW(TAG, "CH%d EEPROM: запись не удалась (%s)", ch, esp_err_to_name(err));
    }
    return err;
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
    // Fix40: ноль пишется ПРАВИЛЬНЫМ Power Down (PD 1 кОм на GND в байте
    // данных) — раньше PD-биты попадали в командный байт и ноль уходил
    // в соседний канал.
    for (int ch = 0; ch < 4; ch++) {
        esp_err_t e = mcp4728_set_voltage_percent(i2c_num, (mcp4728_channel_t)ch, 0.0f);
        if (e != ESP_OK) {
            ESP_LOGW(TAG, "CH%d: сброс в 0 В не удался (%s)", ch, esp_err_to_name(e));
        }
    }
    ESP_LOGI(TAG, "MCP4728: все 4 канала выведены в 0 В (старт без включения выходов)");

    /* Fix40: EEPROM -> «тёмный» старт. При ПОДАЧЕ ПИТАНИЯ микросхема сама
       загружает EEPROM в выходы: заводское значение VDD/2 через усилитель
       0-10В давало ~100% яркости на каждую подачу питания (лента вспыхивала
       до старта прошивки). Теперь при включении питания все каналы в 0 +
       PD 1 кОм на GND. channel_manager при режиме «восстановить» сразу
       перезапишет EEPROM нужным уровнем. */
    {
        uint8_t  pd[4]    = { MCP4728_PD_1K, MCP4728_PD_1K, MCP4728_PD_1K, MCP4728_PD_1K };
        uint16_t value[4] = { 0, 0, 0, 0 };
        esp_err_t ee = mcp4728_eeprom_write_all(i2c_num, pd, value);
        if (ee != ESP_OK) {
            ESP_LOGW(TAG, "EEPROM «тёмный старт» не записан (%s) — повторится при settle", esp_err_to_name(ee));
        }
    }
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
                 names[ch], mcp4728_make_single_command((mcp4728_channel_t)ch));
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
