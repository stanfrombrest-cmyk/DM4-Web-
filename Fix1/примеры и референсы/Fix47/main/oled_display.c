// ============================================
// oled_display.c — SSD1306 128x64 (KinCony DM4) — HOTFIX 2
//
// ГЛАВНАЯ ПРИЧИНА «ШУМА» НА ЭКРАНЕ (найдена!):
//   Предыдущий hotfix отправлял страницу кадра ОДНОЙ транзакцией:
//     { 0x00, 0xB0|p, 0x00, 0x10, 0x40, 128 байт пикселей }
//   По даташиту SSD1306 (гл. 8.1.5.2) управляющий байт задаёт режим
//   для ВСЕХ последующих байтов до STOP, а не только для одного:
//     Co=0, D/C=0 (0x00) — «всё, что дальше — КОМАНДЫ»;
//     Co=0, D/C=1 (0x40) — «всё, что дальше — ДАННЫЕ».
//   Сменить режим ВНУТРИ транзакции с Co=0 нельзя!
//   В итоге: байт 0x40 исполнялся как команда «start line = 0»,
//   а 128 байт пикселей — как поток команд (мусор). В память экрана
//   (GDDRAM) не попадало ни одного байта, и панель показывала
//   случайное содержимое RAM после включения питания — те самые
//   «шум»/«точки». Фреймбуфер при этом был правильный — просто он
//   никогда не доходил до экрана.
//   В рабочей версии данные писались ОТДЕЛЬНОЙ транзакцией с
//   управляющим байтом 0x40 — поэтому там экран работал.
//
//   Исправление: страница кадра уходит как ОДНА шинная операция из
//   двух сегментов с REPEATED START (атомарно под i2c_mutex):
//     Sr → 0x78, 0x00, [0xB0|p, 0x00, 0x10]   — команды (позиция курсора)
//     Sr → 0x78, 0x40, [128 байт кадра]       — данные (сам кадр)
//   Указатель страницы/колонки в SSD1306 сохраняется между сегментами,
//   а сегмент данных начинается со своего управляющего байта 0x40.
//   Полный кадр — те же максимум 8 транзакций, но теперь данные
//   реально попадают в GDDRAM.
//
// Остальное — как в предыдущем hotfix:
//   фреймбуфер 8x128 в RAM, рисование в память, самолечение после
//   ошибок шины (3 ошибки подряд -> переинициализация с восстановлением
//   кадра), API-мьютекс для вызовов из разных задач (status_update и
//   channel_mgr), все задержки заданы в тиках.
// ============================================

#include "oled_display.h"
#include "esp_log.h"
#include "esp_err.h"
#include "i2c_lock.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <string.h>
#include <stdio.h>

static const char *TAG = "OLED";

static i2c_port_t oled_i2c_num = I2C_NUM_0;
static volatile bool oled_initialized = false;

// Команды SSD1306
#define OLED_CMD_DISPLAY_OFF        0xAE
#define OLED_CMD_DISPLAY_ON         0xAF
#define OLED_CMD_SET_DISPLAY_CLOCK  0xD5
#define OLED_CMD_SET_MULTIPLEX      0xA8
#define OLED_CMD_SET_DISPLAY_OFFSET 0xD3
#define OLED_CMD_SET_START_LINE     0x40
#define OLED_CMD_CHARGE_PUMP        0x8D
#define OLED_CMD_SET_MEMORY_MODE    0x20
#define OLED_CMD_SET_COM_PINS       0xDA
#define OLED_CMD_SET_CONTRAST       0x81
#define OLED_CMD_SET_PRECHARGE      0xD9
#define OLED_CMD_SET_VCOM_DETECT    0xDB
#define OLED_CMD_DISPLAY_ALL_ON     0xA4
#define OLED_CMD_DISPLAY_NORMAL     0xA6

// ============================================
// ФРЕЙМБУФЕР: 8 страниц по 128 байт (128x64)
// ============================================
static uint8_t s_fb[8][128];
static bool    s_fb_dirty[8];
static portMUX_TYPE s_fb_mux = portMUX_INITIALIZER_UNLOCKED;

// FIX: мьютекс уровня API — сериализует все публичные вызовы OLED
// между задачами status_update и channel_mgr.
static SemaphoreHandle_t s_api_mutex = NULL;

// Самодиагностика шины
#define OLED_FAIL_LIMIT        3      // ошибок I2C подряд до «падения» экрана
#define OLED_REINIT_PERIOD_MS  5000   // не чаще раза в 5 с
static int        s_consec_fail = 0;
static TickType_t s_last_reinit_tick = 0;

static bool oled_ensure_ready(void);
static void oled_flush_locked(void);   // FIX: выгрузка фреймбуфера без захвата API-мьютекса

// ============================================
// НИЗКОУРОВНЕВАЯ ЗАПИСЬ: одна транзакция = START + ADDR + байты + STOP
// (в старой версии на каждый байт создавалась отдельная транзакция)
// ============================================
static esp_err_t oled_bus_write(const uint8_t *bytes, size_t len) {
    if (i2c_mutex) xSemaphoreTake(i2c_mutex, portMAX_DELAY);

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (OLED_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    if (len > 0) {
        i2c_master_write(cmd, bytes, len, true);
    }
    i2c_master_stop(cmd);
    esp_err_t err = i2c_master_cmd_begin(oled_i2c_num, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);

    if (i2c_mutex) xSemaphoreGive(i2c_mutex);
    return err;
}

// Учёт ошибок: после N подряд неудач экран считается «упавшим»
// и будет автоматически переинициализирован при следующей отрисовке.
static void oled_note_err(esp_err_t err) {
    if (err == ESP_OK) {
        s_consec_fail = 0;
        return;
    }
    s_consec_fail++;
    if (s_consec_fail >= OLED_FAIL_LIMIT && oled_initialized) {
        oled_initialized = false;
        s_consec_fail = 0;
        ESP_LOGW(TAG, "Ошибки I2C подряд — экран будет переинициализирован");
    }
}

// ============================================
// ИНИЦИАЛИЗАЦИЯ SSD1306 ОДНОЙ ТРАНЗАКЦИЕЙ
// (набор команд тот же, что и раньше, проверен на железе)
// ============================================
static const uint8_t s_init_cmds[] = {
    0x00,                        // control byte: дальше идут команды
    OLED_CMD_DISPLAY_OFF,        // 0xAE
    OLED_CMD_SET_DISPLAY_CLOCK,  0x80,
    OLED_CMD_SET_MULTIPLEX,      0x3F,
    OLED_CMD_SET_DISPLAY_OFFSET, 0x00,
    OLED_CMD_SET_START_LINE,
    OLED_CMD_CHARGE_PUMP,        0x14,
    OLED_CMD_SET_MEMORY_MODE,    0x00,
    OLED_CMD_SET_COM_PINS,       0x12,
    OLED_CMD_SET_CONTRAST,       0xCF,
    OLED_CMD_SET_PRECHARGE,      0xF1,
    OLED_CMD_SET_VCOM_DETECT,    0x40,
    OLED_CMD_DISPLAY_ALL_ON,     // 0xA4 — показывать содержимое RAM
    OLED_CMD_DISPLAY_NORMAL,     // 0xA6 — не инверсия
    OLED_CMD_DISPLAY_ON,         // 0xAF
    0xA1, 0xC8                   // сегментный/командный ремапы
};

static bool oled_hw_init(void) {
    // Проверка присутствия: только адрес устройства (как раньше)
    esp_err_t err = oled_bus_write(NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "OLED не отвечает на 0x%02X (%s)", OLED_I2C_ADDR, esp_err_to_name(err));
        return false;
    }

    err = oled_bus_write(s_init_cmds, sizeof(s_init_cmds));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Ошибка инициализации OLED: %s", esp_err_to_name(err));
        return false;
    }
    s_consec_fail = 0;
    return true;
}

// Экран готов? Если нет — пытаемся переинициализировать (не чаще 5 с).
// ВАЖНО: вызывается ТОЛЬКО под s_api_mutex.
static bool oled_ensure_ready(void) {
    if (oled_initialized) return true;

    TickType_t now = xTaskGetTickCount();
    if (s_last_reinit_tick != 0 &&
        (now - s_last_reinit_tick) < pdMS_TO_TICKS(OLED_REINIT_PERIOD_MS)) {
        return false;   // рано — только что была неудачная попытка
    }
    s_last_reinit_tick = now;

    if (!oled_hw_init()) return false;

    oled_initialized = true;
    // помечаем все страницы изменёнными — восстановим последний кадр
    taskENTER_CRITICAL(&s_fb_mux);
    for (int p = 0; p < 8; p++) s_fb_dirty[p] = true;
    taskEXIT_CRITICAL(&s_fb_mux);
    oled_flush_locked();
    ESP_LOGI(TAG, "OLED переинициализирован, изображение восстановлено");
    return true;
}

// ============================================
// ЗАПИСЬ ОДНОЙ СТРАНИЦЫ КАДРА — ПРАВИЛЬНЫЙ ПРОТОКОЛ SSD1306.
//
// Один вызов шины (атомарно под i2c_mutex) из двух сегментов:
//   Sr → 0x78 + 0x00 + [0xB0|p, 0x00, 0x10]  — КОМАНДЫ (курсор)
//   Sr → 0x78 + 0x40 + [128 байт кадра]      — ДАННЫЕ (пиксели)
// Ключевое отличие от сломанной версии: сегмент данных начинается с
// СОБСТВЕННОГО управляющего байта 0x40 после REPEATED START — только
// так SSD1306 переключается из режима команд в режим данных.
// ============================================
static esp_err_t oled_page_write(int page, const uint8_t *pixels) {
    esp_err_t err;

    if (i2c_mutex) xSemaphoreTake(i2c_mutex, portMAX_DELAY);

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();

    // Сегмент 1: команды установки курсора (Co=0, D/C=0)
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (OLED_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, 0x00, true);          // дальше — только команды
    uint8_t cursor[3] = { (uint8_t)(0xB0 | page), 0x00, 0x10 };
    i2c_master_write(cmd, cursor, sizeof(cursor), true);

    // Сегмент 2: REPEATED START + данные кадра (Co=0, D/C=1)
    i2c_master_start(cmd);                           // Sr — новый управляющий байт
    i2c_master_write_byte(cmd, (OLED_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, 0x40, true);          // дальше — только данные
    i2c_master_write(cmd, pixels, 128, true);

    i2c_master_stop(cmd);
    err = i2c_master_cmd_begin(oled_i2c_num, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);

    if (i2c_mutex) xSemaphoreGive(i2c_mutex);
    return err;
}

// ============================================
// ВЫГРУЗКА ФРЕЙМБУФЕРА: максимум 8 шинных операций на весь кадр
// FIX: внутренняя версия БЕЗ захвата s_api_mutex — вызывается только
// когда мьютекс уже взят (из публичных функций), иначе был бы дедлок.
// ============================================
static void oled_flush_locked(void) {
    uint8_t page_buf[128];

    for (int p = 0; p < 8; p++) {
        taskENTER_CRITICAL(&s_fb_mux);
        if (!s_fb_dirty[p]) {
            taskEXIT_CRITICAL(&s_fb_mux);
            continue;
        }
        memcpy(page_buf, s_fb[p], 128);
        s_fb_dirty[p] = false;
        taskEXIT_CRITICAL(&s_fb_mux);

        esp_err_t err = oled_page_write(p, page_buf);
        if (err != ESP_OK) {
            // страница не записана — оставляем её «грязной» для повтора
            taskENTER_CRITICAL(&s_fb_mux);
            s_fb_dirty[p] = true;
            taskEXIT_CRITICAL(&s_fb_mux);
            oled_note_err(err);
        } else {
            s_consec_fail = 0;
        }
    }
}

void oled_flush(void) {
    if (s_api_mutex) xSemaphoreTake(s_api_mutex, portMAX_DELAY);
    if (oled_ensure_ready()) {
        oled_flush_locked();
    }
    if (s_api_mutex) xSemaphoreGive(s_api_mutex);
}

// Очистка фреймбуфера БЕЗ выгрузки на экран (для составных кадров)
static void oled_fb_clear(void) {
    taskENTER_CRITICAL(&s_fb_mux);
    memset(s_fb, 0, sizeof(s_fb));
    for (int p = 0; p < 8; p++) s_fb_dirty[p] = true;
    taskEXIT_CRITICAL(&s_fb_mux);
}

// ============================================
// 5x7 ШРИФТ (только заглавные + цифры + символы)
// ============================================
static const uint8_t font5x7[][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00},
    {0x00, 0x00, 0x5F, 0x00, 0x00},
    {0x00, 0x07, 0x00, 0x07, 0x00},
    {0x14, 0x7F, 0x14, 0x7F, 0x14},
    {0x24, 0x2A, 0x7F, 0x2A, 0x12},
    {0x23, 0x13, 0x08, 0x64, 0x62},
    {0x36, 0x49, 0x55, 0x22, 0x50},
    {0x00, 0x05, 0x03, 0x00, 0x00},
    {0x00, 0x1C, 0x22, 0x41, 0x00},
    {0x00, 0x41, 0x22, 0x1C, 0x00},
    {0x08, 0x2A, 0x1C, 0x2A, 0x08},
    {0x08, 0x08, 0x3E, 0x08, 0x08},
    {0x00, 0x50, 0x30, 0x00, 0x00},
    {0x08, 0x08, 0x08, 0x08, 0x08},
    {0x00, 0x30, 0x30, 0x00, 0x00},
    {0x20, 0x10, 0x08, 0x04, 0x02},
    {0x3E, 0x51, 0x49, 0x45, 0x3E},
    {0x00, 0x42, 0x7F, 0x40, 0x00},
    {0x42, 0x61, 0x51, 0x49, 0x46},
    {0x21, 0x41, 0x45, 0x4B, 0x31},
    {0x18, 0x14, 0x12, 0x7F, 0x10},
    {0x27, 0x45, 0x45, 0x45, 0x39},
    {0x3C, 0x4A, 0x49, 0x49, 0x30},
    {0x01, 0x71, 0x09, 0x05, 0x03},
    {0x36, 0x49, 0x49, 0x49, 0x36},
    {0x06, 0x49, 0x49, 0x29, 0x1E},
    {0x00, 0x36, 0x36, 0x00, 0x00},
    {0x00, 0x56, 0x36, 0x00, 0x00},
    {0x08, 0x14, 0x22, 0x41, 0x00},
    {0x14, 0x14, 0x14, 0x14, 0x14},
    {0x00, 0x41, 0x22, 0x14, 0x08},
    {0x02, 0x01, 0x51, 0x09, 0x06},
    {0x32, 0x49, 0x79, 0x41, 0x3E},
    {0x7E, 0x11, 0x11, 0x11, 0x7E},
    {0x7F, 0x49, 0x49, 0x49, 0x36},
    {0x3E, 0x41, 0x41, 0x41, 0x22},
    {0x7F, 0x41, 0x41, 0x22, 0x1C},
    {0x7F, 0x49, 0x49, 0x49, 0x41},
    {0x7F, 0x09, 0x09, 0x09, 0x01},
    {0x3E, 0x41, 0x49, 0x49, 0x7A},
    {0x7F, 0x08, 0x08, 0x08, 0x7F},
    {0x00, 0x41, 0x7F, 0x41, 0x00},
    {0x20, 0x40, 0x41, 0x3F, 0x01},
    {0x7F, 0x08, 0x14, 0x22, 0x41},
    {0x7F, 0x40, 0x40, 0x40, 0x40},
    {0x7F, 0x02, 0x04, 0x02, 0x7F},
    {0x7F, 0x04, 0x08, 0x10, 0x7F},
    {0x3E, 0x41, 0x41, 0x41, 0x3E},
    {0x7F, 0x09, 0x09, 0x09, 0x06},
    {0x3E, 0x41, 0x51, 0x21, 0x5E},
    {0x7F, 0x09, 0x19, 0x29, 0x46},
    {0x46, 0x49, 0x49, 0x49, 0x31},
    {0x01, 0x01, 0x7F, 0x01, 0x01},
    {0x3F, 0x40, 0x40, 0x40, 0x3F},
    {0x1F, 0x20, 0x40, 0x20, 0x1F},
    {0x7F, 0x20, 0x18, 0x20, 0x7F},
    {0x63, 0x14, 0x08, 0x14, 0x63},
    {0x03, 0x04, 0x78, 0x04, 0x03},
    {0x61, 0x51, 0x49, 0x45, 0x43}
};

// Рисование символа — в ФРЕЙМБУФЕР, шина не трогается
static void oled_draw_char(uint8_t x, uint8_t y, char c) {
    if (x > 120 || y > 7) return;

    uint8_t idx = (uint8_t)c - 32;
    if (idx > 58) return; // нет строчных букв, используем только заглавные

    const uint8_t *glyph = font5x7[idx];

    taskENTER_CRITICAL(&s_fb_mux);
    for (int i = 0; i < 5; i++) {
        s_fb[y][x + i] = glyph[i];
    }
    s_fb_dirty[y] = true;
    taskEXIT_CRITICAL(&s_fb_mux);
}

static void oled_draw_string(uint8_t x, uint8_t y, const char* str) {
    if (!str) return;
    while (*str && x < 120) {
        if (*str >= 32 && *str <= 126) {
            // Если строчная — преобразуем в заглавную, чтобы отобразилась
            char upper = (*str >= 'a' && *str <= 'z') ? (*str - 32) : *str;
            oled_draw_char(x, y, upper);
            x += 6;
        }
        str++;
    }
}

// ============================================
// ПУБЛИЧНЫЙ API — весь под s_api_mutex
// ============================================

void oled_init(i2c_port_t i2c_num) {
    // FIX: создаём API-мьютекс ДО любых операций с экраном
    if (s_api_mutex == NULL) {
        s_api_mutex = xSemaphoreCreateMutex();
    }

    oled_i2c_num = i2c_num;
    oled_initialized = false;
    s_consec_fail = 0;
    s_last_reinit_tick = 0;   // разрешаем попытку сразу
    ESP_LOGI(TAG, "Инициализация OLED на 0x%02X...", OLED_I2C_ADDR);

    // Готовим стартовый кадр в фреймбуфере, затем одна выгрузка
    oled_fb_clear();
    oled_draw_string(0, 0, "DM4 READY!");
    oled_draw_string(0, 3, "WAIT FOR IP...");

    if (s_api_mutex) xSemaphoreTake(s_api_mutex, portMAX_DELAY);
    bool ok = oled_ensure_ready();
    if (s_api_mutex) xSemaphoreGive(s_api_mutex);

    if (!ok) {
        // Экран сейчас не отвечает — не «умираем» навсегда:
        // повтор будет сделан автоматически при следующей отрисовке
        ESP_LOGW(TAG, "OLED сейчас недоступен, попытка будет повторена автоматически");
        return;
    }
    ESP_LOGI(TAG, "OLED готов");
}

void oled_reinit(void) {
    if (s_api_mutex == NULL) {
        s_api_mutex = xSemaphoreCreateMutex();
    }
    if (s_api_mutex) xSemaphoreTake(s_api_mutex, portMAX_DELAY);
    oled_initialized = false;
    s_last_reinit_tick = 0;   // форсируем немедленную попытку
    s_consec_fail = 0;
    oled_ensure_ready();
    if (s_api_mutex) xSemaphoreGive(s_api_mutex);
}

void oled_clear(void) {
    if (s_api_mutex == NULL) return;   // экран ещё не инициализирован
    if (s_api_mutex) xSemaphoreTake(s_api_mutex, portMAX_DELAY);
    oled_fb_clear();
    oled_flush_locked();
    if (s_api_mutex) xSemaphoreGive(s_api_mutex);
}

// ============================================
// ПОКАЗ IP + ОШИБОК (Fix39 — постоянный главный экран)
//
// Макет 128x64 (8 страниц по 8 пикселей, шрифт 5x7):
//   строка 0: "DM4 CONTROLLER"
//   строка 2: "ETHERNET:" / "WIFI:" / "NO CONNECTION"
//   строка 3: IP-адрес активного интерфейса (Ethernet приоритетнее)
//   строка 5: "OK" или "ERR: <источники>" (RS485 / MQTT / TIME)
//
// Экран рисуется ПОСТОЯННО (экран яркости Fix39 удалён — яркость
// и так видна в интерфейсе и в Home Assistant).
// Перерисовка только при фактическом изменении содержимого (без мерцания).
// ============================================
void oled_show_ip(const char* wifi_ip, const char* eth_ip, const char* err_line) {
    if (s_api_mutex == NULL) return;
    if (s_api_mutex) xSemaphoreTake(s_api_mutex, portMAX_DELAY);

    static char last_wifi[16] = "";
    static char last_eth[16]  = "";
    static char last_err[24]  = "x";   // "x" — чтобы первый кадр гарантированно нарисовался
    static int  last_type = -1; // 0=eth, 1=wifi, 2=none

    int current_type;
    if (eth_ip && strlen(eth_ip) > 0) {
        current_type = 0;
    } else if (wifi_ip && strlen(wifi_ip) > 0) {
        current_type = 1;
    } else {
        current_type = 2;
    }

    char errbuf[24];
    if (err_line && err_line[0]) {
        snprintf(errbuf, sizeof(errbuf), "ERR: %.18s", err_line);
    } else {
        snprintf(errbuf, sizeof(errbuf), "OK");
    }

    bool changed = false;
    if (current_type != last_type) changed = true;
    if (current_type == 0 && strcmp(eth_ip, last_eth) != 0) changed = true;
    if (current_type == 1 && strcmp(wifi_ip, last_wifi) != 0) changed = true;
    if (strcmp(errbuf, last_err) != 0) changed = true;

    if (!changed) {
        if (s_api_mutex) xSemaphoreGive(s_api_mutex);
        return;
    }

    oled_fb_clear();
    oled_draw_string(0, 0, "DM4 CONTROLLER");

    if (current_type == 0) {
        oled_draw_string(0, 2, "ETHERNET:");
        oled_draw_string(0, 3, eth_ip);
        strncpy(last_eth, eth_ip, sizeof(last_eth) - 1);
        last_eth[sizeof(last_eth) - 1] = '\0';
    } else if (current_type == 1) {
        oled_draw_string(0, 2, "WIFI:");
        oled_draw_string(0, 3, wifi_ip);
        strncpy(last_wifi, wifi_ip, sizeof(last_wifi) - 1);
        last_wifi[sizeof(last_wifi) - 1] = '\0';
    } else {
        oled_draw_string(0, 2, "NO CONNECTION");
    }

    // Fix39: нижняя строка — наличие ошибок (RS485/MQTT/TIME) или "OK"
    oled_draw_string(0, 5, errbuf);
    strncpy(last_err, errbuf, sizeof(last_err) - 1);
    last_err[sizeof(last_err) - 1] = '\0';

    last_type = current_type;
    oled_flush_locked();
    if (s_api_mutex) xSemaphoreGive(s_api_mutex);
}

// ============================================
// СТАТУС
// ============================================
void oled_show_status(const char* line1, const char* line2, const char* line3, const char* line4) {
    if (s_api_mutex == NULL) return;
    if (s_api_mutex) xSemaphoreTake(s_api_mutex, portMAX_DELAY);
    oled_fb_clear();
    if (line1) oled_draw_string(0, 0, line1);
    if (line2) oled_draw_string(0, 2, line2);
    if (line3) oled_draw_string(0, 4, line3);
    if (line4) oled_draw_string(0, 6, line4);
    oled_flush_locked();
    if (s_api_mutex) xSemaphoreGive(s_api_mutex);
}

// ============================================
// СООБЩЕНИЕ
// ============================================
void oled_show_message(const char* msg) {
    if (s_api_mutex == NULL) return;
    if (s_api_mutex) xSemaphoreTake(s_api_mutex, portMAX_DELAY);
    oled_fb_clear();
    oled_draw_string(0, 3, msg);
    oled_flush_locked();
    if (s_api_mutex) xSemaphoreGive(s_api_mutex);
}
