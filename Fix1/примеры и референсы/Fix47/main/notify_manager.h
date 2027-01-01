// ============================================
// notify_manager.h — Fix43: оповещения в Telegram
//
// Контроллер сам отправляет сообщения в Telegram-бот при выполнении
// условий: «если значение объекта / датчика / кнопки такое-то —
// отправить такой-то текст».
//
// Настройки (вкладка «Оповещения», NVS namespace "ntf"):
//   - включено/выключено;
//   - Bot Token (у @BotFather);
//   - Chat ID (у @userinfobot; отрицательный — для групп).
//
// Правила (до NTF_MAX_RULES, хранятся одним JSON в NVS):
//   источник: аналоговый вход AIN, датчик 1-Wire DS18B20,
//             кнопка/сухой контакт BTN, сетевой объект (LAN);
//   условие:  больше / меньше / равно (± гистерезис);
//             для кнопки: «нажата» / «отпущена»;
//   текст сообщения (до NTF_TEXT_MAX символов);
//   повтор, мин: 0 — однократно при появлении условия,
//                N — отправлять повторно каждые N минут, ПОКА условие
//                выполняется.
//
// Механика: задача оценки раз в 1 с читает источники (аналоговые входы —
// инженерные значения, температуры DS18B20, состояние кнопок, значения
// сетевых объектов локальной сети); при появлении условия (граница
// false->true) или очередном повторе текст кладётся в очередь отправки.
// Отдельная задача-отправитель делает HTTPS POST на
// api.telegram.org/bot<token>/sendMessage (TLS c вшитым в ESP32
// комплектом корневых сертификатов). Результат последней отправки
// виден во вкладке «Оповещения» и в Log.
//
// Fix47: (1) при ошибке сети выполняется точная TLS-проба api.telegram.org
// с захватом причины отказа (esp-tls/mbedtls/errno) — вердикт показывается
// в статусе отправки и по кнопке «Диагностика сети»; (2) настройка
// «Не проверять SSL-сертификат» (обход перехвата TLS на роутере/у
// провайдера); (3) токен и Chat ID чистятся от пробелов/переносов при
// сохранении, Chat ID проверяется на число; (4) одна автоматическая
// повторная попытка при сетевом сбое.
//
// Оценка условий продолжается и без сети; при ошибке отправки попытка
// повторяется не чаще раза в минуту (защита от заваливания TLS-рукопо-
// жатиями при обрыве интернета).
// ============================================

#ifndef NOTIFY_MANAGER_H
#define NOTIFY_MANAGER_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "webserver.h"   // dm4_status_t

#ifdef __cplusplus
extern "C" {
#endif

#define NTF_MAX_RULES 10
#define NTF_TEXT_MAX  160       // текст сообщения, символов
#define NTF_TOKEN_MAX 64        // бот-токен, символов
#define NTF_CHAT_MAX  24        // chat id, символов

// Источник значения правила
typedef enum {
    NTF_SRC_AIN = 0,     // аналоговый вход (инженерные единицы В/мА/кОм)
    NTF_SRC_OW  = 1,     // датчик DS18B20, °C
    NTF_SRC_BTN = 2,     // кнопка / сухой контакт BTN1..4
    NTF_SRC_NET = 3      // сетевой/локальный объект (net_sync)
} ntf_src_t;

// Условие; для NTF_SRC_BTN: 0 = «нажата», 1 = «отпущена»
typedef enum {
    NTF_COND_GREATER = 0,
    NTF_COND_LESS    = 1,
    NTF_COND_EQUAL   = 2   // |value - thr| <= hys
} ntf_cond_t;

// Одно правило оповещения
typedef struct {
    bool     enabled;
    uint8_t  src;              // ntf_src_t
    uint8_t  idx;              // AIN 0..3 / BTN 0..3
    uint8_t  bus;              // 1-Wire шина 0..3
    uint8_t  dev;              // 1-Wire датчик на шине 0..3
    char     net_id[84];       // ID сетевого объекта (net_sync)
    uint8_t  cond;             // ntf_cond_t
    float    thr;              // порог
    float    hys;              // гистерезис для «равно»
    uint16_t repeat_min;       // 0 = однократно; N = повтор каждые N мин
    char     text[NTF_TEXT_MAX];
} ntf_rule_t;

// Инициализация: загрузка конфига/правил из NVS, запуск задач.
// Вызвать из app_main (после net_sync_init — нужны сетевые объекты).
void notify_manager_init(dm4_status_t *status);

// --- Конфиг ---
// Fix47: no_verify — «Не проверять SSL-сертификат»; set_config возвращает
// false, если Chat ID не число (настройки НЕ сохраняются).
bool notify_manager_get_config(bool *en, char *tok, size_t tok_len,
                               char *cid, size_t cid_len, bool *no_verify);
bool notify_manager_set_config(bool en, const char *tok, const char *cid,
                               bool no_verify);

// --- Правила (сохраняются целиком, 0..NTF_MAX_RULES) ---
int  notify_manager_rule_count(void);
bool notify_manager_get_rule(int i, ntf_rule_t *out);
bool notify_manager_set_rules(const ntf_rule_t *rules, int count);

// Условие правила выполняется прямо сейчас (бейдж в интерфейсе).
bool notify_manager_rule_active(int i);

// Отправить тестовое сообщение (кладётся в очередь; false — выключено
// или не заданы токен/Chat ID).
bool notify_manager_send_test(void);

// Последняя попытка отправки (для строки статуса в интерфейсе).
void notify_manager_get_last(bool *valid, bool *ok, int *http,
                             char *out, size_t out_len);

// Fix46: диагностика достижимости api.telegram.org — DNS, TCP-443,
// время устройства и память. Ничего не отправляет; текст готов для
// показа (кнопка «Диагностика сети» и /api/notify/diag).
void notify_manager_net_diag(char *out, size_t out_len);

#ifdef __cplusplus
}
#endif
#endif // NOTIFY_MANAGER_H
