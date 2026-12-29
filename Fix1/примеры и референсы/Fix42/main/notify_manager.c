// ============================================
// notify_manager.c — Fix43: оповещения в Telegram (см. notify_manager.h)
// ============================================

#include "notify_manager.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"      // Fix46: esp_get_free_heap_size (диагностика)
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "esp_tls.h"          // Fix47: точная TLS-проба с захватом причины ошибки
#include "mbedtls/net_sockets.h"  // Fix47: MBEDTLS_ERR_NET_CONN_RESET
#include "lwip/netdb.h"      // Fix46: getaddrinfo (диагностика DNS)
#include "lwip/sockets.h"    // Fix46: TCP-проба 443 (диагностика)
#include "nvs.h"
#include "cJSON.h"
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <time.h>

#include "analog_input.h"
#include "button_manager.h"
#include "onewire_manager.h"
#include "net_sync.h"
#include "mqtt_manager.h"

#define TAG "NTF"

#define NTF_NVS_NAMESPACE "ntf"
#define NTF_EVAL_PERIOD_MS 1000
#define NTF_RETRY_S        60     // не чаще раза в минуту при ошибках
#define NTF_QUEUE_LEN      4

// структура сообщения в очереди отправки (уже готовый текст)
typedef struct {
    char text[NTF_TEXT_MAX + 48];
} ntf_msg_t;

// --- конфиг ---
static bool s_en = false;
static char s_tok[NTF_TOKEN_MAX] = "";
static char s_cid[NTF_CHAT_MAX]  = "";
static bool s_no_verify = false;   // Fix47: не проверять SSL-сертификат (обход перехвата TLS)

// --- правила + их живое состояние ---
static ntf_rule_t s_rules[NTF_MAX_RULES];
static int        s_count = 0;
static bool       s_active[NTF_MAX_RULES];
static uint32_t   s_last_attempt_s[NTF_MAX_RULES];   // последняя ПОПЫТКА отправки
static uint32_t   s_last_fire_s[NTF_MAX_RULES];      // последняя отправленная сработка

static dm4_status_t *s_status = NULL;
static SemaphoreHandle_t s_lock = NULL;
static QueueHandle_t s_queue = NULL;

// последний результат отправки
static bool     s_last_valid = false;
static bool     s_last_ok = false;
static int      s_last_http = 0;
static char     s_last_status[256] = "";   // Fix47: длиннее — помещается вердикт TLS-пробы

static uint32_t uptime_s(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000000LL);
}

// =============================================
// NVS
// =============================================
static void nvs_save_config(void)
{
    nvs_handle_t h;
    if (nvs_open(NTF_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "en", s_en ? 1 : 0);
    nvs_set_str(h, "tok", s_tok);
    nvs_set_str(h, "cid", s_cid);
    nvs_set_u8(h, "nv", s_no_verify ? 1 : 0);   // Fix47: без проверки сертификата
    nvs_commit(h);
    nvs_close(h);
}

static void nvs_save_rules(void)
{
    nvs_handle_t h;
    if (nvs_open(NTF_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return;

    cJSON *arr = cJSON_CreateArray();
    if (arr) {
        for (int i = 0; i < s_count; i++) {
            cJSON *r = cJSON_CreateObject();
            if (!r) break;
            cJSON_AddBoolToObject(r, "enabled", s_rules[i].enabled);
            cJSON_AddNumberToObject(r, "src", s_rules[i].src);
            cJSON_AddNumberToObject(r, "idx", s_rules[i].idx);
            cJSON_AddNumberToObject(r, "bus", s_rules[i].bus);
            cJSON_AddNumberToObject(r, "dev", s_rules[i].dev);
            cJSON_AddStringToObject(r, "net_id", s_rules[i].net_id);
            cJSON_AddNumberToObject(r, "cond", s_rules[i].cond);
            cJSON_AddNumberToObject(r, "thr", (double)s_rules[i].thr);
            cJSON_AddNumberToObject(r, "hys", (double)s_rules[i].hys);
            cJSON_AddNumberToObject(r, "repeat_min", s_rules[i].repeat_min);
            cJSON_AddStringToObject(r, "text", s_rules[i].text);
            cJSON_AddItemToArray(arr, r);
        }
        char *out = cJSON_PrintUnformatted(arr);
        cJSON_Delete(arr);
        if (out) {
            nvs_set_str(h, "rules", out);
            free(out);
        }
    }
    nvs_commit(h);
    nvs_close(h);
}

static void nvs_load_all(void)
{
    nvs_handle_t h;
    if (nvs_open(NTF_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) return;

    uint8_t en = 0;
    if (nvs_get_u8(h, "en", &en) == ESP_OK) s_en = (en != 0);

    size_t len = sizeof(s_tok);
    if (nvs_get_str(h, "tok", s_tok, &len) != ESP_OK) s_tok[0] = '\0';
    len = sizeof(s_cid);
    if (nvs_get_str(h, "cid", s_cid, &len) != ESP_OK) s_cid[0] = '\0';

    uint8_t nv = 0;
    if (nvs_get_u8(h, "nv", &nv) == ESP_OK) s_no_verify = (nv != 0);   // Fix47

    char *buf = NULL;
    size_t blen = 0;
    if (nvs_get_str(h, "rules", NULL, &blen) == ESP_OK && blen > 1) {
        buf = malloc(blen);
        if (buf && nvs_get_str(h, "rules", buf, &blen) == ESP_OK) {
            cJSON *arr = cJSON_Parse(buf);
            if (arr && cJSON_IsArray(arr)) {
                int n = cJSON_GetArraySize(arr);
                if (n > NTF_MAX_RULES) n = NTF_MAX_RULES;
                s_count = 0;
                memset(s_active, 0, sizeof(s_active));
                cJSON *it = NULL;
                cJSON_ArrayForEach(it, arr) {
                    if (!cJSON_IsObject(it) || s_count >= n) break;
                    ntf_rule_t *r = &s_rules[s_count];
                    memset(r, 0, sizeof(*r));
                    cJSON *f;
                    f = cJSON_GetObjectItem(it, "enabled");    if (f && cJSON_IsBool(f))   r->enabled = cJSON_IsTrue(f);
                    f = cJSON_GetObjectItem(it, "src");        if (f && cJSON_IsNumber(f)) r->src = (uint8_t)f->valueint;
                    f = cJSON_GetObjectItem(it, "idx");        if (f && cJSON_IsNumber(f)) r->idx = (uint8_t)f->valueint;
                    f = cJSON_GetObjectItem(it, "bus");        if (f && cJSON_IsNumber(f)) r->bus = (uint8_t)f->valueint;
                    f = cJSON_GetObjectItem(it, "dev");        if (f && cJSON_IsNumber(f)) r->dev = (uint8_t)f->valueint;
                    f = cJSON_GetObjectItem(it, "net_id");     if (f && cJSON_IsString(f) && f->valuestring) {
                                                                   strncpy(r->net_id, f->valuestring, sizeof(r->net_id) - 1);
                                                               }
                    f = cJSON_GetObjectItem(it, "cond");       if (f && cJSON_IsNumber(f)) r->cond = (uint8_t)f->valueint;
                    f = cJSON_GetObjectItem(it, "thr");        if (f && cJSON_IsNumber(f)) r->thr = (float)f->valuedouble;
                    f = cJSON_GetObjectItem(it, "hys");        if (f && cJSON_IsNumber(f)) r->hys = (float)f->valuedouble;
                    f = cJSON_GetObjectItem(it, "repeat_min"); if (f && cJSON_IsNumber(f)) r->repeat_min = (uint16_t)f->valueint;
                    f = cJSON_GetObjectItem(it, "text");       if (f && cJSON_IsString(f) && f->valuestring) {
                                                                   strncpy(r->text, f->valuestring, sizeof(r->text) - 1);
                                                               }
                    if (r->hys <= 0.0f) r->hys = 0.2f;
                    s_count++;
                }
            }
            if (arr) cJSON_Delete(arr);
        }
        if (buf) free(buf);
    }
    nvs_close(h);
}

// =============================================
// Отправка в Telegram (задача-отправитель)
// =============================================
static void ntf_set_last(bool ok, int http, const char *msg)
{
    s_last_valid = true;
    s_last_ok = ok;
    s_last_http = http;
    snprintf(s_last_status, sizeof(s_last_status), "%s", msg);
}

// =========================================================
// Fix47: вспомогательные функции настроек и точной диагностики TLS.
// =========================================================

// убрать пробелы/табуляции/переводы строк по краям (частая ошибка при
// вставке токена из мессенджера/файла)
static void ntf_trim_inplace(char *s)
{
    if (!s || !*s) return;
    char *p = s;
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    size_t len = strlen(p);
    if (p != s) memmove(s, p, len + 1);
    while (len && (s[len - 1] == ' ' || s[len - 1] == '\t' ||
                   s[len - 1] == '\r' || s[len - 1] == '\n')) {
        s[--len] = '\0';
    }
}

// Chat ID должен быть числом (для групп — со знаком минус)
static bool ntf_chat_valid(const char *s)
{
    if (!s || !*s) return false;
    size_t i = (s[0] == '-') ? 1 : 0;
    if (!s[i]) return false;
    for (; s[i]; i++) {
        if (s[i] < '0' || s[i] > '9') return false;
    }
    return true;
}

// человекочитаемая причина по кодам esp-tls / mbedtls / errno.
// esp-tls захватывает -ret (ПОЛОЖИТЕЛЬНЫЙ код mbedtls) — учитываем оба знака.
static void ntf_tls_reason(int esp_code, int mb_err, int eno, int cert_flags,
                           char *out, size_t out_len)
{
    if (cert_flags & MBEDTLS_X509_BADCERT_NOT_TRUSTED) {
        snprintf(out, out_len,
                 "TLS-рукопожатие: сертификат сервера ОТКЛОНЁН — не нашёл доверенный "
                 "корневой CA. Так бывает при перехвате/фильтрации HTTPS на роутере "
                 "(родительский контроль, «безопасный интернет») или у провайдера. "
                 "Как последнее средство включите «Не проверять SSL-сертификат»");
        return;
    }
    if (esp_code == ESP_ERR_MBEDTLS_SSL_HANDSHAKE_FAILED && mb_err) {
        int a = (mb_err < 0) ? -mb_err : mb_err;   // esp-tls кладёт -ret (положительный)
        if (a == (int)(-MBEDTLS_ERR_SSL_CONN_EOF) ||
            a == (int)(-MBEDTLS_ERR_SSL_PEER_CLOSE_NOTIFY)) {
            snprintf(out, out_len,
                     "TLS: соединение ЗАКРЫТО во время рукопожатия — типичный признак "
                     "фильтрации/блокировки HTTPS на пути к api.telegram.org (роутер/провайдер)");
            return;
        }
        if (a == (int)(-MBEDTLS_ERR_SSL_FATAL_ALERT_MESSAGE)) {
            snprintf(out, out_len,
                     "TLS: сервер/фильтр ответил фатальным alert — рукопожатие отклонено "
                     "(характерно для блокировки HTTPS)");
            return;
        }
        if (a == (int)(-MBEDTLS_ERR_SSL_TIMEOUT)) {
            snprintf(out, out_len, "TLS: таймаут рукопожатия — путь до Telegram крайне медленный или фильтруется");
            return;
        }
        if (a == (int)(-MBEDTLS_ERR_SSL_ALLOC_FAILED)) {
            snprintf(out, out_len, "TLS: не хватило памяти для рукопожатия — перезагрузите контроллер и повторите");
            return;
        }
        if (a == (int)(-MBEDTLS_ERR_X509_CERT_VERIFY_FAILED)) {
            snprintf(out, out_len,
                     "TLS: сертификат сервера не прошёл проверку — возможен перехват HTTPS "
                     "на роутере/у провайдера (см. «Не проверять SSL-сертификат»)");
            return;
        }
        if (a == (int)(-MBEDTLS_ERR_NET_CONN_RESET)) {
            snprintf(out, out_len, "TLS: TCP-соединение сброшено во время рукопожатия (фильтр/роутер)");
            return;
        }
        snprintf(out, out_len, "TLS: рукопожатие не удалось, код mbedtls %d (esp=0x%x)", mb_err, esp_code);
        return;
    }
    switch (esp_code) {
    case ESP_ERR_ESP_TLS_CONNECTION_TIMEOUT:
    case ESP_ERR_ESP_TLS_SERVER_HANDSHAKE_TIMEOUT:
        snprintf(out, out_len,
                 "TLS: таймаут рукопожатия — соединение установлено, но ответ не получен "
                 "(медленная сеть или фильтрация HTTPS)");
        return;
    case ESP_ERR_ESP_TLS_TCP_CLOSED_FIN:
        snprintf(out, out_len,
                 "TLS: соединение закрыто во время рукопожатия — типичный признак фильтрации HTTPS");
        return;
    case ESP_ERR_ESP_TLS_FAILED_CONNECT_TO_HOST:
        snprintf(out, out_len, "TLS-проба: TCP-соединение с api.telegram.org:443 не удалось (errno=%d %s)",
                 eno, eno ? strerror(eno) : "");
        return;
    case ESP_ERR_ESP_TLS_CANNOT_RESOLVE_HOSTNAME:
        snprintf(out, out_len, "TLS-проба: DNS перестал разрешать api.telegram.org");
        return;
    case ESP_ERR_ESP_TLS_CANNOT_CREATE_SOCKET:
        snprintf(out, out_len, "TLS-проба: не удалось создать сокет (не хватает ресурсов)");
        return;
    default:
        break;
    }
    if (eno) {
        snprintf(out, out_len, "TLS-проба: ошибка сети, errno=%d (%s)", eno, strerror(eno));
        return;
    }
    snprintf(out, out_len, "TLS: ошибка соединения (esp=0x%x, mbedtls=%d, errno=%d)", esp_code, mb_err, eno);
}

// Fix47: TLS-проба api.telegram.org:443 с захватом ТОЧНОЙ причины отказа.
// Ничего не отправляет; true — рукопожатие проходит, false — вердикт в out.
static bool ntf_tls_probe(char *out, size_t out_len)
{
    esp_tls_t *tls = esp_tls_init();
    if (!tls) {
        snprintf(out, out_len, "TLS-проба: не хватило памяти под TLS-контекст");
        return false;
    }
    esp_tls_cfg_t cfg = {
        .timeout_ms = 15000,
        .crt_bundle_attach = s_no_verify ? NULL : esp_crt_bundle_attach,
    };
    const char *host = "api.telegram.org";
    int ret = esp_tls_conn_new_sync(host, (int)strlen(host), 443, &cfg, tls);
    if (ret >= 0) {
        esp_tls_conn_destroy(tls);
        snprintf(out, out_len,
                 "TLS-рукопожатие ПРОХОДИТ%s — сеть, время и сертификаты в порядке; "
                 "сбой отправки был временным, повторите «Отправить тест»",
                 s_no_verify ? " (без проверки сертификата)" : "");
        return true;
    }
    esp_tls_error_handle_t eh = NULL;
    int esp_code = 0, mb = 0, fl = 0, eno = 0;
    if (esp_tls_get_error_handle(tls, &eh) == ESP_OK && eh) {
        esp_tls_get_and_clear_error_type(eh, ESP_TLS_ERR_TYPE_MBEDTLS, &mb);
        esp_tls_get_and_clear_error_type(eh, ESP_TLS_ERR_TYPE_MBEDTLS_CERT_FLAGS, &fl);
        esp_tls_get_and_clear_error_type(eh, ESP_TLS_ERR_TYPE_SYSTEM, &eno);
        esp_tls_get_and_clear_error_type(eh, ESP_TLS_ERR_TYPE_ESP, &esp_code);
    }
    esp_tls_conn_destroy(tls);
    ntf_tls_reason(esp_code, mb, eno, fl, out, out_len);
    ESP_LOGW(TAG, "TLS-проба: %s (esp=0x%x, mbedtls=%d, errno=%d, flags=0x%x)",
             out, esp_code, mb, eno, fl);
    return false;
}

// =========================================================
// Fix46: ДИАГНОСТИКА ДОСТИЖИМОСТИ api.telegram.org.
// Лестница: 1) DNS -> 2) TCP-443 -> 3) время -> 4) TLS-рукопожатие с
// ТОЧНОЙ причиной ошибки (esp-tls/mbedtls/errno).
// Ничего не отправляет — только проверки; текст готов для UI и Log.
// =========================================================
static void ntf_diag_run(char *out, size_t out_len)
{
    char ip[24] = "?";
    bool dns_ok = false, tcp_ok = false, time_ok = false;
    int  tcp_err = 0;

    // --- 1) DNS: разрешается ли имя ---
    struct addrinfo hints;
    struct addrinfo *res = NULL;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family   = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo("api.telegram.org", "443", &hints, &res) == 0 && res) {
        char *s = inet_ntoa(((struct sockaddr_in *)res->ai_addr)->sin_addr);
        if (s) snprintf(ip, sizeof(ip), "%s", s);
        dns_ok = true;
    }

    // --- 2) TCP: соединяется ли с 443 (неблокирующе, до 5 с) ---
    if (dns_ok && res) {
        int fd = lwip_socket(AF_INET, SOCK_STREAM, 0);
        if (fd >= 0) {
            int fl = lwip_fcntl(fd, F_GETFL, 0);
            if (fl >= 0) lwip_fcntl(fd, F_SETFL, fl | O_NONBLOCK);
            int rc = lwip_connect(fd, res->ai_addr, res->ai_addrlen);
            if (rc == 0) {
                tcp_ok = true;
            } else {
                fd_set wset;
                FD_ZERO(&wset);
                FD_SET(fd, &wset);
                struct timeval tv = { .tv_sec = 5, .tv_usec = 0 };
                if (lwip_select(fd + 1, NULL, &wset, NULL, &tv) > 0) {
                    socklen_t slen = sizeof(tcp_err);
                    lwip_getsockopt(fd, SOL_SOCKET, SO_ERROR, &tcp_err, &slen);
                    tcp_ok = (tcp_err == 0);
                } else {
                    tcp_err = -1;   // таймаут соединения
                }
            }
            lwip_close(fd);
        }
    }
    if (res) freeaddrinfo(res);

    // --- 3) время (для проверки TLS-сертификатов) ---
    time_t now = time(NULL);
    struct tm tmn;
    localtime_r(&now, &tmn);
    int year = tmn.tm_year + 1900;
    time_ok  = (year >= 2024);

    uint32_t heap_kb = (uint32_t)(esp_get_free_heap_size() / 1024);

    // --- итог: конкретная причина для пользователя ---
    if (!dns_ok) {
        snprintf(out, out_len,
                 "DNS не разрешает api.telegram.org — нет DNS-сервера или интернета "
                 "(роутер не раздаёт DNS / нет выхода в WAN). ОЗУ свободно %lu КБ",
                 (unsigned long)heap_kb);
    } else if (!tcp_ok) {
        snprintf(out, out_len,
                 "DNS ок (IP %s), но TCP-443 не соединяется%s — нет выхода в интернет "
                 "либо блокировка у роутера/провайдера. Проверьте на ПК той же сети, "
                 "открывается ли https://api.telegram.org. ОЗУ свободно %lu КБ",
                 ip, (tcp_err == -1 ? " (таймаут)" : ""), (unsigned long)heap_kb);
    } else if (!time_ok) {
        snprintf(out, out_len,
                 "DNS ок (%s), TCP-443 ок, но время устройства %02d.%02d.%04d — TLS "
                 "отклонит сертификат. Проверьте NTP и батарейку RTC DS3231. ОЗУ свободно %lu КБ",
                 ip, tmn.tm_mday, tmn.tm_mon + 1, year, (unsigned long)heap_kb);
    } else {
        // 4) Fix47: точная TLS-проба с захватом причины (esp-tls/mbedtls/errno)
        char tls_msg[224];
        bool tls_ok = ntf_tls_probe(tls_msg, sizeof(tls_msg));
        snprintf(out, out_len,
                 "DNS ок (%s), TCP-443 ок, время ок (%02d.%02d.%04d, ОЗУ свободно %lu КБ). %s",
                 ip, tmn.tm_mday, tmn.tm_mon + 1, year, (unsigned long)heap_kb, tls_msg);
    }
    ESP_LOGW(TAG, "Диагностика сети: %s", out);
}

// публичный доступ — кнопка «Диагностика сети» (POST /api/notify/diag)
void notify_manager_net_diag(char *out, size_t out_len)
{
    ntf_diag_run(out, out_len);
}

// HTTPS POST api.telegram.org/bot<token>/sendMessage {"chat_id":..,"text":..}
// возвращает 0 — доставлено (HTTP 200); != 0 — ошибка (http_code — ответ сервера).
// Fix46: resp_out — сырой ответ сервера (для разбора описания ошибки).
// Fix47: таймаут 20 с; проверка сертификата отключается настройкой;
// при сетевом сбое — одна автоматическая повторная попытка (переводы рукопожатия
// бывают разовыми, особенно при нестабильном интернете).
static int ntf_http_send(const char *text, int *http_code,
                         char *resp_out, size_t resp_len)
{
    *http_code = 0;
    if (!s_tok[0] || !s_cid[0]) return -1;

    char url[160];
    snprintf(url, sizeof(url), "https://api.telegram.org/bot%s/sendMessage", s_tok);

    cJSON *body = cJSON_CreateObject();
    if (!body) return -2;
    cJSON_AddStringToObject(body, "chat_id", s_cid);
    cJSON_AddStringToObject(body, "text", text);
    char *payload = cJSON_PrintUnformatted(body);
    cJSON_Delete(body);
    if (!payload) return -2;
    int plen = (int)strlen(payload);

    int rc = -4;
    for (int attempt = 0; attempt < 2; attempt++) {
        if (attempt) vTaskDelay(pdMS_TO_TICKS(800));   // пауза перед повтором

        esp_http_client_config_t cfg = {
            .url = url,
            .method = HTTP_METHOD_POST,
            .timeout_ms = 20000,      // Fix47: запас на медленную сеть (было 10 с)
            .buffer_size = 2048,
            .buffer_size_tx = 2048,
            // вшитый в IDF комплект корневых сертификатов (Mozilla CA bundle);
            // «Не проверять SSL-сертификат» отключает проверку (обход перехвата TLS)
            .crt_bundle_attach = s_no_verify ? NULL : esp_crt_bundle_attach,
        };

        esp_http_client_handle_t c = esp_http_client_init(&cfg);
        if (!c) {
            rc = -3;
            continue;
        }

        esp_http_client_set_header(c, "Content-Type", "application/json");
        esp_err_t err = esp_http_client_open(c, plen);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Соединение не установлено: %s", esp_err_to_name(err));
            esp_http_client_cleanup(c);
            rc = -4;   // сеть недоступна / DNS / TLS — будет повтор и точная диагностика
            continue;
        }
        esp_http_client_write(c, payload, plen);
        esp_http_client_fetch_headers(c);

        char resp[256] = {0};
        int total = 0;
        while (total < (int)sizeof(resp) - 1) {
            int r = esp_http_client_read(c, resp + total, sizeof(resp) - 1 - total);
            if (r <= 0) break;
            total += r;
        }

        int status = esp_http_client_get_status_code(c);
        esp_http_client_close(c);
        esp_http_client_cleanup(c);

        if (resp_out && resp_len) {
            snprintf(resp_out, resp_len, "%s", resp);
        }
        *http_code = status;
        rc = (status == 200) ? 0 : -5;
        break;   // HTTP-ответ получен — повтор не нужен
    }
    free(payload);
    return rc;
}

static void sender_task(void *pv)
{
    ntf_msg_t msg;
    while (1) {
        if (xQueueReceive(s_queue, &msg, portMAX_DELAY) != pdTRUE) continue;

        if (!s_en || !s_tok[0] || !s_cid[0]) {
            continue;   // выключили, пока сообщение ждало в очереди
        }

        int http = 0;
        char resp[256] = {0};
        int rc = ntf_http_send(msg.text, &http, resp, sizeof(resp));
        if (rc == 0) {
            ntf_set_last(true, http, "Telegram: HTTP 200, сообщение доставлено");
            ESP_LOGI(TAG, "Отправлено: %s", msg.text);
        } else if (rc == -5) {
            // Fix46: разбираем ответ Telegram — точная причина в UI
            // ({"ok":false,"error_code":401,"description":"Unauthorized"} и т. п.)
            char desc[80] = "";
            cJSON *jr = cJSON_Parse(resp);
            if (jr) {
                cJSON *jd = cJSON_GetObjectItem(jr, "description");
                if (jd && cJSON_IsString(jd) && jd->valuestring) {
                    strncpy(desc, jd->valuestring, sizeof(desc) - 1);
                }
                cJSON_Delete(jr);
            }
            const char *hint = "";
            if (http == 401 || strstr(desc, "Unauthorized")) {
                hint = " — неверный Bot Token";
            } else if (strstr(desc, "chat not found")) {
                hint = " — неверный Chat ID";
            } else if (strstr(desc, "can't initiate conversation") ||
                       strstr(desc, "was blocked")) {
                hint = " — сначала напишите боту любое сообщение (/start)";
            } else if (http == 429 || strstr(desc, "Too Many Requests")) {
                hint = " — слишком часто, подождите минуту";
            }
            char st[160];
            if (desc[0]) {
                snprintf(st, sizeof(st), "Telegram HTTP %d: %.70s%.70s", http, desc, hint);
            } else {
                snprintf(st, sizeof(st), "Telegram ответил HTTP %d — проверьте токен и Chat ID", http);
            }
            ntf_set_last(false, http, st);
            ESP_LOGW(TAG, "Ошибка отправки: %s", st);
            ESP_LOGI(TAG, "Ответ Telegram: %.200s", resp);
        } else {
            // Fix46/Fix47: точная причина — DNS / TCP-443 / время / TLS-рукопожатие
            char diag[320];
            ntf_diag_run(diag, sizeof(diag));
            ntf_set_last(false, 0, diag);
        }
    }
}

// =============================================
// Оценка правил (задача, раз в NTF_EVAL_PERIOD_MS)
// =============================================
// прочитать значение источника правила; false — значения сейчас нет
static bool rule_read_value(const ntf_rule_t *r, float *value)
{
    switch (r->src) {
    case NTF_SRC_AIN:
        if (!s_status) return false;
        if (r->idx >= AI_COUNT) return false;
        *value = s_status->analog_inputs[r->idx];
        return true;

    case NTF_SRC_OW: {
        uint64_t addr = 0;
        float temp = 0.0f;
        bool valid = false;
        if (!onewire_manager_get_device(r->bus, r->dev, &addr, &temp, &valid)) return false;
        if (!valid) return false;   // датчика нет / чтение не удалось
        *value = temp;
        return true;
    }

    case NTF_SRC_BTN: {
        btn_runtime_t rt;
        if (r->idx >= BTN_COUNT) return false;
        if (!button_manager_get_runtime(r->idx, &rt)) return false;
        *value = rt.pressed ? 1.0f : 0.0f;
        return true;
    }

    case NTF_SRC_NET: {
        bool valid = false;
        if (!r->net_id[0]) return false;
        if (!net_sync_value_by_id(r->net_id, value, &valid)) return false;
        if (!valid) return false;
        return true;
    }
    }
    return false;
}

// условие правила для текущего значения
static bool rule_cond_met(const ntf_rule_t *r, float v)
{
    if (r->src == NTF_SRC_BTN) {
        return (r->cond == NTF_COND_GREATER) ? (v >= 0.5f) : (v < 0.5f);
    }
    float hys = r->hys;
    if (hys <= 0.0f) hys = 0.2f;
    switch (r->cond) {
    case NTF_COND_GREATER: return v > r->thr;
    case NTF_COND_LESS:    return v < r->thr;
    case NTF_COND_EQUAL:   return fabsf(v - r->thr) <= hys;
    }
    return false;
}

static void eval_task(void *pv)
{
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(NTF_EVAL_PERIOD_MS));

        if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
        if (!s_en || s_count == 0) {
            if (s_lock) xSemaphoreGive(s_lock);
            continue;
        }

        uint32_t now = uptime_s();
        for (int i = 0; i < s_count; i++) {
            ntf_rule_t *r = &s_rules[i];
            if (!r->enabled) {
                s_active[i] = false;
                continue;
            }

            float v = 0.0f;
            if (!rule_read_value(r, &v)) {
                // значения нет (датчик отвалился, объект недоступен) —
                // условие считается снятым
                s_active[i] = false;
                continue;
            }

            bool act = rule_cond_met(r, v);
            bool fire = false;

            if (act && !s_active[i]) {
                // граница: условие только что появилось
                fire = true;
            } else if (act && s_active[i] && r->repeat_min > 0 &&
                       (now - s_last_fire_s[i]) >= (uint32_t)r->repeat_min * 60u) {
                // условие держится — повтор по расписанию
                fire = true;
            }

            s_active[i] = act;

            if (fire) {
                if ((int32_t)(now - s_last_attempt_s[i]) < NTF_RETRY_S && s_last_attempt_s[i] != 0) {
                    // недавно уже была неудачная попытка — не заваливаем сеть
                    continue;
                }
                s_last_attempt_s[i] = now;
                s_last_fire_s[i] = now;

                ntf_msg_t msg;
                memset(&msg, 0, sizeof(msg));
                // префикс — имя устройства, чтобы понимать, ОТ КОГО пришло
                mqtt_settings_t ms;
                mqtt_manager_get_settings(&ms);
                if (ms.device_name[0]) {
                    snprintf(msg.text, sizeof(msg.text), "[%s] %s", ms.device_name, r->text);
                } else {
                    snprintf(msg.text, sizeof(msg.text), "[DM4] %s", r->text);
                }

                ESP_LOGI(TAG, "Правило %d: условие выполнено -> отправка «%s»", i + 1, r->text);
                if (xQueueSend(s_queue, &msg, 0) != pdTRUE) {
                    ESP_LOGW(TAG, "Очередь отправки заполнена — сообщение пропущено");
                    ntf_set_last(false, 0, "Очередь отправки заполнена — сообщение пропущено");
                }
            }
        }
        if (s_lock) xSemaphoreGive(s_lock);
    }
}

// =============================================
// Публичный API
// =============================================
void notify_manager_init(dm4_status_t *status)
{
    s_status = status;
    if (s_lock == NULL) s_lock = xSemaphoreCreateMutex();
    nvs_load_all();

    memset(s_active, 0, sizeof(s_active));
    memset(s_last_attempt_s, 0, sizeof(s_last_attempt_s));
    memset(s_last_fire_s, 0, sizeof(s_last_fire_s));

    s_queue = xQueueCreate(NTF_QUEUE_LEN, sizeof(ntf_msg_t));
    if (!s_queue) {
        ESP_LOGE(TAG, "Не удалось создать очередь отправки — оповещения не работают");
        return;
    }

    // Fix46: стек 12 КБ — запас для TLS-рукопожатия + диагностики сети
    if (xTaskCreate(sender_task, "ntf_send", 12288, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Не удалось создать задачу отправки");
    }
    if (xTaskCreate(eval_task, "ntf_eval", 4096, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Не удалось создать задачу оценки правил");
    }

    ESP_LOGI(TAG, "Оповещения: %s, правил %d (токен %s, chat %s%s)",
             s_en ? "включены" : "выключены", s_count,
             s_tok[0] ? "задан" : "нет", s_cid[0] ? "задан" : "нет",
             s_no_verify ? ", без проверки сертификата" : "");
}

bool notify_manager_get_config(bool *en, char *tok, size_t tok_len,
                               char *cid, size_t cid_len, bool *no_verify)
{
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    if (en) *en = s_en;
    if (tok) { strncpy(tok, s_tok, tok_len - 1); tok[tok_len - 1] = '\0'; }
    if (cid) { strncpy(cid, s_cid, cid_len - 1); cid[cid_len - 1] = '\0'; }
    if (no_verify) *no_verify = s_no_verify;
    if (s_lock) xSemaphoreGive(s_lock);
    return true;
}

bool notify_manager_set_config(bool en, const char *tok, const char *cid, bool no_verify)
{
    // Fix47: чистим от пробелов/переносов по краям и проверяем Chat ID —
    // Token и Chat ID часто вставляются с лишним пробелом/переводом строки
    char t[NTF_TOKEN_MAX], ch[NTF_CHAT_MAX];
    snprintf(t, sizeof(t), "%s", tok ? tok : "");
    snprintf(ch, sizeof(ch), "%s", cid ? cid : "");
    ntf_trim_inplace(t);
    ntf_trim_inplace(ch);
    if (ch[0] && !ntf_chat_valid(ch)) {
        ESP_LOGW(TAG, "Chat ID некорректен: «%s» — должен быть числом (для групп — с минусом)", ch);
        return false;   // настройки НЕ сохраняются — веб вернёт ошибку
    }
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    s_en = en;
    snprintf(s_tok, sizeof(s_tok), "%s", t);
    snprintf(s_cid, sizeof(s_cid), "%s", ch);
    s_no_verify = no_verify;
    if (s_lock) xSemaphoreGive(s_lock);
    nvs_save_config();
    ESP_LOGI(TAG, "Настройки оповещений сохранены (%s%s)", en ? "включены" : "выключены",
             s_no_verify ? ", без проверки сертификата" : "");
    return true;
}

int notify_manager_rule_count(void)
{
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    int n = s_count;
    if (s_lock) xSemaphoreGive(s_lock);
    return n;
}

bool notify_manager_get_rule(int i, ntf_rule_t *out)
{
    if (i < 0 || !out) return false;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    bool ok = (i < s_count);
    if (ok) *out = s_rules[i];
    if (s_lock) xSemaphoreGive(s_lock);
    return ok;
}

bool notify_manager_set_rules(const ntf_rule_t *rules, int count)
{
    if (!rules || count < 0 || count > NTF_MAX_RULES) return false;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    memcpy(s_rules, rules, sizeof(ntf_rule_t) * (size_t)count);
    s_count = count;
    memset(s_active, 0, sizeof(s_active));   // пересчёт с чистого листа
    if (s_lock) xSemaphoreGive(s_lock);
    nvs_save_rules();
    ESP_LOGI(TAG, "Правила оповещений сохранены (%d шт.)", count);
    return true;
}

bool notify_manager_rule_active(int i)
{
    if (i < 0 || i >= NTF_MAX_RULES) return false;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    bool a = (i < s_count) && s_active[i];
    if (s_lock) xSemaphoreGive(s_lock);
    return a;
}

bool notify_manager_send_test(void)
{
    if (!s_tok[0] || !s_cid[0]) return false;

    ntf_msg_t msg;
    memset(&msg, 0, sizeof(msg));
    mqtt_settings_t ms;
    mqtt_manager_get_settings(&ms);
    if (ms.device_name[0]) {
        snprintf(msg.text, sizeof(msg.text), "[%s] Тестовое уведомление — связь с Telegram работает",
                 ms.device_name);
    } else {
        snprintf(msg.text, sizeof(msg.text), "[DM4] Тестовое уведомление — связь с Telegram работает");
    }
    if (xQueueSend(s_queue, &msg, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Очередь отправки заполнена — тест пропущен");
        return false;
    }
    return true;
}

void notify_manager_get_last(bool *valid, bool *ok, int *http,
                             char *out, size_t out_len)
{
    if (valid) *valid = s_last_valid;
    if (ok) *ok = s_last_ok;
    if (http) *http = s_last_http;
    if (out) { strncpy(out, s_last_status, out_len - 1); out[out_len - 1] = '\0'; }
}
