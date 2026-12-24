#include "web_console.h"

#include <cstdarg>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>

#include "cJSON.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "time_sync.h"

static const char *TAG = "web_console";

/* Размеры буферов: слот строки, глубина кольца, лимиты клиента */
#define WC_LINE_MAX     200
#define WC_RING         128
#define WC_MAX_CLIENTS  4
#define WC_OUT_MAX      1400   /* байт строк в одном ws-кадре */
#define WC_SNAPSHOT_MAX 64     /* строк в JSON-снимке GET /api/log */
#define WC_PING_BUF     16     /* входящие контрольные кадры (PING) короткие */

/* --- UTF-8 санитайзер ---------------------------------------------------
   esp_http_server требует, чтобы текстовые WS-кадры были валидным UTF-8.
   Лог может содержать: (а) следы ANSI-escape (уже вырезаны), (б) байты,
   не являющиеся валидной UTF-8 последовательностью (например, обрывки
   многобайтовых символов при парсинге). Заменяем такие байты на '?'.
   Возвращает длину out в байтах (без '\0'). */
static size_t sanitize_utf8(const char *in, size_t in_len, char *out, size_t out_max) {
    size_t i = 0, o = 0;
    while (i < in_len && o < out_max - 1) {
        unsigned char c = (unsigned char)in[i];
        int need = 0;
        uint32_t cp = 0;
        if ((c & 0x80) == 0) { need = 0; cp = c; }
        else if ((c & 0xE0) == 0xC0) { need = 1; cp = c & 0x1F; }
        else if ((c & 0xF0) == 0xE0) { need = 2; cp = c & 0x0F; }
        else if ((c & 0xF8) == 0xF0) { need = 3; cp = c & 0x07; }
        else { out[o++] = '?'; i++; continue; }

        bool valid = true;
        for (int k = 0; k < need && valid; k++) {
            if (i + 1 + k >= in_len) { valid = false; break; }
            unsigned char n = (unsigned char)in[i + 1 + k];
            if ((n & 0xC0) != 0x80) { valid = false; break; }
            cp = (cp << 6) | (n & 0x3F);
        }
        /* дополнительные проверки */
        if (valid) {
            if (need == 1 && cp < 0x80) valid = false;       /* overlong */
            if (need == 2 && cp < 0x800) valid = false;
            if (need == 3 && cp < 0x10000) valid = false;
            if (cp >= 0x110000) valid = false;
            if (cp >= 0xD800 && cp <= 0xDFFF) valid = false; /* surrogate */
        }
        if (!valid) {
            out[o++] = '?';
            i++;
            continue;
        }
        for (int k = 0; k <= need && o < out_max - 1; k++) out[o++] = in[i + k];
        i += need + 1;
    }
    out[o] = '\0';
    return o;
}

/* Захват лога: esp_log_set_vprintf() перехватывает ВЕСЬ вывод, реально
   уходящий в serial (ESP_LOGx прошедшие фильтр уровня; голые printf()
   минуют esp_log и в буфер не попадают). Предыдущий обработчик вызывается
   дальше для вывода в UART/USB-JTAG. В IDF v6
   (CONFIG_LOG_VERSION=1) хук получает полностью сформированную строку
   одним вызовом; накопление до '\n' оставлено для устойчивости к
   многострочным телам сообщений. */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static char     s_ring[WC_RING][WC_LINE_MAX];
static uint32_t s_head;               /* всего закрытых строк */
static char     s_acc[WC_LINE_MAX];
static uint32_t s_acc_len;            /* недописанный фрагмент строки */

struct WsClient {
    int      fd;
    uint32_t cursor;      /* номер строки, с которой клиент ждёт следующую */
    uint32_t seen;        /* счётчик активности: вытесняем самых старых */
    bool     used;
};
static WsClient s_clients[WC_MAX_CLIENTS];
static uint32_t s_seen_cnt;
static vprintf_like_t s_prev_vprintf;

/* Добавить закрытую '\n' строку в кольцевой буфер (вызывается под s_mux) */
static void commit_line_locked(void) {
    char *slot = s_ring[s_head % WC_RING];
    memcpy(slot, s_acc, s_acc_len);
    slot[s_acc_len] = '\0';
    s_head++;
    s_acc_len = 0;
}

/* Фрагмент вывода: копируем в накопитель, по '\n' коммитим в буфер.
   ANSI-последовательности цвета вырезаются, '\r' игнорируется; строки,
   не поместившиеся в слот, обрезаются (хвост до '\n' отбрасывается). */
static void feed_fragment(const char *s, int n) {
    if (n <= 0) return;
    portENTER_CRITICAL(&s_mux);
    bool esc = false;
    for (int i = 0; i < n; i++) {
        char c = s[i];
        if (esc) {
            if (c == 'm') esc = false;
            continue;
        }
        if (c == '\x1b') { esc = true; continue; }
        if (c == '\r') continue;
        if (c == '\n') {
            if (s_acc_len) commit_line_locked();
            continue;
        }
        if (s_acc_len < WC_LINE_MAX - 1) s_acc[s_acc_len++] = c;
    }
    portEXIT_CRITICAL(&s_mux);
}

/* Перехватчик esp_log: форматирует строку в буфер и дублирует её в web,
   затем возвращает строку предыдущему обработчику (serial). Хук реентера-
   бел — может вызываться параллельно из разных задач: доступ к состоянию
   только под spinlock; логи внутри хука писать нельзя (рекурсия). */
static int capture_vprintf(const char *fmt, va_list args) {
    char format_buf[256];
    char *allocated_format = nullptr;
    const char *output_fmt = fmt;
    const char *p = fmt;
    if (*p == '\x1b') {
        const char *end = strchr(p, 'm');
        if (end) p = end + 1;
    }
    bool replace_timestamp = false;
    if (time_sync_is_synced() && *p && strchr("EIWDV", *p) &&
        p[1] == ' ' && p[2] == '(' &&
        strncmp(p + 3, "%" PRIu32 ")", sizeof("%" PRIu32 ")") - 1) == 0) {
        const char *timestamp = p + 3;
        time_t now = time(nullptr);
        struct tm local;
        if (localtime_r(&now, &local)) {
            size_t size = strlen(fmt) + 9;
            char *out = size <= sizeof(format_buf) ? format_buf : (allocated_format = (char *)malloc(size));
            if (out) {
                snprintf(out, size, "%.*s%02d:%02d:%02d%s",
                         (int)(timestamp - fmt), fmt, local.tm_hour, local.tm_min, local.tm_sec,
                         timestamp + sizeof("%" PRIu32) - 1);
                output_fmt = out;
                replace_timestamp = true;
            }
        }
    }
    va_list output_args;
    va_copy(output_args, args);
    if (replace_timestamp) (void)va_arg(output_args, uint32_t);
    char tmp[WC_LINE_MAX];
    va_list a;
    va_copy(a, output_args);
    int n = vsnprintf(tmp, sizeof(tmp), output_fmt, a);
    va_end(a);
    if (n > 0) feed_fragment(tmp, n < (int)sizeof(tmp) ? n : (int)sizeof(tmp) - 1);
    int result = n;
    if (s_prev_vprintf) {
        result = s_prev_vprintf(output_fmt, output_args);
    }
    va_end(output_args);
    free(allocated_format);
    return result;
}

esp_err_t web_console_init(void) {
    if (s_prev_vprintf) return ESP_OK;   /* идемпотентно */
    s_prev_vprintf = esp_log_set_vprintf(capture_vprintf);
    /* Эта самая строка попадёт в буфер и уйдёт в консоль браузера */
    ESP_LOGI(TAG, "serial-лог зеркалится в браузер (кольцо %d строк)", WC_RING);
    return ESP_OK;
}

/* --- WebSocket-клиенты --- */

void web_console_on_client_close(int fd) {
    portENTER_CRITICAL(&s_mux);
    for (auto &c : s_clients)
        if (c.used && c.fd == fd) c.used = false;
    portEXIT_CRITICAL(&s_mux);
}

/* Подписка: свободный слот либо вытеснение самого старого клиента */
static WsClient *subscribe_locked(int fd) {
    WsClient *free_slot = nullptr, *oldest = &s_clients[0];
    for (auto &c : s_clients) {
        if (c.used && c.fd == fd) { c.seen = ++s_seen_cnt; return &c; }
        if (!c.used && !free_slot) free_slot = &c;
        if (c.used && c.seen < oldest->seen) oldest = &c;
    }
    WsClient *c = free_slot ? free_slot : oldest;
    c->fd = fd;
    /* Стартовый курсор = начало накопленного снимка (до WC_RING строк назад) */
    c->cursor = (s_head > WC_RING) ? (s_head - WC_RING) : 0;
    c->seen = ++s_seen_cnt;
    c->used = true;
    return c;
}

/* Отправить клиенту все строки с его курсора батчами ≤ WC_OUT_MAX.
   Каждая строка копируется под критической секцией, чтобы писатель не
   перезаписал слот параллельно; затем строка санитизируется до валидного
   UTF-8, потому что текстовый WS-кадр с невалидными байтами браузер
   разорвёт с ошибкой "Could not decode a text frame as UTF-8". */
static esp_err_t send_pending(httpd_req_t *req, WsClient *c) {
    static char raw[WC_LINE_MAX];      /* исходная строка из кольца */
    static char out[WC_OUT_MAX];       /* батч для отправки */
    uint32_t head = s_head;
    while (c->cursor < head) {
        size_t used = 0;
        uint32_t upto = c->cursor;
        bool dropped = false;
        portENTER_CRITICAL(&s_mux);
        head = s_head;
        /* Клиент сильно отстал — отдаём только последние WC_RING строк */
        if (head - c->cursor > WC_RING) {
            upto = head - WC_RING;
            dropped = true;
        }
        portEXIT_CRITICAL(&s_mux);

        if (dropped) {
            char warn[WC_LINE_MAX], warn_clean[WC_LINE_MAX];
            size_t wl = snprintf(warn, sizeof(warn),
                                 "!потеряно %u строк лога (медленный клиент)",
                                 (unsigned)(upto - c->cursor));
            size_t clean_wl = sanitize_utf8(warn, wl, warn_clean, sizeof(warn_clean));
            if (clean_wl && used + clean_wl + 1 <= sizeof(out)) {
                memcpy(out + used, warn_clean, clean_wl);
                used += clean_wl;
                out[used++] = '\n';
            }
        }

        while (upto < head) {
            portENTER_CRITICAL(&s_mux);
            memcpy(raw, s_ring[upto % WC_RING], WC_LINE_MAX);
            head = s_head;
            portEXIT_CRITICAL(&s_mux);

            size_t ll = strnlen(raw, WC_LINE_MAX);
            char line[WC_LINE_MAX];
            size_t clean_len = sanitize_utf8(raw, ll, line, sizeof(line));
            if (clean_len == 0) { upto++; continue; }
            if (used + clean_len + 1 > sizeof(out)) break;
            memcpy(out + used, line, clean_len);
            used += clean_len;
            out[used++] = '\n';
            upto++;
        }
        portENTER_CRITICAL(&s_mux);
        c->cursor = (upto > head) ? head : upto;
        portEXIT_CRITICAL(&s_mux);
        if (used) {
            httpd_ws_frame_t pkt = {};
            pkt.type = HTTPD_WS_TYPE_TEXT;
            pkt.payload = (uint8_t *)out;
            pkt.len = used;
            esp_err_t r = httpd_ws_send_frame(req, &pkt);
            if (r != ESP_OK) return r;
        }
        portENTER_CRITICAL(&s_mux);
        head = s_head;
        portEXIT_CRITICAL(&s_mux);
    }
    return ESP_OK;
}

/* GET /api/log/ws: первый кадр — handshake, регистрируем сокет и сразу
   отдаем снимок; далее браузер опрашивает пустыми кадрами — на каждый кадр
   отвечаем недостающими строками. PING отвечаем PONG. */
esp_err_t web_console_ws_handler(httpd_req_t *req) {
    httpd_ws_frame_t pkt = {};
    if (httpd_ws_recv_frame(req, &pkt, 0) != ESP_OK) return ESP_FAIL;
    if (pkt.type == HTTPD_WS_TYPE_CLOSE) return ESP_OK;
    uint8_t buf[WC_PING_BUF] = {0};
    if (pkt.len > sizeof(buf)) return ESP_FAIL;   /* посторонний клиент — закрываем */
    if (pkt.len > 0) {
        pkt.payload = buf;
        if (httpd_ws_recv_frame(req, &pkt, sizeof(buf)) != ESP_OK) return ESP_FAIL;
    }
    if (pkt.type == HTTPD_WS_TYPE_PING) {
        httpd_ws_frame_t pong = {};
        pong.type = HTTPD_WS_TYPE_PONG;
        pong.payload = (pkt.len > 0) ? pkt.payload : nullptr;
        pong.len = pkt.len;
        return httpd_ws_send_frame(req, &pong);
    }
    int fd = httpd_req_to_sockfd(req);
    WsClient *c;
    portENTER_CRITICAL(&s_mux);
    c = subscribe_locked(fd);
    portEXIT_CRITICAL(&s_mux);
    return send_pending(req, c);
}

/* GET /api/log: JSON-снимок последних до WC_SNAPSHOT_MAX строк (curl-диагностика) */
esp_err_t web_console_log_handler(httpd_req_t *req) {
    static char snap[WC_SNAPSHOT_MAX][WC_LINE_MAX];
    portENTER_CRITICAL(&s_mux);
    const uint32_t head = s_head;
    const uint32_t beg = (head > WC_SNAPSHOT_MAX) ? (head - WC_SNAPSHOT_MAX) : 0;
    const uint32_t n = head - beg;
    for (uint32_t i = 0; i < n; i++) memcpy(snap[i], s_ring[(beg + i) % WC_RING], WC_LINE_MAX);
    portEXIT_CRITICAL(&s_mux);

    cJSON *o = cJSON_CreateObject();
    if (!o) return httpd_resp_send_500(req);
    cJSON *arr = cJSON_AddArrayToObject(o, "lines");
    for (uint32_t i = 0; i < n; i++) {
        char clean[WC_LINE_MAX];
        size_t cl = sanitize_utf8(snap[i], strnlen(snap[i], WC_LINE_MAX), clean, sizeof(clean));
        cJSON_AddItemToArray(arr, cJSON_CreateString(clean));
    }
    cJSON_AddNumberToObject(o, "total", (double)head);
    cJSON_AddNumberToObject(o, "first", (double)beg);
    char *str = cJSON_PrintUnformatted(o);
    httpd_resp_set_type(req, "application/json");
    esp_err_t r = httpd_resp_send(req, str, strlen(str));
    cJSON_free(str);
    cJSON_Delete(o);
    return r;
}