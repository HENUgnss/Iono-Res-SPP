#include "ionospp_rtcm_nav.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <pthread.h>
#include <unistd.h>
#include <errno.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <netdb.h>
#include <android/log.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MON_TAG "NtripRtcmMonitor"
#define MON_LOGI(...) __android_log_print(ANDROID_LOG_INFO, MON_TAG, __VA_ARGS__)
#define MON_LOGW(...) __android_log_print(ANDROID_LOG_WARN, MON_TAG, __VA_ARGS__)
#define MON_LOGE(...) __android_log_print(ANDROID_LOG_ERROR, MON_TAG, __VA_ARGS__)

typedef struct {
    uint64_t bytes_total;
    uint64_t frames_total;
    uint64_t crc_ok;
    uint64_t crc_fail;
    uint64_t eph_total;
    uint64_t ssr_total;
    uint64_t t1019;
    uint64_t t1020;
    uint64_t t1042;
    uint64_t t1043;
    uint64_t t1041;
    uint64_t t1044;
    uint64_t t1045;
    uint64_t t1046;
    uint64_t other;
    uint64_t reconnects;
    uint64_t connect_cycles;
    int last_type;
    int running;
    int connected;
    char state[32];
    char last_error[256];
} rtcm_monitor_stats_t;

typedef struct {
    char host[128];
    int port;
    char mount[128];
    char user[64];
    char pass[64];
    char ntrip_ver[64]; /* Ntrip-Version HTTP header value, such as Ntrip/2.0. */
} ntrip_cfg_t;

static pthread_t g_thread;
static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;
static volatile int g_running = 0;
static volatile int g_thread_started = 0;
static int g_sock = -1;
static ntrip_cfg_t g_cfg;
static rtcm_monitor_stats_t g_stats;

static uint8_t s_frame_buf[16384];
static int s_frame_used;
static int s_http_chunked;
static int s_chunk_need;
static int s_chunk_state;
static uint8_t s_chunk_line[64];
static int s_chunk_line_used;
static int s_chunk_crlf_pos;

enum {
    CHUNK_READ_SIZE = 0,
    CHUNK_READ_DATA = 1,
    CHUNK_READ_DATA_CRLF = 2,
    CHUNK_DONE = 3
};

static const uint32_t CRC24Q_POLY = 0x1864CFB;
void rtcm_monitor_feed(const unsigned char *data, int len);
static void feed_http_chunked(const uint8_t *data, int len);

static void set_last_error(const char *msg)
{
    pthread_mutex_lock(&g_mu);
    snprintf(g_stats.last_error, sizeof(g_stats.last_error), "%s", msg ? msg : "");
    pthread_mutex_unlock(&g_mu);
}

static uint32_t crc24q(const uint8_t *data, int len)
{
    uint32_t crc = 0;
    int i, j;
    for (i = 0; i < len; i++) {
        crc ^= ((uint32_t)data[i]) << 16;
        for (j = 0; j < 8; j++) {
            crc <<= 1;
            if (crc & 0x1000000) crc ^= CRC24Q_POLY;
        }
    }
    return crc & 0xFFFFFF;
}

static int b64_encode(const unsigned char *in, int in_len, char *out, int out_cap)
{
    static const char tbl[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    int i = 0, o = 0;
    while (i < in_len) {
        int b0 = in[i++];
        int b1 = (i < in_len) ? in[i++] : -1;
        int b2 = (i < in_len) ? in[i++] : -1;
        if (o + 4 >= out_cap) return 0;
        out[o++] = tbl[(b0 >> 2) & 0x3F];
        out[o++] = tbl[((b0 & 0x3) << 4) | ((b1 >= 0 ? b1 : 0) >> 4)];
        out[o++] = (b1 >= 0) ? tbl[((b1 & 0xF) << 2) | ((b2 >= 0 ? b2 : 0) >> 6)] : '=';
        out[o++] = (b2 >= 0) ? tbl[b2 & 0x3F] : '=';
    }
    out[o] = '\0';
    return 1;
}

static int connect_tcp(const char *host, int port)
{
    char port_str[16];
    struct addrinfo hints, *res = NULL, *rp = NULL;
    int s = -1;
    int gai;
    snprintf(port_str, sizeof(port_str), "%d", port);
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    gai = getaddrinfo(host, port_str, &hints, &res);
    if (gai != 0) {
        char err[160];
        snprintf(err, sizeof(err), "getaddrinfo: %s", gai_strerror(gai));
        set_last_error(err);
        MON_LOGE("%s", err);
        return -1;
    }
    for (rp = res; rp != NULL; rp = rp->ai_next) {
        s = (int)socket(rp->ai_family, rp->ai_socktype, rp->ai_protocol);
        if (s < 0) {
            char err[160];
            snprintf(err, sizeof(err), "socket: %s", strerror(errno));
            set_last_error(err);
            continue;
        }
        if (connect(s, rp->ai_addr, rp->ai_addrlen) == 0) break;
        {
            char err[192];
            snprintf(err, sizeof(err), "connect %s:%d: %s", host, port, strerror(errno));
            set_last_error(err);
            MON_LOGE("%s", err);
        }
        close(s);
        s = -1;
    }
    freeaddrinfo(res);
    return s;
}

static void copy_ntrip_version_field(const char *in, char *out, size_t outsz)
{
    size_t i;
    if (!out || outsz == 0) return;
    if (!in || !*in) {
        snprintf(out, outsz, "Ntrip/2.0");
        return;
    }
    strncpy(out, in, outsz - 1);
    out[outsz - 1] = '\0';
    for (i = 0; out[i]; i++) {
        if (out[i] == '\r' || out[i] == '\n') {
            out[i] = '\0';
            break;
        }
    }
    if (out[0] == '\0')
        snprintf(out, outsz, "Ntrip/2.0");
}

static int send_all(int sock, const char *buf, int len)
{
    int sent = 0;
    while (sent < len) {
        int n = (int)send(sock, buf + sent, (size_t)(len - sent), 0);
        if (n > 0) {
            sent += n;
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        return 0;
    }
    return 1;
}

static int send_ntrip_request(int sock, const ntrip_cfg_t *cfg)
{
    char auth_src[160];
    char auth_b64[256];
    char req[768];
    int n;
    const char *ver = (cfg->ntrip_ver[0] != '\0') ? cfg->ntrip_ver : "Ntrip/2.0";
    const char *mount = cfg->mount;
    while (*mount == '/') mount++;
    if (cfg->user[0] != '\0') {
        snprintf(auth_src, sizeof(auth_src), "%s:%s", cfg->user, cfg->pass);
        if (!b64_encode((const unsigned char *)auth_src, (int)strlen(auth_src), auth_b64, (int)sizeof(auth_b64))) {
            return 0;
        }
        n = snprintf(req, sizeof(req),
                     "GET /%s HTTP/1.1\r\n"
                     "Host: %s:%d\r\n"
                     "Ntrip-Version: %s\r\n"
                     "User-Agent: NTRIP IonoSpp/1.0\r\n"
                     "Accept: */*\r\n"
                     "Connection: close\r\n"
                     "Authorization: Basic %s\r\n\r\n",
                     mount, cfg->host, cfg->port, ver, auth_b64);
    } else {
        n = snprintf(req, sizeof(req),
                     "GET /%s HTTP/1.1\r\n"
                     "Host: %s:%d\r\n"
                     "Ntrip-Version: %s\r\n"
                     "User-Agent: NTRIP IonoSpp/1.0\r\n"
                     "Accept: */*\r\n"
                     "Connection: close\r\n\r\n",
                     mount, cfg->host, cfg->port, ver);
    }
    if (n <= 0 || n >= (int)sizeof(req)) return 0;
    return send_all(sock, req, n);
}

/* Copy printable prefix of response into last_error for debugging */
static void save_http_error_preview(const char *buf, int total)
{
    char err[256];
    int i, o = 0;
    err[0] = '\0';
    snprintf(err, sizeof(err), "NTRIP response rejected (first bytes): ");
    o = (int)strlen(err);
    for (i = 0; i < total && o < (int)sizeof(err) - 4; i++) {
        unsigned char c = (unsigned char)buf[i];
        if (c >= 32 && c < 127) err[o++] = (char)c;
        else err[o++] = '.';
    }
    err[o] = '\0';
    set_last_error(err);
    MON_LOGE("%s", err);
}

static int hex_to_int(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

static void reset_http_body_state(void)
{
    s_http_chunked = 0;
    s_chunk_need = 0;
    s_chunk_state = CHUNK_READ_SIZE;
    s_chunk_line_used = 0;
    s_chunk_crlf_pos = 0;
}

static int find_bytes(const char *buf, int len, const char *needle, int needle_len)
{
    int i;
    if (!buf || !needle || needle_len <= 0 || len < needle_len) return -1;
    for (i = 0; i <= len - needle_len; i++) {
        if (memcmp(buf + i, needle, (size_t)needle_len) == 0) return i;
    }
    return -1;
}

static int contains_ascii_case_insensitive(const char *buf, int len, const char *needle)
{
    int i, j;
    int needle_len = (int)strlen(needle);
    for (i = 0; i <= len - needle_len; i++) {
        for (j = 0; j < needle_len; j++) {
            unsigned char a = (unsigned char)buf[i + j];
            unsigned char b = (unsigned char)needle[j];
            if (a >= 'A' && a <= 'Z') a = (unsigned char)(a - 'A' + 'a');
            if (b >= 'A' && b <= 'Z') b = (unsigned char)(b - 'A' + 'a');
            if (a != b) break;
        }
        if (j == needle_len) return 1;
    }
    return 0;
}

static int status_line_is_ok(const char *buf, int line_len, int *is_icy)
{
    int code_pos;
    *is_icy = 0;
    if (line_len >= 12 &&
        (memcmp(buf, "HTTP/1.1 ", 9) == 0 || memcmp(buf, "HTTP/1.0 ", 9) == 0)) {
        code_pos = 9;
    } else if (line_len >= 7 && memcmp(buf, "ICY ", 4) == 0) {
        code_pos = 4;
        *is_icy = 1;
    } else {
        return 0;
    }
    return buf[code_pos] == '2' && buf[code_pos + 1] == '0' && buf[code_pos + 2] == '0' &&
           (line_len == code_pos + 3 || buf[code_pos + 3] == ' ');
}

static int parse_chunk_size(const uint8_t *line, int len)
{
    int i, value = 0, seen = 0;
    for (i = 0; i < len && line[i] != ';'; i++) {
        int h = hex_to_int((char)line[i]);
        if (h < 0 || value > 0x07FFFFFF) return -1;
        value = (value << 4) | h;
        seen = 1;
    }
    return seen ? value : -1;
}

static void feed_http_chunked(const uint8_t *data, int len)
{
    int i = 0;
    while (i < len && s_chunk_state != CHUNK_DONE) {
        if (s_chunk_state == CHUNK_READ_SIZE) {
            uint8_t c = data[i++];
            if (s_chunk_line_used >= (int)sizeof(s_chunk_line)) {
                set_last_error("HTTP chunk-size line too long");
                s_chunk_state = CHUNK_DONE;
                return;
            }
            s_chunk_line[s_chunk_line_used++] = c;
            if (c == '\n') {
                int size;
                if (s_chunk_line_used < 2 || s_chunk_line[s_chunk_line_used - 2] != '\r') {
                    set_last_error("malformed HTTP chunk-size line");
                    s_chunk_state = CHUNK_DONE;
                    return;
                }
                size = parse_chunk_size(s_chunk_line, s_chunk_line_used - 2);
                s_chunk_line_used = 0;
                if (size < 0) {
                    set_last_error("invalid HTTP chunk size");
                    s_chunk_state = CHUNK_DONE;
                    return;
                }
                if (size == 0) {
                    s_chunk_state = CHUNK_DONE;
                    return;
                }
                s_chunk_need = size;
                s_chunk_state = CHUNK_READ_DATA;
            }
        } else if (s_chunk_state == CHUNK_READ_DATA) {
            int take = s_chunk_need;
            if (take > len - i) take = len - i;
            if (take > 0) rtcm_monitor_feed(data + i, take);
            i += take;
            s_chunk_need -= take;
            if (s_chunk_need == 0) {
                s_chunk_crlf_pos = 0;
                s_chunk_state = CHUNK_READ_DATA_CRLF;
            }
        } else if (s_chunk_state == CHUNK_READ_DATA_CRLF) {
            uint8_t expected = s_chunk_crlf_pos == 0 ? '\r' : '\n';
            if (data[i++] != expected) {
                set_last_error("malformed HTTP chunk terminator");
                s_chunk_state = CHUNK_DONE;
                return;
            }
            if (++s_chunk_crlf_pos == 2) {
                s_chunk_crlf_pos = 0;
                s_chunk_state = CHUNK_READ_SIZE;
            }
        }
    }
}

static int read_http_ok(int sock)
{
    char buf[8192];
    int n, total = 0, line_end = -1, header_end = -1, is_icy = 0;
    reset_http_body_state();
    while (total < (int)sizeof(buf)) {
        n = (int)recv(sock, buf + total, sizeof(buf) - (size_t)total, 0);
        if (n <= 0) {
            if (total == 0) {
                set_last_error("recv NTRIP response: peer closed");
                MON_LOGE("recv NTRIP response: empty");
            } else {
                save_http_error_preview(buf, total);
            }
            return 0;
        }
        total += n;
        if (line_end < 0) line_end = find_bytes(buf, total, "\r\n", 2);
        if (line_end >= 0 && !status_line_is_ok(buf, line_end, &is_icy)) {
            save_http_error_preview(buf, line_end);
            return 0;
        }
        if (line_end < 0) continue;
        if (is_icy) {
            header_end = line_end + 2;
            break;
        }
        {
            int marker = find_bytes(buf, total, "\r\n\r\n", 4);
            if (marker >= 0) {
                header_end = marker + 4;
                break;
            }
        }
    }
    if (line_end < 0 || header_end < 0) {
        save_http_error_preview(buf, total);
        return 0;
    }
    if (!is_icy) {
        s_http_chunked = contains_ascii_case_insensitive(
                buf, header_end, "transfer-encoding: chunked");
    }
    if (total > header_end) {
        if (s_http_chunked) feed_http_chunked((const uint8_t *)buf + header_end, total - header_end);
        else rtcm_monitor_feed((const unsigned char *)buf + header_end, total - header_end);
    }
    return 1;
}

/* Caller must hold g_mu */
static void process_rtcm_frame_locked(const uint8_t *frame, int frame_len)
{
    int type;
    uint32_t calc_crc, got_crc;
    if (frame_len < 6) return;
    calc_crc = crc24q(frame, frame_len - 3);
    got_crc = ((uint32_t)frame[frame_len - 3] << 16) | ((uint32_t)frame[frame_len - 2] << 8) | frame[frame_len - 1];
    g_stats.frames_total++;
    if (calc_crc != got_crc) {
        g_stats.crc_fail++;
        return;
    }
    g_stats.crc_ok++;
    /* Feed only CRC-passed full RTCM frames to decoder.
     * This avoids polluting decoder with HTTP chunked markers or garbage bytes. */
    ionospp_rtcm_nav_feed(frame, frame_len);
    type = ((frame[3] << 4) | (frame[4] >> 4)) & 0x0FFF;
    g_stats.last_type = type;
    if (type >= 1057 && type <= 1068) g_stats.ssr_total++;
    switch (type) {
        case 1019: g_stats.eph_total++; g_stats.t1019++; break;
        case 1020: g_stats.eph_total++; g_stats.t1020++; break;
        case 1041: g_stats.eph_total++; g_stats.t1041++; break;
        case 1042: g_stats.eph_total++; g_stats.t1042++; break;
        case 1043: g_stats.eph_total++; g_stats.t1043++; break;
        case 1044: g_stats.eph_total++; g_stats.t1044++; break;
        case 1045: g_stats.eph_total++; g_stats.t1045++; break;
        case 1046: g_stats.eph_total++; g_stats.t1046++; break;
        default: g_stats.other++; break;
    }
}

/* Caller must hold g_mu */
static void consume_bytes_locked(uint8_t *buf, int *used_len)
{
    int i = 0;
    int n = *used_len;
    while (i + 6 <= n) {
        int payload_len, frame_len;
        if (buf[i] != 0xD3) {
            i++;
            continue;
        }
        payload_len = ((buf[i + 1] & 0x03) << 8) | buf[i + 2];
        frame_len = 3 + payload_len + 3;
        if (i + frame_len > n) break;
        process_rtcm_frame_locked(buf + i, frame_len);
        i += frame_len;
    }
    if (i > 0) {
        memmove(buf, buf + i, (size_t)(n - i));
        *used_len = n - i;
    }
}

void rtcm_monitor_feed(const unsigned char *data, int len)
{
    if (!data || len <= 0) return;
    pthread_mutex_lock(&g_mu);
    g_stats.bytes_total += (uint64_t)len;
    if (s_frame_used + len > (int)sizeof(s_frame_buf)) {
        s_frame_used = 0;
        snprintf(g_stats.last_error, sizeof(g_stats.last_error), "frame buffer overflow, reset");
    }
    memcpy(s_frame_buf + s_frame_used, data, (size_t)len);
    s_frame_used += len;
    consume_bytes_locked(s_frame_buf, &s_frame_used);
    pthread_mutex_unlock(&g_mu);
}

void rtcm_monitor_set_connected(int connected)
{
    pthread_mutex_lock(&g_mu);
    g_stats.connected = connected ? 1 : 0;
    if (connected) snprintf(g_stats.state, sizeof(g_stats.state), "STREAMING");
    pthread_mutex_unlock(&g_mu);
}

void rtcm_monitor_set_state(const char *state)
{
    pthread_mutex_lock(&g_mu);
    snprintf(g_stats.state, sizeof(g_stats.state), "%s", state ? state : "");
    pthread_mutex_unlock(&g_mu);
}

void rtcm_monitor_note_connect_attempt(void)
{
    pthread_mutex_lock(&g_mu);
    g_stats.connect_cycles++;
    pthread_mutex_unlock(&g_mu);
}

void rtcm_monitor_note_reconnect(void)
{
    pthread_mutex_lock(&g_mu);
    g_stats.reconnects++;
    pthread_mutex_unlock(&g_mu);
}

void rtcm_monitor_set_last_error(const char *error)
{
    pthread_mutex_lock(&g_mu);
    snprintf(g_stats.last_error, sizeof(g_stats.last_error), "%s", error ? error : "");
    pthread_mutex_unlock(&g_mu);
}

void rtcm_monitor_reset_session(void)
{
    pthread_mutex_lock(&g_mu);
    memset(&g_stats, 0, sizeof(g_stats));
    s_frame_used = 0;
    reset_http_body_state();
    g_stats.running = 1;
    snprintf(g_stats.state, sizeof(g_stats.state), "CONNECTING");
    pthread_mutex_unlock(&g_mu);
    ionospp_rtcm_nav_reset_stream();
}

static int register_active_socket(int sock)
{
    int ok;
    pthread_mutex_lock(&g_mu);
    ok = g_running ? 1 : 0;
    if (ok) g_sock = sock;
    pthread_mutex_unlock(&g_mu);
    return ok;
}

static void close_and_release_socket(int sock)
{
    close(sock);
    pthread_mutex_lock(&g_mu);
    if (g_sock == sock) g_sock = -1;
    g_stats.connected = 0;
    pthread_mutex_unlock(&g_mu);
}

static void wait_reconnect_backoff(int seconds)
{
    int i;
    for (i = 0; i < seconds && g_running; i++) sleep(1);
}

static void *monitor_thread(void *arg)
{
    int backoff_sec = 1;
    (void)arg;
    while (g_running) {
        pthread_mutex_lock(&g_mu);
        g_stats.connect_cycles++;
        pthread_mutex_unlock(&g_mu);

        int sock = connect_tcp(g_cfg.host, g_cfg.port);
        if (sock < 0) {
            wait_reconnect_backoff(backoff_sec);
            if (backoff_sec < 60) backoff_sec = backoff_sec > 30 ? 60 : backoff_sec * 2;
            continue;
        }
        if (!register_active_socket(sock)) {
            close(sock);
            break;
        }
        if (!send_ntrip_request(sock, &g_cfg)) {
            set_last_error("send request failed");
            MON_LOGE("send request failed");
            close_and_release_socket(sock);
            wait_reconnect_backoff(backoff_sec);
            if (backoff_sec < 60) backoff_sec = backoff_sec > 30 ? 60 : backoff_sec * 2;
            continue;
        }
        if (!read_http_ok(sock)) {
            close_and_release_socket(sock);
            wait_reconnect_backoff(backoff_sec);
            if (backoff_sec < 60) backoff_sec = backoff_sec > 30 ? 60 : backoff_sec * 2;
            continue;
        }
        pthread_mutex_lock(&g_mu);
        g_stats.connected = 1;
        pthread_mutex_unlock(&g_mu);
        backoff_sec = 1;
        MON_LOGI("NTRIP connected (plain TCP): %s:%d/%s", g_cfg.host, g_cfg.port, g_cfg.mount);
        while (g_running) {
            uint8_t recv_buf[2048];
            int n = (int)recv(sock, recv_buf, sizeof(recv_buf), 0);
            if (n <= 0) {
                if (!g_running) break;
                if (n < 0) {
                    char err[160];
                    snprintf(err, sizeof(err), "recv body: %s", strerror(errno));
                    set_last_error(err);
                } else {
                    set_last_error("recv body: peer closed");
                }
                break;
            }
            if (s_http_chunked) feed_http_chunked(recv_buf, n);
            else rtcm_monitor_feed(recv_buf, n);
        }
        close_and_release_socket(sock);
        pthread_mutex_lock(&g_mu);
        g_stats.reconnects++;
        pthread_mutex_unlock(&g_mu);
        if (g_running) {
            wait_reconnect_backoff(backoff_sec);
            if (backoff_sec < 60) backoff_sec = backoff_sec > 30 ? 60 : backoff_sec * 2;
        }
    }
    return NULL;
}

int rtcm_monitor_start(const char *host, int port, const char *mount, const char *user, const char *pass,
                       const char *ntrip_ver)
{
    if (!host || !mount || port <= 0) return 0;
    pthread_mutex_lock(&g_mu);
    if (g_running) {
        pthread_mutex_unlock(&g_mu);
        return 1;
    }
    memset(&g_cfg, 0, sizeof(g_cfg));
    memset(&g_stats, 0, sizeof(g_stats));
    s_frame_used = 0;
    reset_http_body_state();
    g_sock = -1;
    snprintf(g_cfg.host, sizeof(g_cfg.host), "%s", host);
    g_cfg.port = port;
    snprintf(g_cfg.mount, sizeof(g_cfg.mount), "%s", mount);
    if (user) snprintf(g_cfg.user, sizeof(g_cfg.user), "%s", user);
    if (pass) snprintf(g_cfg.pass, sizeof(g_cfg.pass), "%s", pass);
    copy_ntrip_version_field(ntrip_ver, g_cfg.ntrip_ver, sizeof(g_cfg.ntrip_ver));
    g_running = 1;
    g_stats.running = 1;
    snprintf(g_stats.state, sizeof(g_stats.state), "CONNECTING");
    pthread_mutex_unlock(&g_mu);
    ionospp_rtcm_nav_reset_stream();
    if (pthread_create(&g_thread, NULL, monitor_thread, NULL) != 0) {
        pthread_mutex_lock(&g_mu);
        g_running = 0;
        g_stats.running = 0;
        snprintf(g_stats.last_error, sizeof(g_stats.last_error), "pthread_create failed");
        pthread_mutex_unlock(&g_mu);
        return 0;
    }
    g_thread_started = 1;
    return 1;
}

void rtcm_monitor_stop(void)
{
    int sock;
    pthread_mutex_lock(&g_mu);
    g_running = 0;
    g_stats.running = 0;
    g_stats.connected = 0;
    snprintf(g_stats.state, sizeof(g_stats.state), "STOPPED");
    s_frame_used = 0;
    sock = g_sock;
    pthread_mutex_unlock(&g_mu);
    if (sock >= 0) shutdown(sock, SHUT_RDWR);
    if (g_thread_started) {
        pthread_join(g_thread, NULL);
        g_thread_started = 0;
    }
    pthread_mutex_lock(&g_mu);
    g_sock = -1;
    pthread_mutex_unlock(&g_mu);
}

void rtcm_monitor_get_summary(char *out, int out_len)
{
    rtcm_monitor_stats_t s;
    if (!out || out_len <= 0) return;
    pthread_mutex_lock(&g_mu);
    s = g_stats;
    pthread_mutex_unlock(&g_mu);
    snprintf(out, (size_t)out_len,
             "running=%d,connected=%d,state=%s,bytes=%llu,frames=%llu,crc_ok=%llu,crc_fail=%llu,"
             "eph_total=%llu,ssr_total=%llu,last_type=%d,"
             "1019=%llu,1020=%llu,1041=%llu,1042=%llu,1043=%llu,1044=%llu,1045=%llu,1046=%llu,other=%llu,"
             "reconnects=%llu,cycles=%llu,last_error=%s",
             s.running, s.connected, s.state,
             (unsigned long long)s.bytes_total,
             (unsigned long long)s.frames_total,
             (unsigned long long)s.crc_ok,
             (unsigned long long)s.crc_fail,
             (unsigned long long)s.eph_total,
             (unsigned long long)s.ssr_total,
             s.last_type,
             (unsigned long long)s.t1019,
             (unsigned long long)s.t1020,
             (unsigned long long)s.t1041,
             (unsigned long long)s.t1042,
             (unsigned long long)s.t1043,
             (unsigned long long)s.t1044,
             (unsigned long long)s.t1045,
             (unsigned long long)s.t1046,
             (unsigned long long)s.other,
             (unsigned long long)s.reconnects,
             (unsigned long long)s.connect_cycles,
             s.last_error);
}

#ifdef __cplusplus
}
#endif
