#include "telemetry.h"
#include "esp_wifi.h"
#include "esp_heap_caps.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>

static mimi_telemetry_t g_telem = {
    .motor_l    = 0,
    .motor_r    = 0,
    .claw_angle = 0,
    .tof_mm     = -1,
    .tof2_mm    = -1,
    .chain_tof_mm = -1,
    .line       = { -1, -1, -1, -1 },
    .vbat_mv    = -1,
    .rssi       = 0,
    .heap_free  = 0,
    .last_tool  = "---",
    .msg_in     = "---",
    .msg_out    = "---",
    .imu_ax = 0, .imu_ay = 0, .imu_az = 0,
    .imu_gx = 0, .imu_gy = 0, .imu_gz = 0,
    .imu_ok = false,
};

void telemetry_init(void) {
    g_telem.mutex = xSemaphoreCreateMutex();
}

/* 長い文字列を切り詰めてコピーする。UTF-8の文字の途中では切らない（不正なJSONになるため）。 */
static void copy_utf8(char *dst, const char *src, size_t dst_len) {
    size_t n = strnlen(src, dst_len);
    if (n == dst_len) {
        n = dst_len - 1;
        while (n > 0 && ((unsigned char)src[n] & 0xC0) == 0x80) n--;   /* 文字の先頭まで戻る */
    }
    memcpy(dst, src, n);
    dst[n] = '\0';
}

/* ---- 書き込みAPI ---- */

void telemetry_set_motor(int left, int right) {
    if (xSemaphoreTake(g_telem.mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        g_telem.motor_l = left;
        g_telem.motor_r = right;
        xSemaphoreGive(g_telem.mutex);
    }
}

void telemetry_set_claw(int angle) {
    if (xSemaphoreTake(g_telem.mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        g_telem.claw_angle = angle;
        xSemaphoreGive(g_telem.mutex);
    }
}

void telemetry_set_last_tool(const char *name) {
    if (!name) return;
    if (xSemaphoreTake(g_telem.mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        copy_utf8(g_telem.last_tool, name, TELEM_TOOL_LEN);
        xSemaphoreGive(g_telem.mutex);
    }
}

void telemetry_set_msg_in(const char *msg) {
    if (!msg) return;
    if (xSemaphoreTake(g_telem.mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        copy_utf8(g_telem.msg_in, msg, TELEM_MSG_LEN);
        xSemaphoreGive(g_telem.mutex);
    }
}

void telemetry_set_msg_out(const char *msg) {
    if (!msg) return;
    if (xSemaphoreTake(g_telem.mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        copy_utf8(g_telem.msg_out, msg, TELEM_MSG_LEN);
        xSemaphoreGive(g_telem.mutex);
    }
}

void telemetry_set_tof(int mm) {
    if (xSemaphoreTake(g_telem.mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        g_telem.tof_mm = mm;
        xSemaphoreGive(g_telem.mutex);
    }
}

void telemetry_set_tof2(int mm) {
    if (xSemaphoreTake(g_telem.mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        g_telem.tof2_mm = mm;
        xSemaphoreGive(g_telem.mutex);
    }
}

void telemetry_get_rc(int *tof_mm, int *tof2_mm, int *vbat_mv) {
    int a = -1, b = -1, c = -1;
    if (xSemaphoreTake(g_telem.mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        a = g_telem.tof_mm; b = g_telem.tof2_mm; c = g_telem.vbat_mv;
        xSemaphoreGive(g_telem.mutex);
    }
    if (tof_mm)  *tof_mm  = a;
    if (tof2_mm) *tof2_mm = b;
    if (vbat_mv) *vbat_mv = c;
}

void telemetry_set_chain_tof(int mm) {
    if (xSemaphoreTake(g_telem.mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        g_telem.chain_tof_mm = mm;
        xSemaphoreGive(g_telem.mutex);
    }
}

void telemetry_set_line(int c0, int c1, int c2, int c3) {
    if (xSemaphoreTake(g_telem.mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        g_telem.line[0] = c0; g_telem.line[1] = c1;
        g_telem.line[2] = c2; g_telem.line[3] = c3;
        xSemaphoreGive(g_telem.mutex);
    }
}

void telemetry_set_vbat(int mv) {
    if (xSemaphoreTake(g_telem.mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        g_telem.vbat_mv = mv;
        xSemaphoreGive(g_telem.mutex);
    }
}

void telemetry_set_imu(float ax, float ay, float az,
                        float gx, float gy, float gz) {
    if (xSemaphoreTake(g_telem.mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        g_telem.imu_ax = ax; g_telem.imu_ay = ay; g_telem.imu_az = az;
        g_telem.imu_gx = gx; g_telem.imu_gy = gy; g_telem.imu_gz = gz;
        g_telem.imu_ok = true;
        xSemaphoreGive(g_telem.mutex);
    }
}

/* ---- JSON シリアライズ ---- */

/* buf の *n 文字目から書き足す。入り切らなければ false（*n は進めない）。 */
static bool append_fmt(char *buf, size_t len, size_t *n, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    int w = vsnprintf(buf + *n, len - *n, fmt, ap);
    va_end(ap);
    if (w < 0 || (size_t)w >= len - *n) return false;
    *n += w;
    return true;
}

// JSON文字列として安全にエスケープして書き足す。
// " \ \n \r \t および制御文字(<0x20) をすべて処理する。
// これを怠ると Telegram メッセージの改行で JSON.parse が例外を投げ、
// ブラウザ側のテレメトリ更新が全停止する。
static bool append_escaped(char *buf, size_t len, size_t *n, const char *src) {
    for (; *src; src++) {
        unsigned char c = (unsigned char)*src;
        bool ok;
        if      (c == '"')  ok = append_fmt(buf, len, n, "\\\"");
        else if (c == '\\') ok = append_fmt(buf, len, n, "\\\\");
        else if (c == '\n') ok = append_fmt(buf, len, n, "\\n");
        else if (c == '\r') ok = append_fmt(buf, len, n, "\\r");
        else if (c == '\t') ok = append_fmt(buf, len, n, "\\t");
        else if (c < 0x20)  ok = append_fmt(buf, len, n, "\\u%04x", c);
        else                ok = append_fmt(buf, len, n, "%c", c);
        if (!ok) return false;
    }
    return true;
}

int telemetry_to_json(char *buf, size_t len) {
    // WiFi RSSI を毎回更新
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        g_telem.rssi = ap.rssi;
    }
    g_telem.heap_free = (int)esp_get_free_heap_size();

    /* 途中で切れたJSONは返さない。全体が書けたときだけ長さを返し、それ以外は 0 と空文字列。 */
    if (len == 0) return 0;
    buf[0] = '\0';
    size_t n = 0;
    bool ok = false;
    if (xSemaphoreTake(g_telem.mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        ok = append_fmt(buf, len, &n,
                "{"
                "\"motor_l\":%d,"
                "\"motor_r\":%d,"
                "\"claw_angle\":%d,"
                "\"tof_mm\":%d,"
                "\"tof2_mm\":%d,"
                "\"chain_tof_mm\":%d,"
                "\"line\":[%d,%d,%d,%d],"
                "\"vbat_mv\":%d,"
                "\"rssi\":%d,"
                "\"heap_free\":%d,"
                "\"last_tool\":\"",
                g_telem.motor_l, g_telem.motor_r, g_telem.claw_angle,
                g_telem.tof_mm,
                g_telem.tof2_mm,
                g_telem.chain_tof_mm,
                g_telem.line[0], g_telem.line[1], g_telem.line[2], g_telem.line[3],
                g_telem.vbat_mv,
                g_telem.rssi,    g_telem.heap_free)
          && append_escaped(buf, len, &n, g_telem.last_tool)
          && append_fmt(buf, len, &n, "\",\"msg_in\":\"")
          && append_escaped(buf, len, &n, g_telem.msg_in)
          && append_fmt(buf, len, &n, "\",\"msg_out\":\"")
          && append_escaped(buf, len, &n, g_telem.msg_out)
          && append_fmt(buf, len, &n,
                "\","
                "\"imu_ok\":%s,"
                "\"imu_ax\":%.2f,\"imu_ay\":%.2f,\"imu_az\":%.2f,"
                "\"imu_gx\":%.1f,\"imu_gy\":%.1f,\"imu_gz\":%.1f"
                "}",
                g_telem.imu_ok ? "true" : "false",
                g_telem.imu_ax, g_telem.imu_ay, g_telem.imu_az,
                g_telem.imu_gx, g_telem.imu_gy, g_telem.imu_gz);
        xSemaphoreGive(g_telem.mutex);
    }
    if (!ok) {
        buf[0] = '\0';
        return 0;
    }
    return (int)n;
}
