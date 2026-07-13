#include "telemetry.h"
#include "esp_wifi.h"
#include "esp_heap_caps.h"
#include <string.h>
#include <stdio.h>

static mimi_telemetry_t g_telem = {
    .motor_l    = 0,
    .motor_r    = 0,
    .claw_angle = 0,
    .tof_mm     = -1,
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
        strlcpy(g_telem.last_tool, name, TELEM_TOOL_LEN);
        xSemaphoreGive(g_telem.mutex);
    }
}

void telemetry_set_msg_in(const char *msg) {
    if (!msg) return;
    if (xSemaphoreTake(g_telem.mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        strlcpy(g_telem.msg_in, msg, TELEM_MSG_LEN);
        xSemaphoreGive(g_telem.mutex);
    }
}

void telemetry_set_msg_out(const char *msg) {
    if (!msg) return;
    if (xSemaphoreTake(g_telem.mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        strlcpy(g_telem.msg_out, msg, TELEM_MSG_LEN);
        xSemaphoreGive(g_telem.mutex);
    }
}

void telemetry_set_tof(int mm) {
    if (xSemaphoreTake(g_telem.mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        g_telem.tof_mm = mm;
        xSemaphoreGive(g_telem.mutex);
    }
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

// JSON文字列として安全にエスケープする。
// " \ \n \r \t および制御文字(<0x20) をすべて処理する。
// これを怠ると Telegram メッセージの改行で JSON.parse が例外を投げ、
// ブラウザ側のテレメトリ更新が全停止する。
static int escape_json_str(const char *src, char *dst, size_t dst_len) {
    size_t i = 0;
    int out = 0;
    while (src[i] && out + 7 < (int)dst_len) {  // \uXXXX + null = 7bytes余裕
        unsigned char c = (unsigned char)src[i++];
        if      (c == '"')  { dst[out++]='\\'; dst[out++]='"';  }
        else if (c == '\\') { dst[out++]='\\'; dst[out++]='\\'; }
        else if (c == '\n') { dst[out++]='\\'; dst[out++]='n';  }
        else if (c == '\r') { dst[out++]='\\'; dst[out++]='r';  }
        else if (c == '\t') { dst[out++]='\\'; dst[out++]='t';  }
        else if (c < 0x20) {
            // その他の制御文字: \uXXXX 形式
            out += snprintf(dst + out, dst_len - out, "\\u%04x", c);
        } else {
            dst[out++] = (char)c;
        }
    }
    dst[out] = '\0';
    return out;
}

int telemetry_to_json(char *buf, size_t len) {
    // WiFi RSSI を毎回更新
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        g_telem.rssi = ap.rssi;
    }
    g_telem.heap_free = (int)esp_get_free_heap_size();

    int n = 0;
    if (xSemaphoreTake(g_telem.mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        char e_in [TELEM_MSG_LEN * 2];
        char e_out[TELEM_MSG_LEN * 2];
        escape_json_str(g_telem.msg_in,  e_in,  sizeof(e_in));
        escape_json_str(g_telem.msg_out, e_out, sizeof(e_out));

        n = snprintf(buf, len,
            "{"
            "\"motor_l\":%d,"
            "\"motor_r\":%d,"
            "\"claw_angle\":%d,"
            "\"tof_mm\":%d,"
            "\"chain_tof_mm\":%d,"
            "\"line\":[%d,%d,%d,%d],"
            "\"vbat_mv\":%d,"
            "\"rssi\":%d,"
            "\"heap_free\":%d,"
            "\"last_tool\":\"%s\","
            "\"msg_in\":\"%s\","
            "\"msg_out\":\"%s\","
            "\"imu_ok\":%s,"
            "\"imu_ax\":%.2f,\"imu_ay\":%.2f,\"imu_az\":%.2f,"
            "\"imu_gx\":%.1f,\"imu_gy\":%.1f,\"imu_gz\":%.1f"
            "}",
            g_telem.motor_l, g_telem.motor_r, g_telem.claw_angle,
            g_telem.tof_mm,
            g_telem.chain_tof_mm,
            g_telem.line[0], g_telem.line[1], g_telem.line[2], g_telem.line[3],
            g_telem.vbat_mv,
            g_telem.rssi,    g_telem.heap_free,
            g_telem.last_tool, e_in, e_out,
            g_telem.imu_ok ? "true" : "false",
            g_telem.imu_ax, g_telem.imu_ay, g_telem.imu_az,
            g_telem.imu_gx, g_telem.imu_gy, g_telem.imu_gz);
        xSemaphoreGive(g_telem.mutex);
    }
    return n;
}
