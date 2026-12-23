#include "tools/tool_robot.h"
#include "telemetry.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "cJSON.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include <string.h>
#include <stdio.h>

static const char *TAG = "tool_robot";

/* ===== ATOM Lite Bridge (UART2, Port A: G1/G2, 115200 8N1) =====
 *
 * Atomic Motion Base (addr=0x38, I2C SDA=G25/SCL=G21) への直接アクセスは
 * ATOM Lite 側 (ATOM_Lite_Motion_Bridge.ino, HardwareSerial(2)) に移管済み。
 * S3R-CAM Port A (G1/G2) から Groveケーブルで ATOM Lite Port A/Grove
 * (RX=G32/TX=G26) に直結し、UARTで「ATOM Lite Bridge」プロトコルを送受信する。
 * この内部I2C(addr=0x38)はS3R-CAM側からは見えない（addr=0x42は存在しない）。
 *
 * ⚠️ S3R-CAM側 G1/G2 の TX/RX 割り当ては未確定。配線後に応答が得られない
 *    場合は BRIDGE_TX_PIN/BRIDGE_RX_PIN を入れ替えること。
 *
 * パケット形式:
 *   [0xAA][0x55][LEN][0x01][CMD][...DATA...][CRC8][0x55][0xAA]
 *   LEN  = INDEX_ID(0x01) + CMD + DATA の合計バイト数 (CRC8は含まない)
 *   CRC8 = INDEX_ID, CMD, DATA各バイトの単純合計を8bitでラップ
 *
 * 応答（ATOM Lite → S3R-CAM）も同じ枠で、CMDの位置に ACK(0x06)/NAK(0x15) を入れ、
 * DATAに元のCMDをエコーバックする (常に9byte固定: AA 55 03 01 STATUS ECHO_CMD CRC 55 AA)
 * 受信は ATOM Lite 側と同様の状態機械 (WAIT_H1〜WAIT_F2) でバイト単位にパースする。
 */
#define BRIDGE_UART_PORT     UART_NUM_1
#define BRIDGE_TX_PIN        1
#define BRIDGE_RX_PIN        2
#define BRIDGE_BAUD          115200
#define BRIDGE_RX_BUF_SIZE   256
#define BRIDGE_TX_BUF_SIZE   256
#define BRIDGE_TIMEOUT_MS    500  /* 200→500ms: VoiceS3R の ToF 測距中(最大100ms)に
                                    * SET_MOTORS が届いた場合のレスポンス遅延を吸収 */
#define BRIDGE_RESP_BODY_MAX 8   // 応答body(INDEX_ID+STATUS+ECHO_CMD)の最大長

#define BRIDGE_CMD_SET_MOTORS    0x60  // data=[m1(int8), m2(int8)]
#define BRIDGE_CMD_SET_SERVO     0x61  // data=[ch(1-4), angle(0-180)]
#define BRIDGE_CMD_SERVO_DETACH  0x62  // data=[ch(1-4)]
#define BRIDGE_CMD_STOP_ALL      0x63  // data なし
#define BRIDGE_CMD_HEARTBEAT     0xFD  // data なし

#define BRIDGE_ACK   0x06
#define BRIDGE_NAK   0x15

/* クロー用サーボの論理チャンネル番号 (Atomic Motion Base CH1) */
#define SERVO_CH1           1

#define CLAW_OPEN_ANGLE     30
#define CLAW_CLOSE_ANGLE    155  // 170°はハードストップに当たって加熱するため155°に抑制
#define CLAW_ANGLE_MIN      20
#define CLAW_ANGLE_MAX      165  // 170°のハードストップ手前まで。保持してもストール発熱しない範囲

/* クローのOpen/Close角度は実行時可変（ダッシュボードから調整）。 */
static volatile int s_claw_open_angle  = CLAW_OPEN_ANGLE;
static volatile int s_claw_close_angle = CLAW_CLOSE_ANGLE;

#define INVERT_LEFT         true
#define INVERT_RIGHT        false

#define LEFT_TRIM           0
#define RIGHT_TRIM          10

static bool s_initialized = false;
static int s_left_trim  = LEFT_TRIM;
static int s_right_trim = RIGHT_TRIM;
static TimerHandle_t s_servo_watchdog = NULL;
static SemaphoreHandle_t s_bridge_mutex = NULL;

#define BRIDGE_CMD_GET_TOF  0xFE  // VoiceS3R が Port B の VL53L0X を読んで返す
#define BRIDGE_CMD_GET_LINE 0xFC  // VoiceS3R が 0x49 のラインセンサを読んで返す
#define BRIDGE_CMD_GET_VBAT 0xF7  // VoiceS3R が INA226(0x40) を読んでバッテリー電圧mVを返す
#define BRIDGE_CMD_GET_TOF2      0xF2  // 2台目ToF(上段/VL53L0X, Port B想定)の距離取得
#define BRIDGE_CMD_GET_CHAIN_TOF 0xF3  // VoiceS3R が M5Stack Chain ToF(VL53L0C, UARTデイジーチェーン,
                                        // Port B/Port Cどちらでも自動検出)を読んで返す(トライアル)

#define SERVO_WATCHDOG_MS   3000

static uint8_t bridge_crc8(const uint8_t *buf, size_t len)
{
    uint8_t sum = 0;
    for (size_t i = 0; i < len; i++) sum = (uint8_t)(sum + buf[i]);
    return sum;
}

/* 受信状態機械: ATOM Lite側 (ATOM_Lite_Motion_Bridge.ino) と同様に
 * [0xAA][0x55][LEN][...BODY(LEN bytes)...][CRC8][0x55][0xAA] をバイト単位でパースする。
 * BODY = [INDEX_ID, STATUS(ACK/NAK), ECHO_CMD] (LEN=3)。
 * CRC8検証・末尾フレーマ確認に成功すると true を返し、status/echo_cmdを書き出す。
 * 全体タイムアウト(BRIDGE_TIMEOUT_MS)以内に有効フレームを得られなければ false。 */
static bool bridge_recv_frame(uint8_t *out_status, uint8_t *out_echo_cmd)
{
    enum { WAIT_H1, WAIT_H2, WAIT_LEN, WAIT_BODY, WAIT_CRC, WAIT_F1, WAIT_F2 } state = WAIT_H1;
    uint8_t body[BRIDGE_RESP_BODY_MAX];
    uint8_t body_len = 0, body_idx = 0, crc_recv = 0;
    int64_t deadline_us = esp_timer_get_time() + (int64_t)BRIDGE_TIMEOUT_MS * 1000;

    while (1) {
        int64_t remain_us = deadline_us - esp_timer_get_time();
        if (remain_us <= 0) return false;
        TickType_t remain_ticks = pdMS_TO_TICKS((remain_us + 999) / 1000);
        if (remain_ticks == 0) remain_ticks = 1;

        uint8_t b;
        if (uart_read_bytes(BRIDGE_UART_PORT, &b, 1, remain_ticks) != 1) return false;

        switch (state) {
        case WAIT_H1:
            if (b == 0xAA) state = WAIT_H2;
            break;
        case WAIT_H2:
            state = (b == 0x55) ? WAIT_LEN : WAIT_H1;
            break;
        case WAIT_LEN:
            if (b == 0 || b > BRIDGE_RESP_BODY_MAX) {
                state = WAIT_H1; // 異常LEN → 再同期
                break;
            }
            body_len = b;
            body_idx = 0;
            state = WAIT_BODY;
            break;
        case WAIT_BODY:
            body[body_idx++] = b;
            if (body_idx >= body_len) state = WAIT_CRC;
            break;
        case WAIT_CRC:
            crc_recv = b;
            state = WAIT_F1;
            break;
        case WAIT_F1:
            state = (b == 0x55) ? WAIT_F2 : WAIT_H1;
            break;
        case WAIT_F2:
            if (b != 0xAA) { state = WAIT_H1; break; }
            if (bridge_crc8(body, body_len) != crc_recv) {
                state = WAIT_H1; // CRC不一致 → 再同期して継続
                break;
            }
            if (body_len < 3) {
                state = WAIT_H1; // STATUS/ECHO_CMDが無い不正フレーム
                break;
            }
            *out_status   = body[1];
            *out_echo_cmd = body[2];
            return true;
        }
    }
}

/* ATOM Lite Bridge (UART2, Port A) へコマンドパケットを送信し、ACK/NAK 応答を待つ。
 * フレーム検証・ACK/NAK判定を含めて最大3回までリトライする。 */
static esp_err_t bridge_send_cmd(uint8_t cmd, const uint8_t *data, uint8_t data_len)
{
    if (!s_initialized) return ESP_ERR_INVALID_STATE;

    uint8_t pkt[16];
    uint8_t len_field = (uint8_t)(2 /* id+cmd */ + data_len); // CRC8は含まない
    uint8_t idx = 0;
    pkt[idx++] = 0xAA;
    pkt[idx++] = 0x55;
    pkt[idx++] = len_field;
    pkt[idx++] = 0x01; // INDEX_ID
    pkt[idx++] = cmd;
    for (uint8_t i = 0; i < data_len; i++) pkt[idx++] = data[i];
    pkt[idx++] = bridge_crc8(&pkt[3], len_field); // id+cmd+data の総和
    pkt[idx++] = 0x55;
    pkt[idx++] = 0xAA;

    if (s_bridge_mutex && xSemaphoreTake(s_bridge_mutex, pdMS_TO_TICKS(500)) != pdTRUE) {
        ESP_LOGW(TAG, "bridge_send_cmd 0x%02X: mutex timeout", cmd);
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t _ret = ESP_ERR_TIMEOUT;
    for (int attempt = 1; attempt <= 3; attempt++) {
        uart_flush_input(BRIDGE_UART_PORT);
        int written = uart_write_bytes(BRIDGE_UART_PORT, (const char *)pkt, idx);
        if (written != idx) {
            ESP_LOGW(TAG, "bridge cmd=0x%02X: uart_write_bytes failed (attempt %d/3): wrote %d/%d bytes",
                     cmd, attempt, written, idx);
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        uint8_t status = 0, echo_cmd = 0;
        if (!bridge_recv_frame(&status, &echo_cmd)) {
            ESP_LOGW(TAG, "bridge cmd=0x%02X: no valid response within %dms (attempt %d/3)"
                          " — check Port A TX/RX wiring (G1/G2 swap?)", cmd, BRIDGE_TIMEOUT_MS, attempt);
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        if (echo_cmd != cmd) {
            ESP_LOGW(TAG, "bridge cmd=0x%02X: echoed cmd mismatch (got 0x%02X)", cmd, echo_cmd);
        }
        if (status == BRIDGE_NAK) {
            ESP_LOGW(TAG, "bridge cmd=0x%02X: NAK from ATOM Lite Bridge", cmd);
            _ret = ESP_FAIL;
            break;
        }
        if (status != BRIDGE_ACK) {
            ESP_LOGW(TAG, "bridge cmd=0x%02X: unexpected status 0x%02X", cmd, status);
            _ret = ESP_ERR_INVALID_RESPONSE;
            break;
        }
        _ret = ESP_OK;
        break;
    }
    if (_ret == ESP_ERR_TIMEOUT) {
        ESP_LOGE(TAG, "bridge cmd=0x%02X: failed after 3 attempts"
                      " — check Port A TX/RX wiring (G1/G2 swap?)", cmd);
    }
    if (s_bridge_mutex) xSemaphoreGive(s_bridge_mutex);
    return _ret;
}

/* VoiceS3R の VL53L0X 読み取り: CMD_GET_TOF (0xFE) を送信し 11byte 応答を受信。
 * 応答: AA 55 05 01 ACK(06) FE mm_H mm_L CRC 55 AA
 * 0xFFFF が返った場合はセンサー未検出または測距失敗。 */
esp_err_t bridge_get_tof(uint16_t *mm)
{
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    if (!mm) return ESP_ERR_INVALID_ARG;

    uint8_t pkt[9];
    uint8_t len_field = 2; /* INDEX_ID + CMD */
    uint8_t idx = 0;
    pkt[idx++] = 0xAA; pkt[idx++] = 0x55;
    pkt[idx++] = len_field;
    pkt[idx++] = 0x01; pkt[idx++] = BRIDGE_CMD_GET_TOF;
    pkt[idx++] = bridge_crc8(&pkt[3], len_field);
    pkt[idx++] = 0x55; pkt[idx++] = 0xAA;

    if (s_bridge_mutex && xSemaphoreTake(s_bridge_mutex, pdMS_TO_TICKS(600)) != pdTRUE) {
        ESP_LOGW(TAG, "bridge_get_tof: mutex timeout (another cmd in flight?)");
        return ESP_ERR_TIMEOUT;
    }

    uart_flush_input(BRIDGE_UART_PORT);
    int sent = uart_write_bytes(BRIDGE_UART_PORT, (const char *)pkt, idx);
    if (sent != idx) {
        ESP_LOGE(TAG, "bridge_get_tof: uart_write failed (%d/%d)", sent, idx);
        if (s_bridge_mutex) xSemaphoreGive(s_bridge_mutex);
        return ESP_FAIL;
    }

    /* 応答パーサ: LEN=5 の拡張フレームを受け付ける (既存 BRIDGE_RESP_BODY_MAX=8 の範囲内) */
    enum { WAIT_H1, WAIT_H2, WAIT_LEN, WAIT_BODY, WAIT_CRC, WAIT_F1, WAIT_F2 } state = WAIT_H1;
    uint8_t body[8] = {0};
    uint8_t body_len = 0, body_idx = 0;
    int64_t deadline_us = esp_timer_get_time() + 500000LL; /* 500ms: VL53L0X測距込み */

    esp_err_t ret = ESP_ERR_TIMEOUT;
    while (esp_timer_get_time() < deadline_us) {
        uint8_t b;
        TickType_t remain = pdMS_TO_TICKS((deadline_us - esp_timer_get_time()) / 1000 + 1);
        if (uart_read_bytes(BRIDGE_UART_PORT, &b, 1, remain) != 1) break;

        switch (state) {
        case WAIT_H1: if (b == 0xAA) state = WAIT_H2; break;
        case WAIT_H2: state = (b == 0x55) ? WAIT_LEN : WAIT_H1; break;
        case WAIT_LEN:
            if (b == 0 || b > 8) { state = WAIT_H1; break; }
            body_len = b; body_idx = 0; state = WAIT_BODY; break;
        case WAIT_BODY:
            body[body_idx++] = b;
            if (body_idx >= body_len) { state = WAIT_CRC; }
            break;
        case WAIT_CRC:
            if (bridge_crc8(body, body_len) != b) { state = WAIT_H1; break; }
            state = WAIT_F1; break;
        case WAIT_F1: state = (b == 0x55) ? WAIT_F2 : WAIT_H1; break;
        case WAIT_F2:
            if (b == 0xAA && body_len >= 5 &&
                body[0] == 0x01 && body[1] == BRIDGE_ACK && body[2] == BRIDGE_CMD_GET_TOF) {
                uint16_t raw = ((uint16_t)body[3] << 8) | body[4];
                /* VoiceS3R側の特殊値:
                 *   0xFFFF = センサー検出不可 → ESP_ERR_NOT_FOUND
                 *   0xFFFE = 動作中だが対象なし → ESP_OK のまま値を通し、
                 *            呼び出し側(tool_tof.c)が「測定値なし」として扱う */
                if (raw == 0xFFFF) {
                    ret = ESP_ERR_NOT_FOUND;
                } else {
                    *mm = raw;
                    ret = ESP_OK;
                }
            } else {
                ESP_LOGW(TAG, "bridge_get_tof: unexpected frame len=%d b0=%02X b1=%02X b2=%02X",
                         body_len, body[0], body[1], body[2]);
                ret = ESP_ERR_INVALID_RESPONSE;
            }
            goto done;
        }
    }
done:
    if (s_bridge_mutex) xSemaphoreGive(s_bridge_mutex);
    return ret;
}

/* VoiceS3R 経由で INA226 のバッテリー電圧を読む: CMD_GET_VBAT(0xF7) を送信。
 * 応答: AA 55 05 01 ACK F7 mv_H mv_L CRC 55 AA。0xFFFF=INA226非搭載。 */
esp_err_t bridge_get_vbat(uint16_t *mv)
{
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    if (!mv) return ESP_ERR_INVALID_ARG;

    uint8_t pkt[9];
    uint8_t idx = 0;
    pkt[idx++] = 0xAA; pkt[idx++] = 0x55;
    pkt[idx++] = 2;
    pkt[idx++] = 0x01; pkt[idx++] = BRIDGE_CMD_GET_VBAT;
    pkt[idx++] = bridge_crc8(&pkt[3], 2);
    pkt[idx++] = 0x55; pkt[idx++] = 0xAA;

    if (s_bridge_mutex && xSemaphoreTake(s_bridge_mutex, pdMS_TO_TICKS(400)) != pdTRUE)
        return ESP_ERR_TIMEOUT;
    uart_flush_input(BRIDGE_UART_PORT);
    uart_write_bytes(BRIDGE_UART_PORT, (const char *)pkt, idx);

    enum { WAIT_H1, WAIT_H2, WAIT_LEN, WAIT_BODY, WAIT_CRC, WAIT_F1, WAIT_F2 } st = WAIT_H1;
    uint8_t body[8] = {0};
    uint8_t body_len = 0, body_idx = 0;
    int64_t deadline_us = esp_timer_get_time() + 250000LL;
    esp_err_t ret = ESP_ERR_TIMEOUT;

    while (esp_timer_get_time() < deadline_us) {
        uint8_t b;
        TickType_t remain = pdMS_TO_TICKS((deadline_us - esp_timer_get_time()) / 1000 + 1);
        if (uart_read_bytes(BRIDGE_UART_PORT, &b, 1, remain) != 1) break;
        switch (st) {
        case WAIT_H1: if (b == 0xAA) st = WAIT_H2; break;
        case WAIT_H2: st = (b == 0x55) ? WAIT_LEN : WAIT_H1; break;
        case WAIT_LEN:
            if (b == 0 || b > 8) { st = WAIT_H1; break; }
            body_len = b; body_idx = 0; st = WAIT_BODY; break;
        case WAIT_BODY:
            body[body_idx++] = b;
            if (body_idx >= body_len) st = WAIT_CRC;
            break;
        case WAIT_CRC:
            if (bridge_crc8(body, body_len) != b) { st = WAIT_H1; break; }
            st = WAIT_F1; break;
        case WAIT_F1: st = (b == 0x55) ? WAIT_F2 : WAIT_H1; break;
        case WAIT_F2:
            if (b == 0xAA && body_len >= 5 &&
                body[0] == 0x01 && body[1] == BRIDGE_ACK && body[2] == BRIDGE_CMD_GET_VBAT) {
                uint16_t raw = ((uint16_t)body[3] << 8) | body[4];
                if (raw == 0xFFFF) ret = ESP_ERR_NOT_FOUND;
                else { *mv = raw; ret = ESP_OK; }
            } else {
                ret = ESP_ERR_INVALID_RESPONSE;
            }
            goto vbat_done;
        }
    }
vbat_done:
    if (s_bridge_mutex) xSemaphoreGive(s_bridge_mutex);
    return ret;
}

/* トライアル: VoiceS3R 経由で M5Stack Chain ToF(VL53L0C, UARTデイジーチェーン)を読む。
 * CMD_GET_CHAIN_TOF(0xF3) を送信。VoiceS3R側は起動時に Port B/Port C いずれの
 * Groveケーブル配線でも自動検出する(候補ピンスキャン)。
 * 応答: AA 55 05 01 ACK F3 mm_H mm_L CRC 55 AA。0xFFFF=未検出/測距失敗。 */
esp_err_t bridge_get_chain_tof(uint16_t *mm)
{
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    if (!mm) return ESP_ERR_INVALID_ARG;

    uint8_t pkt[9];
    uint8_t idx = 0;
    pkt[idx++] = 0xAA; pkt[idx++] = 0x55;
    pkt[idx++] = 2;
    pkt[idx++] = 0x01; pkt[idx++] = BRIDGE_CMD_GET_CHAIN_TOF;
    pkt[idx++] = bridge_crc8(&pkt[3], 2);
    pkt[idx++] = 0x55; pkt[idx++] = 0xAA;

    if (s_bridge_mutex && xSemaphoreTake(s_bridge_mutex, pdMS_TO_TICKS(400)) != pdTRUE)
        return ESP_ERR_TIMEOUT;
    uart_flush_input(BRIDGE_UART_PORT);
    uart_write_bytes(BRIDGE_UART_PORT, (const char *)pkt, idx);

    enum { WAIT_H1, WAIT_H2, WAIT_LEN, WAIT_BODY, WAIT_CRC, WAIT_F1, WAIT_F2 } st = WAIT_H1;
    uint8_t body[8] = {0};
    uint8_t body_len = 0, body_idx = 0;
    int64_t deadline_us = esp_timer_get_time() + 300000LL; /* 300ms: Chain UART往復込み */
    esp_err_t ret = ESP_ERR_TIMEOUT;

    while (esp_timer_get_time() < deadline_us) {
        uint8_t b;
        TickType_t remain = pdMS_TO_TICKS((deadline_us - esp_timer_get_time()) / 1000 + 1);
        if (uart_read_bytes(BRIDGE_UART_PORT, &b, 1, remain) != 1) break;
        switch (st) {
        case WAIT_H1: if (b == 0xAA) st = WAIT_H2; break;
        case WAIT_H2: st = (b == 0x55) ? WAIT_LEN : WAIT_H1; break;
        case WAIT_LEN:
            if (b == 0 || b > 8) { st = WAIT_H1; break; }
            body_len = b; body_idx = 0; st = WAIT_BODY; break;
        case WAIT_BODY:
            body[body_idx++] = b;
            if (body_idx >= body_len) st = WAIT_CRC;
            break;
        case WAIT_CRC:
            if (bridge_crc8(body, body_len) != b) { st = WAIT_H1; break; }
            st = WAIT_F1; break;
        case WAIT_F1: st = (b == 0x55) ? WAIT_F2 : WAIT_H1; break;
        case WAIT_F2:
            if (b == 0xAA && body_len >= 5 &&
                body[0] == 0x01 && body[1] == BRIDGE_ACK && body[2] == BRIDGE_CMD_GET_CHAIN_TOF) {
                uint16_t raw = ((uint16_t)body[3] << 8) | body[4];
                if (raw == 0xFFFF) ret = ESP_ERR_NOT_FOUND;
                else { *mm = raw; ret = ESP_OK; }
            } else {
                ret = ESP_ERR_INVALID_RESPONSE;
            }
            goto chain_tof_done;
        }
    }
chain_tof_done:
    if (s_bridge_mutex) xSemaphoreGive(s_bridge_mutex);
    return ret;
}

/* 2台目ToF（上段/VL53L0X）を CMD_GET_TOF2(0xF2) で読む。
 * 1台目(bridge_get_tof)と同じ規約:
 *   0xFFFF → ESP_ERR_NOT_FOUND（センサー検出不可）
 *   0xFFFE → ESP_OK かつ *mm=TOF_RAW_NO_TARGET（動作中だが対象なし） */
esp_err_t bridge_get_tof2(uint16_t *mm)
{
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    if (!mm) return ESP_ERR_INVALID_ARG;

    uint8_t pkt[9];
    uint8_t idx = 0;
    pkt[idx++] = 0xAA; pkt[idx++] = 0x55;
    pkt[idx++] = 2;
    pkt[idx++] = 0x01; pkt[idx++] = BRIDGE_CMD_GET_TOF2;
    pkt[idx++] = bridge_crc8(&pkt[3], 2);
    pkt[idx++] = 0x55; pkt[idx++] = 0xAA;

    if (s_bridge_mutex && xSemaphoreTake(s_bridge_mutex, pdMS_TO_TICKS(400)) != pdTRUE)
        return ESP_ERR_TIMEOUT;
    uart_flush_input(BRIDGE_UART_PORT);
    uart_write_bytes(BRIDGE_UART_PORT, (const char *)pkt, idx);

    enum { WAIT_H1, WAIT_H2, WAIT_LEN, WAIT_BODY, WAIT_CRC, WAIT_F1, WAIT_F2 } st = WAIT_H1;
    uint8_t body[8] = {0};
    uint8_t body_len = 0, body_idx = 0;
    int64_t deadline_us = esp_timer_get_time() + 200000LL;
    esp_err_t ret = ESP_ERR_TIMEOUT;

    while (esp_timer_get_time() < deadline_us) {
        uint8_t b;
        TickType_t remain = pdMS_TO_TICKS((deadline_us - esp_timer_get_time()) / 1000 + 1);
        if (uart_read_bytes(BRIDGE_UART_PORT, &b, 1, remain) != 1) break;
        switch (st) {
        case WAIT_H1: if (b == 0xAA) st = WAIT_H2; break;
        case WAIT_H2: st = (b == 0x55) ? WAIT_LEN : WAIT_H1; break;
        case WAIT_LEN:
            if (b == 0 || b > 8) { st = WAIT_H1; break; }
            body_len = b; body_idx = 0; st = WAIT_BODY; break;
        case WAIT_BODY:
            body[body_idx++] = b;
            if (body_idx >= body_len) st = WAIT_CRC;
            break;
        case WAIT_CRC:
            if (bridge_crc8(body, body_len) != b) { st = WAIT_H1; break; }
            st = WAIT_F1; break;
        case WAIT_F1: st = (b == 0x55) ? WAIT_F2 : WAIT_H1; break;
        case WAIT_F2:
            if (b == 0xAA && body_len >= 5 &&
                body[0] == 0x01 && body[1] == BRIDGE_ACK && body[2] == BRIDGE_CMD_GET_TOF2) {
                uint16_t raw = ((uint16_t)body[3] << 8) | body[4];
                if (raw == 0xFFFF) ret = ESP_ERR_NOT_FOUND;
                else { *mm = raw; ret = ESP_OK; }
            } else {
                ret = ESP_ERR_INVALID_RESPONSE;
            }
            goto tof2_done;
        }
    }
tof2_done:
    if (s_bridge_mutex) xSemaphoreGive(s_bridge_mutex);
    return ret;
}

/* VoiceS3R 経由でラインセンサ(0x49)を読む: CMD_GET_LINE(0xFC) を送信し
 * 応答 AA 55 07 01 ACK FC d0 d1 d2 d3 CRC 55 AA から生4バイト(4ch)を取得。
 * buf4 に4バイト書き込む。デバイス無応答時は各バイト 0xFF。 */
esp_err_t bridge_get_line(uint8_t *buf4)
{
    if (!s_initialized) return ESP_ERR_INVALID_STATE;

    uint8_t pkt[9];
    uint8_t idx = 0;
    pkt[idx++] = 0xAA; pkt[idx++] = 0x55;
    pkt[idx++] = 2; /* INDEX_ID + CMD */
    pkt[idx++] = 0x01; pkt[idx++] = BRIDGE_CMD_GET_LINE;
    pkt[idx++] = bridge_crc8(&pkt[3], 2);
    pkt[idx++] = 0x55; pkt[idx++] = 0xAA;

    if (s_bridge_mutex && xSemaphoreTake(s_bridge_mutex, pdMS_TO_TICKS(600)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    uart_flush_input(BRIDGE_UART_PORT);
    uart_write_bytes(BRIDGE_UART_PORT, (const char *)pkt, idx);

    enum { WAIT_H1, WAIT_H2, WAIT_LEN, WAIT_BODY, WAIT_CRC, WAIT_F1, WAIT_F2 } state = WAIT_H1;
    uint8_t body[8] = {0};
    uint8_t body_len = 0, body_idx = 0;
    int64_t deadline_us = esp_timer_get_time() + 300000LL; /* 300ms */
    esp_err_t ret = ESP_ERR_TIMEOUT;

    while (esp_timer_get_time() < deadline_us) {
        uint8_t bb;
        TickType_t remain = pdMS_TO_TICKS((deadline_us - esp_timer_get_time()) / 1000 + 1);
        if (uart_read_bytes(BRIDGE_UART_PORT, &bb, 1, remain) != 1) break;
        switch (state) {
        case WAIT_H1: if (bb == 0xAA) state = WAIT_H2; break;
        case WAIT_H2: state = (bb == 0x55) ? WAIT_LEN : WAIT_H1; break;
        case WAIT_LEN:
            if (bb == 0 || bb > 8) { state = WAIT_H1; break; }
            body_len = bb; body_idx = 0; state = WAIT_BODY; break;
        case WAIT_BODY:
            body[body_idx++] = bb;
            if (body_idx >= body_len) state = WAIT_CRC;
            break;
        case WAIT_CRC:
            if (bridge_crc8(body, body_len) != bb) { state = WAIT_H1; break; }
            state = WAIT_F1; break;
        case WAIT_F1: state = (bb == 0x55) ? WAIT_F2 : WAIT_H1; break;
        case WAIT_F2:
            if (bb == 0xAA && body_len >= 7 &&
                body[0] == 0x01 && body[1] == BRIDGE_ACK && body[2] == BRIDGE_CMD_GET_LINE) {
                if (buf4) {
                    buf4[0] = body[3]; buf4[1] = body[4];
                    buf4[2] = body[5]; buf4[3] = body[6];
                }
                ret = ESP_OK;
            } else {
                ret = ESP_ERR_INVALID_RESPONSE;
            }
            goto line_done;
        }
    }
line_done:
    if (s_bridge_mutex) xSemaphoreGive(s_bridge_mutex);
    return ret;
}

static esp_err_t bridge_heartbeat(void)
{
    return bridge_send_cmd(BRIDGE_CMD_HEARTBEAT, NULL, 0);
}

static int8_t compute_motor_val(int ch, int speed)
{
    if (speed > 100)  speed = 100;
    if (speed < -100) speed = -100;
    if (ch == 0) speed = speed * (100 + s_left_trim)  / 100;
    if (ch == 1) speed = speed * (100 + s_right_trim) / 100;
    if (speed > 127)  speed = 127;
    if (speed < -127) speed = -127;
    int8_t val = (int8_t)speed;
    if (ch == 0 && INVERT_LEFT)  val = -val;
    if (ch == 1 && INVERT_RIGHT) val = -val;
    return val;
}

/* 両輪モーターを SET_MOTORS (0x60) で一括設定する。 */
static esp_err_t set_motors(int left_speed, int right_speed)
{
    int8_t lv = compute_motor_val(0, left_speed);
    int8_t rv = compute_motor_val(1, right_speed);
    ESP_LOGI(TAG, "set_motors: left=%d(0x%02X) right=%d(0x%02X) via ATOM Lite Bridge",
             lv, (uint8_t)lv, rv, (uint8_t)rv);
    uint8_t data[2] = {(uint8_t)lv, (uint8_t)rv};
    esp_err_t ret = bridge_send_cmd(BRIDGE_CMD_SET_MOTORS, data, sizeof(data));
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "set_motors: bridge SET_MOTORS failed (%s)", esp_err_to_name(ret));
    }
    telemetry_set_motor(left_speed, right_speed);  /* RC/手動時のPWMをダッシュボードに反映 */
    return ret;
}

static esp_err_t servo_set_angle(uint8_t ch, uint8_t angle)
{
    uint8_t data[2] = {ch, angle};
    return bridge_send_cmd(BRIDGE_CMD_SET_SERVO, data, sizeof(data));
}

static bool servo_detach(uint8_t ch)
{
    for (int attempt = 0; attempt < 5; attempt++) {
        uint8_t data[1] = {ch};
        if (bridge_send_cmd(BRIDGE_CMD_SERVO_DETACH, data, sizeof(data)) == ESP_OK) {
            ESP_LOGI(TAG, "servo CH%d detached via bridge (attempt %d)", ch, attempt + 1);
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    ESP_LOGE(TAG, "servo CH%d detach FAILED after 5 attempts — watchdog will retry", ch);
    return false;
}

static void servo_watchdog_cb(TimerHandle_t xTimer)
{
    ESP_LOGW(TAG, "servo watchdog fired — forcing detach + emergency park via bridge");
    servo_detach(SERVO_CH1);
    // デタッチ失敗の有無に関わらず、サーボをニュートラル(90°)に移動して
    // ハードストップへの圧力を除去する（最優先の安全動作）
    servo_set_angle(SERVO_CH1, 90);
    ESP_LOGW(TAG, "servo emergency parked at 90 deg");
    // 次の watchdog 発火はしない（90°に移動済みで危険状態は解消）
}

/* 可動範囲をハードウェア限界から少し内側に保つリリーフ角を計算する。
 * SERVO_DETACH が失敗した場合でもサーボをハードストップに押し付けない。 */
static esp_err_t servo_move_safe(uint8_t angle, uint32_t wait_ms)
{
    ESP_LOGI(TAG, "servo_move_safe: CH%d angle=%d (via ATOM Lite Bridge)", SERVO_CH1, angle);
    if (s_servo_watchdog) xTimerReset(s_servo_watchdog, 0);

    esp_err_t ret = ESP_FAIL;
    for (int attempt = 0; attempt < 3; attempt++) {
        ret = servo_set_angle(SERVO_CH1, angle);
        if (ret == ESP_OK) break;
        ESP_LOGW(TAG, "claw angle write failed (attempt %d/3): angle=%d err=%s",
                 attempt + 1, angle, esp_err_to_name(ret));
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (ret == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(wait_ms));
        ESP_LOGI(TAG, "claw CH%d -> %d deg OK (hold)", SERVO_CH1, angle);

        // ★指定角に到達したら「保持トルクを維持したままその場で保持」する。
        //   デタッチ(PWM off)すると保持力が無くなり、クローがバネ的に開いてしまうため
        //   デタッチしない。既定のClose 155°はハードストップ(≈170°)より手前なので、
        //   保持してもストール(押し付け)にはならず発熱しない。
        //   開放したい時はダッシュボードの Park（緊急パーク）を使う。
        // watchdogは停止（自動でニュートラル90°へ動かして開かせないため）。
        if (s_servo_watchdog) xTimerStop(s_servo_watchdog, 0);
    } else {
        ESP_LOGE(TAG, "claw CH%d angle=%d FAILED after 3 attempts: %s",
                 SERVO_CH1, angle, esp_err_to_name(ret));
        if (s_servo_watchdog) xTimerStop(s_servo_watchdog, 0);
    }
    return ret;
}

static void linefollow_task(void *arg);  /* 前方宣言（実体は後方に定義） */

esp_err_t tool_robot_init(void)
{
    if (s_initialized) return ESP_OK;

    s_bridge_mutex = xSemaphoreCreateMutex();

    /* ATOM Lite Bridge UART (Port A: TX=GPIO1, RX=GPIO2, 115200 8N1) */
    uart_config_t uart_cfg = {
        .baud_rate  = BRIDGE_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t ret = uart_driver_install(BRIDGE_UART_PORT, BRIDGE_RX_BUF_SIZE, BRIDGE_TX_BUF_SIZE, 0, NULL, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ATOM Lite Bridge UART driver install failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ret = uart_param_config(BRIDGE_UART_PORT, &uart_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ATOM Lite Bridge UART param config failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ret = uart_set_pin(BRIDGE_UART_PORT, BRIDGE_TX_PIN, BRIDGE_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ATOM Lite Bridge UART pin set failed (TX=G%d RX=G%d): %s",
                 BRIDGE_TX_PIN, BRIDGE_RX_PIN, esp_err_to_name(ret));
        return ret;
    }

    s_initialized = true; // bridge_send_cmd() はこれ以降のみ動作する

    ESP_LOGI(TAG, "ATOM Lite Bridge UART ready (Port A: G1/G2, 115200 8N1)");

    // 起動時にサーボCH1をデタッチ（加熱防止）
    servo_detach(SERVO_CH1);

    s_servo_watchdog = xTimerCreate("servo_wd",
                                    pdMS_TO_TICKS(SERVO_WATCHDOG_MS),
                                    pdFALSE, NULL, servo_watchdog_cb);
    if (!s_servo_watchdog) {
        ESP_LOGE(TAG, "failed to create servo watchdog timer");
    }

    esp_err_t hb = bridge_heartbeat();
    if (hb == ESP_OK) {
        ESP_LOGI(TAG, "ATOM Lite Bridge OK (UART2: Port A G1/G2, 115200 8N1)");
    } else {
        ESP_LOGW(TAG, "ATOM Lite Bridge heartbeat failed (%s)"
                      " — try swapping BRIDGE_TX_PIN/BRIDGE_RX_PIN (Port A G1/G2)",
                 esp_err_to_name(hb));
    }

    /* ライントレース制御タスク（OFF時はアイドル） */
    xTaskCreate(linefollow_task, "linefollow", 4096, NULL, 4, NULL);

    return ESP_OK;
}

esp_err_t tool_motor_drive_execute(const char *input_json, char *output, size_t output_size)
{
    if (!s_initialized) {
        snprintf(output, output_size, "Error: robot not initialized");
        return ESP_FAIL;
    }
    cJSON *root = cJSON_Parse(input_json);
    if (!root) {
        snprintf(output, output_size, "Error: invalid JSON");
        return ESP_ERR_INVALID_ARG;
    }
    cJSON *speed_obj    = cJSON_GetObjectItem(root, "speed");
    cJSON *steer_obj    = cJSON_GetObjectItem(root, "steer");
    cJSON *duration_obj = cJSON_GetObjectItem(root, "duration_ms");
    int speed    = cJSON_IsNumber(speed_obj)    ? (int)speed_obj->valuedouble    : 50;
    int steer    = cJSON_IsNumber(steer_obj)    ? (int)steer_obj->valuedouble    : 0;
    int duration = cJSON_IsNumber(duration_obj) ? (int)duration_obj->valuedouble : 0;
    cJSON_Delete(root);

    set_motors(speed + steer, speed - steer);
    telemetry_set_motor(speed + steer, speed - steer);

    if (duration > 0) {
        vTaskDelay(pdMS_TO_TICKS(duration));
        set_motors(0, 0);
        telemetry_set_motor(0, 0);
        snprintf(output, output_size,
                 "motor_drive: speed=%d steer=%d for %dms, then stopped",
                 speed, steer, duration);
    } else {
        snprintf(output, output_size,
                 "motor_drive: speed=%d steer=%d (running until stopped)",
                 speed, steer);
    }
    ESP_LOGI(TAG, "%s", output);
    return ESP_OK;
}

esp_err_t tool_motor_stop_execute(const char *input_json, char *output, size_t output_size)
{
    (void)input_json;
    if (!s_initialized) {
        snprintf(output, output_size, "Error: robot not initialized");
        return ESP_FAIL;
    }
    esp_err_t ret = bridge_send_cmd(BRIDGE_CMD_STOP_ALL, NULL, 0);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "motor_stop: bridge STOP_ALL failed (%s), falling back to SET_MOTORS(0,0)",
                 esp_err_to_name(ret));
        set_motors(0, 0);
    }
    telemetry_set_motor(0, 0);
    snprintf(output, output_size, "Motors stopped");
    ESP_LOGI(TAG, "motor_stop");
    return ESP_OK;
}

esp_err_t tool_claw_open_execute(const char *input_json, char *output, size_t output_size)
{
    (void)input_json;
    if (!s_initialized) {
        snprintf(output, output_size, "Error: robot not initialized");
        return ESP_FAIL;
    }
    int a = s_claw_open_angle;
    esp_err_t ret = servo_move_safe((uint8_t)a, 600); // 600ms: SG90到達後すぐデタッチ
    if (ret != ESP_OK) {
        snprintf(output, output_size,
                 "Error: claw_open failed (Bridge error: %s). Please retry.", esp_err_to_name(ret));
        return ret;
    }
    telemetry_set_claw(a);
    snprintf(output, output_size, "Claw opened (%d deg)", a);
    return ESP_OK;
}

esp_err_t tool_claw_close_execute(const char *input_json, char *output, size_t output_size)
{
    (void)input_json;
    if (!s_initialized) {
        snprintf(output, output_size, "Error: robot not initialized");
        return ESP_FAIL;
    }
    int a = s_claw_close_angle;
    esp_err_t ret = servo_move_safe((uint8_t)a, 600); // 600ms: SG90到達後すぐデタッチ
    if (ret != ESP_OK) {
        snprintf(output, output_size,
                 "Error: claw_close failed (Bridge error: %s). Please retry.", esp_err_to_name(ret));
        return ret;
    }
    telemetry_set_claw(a);
    snprintf(output, output_size, "Claw closed (%d deg)", a);
    return ESP_OK;
}

/* クローのOpen/Close角度を実行時に設定/取得（ダッシュボード用）。 */
void tool_robot_set_claw_angles(int open_a, int close_a)
{
    if (open_a  < CLAW_ANGLE_MIN) open_a  = CLAW_ANGLE_MIN;
    if (open_a  > CLAW_ANGLE_MAX) open_a  = CLAW_ANGLE_MAX;
    if (close_a < CLAW_ANGLE_MIN) close_a = CLAW_ANGLE_MIN;
    if (close_a > CLAW_ANGLE_MAX) close_a = CLAW_ANGLE_MAX;
    s_claw_open_angle  = open_a;
    s_claw_close_angle = close_a;
    ESP_LOGI(TAG, "claw angles set: open=%d close=%d", open_a, close_a);
}

void tool_robot_get_claw_angles(int *open_a, int *close_a)
{
    if (open_a)  *open_a  = s_claw_open_angle;
    if (close_a) *close_a = s_claw_close_angle;
}

esp_err_t tool_claw_set_angle_execute(const char *input_json, char *output, size_t output_size)
{
    if (!s_initialized) {
        snprintf(output, output_size, "Error: robot not initialized");
        return ESP_FAIL;
    }
    cJSON *root = cJSON_Parse(input_json ? input_json : "{}");
    int angle = 90;
    if (root) {
        cJSON *a = cJSON_GetObjectItem(root, "angle");
        if (cJSON_IsNumber(a)) angle = (int)a->valuedouble;
        cJSON_Delete(root);
    }
    if (angle < CLAW_OPEN_ANGLE)  angle = CLAW_OPEN_ANGLE;
    if (angle > CLAW_CLOSE_ANGLE) angle = CLAW_CLOSE_ANGLE;

    esp_err_t ret = servo_move_safe((uint8_t)angle, 600);
    if (ret != ESP_OK) {
        snprintf(output, output_size,
                 "Error: claw_set_angle(%d) failed (Bridge error: %s). Please retry.",
                 angle, esp_err_to_name(ret));
        return ret;
    }
    telemetry_set_claw(angle);
    snprintf(output, output_size, "Claw angle set to %d deg", angle);
    return ESP_OK;
}

/* B-3: claw_open/claw_close/claw_set_angle を1ツールに統合。
 * {"action":"open"|"close"|"set_angle", "angle":N(set_angleのみ)} */
esp_err_t tool_claw_execute(const char *input_json, char *output, size_t output_size)
{
    cJSON *root = cJSON_Parse(input_json ? input_json : "{}");
    if (!root) {
        snprintf(output, output_size, "Error: invalid JSON");
        return ESP_ERR_INVALID_ARG;
    }
    cJSON *action_obj = cJSON_GetObjectItem(root, "action");
    const char *action = cJSON_IsString(action_obj) ? action_obj->valuestring : "";

    esp_err_t ret;
    if (strcmp(action, "open") == 0) {
        ret = tool_claw_open_execute("{}", output, output_size);
    } else if (strcmp(action, "close") == 0) {
        ret = tool_claw_close_execute("{}", output, output_size);
    } else if (strcmp(action, "set_angle") == 0) {
        char sub_json[64];
        cJSON *angle_obj = cJSON_GetObjectItem(root, "angle");
        int angle = cJSON_IsNumber(angle_obj) ? (int)angle_obj->valuedouble : 90;
        snprintf(sub_json, sizeof(sub_json), "{\"angle\":%d}", angle);
        ret = tool_claw_set_angle_execute(sub_json, output, output_size);
    } else {
        snprintf(output, output_size,
                 "Error: action must be 'open', 'close', or 'set_angle' (got '%s')", action);
        ret = ESP_ERR_INVALID_ARG;
    }
    cJSON_Delete(root);
    return ret;
}

/* B-3: motor_drive/motor_stop を1ツールに統合。
 * {"action":"drive","speed":N,"steer":N,"duration_ms":N} または {"action":"stop"} */
esp_err_t tool_motor_execute(const char *input_json, char *output, size_t output_size)
{
    cJSON *root = cJSON_Parse(input_json ? input_json : "{}");
    if (!root) {
        snprintf(output, output_size, "Error: invalid JSON");
        return ESP_ERR_INVALID_ARG;
    }
    cJSON *action_obj = cJSON_GetObjectItem(root, "action");
    const char *action = cJSON_IsString(action_obj) ? action_obj->valuestring : "drive";
    esp_err_t ret;
    if (strcmp(action, "stop") == 0) {
        ret = tool_motor_stop_execute("{}", output, output_size);
    } else if (strcmp(action, "drive") == 0) {
        ret = tool_motor_drive_execute(input_json, output, output_size);
    } else {
        snprintf(output, output_size, "Error: action must be 'drive' or 'stop' (got '%s')", action);
        ret = ESP_ERR_INVALID_ARG;
    }
    cJSON_Delete(root);
    return ret;
}

void tool_robot_write_reg(uint8_t reg, uint8_t val)
{
    // CLI servo_set/servo_off との互換用: reg=0x00+(ch-1) → ch=1-4 にマップし、
    // ATOM Lite Bridge の SET_SERVO(0x61)/SERVO_DETACH(0x62) に変換する。
    uint8_t ch = (uint8_t)(reg + 1);
    if (ch < 1 || ch > 4) {
        ESP_LOGW(TAG, "tool_robot_write_reg: reg=0x%02x out of range (CH1-4 only)", reg);
        return;
    }
    if (val == 0) {
        servo_detach(ch);
    } else {
        servo_set_angle(ch, val);
    }
}

void tool_robot_set_trim(int left, int right)
{
    s_left_trim  = left;
    s_right_trim = right;
    ESP_LOGI(TAG, "motor trim set: left=%d right=%d", left, right);
}

void tool_robot_motor_raw(int left, int right)
{
    set_motors(left, right);
}

/* ===================== ライントレース制御 =====================
 * 4chラインセンサ(ADS1015)の加重重心からライン位置を求め、P制御で差動操舵。
 * 白紙(値~100)＋20mm黒ライン(値~10)。darkness=max(0,100-値)を重みに重心計算。
 * H1=左..H4=右、位置 {-3,-1,1,3}。center<0=ライン左→左に曲がる。
 * コースアウト(ライン消失)中は直前の指令で走行継続、2秒継続で自動停止+OFF。 */
/* ★2026-07-01 アーキテクチャ刷新:
 * 制御ループは VoiceS3R 側に移植した（センサもモーターも VoiceS3R の I2C 直結のため、
 * UART往復(15-20ms)を排除して ~125Hz 制御・低ジッタを実現）。
 * S3R-CAM 側は「ON/OFF＋パラメータ送信」と「状態ポーリング」のみを行う。
 *   CMD_LF_CTRL  (0xFA): data=[on, baseL, baseR, kp]
 *   CMD_LF_STATE (0xF9): 応答 data=[F9, on, state, pos_x10] */
#define BRIDGE_CMD_LF_CTRL   0xFA
#define BRIDGE_CMD_LF_STATE  0xF9
#define BRIDGE_CMD_LF_SPEED  0xF8   /* data=[scale%] 40-150。カメラ先読みの速度調整 */

#define LF_BASE_DEFAULT     60
#define LF_KP_DEFAULT       20

static volatile bool s_linefollow_on = false;
static volatile int s_lf_base_l = LF_BASE_DEFAULT;
static volatile int s_lf_base_r = LF_BASE_DEFAULT;
static volatile int s_lf_kp     = LF_KP_DEFAULT;

/* VoiceS3R の LF エンジンへ ON/OFF＋パラメータを送る（標準ACK応答） */
static esp_err_t bridge_lf_ctrl(uint8_t on)
{
    uint8_t data[4] = { on, (uint8_t)s_lf_base_l, (uint8_t)s_lf_base_r, (uint8_t)s_lf_kp };
    return bridge_send_cmd(BRIDGE_CMD_LF_CTRL, data, sizeof(data));
}

/* カメラ先読みによる速度スケール(%)を送る。VoiceS3R側は800ms未更新で自動100%復帰 */
esp_err_t bridge_lf_speed(uint8_t scale_percent)
{
    uint8_t data[1] = { scale_percent };
    return bridge_send_cmd(BRIDGE_CMD_LF_SPEED, data, sizeof(data));
}

/* B-2: 定型WAVフレーズを発話させる（AquesTalk頒布ライセンス未取得のため固定フレーズ方式）。
 * phrase_id: 0=こんにちは(テスト用) 1=ガード停止発話（通常はVoiceS3R側が自動再生するため
 * エージェントから明示的に呼ぶのは主に0のテスト用途） */
#define BRIDGE_CMD_SPEAK  0xF6
esp_err_t bridge_speak(uint8_t phrase_id)
{
    uint8_t data[1] = { phrase_id };
    return bridge_send_cmd(BRIDGE_CMD_SPEAK, data, sizeof(data));
}

/* ToF安全ガードの有効/無効・停止距離をダッシュボードから変更する。
 * 電源断/リセットでは継承されず、必ず有効・150mmの安全側に戻る(VoiceS3R側の仕様)。
 * テレメトリ表示用に直近の設定値をS3R-CAM側でキャッシュする(毎回UART往復させないため)。 */
#define BRIDGE_CMD_SET_GUARD  0xF5
#define BRIDGE_CMD_GET_GUARD  0xF4
static bool     s_guardEnabledCache = true;
/* VoiceS3R側 TOF_GUARD_D_MIN_DEFAULT_MM と同じ既定値にしておく
 * （起動直後、まだGET_GUARDで実値を取得できていない間の表示用キャッシュ） */
static uint16_t s_guardDMinCache    = 90;

esp_err_t bridge_set_guard(bool enabled, uint16_t d_min_mm)
{
    uint8_t data[3] = { (uint8_t)(enabled ? 1 : 0), (uint8_t)(d_min_mm >> 8), (uint8_t)(d_min_mm & 0xFF) };
    esp_err_t ret = bridge_send_cmd(BRIDGE_CMD_SET_GUARD, data, sizeof(data));
    if (ret == ESP_OK) {
        s_guardEnabledCache = enabled;
        s_guardDMinCache = d_min_mm;
    }
    return ret;
}

void tool_robot_get_guard_cache(bool *enabled, uint16_t *d_min_mm)
{
    if (enabled) *enabled = s_guardEnabledCache;
    if (d_min_mm) *d_min_mm = s_guardDMinCache;
}

/* VoiceS3R の現在のガード状態(有効/無効・D_MIN)を取得: 応答 body=[01,ACK,F4,enabled,hi,lo] (LEN=6) */
esp_err_t bridge_get_guard(bool *enabled, uint16_t *d_min_mm)
{
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    if (!enabled || !d_min_mm) return ESP_ERR_INVALID_ARG;

    uint8_t pkt[9];
    uint8_t idx = 0;
    pkt[idx++] = 0xAA; pkt[idx++] = 0x55;
    pkt[idx++] = 2;
    pkt[idx++] = 0x01; pkt[idx++] = BRIDGE_CMD_GET_GUARD;
    pkt[idx++] = bridge_crc8(&pkt[3], 2);
    pkt[idx++] = 0x55; pkt[idx++] = 0xAA;

    if (s_bridge_mutex && xSemaphoreTake(s_bridge_mutex, pdMS_TO_TICKS(400)) != pdTRUE)
        return ESP_ERR_TIMEOUT;
    uart_flush_input(BRIDGE_UART_PORT);
    uart_write_bytes(BRIDGE_UART_PORT, (const char *)pkt, idx);

    enum { WAIT_H1, WAIT_H2, WAIT_LEN, WAIT_BODY, WAIT_CRC, WAIT_F1, WAIT_F2 } st = WAIT_H1;
    uint8_t body[8] = {0};
    uint8_t body_len = 0, body_idx = 0;
    int64_t deadline_us = esp_timer_get_time() + 250000LL;
    esp_err_t ret = ESP_ERR_TIMEOUT;

    while (esp_timer_get_time() < deadline_us) {
        uint8_t b;
        TickType_t remain = pdMS_TO_TICKS((deadline_us - esp_timer_get_time()) / 1000 + 1);
        if (uart_read_bytes(BRIDGE_UART_PORT, &b, 1, remain) != 1) break;
        switch (st) {
        case WAIT_H1: if (b == 0xAA) st = WAIT_H2; break;
        case WAIT_H2: st = (b == 0x55) ? WAIT_LEN : WAIT_H1; break;
        case WAIT_LEN:
            if (b == 0 || b > 8) { st = WAIT_H1; break; }
            body_len = b; body_idx = 0; st = WAIT_BODY; break;
        case WAIT_BODY:
            body[body_idx++] = b;
            if (body_idx >= body_len) st = WAIT_CRC;
            break;
        case WAIT_CRC:
            if (bridge_crc8(body, body_len) != b) { st = WAIT_H1; break; }
            st = WAIT_F1; break;
        case WAIT_F1: st = (b == 0x55) ? WAIT_F2 : WAIT_H1; break;
        case WAIT_F2:
            if (b == 0xAA && body_len >= 6 &&
                body[0] == 0x01 && body[1] == BRIDGE_ACK && body[2] == BRIDGE_CMD_GET_GUARD) {
                *enabled = (body[3] != 0);
                *d_min_mm = ((uint16_t)body[4] << 8) | body[5];
                ret = ESP_OK;
            }
            st = WAIT_H1;
            goto guard_done;
        }
    }
guard_done:
    if (s_bridge_mutex) xSemaphoreGive(s_bridge_mutex);
    return ret;
}

/* VoiceS3R の LF 状態を取得: 応答 body=[01,ACK,F9,on,state,pos_x10] (LEN=6) */
static esp_err_t bridge_lf_state(uint8_t *on, uint8_t *state)
{
    if (!s_initialized) return ESP_ERR_INVALID_STATE;

    uint8_t pkt[9];
    uint8_t idx = 0;
    pkt[idx++] = 0xAA; pkt[idx++] = 0x55;
    pkt[idx++] = 2;
    pkt[idx++] = 0x01; pkt[idx++] = BRIDGE_CMD_LF_STATE;
    pkt[idx++] = bridge_crc8(&pkt[3], 2);
    pkt[idx++] = 0x55; pkt[idx++] = 0xAA;

    if (s_bridge_mutex && xSemaphoreTake(s_bridge_mutex, pdMS_TO_TICKS(400)) != pdTRUE)
        return ESP_ERR_TIMEOUT;
    uart_flush_input(BRIDGE_UART_PORT);
    uart_write_bytes(BRIDGE_UART_PORT, (const char *)pkt, idx);

    enum { WAIT_H1, WAIT_H2, WAIT_LEN, WAIT_BODY, WAIT_CRC, WAIT_F1, WAIT_F2 } st = WAIT_H1;
    uint8_t body[8] = {0};
    uint8_t body_len = 0, body_idx = 0;
    int64_t deadline_us = esp_timer_get_time() + 250000LL;
    esp_err_t ret = ESP_ERR_TIMEOUT;

    while (esp_timer_get_time() < deadline_us) {
        uint8_t bb;
        TickType_t remain = pdMS_TO_TICKS((deadline_us - esp_timer_get_time()) / 1000 + 1);
        if (uart_read_bytes(BRIDGE_UART_PORT, &bb, 1, remain) != 1) break;
        switch (st) {
        case WAIT_H1: if (bb == 0xAA) st = WAIT_H2; break;
        case WAIT_H2: st = (bb == 0x55) ? WAIT_LEN : WAIT_H1; break;
        case WAIT_LEN:
            if (bb == 0 || bb > 8) { st = WAIT_H1; break; }
            body_len = bb; body_idx = 0; st = WAIT_BODY; break;
        case WAIT_BODY:
            body[body_idx++] = bb;
            if (body_idx >= body_len) st = WAIT_CRC;
            break;
        case WAIT_CRC:
            if (bridge_crc8(body, body_len) != bb) { st = WAIT_H1; break; }
            st = WAIT_F1; break;
        case WAIT_F1: st = (bb == 0x55) ? WAIT_F2 : WAIT_H1; break;
        case WAIT_F2:
            if (bb == 0xAA && body_len >= 5 &&
                body[0] == 0x01 && body[1] == BRIDGE_ACK && body[2] == BRIDGE_CMD_LF_STATE) {
                if (on)    *on    = body[3];
                if (state) *state = body[4];
                ret = ESP_OK;
            } else {
                ret = ESP_ERR_INVALID_RESPONSE;
            }
            goto done;
        }
    }
done:
    if (s_bridge_mutex) xSemaphoreGive(s_bridge_mutex);
    return ret;
}

void tool_robot_set_linefollow_base(int left, int right)
{
    if (left  < 0)   left  = 0;
    if (left  > 100) left  = 100;
    if (right < 0)   right = 0;
    if (right > 100) right = 100;
    s_lf_base_l = left;
    s_lf_base_r = right;
    ESP_LOGI(TAG, "linefollow base L=%d R=%d", left, right);
    if (s_linefollow_on) bridge_lf_ctrl(1);   /* 走行中はライブ反映 */
}

void tool_robot_get_linefollow_base(int *left, int *right)
{
    if (left)  *left  = s_lf_base_l;
    if (right) *right = s_lf_base_r;
}

void tool_robot_set_linefollow_gain(int kp)
{
    if (kp < 1)  kp = 1;
    if (kp > 40) kp = 40;
    s_lf_kp = kp;
    ESP_LOGI(TAG, "linefollow KP=%d", kp);
    if (s_linefollow_on) bridge_lf_ctrl(1);   /* 走行中はライブ反映 */
}

int tool_robot_get_linefollow_gain(void) { return s_lf_kp; }

void tool_robot_set_linefollow(bool on)
{
    s_linefollow_on = on;
    esp_err_t e = bridge_lf_ctrl(on ? 1 : 0);
    ESP_LOGI(TAG, "linefollow %s (VoiceS3R engine): %s",
             on ? "ON" : "OFF", esp_err_to_name(e));
    if (!on) set_motors(0, 0);   /* 念のため停止も送る */
}

bool tool_robot_get_linefollow(void) { return s_linefollow_on; }

/* 状態監視タスク: 制御は VoiceS3R 上の LF エンジンが実行。
 * ここでは 300ms ごとに状態をポーリングして s_linefollow_on を同期する
 * （コースアウト2秒の自動OFFがダッシュボードのボタン表示に反映される）。 */
static void linefollow_task(void *arg)
{
    (void)arg;
    int fail = 0;
    for (;;) {
        if (s_linefollow_on) {
            uint8_t on = 0, st = 0;
            if (bridge_lf_state(&on, &st) == ESP_OK) {
                fail = 0;
                if (!on && s_linefollow_on) {
                    s_linefollow_on = false;
                    ESP_LOGW(TAG, "linefollow: VoiceS3R側で自動OFF (course-out)");
                }
            } else if (++fail >= 10) {
                /* ブリッジ喪失: 安全のためローカル状態もOFFに */
                s_linefollow_on = false;
                fail = 0;
                ESP_LOGW(TAG, "linefollow: bridge lost -> OFF");
            }
            vTaskDelay(pdMS_TO_TICKS(300));
        } else {
            vTaskDelay(pdMS_TO_TICKS(300));
        }
    }
}

i2c_master_bus_handle_t tool_robot_get_i2c_bus(void)
{
    // Port A (G1/G2) は ATOM Lite Bridge 用 UART として使用中のため、
    // I2C_NUM_0 (GPIO38/39) バスはこの構成では作成しない（未使用・予約のみ）。
    // BMI270 IMU は soft-I2C (SDA=GPIO45/SCL=GPIO0) を使用するため影響なし。
    return NULL;
}

void tool_robot_servo_emergency_park(void)
{
    ESP_LOGW(TAG, "servo_emergency_park: detaching CH1 via ATOM Lite Bridge and moving to 90 deg");
    servo_detach(SERVO_CH1);
    servo_set_angle(SERVO_CH1, 90);
    if (s_servo_watchdog) xTimerStop(s_servo_watchdog, 0);
}
