#pragma once
// telemetry.h  — グローバルテレメトリ状態（mutex保護）
// Port 80 WebSocket が読み取り、各ツール関数が更新する

#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define TELEM_MSG_LEN  256
#define TELEM_TOOL_LEN  64
/* telemetry_to_json() に必要な最大バイト数。文字列は全部が制御文字だと1バイトが6バイト(\uXXXX)になる */
#define TELEM_JSON_MAX  (1024 + 6 * (TELEM_TOOL_LEN + 2 * TELEM_MSG_LEN))

typedef struct {
    int   motor_l;                    // モーター左  -100〜+100
    int   motor_r;                    // モーター右  -100〜+100
    int   claw_angle;                 // サーボ角度  0=デタッチ, 30〜170
    int   rssi;                       // WiFi RSSI dBm
    int   heap_free;                  // ヒープ空き bytes
    char  last_tool[TELEM_TOOL_LEN]; // 最後に呼ばれたツール名
    char  msg_in [TELEM_MSG_LEN];    // 最後に受け取ったTelegramメッセージ
    char  msg_out[TELEM_MSG_LEN];    // 最後に送ったTelegramメッセージ
    /* ToF距離 mm。-1 = センサー検出不可(ダッシュボード "---")
     *             -2 = センサーは動作中だが対象なし(ダッシュボード "***") */
    int   tof_mm;                      // 1台目(下段/VL53L1X, ピンポン玉の上端を捉える高さ)
    int   tof2_mm;                     // 2台目(上段/VL53L0X, 玉より背の高い障害物用)
    int   chain_tof_mm;                // M5Stack Chain ToF距離 mm (トライアル, -1 = 未計測/未検出)
    int   line[4];                     // ライントレースセンサ4ch 生値 (-1 = 未取得)
    int   vbat_mv;                     // バッテリー電圧 mV (INA226)  (-1 = 未取得/非搭載)
    // IMU (MPU6886)
    float imu_ax, imu_ay, imu_az;    // 加速度 [g]
    float imu_gx, imu_gy, imu_gz;    // 角速度 [deg/s]
    bool  imu_ok;                    // センサー有効フラグ
    SemaphoreHandle_t mutex;
} mimi_telemetry_t;

// 初期化（mimi.c の app_main で呼ぶ）
void telemetry_init(void);

// 各ツール関数から呼ぶ更新API
void telemetry_set_motor   (int left, int right);
void telemetry_set_claw    (int angle);
void telemetry_set_last_tool(const char *name);
void telemetry_set_msg_in  (const char *msg);
void telemetry_set_msg_out (const char *msg);
void telemetry_set_tof     (int mm);
void telemetry_set_tof2(int mm);
// RCアプリ用: 必要な値だけをmutex下でまとめて取得する（JSON生成より軽い）
void telemetry_get_rc(int *tof_mm, int *tof2_mm, int *vbat_mv);
void telemetry_set_chain_tof(int mm);
void telemetry_set_line    (int c0, int c1, int c2, int c3);
void telemetry_set_vbat    (int mv);
void telemetry_set_imu     (float ax, float ay, float az,
                             float gx, float gy, float gz);

// JSONシリアライズ（最大lenバイト書き込む。TELEM_JSON_MAX あれば必ず入る）
// 戻り値 = JSONの長さ。バッファ不足やmutex取得失敗なら 0（bufは空文字列。途中で切れたJSONは返さない）
int  telemetry_to_json(char *buf, size_t len);
