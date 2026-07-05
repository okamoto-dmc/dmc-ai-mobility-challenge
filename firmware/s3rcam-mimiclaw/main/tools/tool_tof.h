#pragma once
// tool_tof.h — M5Stack Unit Mini ToF-90° (VL53L0X) センサー用ツール
//
// ⚠️ 2026-06-20 修正: 旧版は「Chain UARTプロトコル(AA55ヘッダ+CRC8)」を前提にしていたが、
//    これは誤りだったため I2C ベースに全面書き換えした。
//
//    根拠 (実機確認はしていないが、両製品の公式ドキュメントで確認済み):
//      - M5Stack "Unit Mini ToF-90°" 公式ドキュメント
//        (https://docs.m5stack.com/en/unit/Unit%20Mini%20ToF-90)
//        → センサーチップは VL53L0X、Communication Interface = I2C、addr = 0x29
//          (UART/Chainプロトコルではない、ふつうの Grove I2C Unit)
//      - "Atomic ToChain Base" 公式ドキュメント
//        (https://docs.m5stack.com/en/accessory/Atomic_ToChain_Base)
//        → AtomS3/S3R 用デフォルト配線: GND / 5V(VCC) / IO1=G5 / IO2=G6
//          (Chain系UARTデバイス用アダプタだが、基板上は単純なIOピン引き出しに
//           半田パッドで自由に配線できる仕組みのため、I2C信号も中継可能)
//
// 接続構成:
//   ATOM S3R-CAM 底面拡張ピン G5(IO1) / G6(IO2)
//     ── Atomic ToChain Base (デフォルト配線、半田変更なし) ──
//   Unit Mini ToF-90° (HY2.0-4P, Black=GND Red=5V Yellow=SDA White=SCL)
//
// ⚠️ IO1↔SDA, IO2↔SCL の対応（G5=SDA, G6=SCL）は両ドキュメントのピン名の並び順
//    (GND,VCC,IO1,IO2 ↔ GND,5V,SDA,SCL) から推測したものであり、ToChain Base の
//    実体配線（はんだパッド次第で変更可能）までは公式ページからは確認できていない。
//    tool_tof_init() は起動時に 0x29 が見えるか I2C スキャンしてログに出す。
//    "device found at 0x29" が出ない場合は、まず Groveケーブルの極性/挿し込みを確認し、
//    それでも解決しない場合は TOF_SDA_PIN / TOF_SCL_PIN (G5/G6) を入れ替えて再ビルドすること。
//
// G5/G6 は CLAUDE.md 記載の「Bottom GPIO: G5/G6/G7/G8/G38/G39」のうちの2本で、
// カメラ(DVP)・BMI270(soft I2C, G45/G0)・Port A(G1/G2, ATOM Lite Bridge UART)・
// I2C_NUM_0(未使用, G38/G39) のいずれとも重複しない。

#include <stdint.h>
#include "esp_err.h"
#include "cJSON.h"

#ifdef __cplusplus
extern "C" {
#endif

// ---- 初期化 ----
// I2C_NUM_? (新規バス) を SDA=GPIO5 / SCL=GPIO6, 100kHz で初期化し、
// VL53L0X の bring-up シーケンス（データ初期化・SPAD設定・デフォルトチューニング・
// リファレンスキャリブレーション）を実行する。
// mimi.c の初期化シーケンスから1回だけ呼ぶこと（カメラ/IMU初期化の前後どちらでも可）。
esp_err_t tool_tof_init(void);

// ---- 低レベル測距 API ----
// VL53L0X に対して単発測距 (Single Ranging) を1回実行し、結果を取得する。
// 戻り値:
//   ESP_OK                   : *distance_mm に有効値 (mm) を格納
//   ESP_ERR_TIMEOUT          : 測距完了待ちタイムアウト（未接続 or 配線不良）
//   ESP_ERR_INVALID_RESPONSE : RangeStatus が異常（範囲外・信号弱）
esp_err_t tool_tof_get_distance(uint16_t *distance_mm);

// ---- 接続確認 ----
// I2C addr=0x29 への probe (ACK確認) のみ。Chain UARTのハートビートとは異なり、
// 単純な「デバイスがバス上に存在するか」の確認。
esp_err_t tool_tof_heartbeat(void);

// ---- バックグラウンド測距タスク ----
// 200ms間隔で tool_tof_get_distance() を呼び、telemetry_set_tof(mm) で
// ダッシュボードに反映する常駐タスクを起動する。
// 失敗時は telemetry_set_tof(-1) のまま（ダッシュボード上は "---"）。
esp_err_t tool_tof_start_polling_task(void);

// ---- tool_registry 登録用 ----
// 既存ツール (tool_camera.c の scan_area など) と同じ呼び出し規約を想定。
// 実際の tool_registry.c の関数ポインタ型・tool_def構造体に合わせて
// 型名/シグネチャを調整すること（MAX_TOOLS=16 は現在満杯のため、登録する場合は
// 既存ツールの削除/統合が必要。背景テレメトリとしてのみ使うなら登録不要）。
//
// 戻り値の out_json 例:
//   成功: {"distance_mm":123}
//   失敗: {"error":"timeout"} / {"error":"invalid_response"} / {"error":"not_found"}
esp_err_t tool_scan_distance_exec(const cJSON *args, char *out_json, size_t out_len);

#ifdef __cplusplus
}
#endif
