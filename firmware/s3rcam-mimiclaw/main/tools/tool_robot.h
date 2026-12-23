#pragma once
#include "esp_err.h"
#include <stdbool.h>
#include "driver/i2c_master.h"

esp_err_t tool_robot_init(void);
esp_err_t tool_motor_drive_execute(const char *input_json, char *output, size_t output_size);
esp_err_t tool_motor_stop_execute(const char *input_json, char *output, size_t output_size);
esp_err_t tool_claw_open_execute(const char *input_json, char *output, size_t output_size);
esp_err_t tool_claw_close_execute(const char *input_json, char *output, size_t output_size);
esp_err_t tool_claw_set_angle_execute(const char *input_json, char *output, size_t output_size);

/* B-3: ツール統合版。claw_open/close/set_angle → claw、motor_drive/stop → motor */
esp_err_t tool_claw_execute(const char *input_json, char *output, size_t output_size);
esp_err_t tool_motor_execute(const char *input_json, char *output, size_t output_size);

/* キャリブレーション用：CLIからサーボ(CH1-4)をATOM Lite Bridge経由で直接操作
 * reg=0x00+(ch-1) (Atomic Motion Baseのサーボ角レジスタ番号に対応, ch=1-4)
 * val=0 → SERVO_DETACH(ch) / val!=0 → SET_SERVO(ch, val) */
void tool_robot_write_reg(uint8_t reg, uint8_t val);
void tool_robot_set_trim(int left, int right);
void tool_robot_motor_raw(int left, int right);

/* 緊急: サーボをニュートラル(90°)に移動してハードストップへの圧力を除去する */
void tool_robot_servo_emergency_park(void);

/* ライントレース走行 ON/OFF。ON時は専用タスクが4chラインセンサで自律走行。
 * コースアウト2秒で自動的に OFF になる。 */
void tool_robot_set_linefollow(bool on);
bool tool_robot_get_linefollow(void);

/* ライントレースの前進ベースPWMを左右独立で設定/取得 (0..100)。左右差の吸収用。 */
void tool_robot_set_linefollow_base(int left, int right);
void tool_robot_get_linefollow_base(int *left, int *right);

/* ライントレースの操舵Pゲイン設定/取得 (1..40)。大きいほどキビキビ曲がる。 */
void tool_robot_set_linefollow_gain(int kp);
int  tool_robot_get_linefollow_gain(void);

/* クローのOpen/Close角度を実行時に設定/取得 (20..160)。 */
void tool_robot_set_claw_angles(int open_a, int close_a);
void tool_robot_get_claw_angles(int *open_a, int *close_a);

/* カメラ先読み用: LF走行速度スケール(%) を VoiceS3R へ送る (40-150)。
 * VoiceS3R側は800ms更新が無ければ自動で100%に戻る（フェイルセーフ）。 */
esp_err_t bridge_lf_speed(uint8_t scale_percent);

/* VoiceS3R に接続された ToF(VL53L1X) を UART CMD_GET_TOF (0xFE) 経由で読む。
 * tool_robot_init() の後に呼ぶこと。
 *
 * 戻り値と *mm の意味（VoiceS3R側 TOF_VAL_* と対応。値を変える時は両方直すこと）:
 *   ESP_OK              かつ *mm < TOF_RAW_NO_TARGET … 実測距離[mm]
 *   ESP_OK              かつ *mm == TOF_RAW_NO_TARGET … センサーは動作中だが対象なし
 *   ESP_ERR_NOT_FOUND   … センサー検出不可（未接続・故障・I2C応答なし） */
#define TOF_RAW_NO_TARGET  0xFFFE
esp_err_t bridge_get_tof(uint16_t *mm);

/* 2台目ToF（上段/VL53L0X、ピンポン玉より背の高い障害物用）。
 * 戻り値・*mm の規約は bridge_get_tof() と同じ。
 * ⚠️ 1台目と同じI2Cアドレス(0x29)のため、VoiceS3R側で別ポート(別ピン)に接続が必要。 */
esp_err_t bridge_get_tof2(uint16_t *mm);

/* VoiceS3R 経由でラインセンサ(0x49)の生4バイト(4ch)を読む。buf4に4バイト書く。無応答時は各 0xFF。 */
esp_err_t bridge_get_line(uint8_t *buf4);

/* VoiceS3R 経由で INA226(0x40) のバッテリー電圧(mV)を読む。
 * INA226非搭載(Motion Base v1.0)時は ESP_ERR_NOT_FOUND。 */
esp_err_t bridge_get_vbat(uint16_t *mv);

/* トライアル: VoiceS3R 経由で M5Stack Chain ToF(VL53L0C, UARTデイジーチェーン,
 * https://www.switch-science.com/products/11001) の距離(mm)を読む。
 * VoiceS3R側が起動時にPort B/Port Cどちらの配線でも自動検出する。
 * 未検出/測距失敗時は ESP_ERR_NOT_FOUND。 */
esp_err_t bridge_get_chain_tof(uint16_t *mm);

/* B-2: VoiceS3R に定型WAVフレーズを発話させる (CMD_SPEAK 0xF6)。
 * phrase_id: 0=こんにちは(テスト用) 1=ガード停止発話（通常はVoiceS3R側が自動再生） */
esp_err_t bridge_speak(uint8_t phrase_id);

/* ToF安全ガード(D_MIN)の有効/無効・停止距離をダッシュボードから変更する。
 * 電源断/リセットでは継承されず、必ず有効・150mmの安全側に戻る(VoiceS3R側の仕様)。 */
esp_err_t bridge_set_guard(bool enabled, uint16_t d_min_mm);
esp_err_t bridge_get_guard(bool *enabled, uint16_t *d_min_mm);

/* 直近にbridge_set_guard()で設定した値をS3R-CAM側のキャッシュから取得(UART往復なし)。
 * 起動直後(未設定)はデフォルト値 enabled=true, d_min_mm=150 を返す。 */
void tool_robot_get_guard_cache(bool *enabled, uint16_t *d_min_mm);

/* Atomic Motion Base は ATOM Lite Bridge (UART, Port A: TX=G1/RX=G2) に
 * 移行済み。Port A は UART として使用されるため、I2C_NUM_0 (GPIO38/39) バスは
 * この構成では作成されない（常に NULL を返す。ATOM Lite Bridge とは無関係）。
 * BMI270 IMU は soft-I2C (SDA=GPIO45/SCL=GPIO0) を使用するため影響なし。 */
i2c_master_bus_handle_t tool_robot_get_i2c_bus(void);
