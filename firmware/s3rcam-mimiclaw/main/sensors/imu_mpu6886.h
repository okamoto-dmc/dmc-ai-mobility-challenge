#pragma once
#include "esp_err.h"
#include "driver/i2c_master.h"
#include <stdbool.h>

/* IMU ドライバ — ATOM S3R-CAM 内蔵 BMI270 (6軸) + BMM150 (磁気) 対応
 *
 * BMI270: SDA=GPIO45, SCL=GPIO0, I2C addr=0x68
 * BMM150: BMI270 の Secondary Interface 経由 (直接 I2C アクセス不要)
 *
 * 初期化:
 *   imu_mpu6886_init()          — ソフトウェア I2C (GPIO45/GPIO0) で直接起動
 *   imu_mpu6886_init_with_bus() — 既存ハードウェア I2C バス共有（GPIO38/39 等）
 *
 * ※ 関数名は既存コードとの互換性のため mpu6886 のままにしてある。
 */

typedef struct {
    float ax, ay, az;   // 加速度 [g]
    float gx, gy, gz;   // 角速度 [deg/s]
} imu_data_t;

/* 既存 I2C バスを共有して初期化（GPIO38/39 等） */
esp_err_t imu_mpu6886_init_with_bus(i2c_master_bus_handle_t bus);

/* ソフトウェア I2C (bit-bang, GPIO45 SDA / GPIO0 SCL) で初期化 */
esp_err_t imu_mpu6886_init(void);

/* センサーが正常に初期化されているか */
bool imu_mpu6886_is_ready(void);

/* 最新データを読み取る。初期化前に呼ぶと ESP_ERR_INVALID_STATE を返す。 */
esp_err_t imu_mpu6886_read(imu_data_t *out);
