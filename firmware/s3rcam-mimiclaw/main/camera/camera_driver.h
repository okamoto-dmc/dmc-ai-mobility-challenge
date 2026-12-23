#pragma once
#include "esp_err.h"
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

/* Initialize the on-board GC0308 camera (M5Stack ATOMS3R-CAM pin map).
 * Safe to call multiple times; subsequent calls are no-ops. */
esp_err_t camera_driver_init(void);

esp_err_t camera_driver_deinit(void);
/* Whether camera_driver_init() has reported a working sensor. */
bool camera_driver_is_ready(void);

/* Capture one JPEG frame. On success, returns a malloc'd heap buffer in *out_buf
 * (PSRAM-backed when possible) containing JPEG bytes, and its length in *out_len.
 * The caller must free *out_buf when done.
 * Returns ESP_OK on success. */
esp_err_t camera_driver_capture_jpeg(uint8_t **out_buf, size_t *out_len);

/* 高速ストリーミング用キャプチャ (malloc+memcpy あり)。
 * The caller must free *out_buf when done. */
esp_err_t camera_driver_capture_stream_jpeg(uint8_t **out_buf, size_t *out_len);

/* ゼロコピーストリーミング用: malloc+memcpy を省いてカメラフレームバッファを直接返す。
 * 使い終わったら必ず camera_driver_fb_return() を呼ぶこと。
 * camera_driver_init() 後に呼ぶこと (lazy init 付き)。 */
#include "esp_camera.h"
esp_err_t camera_driver_fb_get(camera_fb_t **fb);
void      camera_driver_fb_return(camera_fb_t *fb);

/* ---- ランタイム調整（ダッシュボードから） ---- */
esp_err_t   camera_driver_set_quality(int q);                  /* JPEG品質 4-63 (低=高画質) */
esp_err_t   camera_driver_set_framesize_name(const char *name);/* "qvga"/"cif"/"hvga"/"vga" */
int         camera_driver_get_quality(void);
const char *camera_driver_get_framesize_name(void);

/* ---- 性能計測（FPSボトルネック診断） ----
 * 1フレームあたりの所要時間の指数移動平均（直近8フレーム相当）を返す。
 * 読み取りで状態をリセットしないので、何度呼んでも同じ値が得られる。
 * frames        : 起動以降にエンコードした累計フレーム数
 * avg_capture_us: esp_camera_fb_get()（センサー/DMA待ち）
 * avg_encode_us : JPEGエンコードのCPU時間 */
void camera_driver_get_perf(uint32_t *frames, uint32_t *avg_capture_us, uint32_t *avg_encode_us);

/* デバッグ: 次回の初期化から hmirror/vflip を上書き(-1で#define値に戻す) */
void camera_driver_debug_flip(int h, int v);

