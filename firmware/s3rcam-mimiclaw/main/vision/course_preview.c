#include "course_preview.h"
#include "../camera/camera_driver.h"
#include "../web/cam_stream_server.h"
#include "../tools/tool_robot.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "jpeg_decoder.h"
#include <string.h>
#include <math.h>

static const char *TAG = "preview";

/* ---- 解析パラメータ ----
 * 画像座標: 下=手前(ロボット直前)、上=遠方。
 * 3本の水平バンドでラインの横位置を検出し、遠方の逸れ具合からカーブを予測する。 */
#define BAND_NEAR_F   0.80f   /* 手前バンド (画像高さ比) */
#define BAND_MID_F    0.62f
#define BAND_FAR_F    0.45f   /* これより上は背景(机の外)なので見ない */

#define SCALE_STRAIGHT 135    /* 直進: 35%加速 */
#define SCALE_SLIGHT   105
#define SCALE_CURVE     72    /* カーブ接近: 28%減速 */
#define SCALE_SHARP     68    /* 遠方でライン喪失=急カーブ: 32%減速 */
#define SCALE_NEUTRAL  100    /* 不明: 純粋ライントレース */

/* 最大 VGA(640x480) の 1/4 = 160x120 RGB888（マージン込みで200x152を確保） */
#define OUT_W_MAX 200
#define OUT_H_MAX 152
#define OUT_BUF_SIZE (OUT_W_MAX * OUT_H_MAX * 3)

static volatile bool s_enabled = false;
static volatile int  s_scale   = SCALE_NEUTRAL;
static uint8_t *s_outbuf = NULL;

void course_preview_set_enabled(bool on)
{
    s_enabled = on;
    if (!on) {
        s_scale = SCALE_NEUTRAL;
        bridge_lf_speed(SCALE_NEUTRAL);   /* 即時ニュートラルへ */
    }
    ESP_LOGI(TAG, "course preview %s", on ? "ENABLED" : "DISABLED");
}

bool course_preview_get_enabled(void) { return s_enabled; }
int  course_preview_get_scale(void)   { return s_scale; }

/* バンド1本のライン横位置検出。
 * y行±1の3行を平均した輝度列を作り、行平均の55%を閾値に最大暗ランを探す。
 * 見つかれば *xn に正規化位置(-1..+1, 0=中央)を書いて true。 */
static bool find_line_x(const uint8_t *rgb, int w, int h, int y, float *xn)
{
    if (y < 1 || y >= h - 1 || w < 16) return false;

    static uint8_t row[OUT_W_MAX];
    int sum = 0;
    for (int x = 0; x < w; x++) {
        int g = 0;
        for (int dy = -1; dy <= 1; dy++) {
            const uint8_t *p = rgb + ((y + dy) * w + x) * 3;
            g += (p[0] + 2 * p[1] + p[2]) >> 2;   /* 輝度近似 */
        }
        row[x] = (uint8_t)(g / 3);
        sum += row[x];
    }
    int mean = sum / w;
    int th = (mean * 55) / 100;
    if (th < 8) th = 8;   /* 全体が暗すぎる画像は棄却気味に */

    /* 最大暗ラン探索 */
    int best_len = 0, best_cx = -1, run = 0, run_start = 0;
    for (int x = 0; x <= w; x++) {
        bool dark = (x < w) && (row[x] < th);
        if (dark) {
            if (run == 0) run_start = x;
            run++;
        } else if (run > 0) {
            if (run > best_len) { best_len = run; best_cx = run_start + run / 2; }
            run = 0;
        }
    }
    /* ライン幅の妥当性 (幅の2%〜45%) */
    if (best_len < (w * 2) / 100 + 1 || best_len > (w * 45) / 100) return false;

    *xn = ((float)best_cx - w / 2.0f) / (w / 2.0f);
    return true;
}

/* 1フレーム解析して速度スケール%を返す */
static int analyze(const uint8_t *rgb, int w, int h)
{
    float xn = 0, xm = 0, xf = 0;
    bool fn = find_line_x(rgb, w, h, (int)(h * BAND_NEAR_F), &xn);
    bool fm = find_line_x(rgb, w, h, (int)(h * BAND_MID_F),  &xm);
    bool ff = find_line_x(rgb, w, h, (int)(h * BAND_FAR_F),  &xf);

    if (!fn && !fm) return SCALE_NEUTRAL;      /* コース不明 → 純粋ライントレース */

    if (fn && fm && ff) {
        /* 手前→中間の直線を遠方へ外挿し、実際の遠方位置との逸れ=カーブ度 */
        float pred = xm + (xm - xn) * ((BAND_MID_F - BAND_FAR_F) / (BAND_NEAR_F - BAND_MID_F));
        float dev   = fabsf(xf - pred);
        float worst = fmaxf(fabsf(xf), fabsf(xm));
        if (dev < 0.10f && worst < 0.30f) return SCALE_STRAIGHT;
        if (dev < 0.22f && worst < 0.45f) return SCALE_SLIGHT;
        return SCALE_CURVE;
    }
    if (fn && fm && !ff) return SCALE_SHARP;   /* 遠方でライン喪失 = 急カーブ接近 */
    if (fn && !fm)       return 85;            /* 中間喪失 = 要注意 */
    return SCALE_NEUTRAL;
}

static void preview_task(void *arg)
{
    (void)arg;
    int straight_streak = 0;
    bool was_active = false;

    for (;;) {
        bool lf_on = tool_robot_get_linefollow();
        if (!s_enabled) {
            if (was_active) {
                was_active = false;
                /* OFF遷移: ストリームが動いていなければカメラを停止する。
                 * 消費者ゼロのフリーランニングDMAを放置するとカメラがスタックし
                 * WiFiも圧迫するため(実測でsnapshotが500になる) */
                if (!cam_stream_is_active()) {
                    camera_driver_deinit();
                }
            }
            straight_streak = 0;
            vTaskDelay(pdMS_TO_TICKS(300));
            continue;
        }

        /* フレーム取得 (ストリームと共存: fbキューを共有) */
        camera_fb_t *fb = NULL;
        if (camera_driver_fb_get(&fb) != ESP_OK || !fb) {
            vTaskDelay(pdMS_TO_TICKS(300));
            continue;
        }

        esp_jpeg_image_cfg_t cfg = {
            .indata      = fb->buf,
            .indata_size = fb->len,
            .outbuf      = s_outbuf,
            .outbuf_size = OUT_BUF_SIZE,
            .out_format  = JPEG_IMAGE_FORMAT_RGB888,
            .out_scale   = JPEG_IMAGE_SCALE_1_4,
        };
        esp_jpeg_image_output_t oi = {0};
        esp_err_t de = esp_jpeg_decode(&cfg, &oi);
        camera_driver_fb_return(fb);

        int scale = SCALE_NEUTRAL;
        if (de == ESP_OK && oi.width >= 16 && oi.height >= 16 &&
            oi.width <= OUT_W_MAX && oi.height <= OUT_H_MAX) {
            scale = analyze(s_outbuf, oi.width, oi.height);
        }

        /* 非対称スムージング: 減速は即時 / 加速は2回連続で確信してから (安全側) */
        if (scale > 110) {
            straight_streak++;
            if (straight_streak < 2) scale = SCALE_SLIGHT;
        } else {
            straight_streak = 0;
        }

        s_scale = scale;
        was_active = true;

        /* 速度送信はライントレース走行中のみ（それ以外は解析のみ=ダッシュボード表示用） */
        if (lf_on) {
            bridge_lf_speed((uint8_t)scale);
        }

        vTaskDelay(pdMS_TO_TICKS(200));   /* ~5Hz */
    }
}

esp_err_t course_preview_start(void)
{
    s_outbuf = heap_caps_malloc(OUT_BUF_SIZE, MALLOC_CAP_SPIRAM);
    if (!s_outbuf) {
        ESP_LOGE(TAG, "outbuf alloc failed");
        return ESP_ERR_NO_MEM;
    }
    /* デコード(CPU重め)はカメラと同じコア1に固定し、WiFi(コア0)を妨げない */
    BaseType_t ok = xTaskCreatePinnedToCore(preview_task, "preview", 6144, NULL, 2, NULL, 1);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "task create failed");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "course preview task started (disabled by default)");
    return ESP_OK;
}
