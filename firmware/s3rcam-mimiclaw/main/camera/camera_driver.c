#include "camera_driver.h"

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "esp_log.h"
#include "esp_camera.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"

static const char *TAG = "camera";

/* M5Stack ATOM S3R-CAM M12 (OV3660) DVP pin map
 * 公式ドキュメント: https://docs.m5stack.com/en/core/AtomS3R-M12
 */
#define CAM_PIN_PWDN    18
#define CAM_PIN_RESET   -1
#define CAM_PIN_XCLK    21
#define CAM_PIN_SIOD    12
#define CAM_PIN_SIOC     9
#define CAM_PIN_D7      13
#define CAM_PIN_D6      11
#define CAM_PIN_D5      17
#define CAM_PIN_D4       4
#define CAM_PIN_D3      48
#define CAM_PIN_D2      46
#define CAM_PIN_D1      42
#define CAM_PIN_D0       3
#define CAM_PIN_VSYNC   10
#define CAM_PIN_HREF    14
#define CAM_PIN_PCLK    40

/*
 * M5Stack公式サンプル準拠 (camera.ino #define USE_ATOMS3R_M12):
 *   PIXFORMAT_JPEG + FRAMESIZE_UXGA (1600x1200) → HW JPEG → fb->buf そのまま出力
 *
 * ✅ FRAMESIZE_UXGA = フルセンサー使用 → 最大画角 (120° FOV)
 * ✅ PIXFORMAT_JPEG = OV3660ハードウェアJPEGエンコーダ使用 (fmt2jpg不要・高速)
 * ✅ jpeg_quality = 10 (OV3660 COMPRESSION_CTRL07: 0-63、低=高画質)
 *
 * ⚠️ センサーは基板上に90°回転実装。出力は90°横向きになる。
 *    ダッシュボードのCSSで transform: rotate(90deg) して補正すること。
 *    Claude Vision は回転画像でも解析可能。
 *
 * 参考: https://github.com/m5stack/M5AtomS3/blob/main/examples/Basics/camera/camera.ino
 */
/* バッファは SVGA(800x600) で確保し、ランタイムで QVGA/VGA/SVGA を切り替え可能にする。
 * （フレームバッファは init 時の frame_size で確保され set_framesize では再確保されないため、
 *   最大解像度の SVGA で確保しておく必要がある）。起動デフォルトは VGA。 */
/* バッファは SVGA で確保。UXGA等の高解像度ストリームは2.4GHz回線を飽和させ
 * ping 470ms超に崩壊する(実測)ため、ストリーム上限を SVGA に制限する。 */
#define CAM_FRAMESIZE       FRAMESIZE_SVGA  /* バッファ確保用の最大解像度(800x600) */
#define CAM_DEFAULT_FRAMESIZE FRAMESIZE_QVGA /* 起動時のデフォルト解像度。弱電界(RSSI-70台)でも
                                              * 12fps出る軽さを優先。リンク良好時はダッシュボードで
                                              * VGA/SVGAに上げられる。 */
#define CAM_QUALITY     22               /* OV3660 HW JPEG品質 (低=高画質, 0-63)。
                                            * ダッシュボードからランタイム変更可能。 */
#define CAM_HMIRROR     1                /* 左右反転補正(鏡写しを直す)。逆なら0に */
#define CAM_VFLIP       0                /* 上下反転。必要なら1に */

static bool s_initialized = false;

/* init/deinit/fb_get の排他。ストリーム(httpd)・先読み(preview)・snapshot の
 * 3タスクが同時にカメラを init/deinit するとSCCB/DMAがスタックするため必須。 */
static SemaphoreHandle_t s_cam_mutex = NULL;
#define CAM_LOCK()   do { if (s_cam_mutex) xSemaphoreTake(s_cam_mutex, portMAX_DELAY); } while (0)
#define CAM_UNLOCK() do { if (s_cam_mutex) xSemaphoreGive(s_cam_mutex); } while (0)

/* ランタイム調整状態（ダッシュボードから変更） */
static int          s_cur_quality   = CAM_QUALITY;
static framesize_t  s_cur_framesize = CAM_DEFAULT_FRAMESIZE;

/* OV3660のSCCB(0x3C)を1回だけプローブする。
 * ★これは必須の副作用: 電源投入直後のOV3660はこのダミートランザクションで
 *   I2Cが整定し、esp_camera_init のPID読みが通るようになる（省略すると
 *   "Detected camera not supported (0x106)" で失敗する実測問題）。
 * ★旧実装の全アドレススキャン(0x08-0x77)は、deinit直後の再initで
 *   タイムアウト連発→数十秒ブロックするため単一アドレスに限定。 */
/* OV3660(0x3C)をプローブし esp_err_t を返す。数回リトライして「寝ぼけたセンサーを起こす」効果も兼ねる。
 *   ESP_OK           : センサー応答あり
 *   ESP_ERR_NOT_FOUND: バスは生きているがACK無し（センサー沈黙。initで起きる可能性あり）
 *   ESP_ERR_TIMEOUT  : SDA/SCLが応答しない＝コネクタ断/未接続（initしても無駄→即バックオフ） */
static esp_err_t probe_sccb_once(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = -1,
        .sda_io_num = CAM_PIN_SIOD,
        .scl_io_num = CAM_PIN_SIOC,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus = NULL;
    if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) return ESP_FAIL;
    esp_err_t r = ESP_FAIL;
    for (int i = 0; i < 3 && r != ESP_OK; i++) {
        r = i2c_master_probe(bus, 0x3C, 40);
    }
    ESP_LOGI(TAG, "SCCB probe 0x3C: %s", esp_err_to_name(r));
    i2c_del_master_bus(bus);
    return r;
}

/* カメラ初期化失敗時のバックオフ期限(us)。カメラ未接続/故障時に
 * ブラウザの自動再接続が数秒かかる init を連打してI2Cエラー嵐になるのを防ぐ。 */
static int64_t s_init_fail_until = 0;

static esp_err_t camera_init_unlocked(void)
{
    if (s_initialized) return ESP_OK;

    /* 直近の初期化失敗から一定時間はリトライしない（無駄な数秒ブロックの連打防止） */
    if (esp_timer_get_time() < s_init_fail_until) return ESP_ERR_NOT_FOUND;

    /* POWER_N (GPIO18): HIGH(PowerDown) -> LOW(ON) */
    gpio_config_t pwr = {
        .pin_bit_mask = 1ULL << CAM_PIN_PWDN,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&pwr);
    gpio_set_level(CAM_PIN_PWDN, 1);
    vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level(CAM_PIN_PWDN, 0);
    vTaskDelay(pdMS_TO_TICKS(500));  /* M5Stack公式: 500ms settle */
    ESP_LOGI(TAG, "POWER_N HIGH->LOW, 500ms settle");

    /* OV3660のI2C整定＋存在確認。
     * TIMEOUT(バス断/コネクタ未接続)のときだけ重い esp_camera_init を回避して即バックオフ。
     * NOT_FOUND(バス生・センサー沈黙)は esp_camera_init 内のリセット手順で起きることがあるので試行する。 */
    esp_err_t pr = probe_sccb_once();
    if (pr == ESP_ERR_TIMEOUT) {
        ESP_LOGW(TAG, "SCCB bus dead (connector loose/absent) -> backoff 5s");
        s_init_fail_until = esp_timer_get_time() + 5000000LL;
        return ESP_ERR_NOT_FOUND;
    }

    camera_config_t cfg = {
        .pin_pwdn      = -1,
        .pin_reset     = CAM_PIN_RESET,
        .pin_xclk      = CAM_PIN_XCLK,
        .pin_sccb_sda  = CAM_PIN_SIOD,
        .pin_sccb_scl  = CAM_PIN_SIOC,
        .pin_d7 = CAM_PIN_D7, .pin_d6 = CAM_PIN_D6,
        .pin_d5 = CAM_PIN_D5, .pin_d4 = CAM_PIN_D4,
        .pin_d3 = CAM_PIN_D3, .pin_d2 = CAM_PIN_D2,
        .pin_d1 = CAM_PIN_D1, .pin_d0 = CAM_PIN_D0,
        .pin_vsync = CAM_PIN_VSYNC,
        .pin_href  = CAM_PIN_HREF,
        .pin_pclk  = CAM_PIN_PCLK,
        .xclk_freq_hz  = 12000000,  /* 20→10MHz: DVPクロック高調波によるEMIが2.4GHzアンテナの
                                     * 受信を潰す対策。弱電界(RSSI-70台)でカメラON時のみWiFiが
                                     * 崩壊する現象の主因（カメラOFF=34KB/s, ON=3KB/sの実測差） */
        .ledc_timer    = LEDC_TIMER_0,
        .ledc_channel  = LEDC_CHANNEL_0,
        /* M5Stack M12公式設定 */
        .pixel_format  = PIXFORMAT_JPEG,
        .frame_size    = CAM_FRAMESIZE,
        .jpeg_quality  = CAM_QUALITY,
        .fb_count      = 3,   /* 2→3: ネットワーク瞬間遅延でもバッファ余裕を持たせDMA停止を防ぐ
                               *      (QVGA JPEGバッファは15KB×3で軽量) */
        .fb_location   = CAMERA_FB_IN_PSRAM,
        .grab_mode     = CAMERA_GRAB_LATEST,
        .sccb_i2c_port = 0,
    };

    esp_err_t err = esp_camera_init(&cfg);
    if (err != ESP_OK) {
        /* 再init時にセンサーが寝ぼけていることがあるため電源再投入して1回リトライ */
        ESP_LOGW(TAG, "esp_camera_init failed (0x%x), power-cycling and retrying once", err);
        gpio_set_level(CAM_PIN_PWDN, 1);
        vTaskDelay(pdMS_TO_TICKS(100));
        gpio_set_level(CAM_PIN_PWDN, 0);
        vTaskDelay(pdMS_TO_TICKS(500));
        probe_sccb_once();
        err = esp_camera_init(&cfg);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_camera_init failed: 0x%x (camera absent? backoff 5s)", err);
        s_init_fail_until = esp_timer_get_time() + 5000000LL;  /* 5秒バックオフ */
        return err;
    }
    s_init_fail_until = 0;  /* 成功したらバックオフ解除 */

    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        ESP_LOGI(TAG, "Sensor PID=0x%04x", s->id.PID);
        /* 現在の解像度・画質を復元（衝撃でセンサーがリセットして設定を失った後の
         * 再init時に、ユーザーが選んでいた解像度をQVGAに戻さないため s_cur_framesize を使う）。 */
        s->set_framesize(s, s_cur_framesize);
        s->set_quality(s, s_cur_quality);
        /* 左右反転(鏡写し)補正。センサー側で直すのでストリーム/スナップ/録画/解析すべてに反映。
         * 方向が逆なら CAM_HMIRROR/CAM_VFLIP を入れ替える。 */
        s->set_hmirror(s, CAM_HMIRROR);
        s->set_vflip(s, CAM_VFLIP);
    }

    s_initialized = true;
    ESP_LOGI(TAG, "Camera ready: OV3660 (buf=UXGA max, default=VGA, q=%d, fb_count=3)", s_cur_quality);
    ESP_LOGI(TAG, "Note: image 90deg rotated (sensor physical orientation)");
    return ESP_OK;
}

esp_err_t camera_driver_init(void)
{
    if (!s_cam_mutex) s_cam_mutex = xSemaphoreCreateMutex();  /* 初回はboot時の単一タスクで生成 */
    CAM_LOCK();
    esp_err_t e = camera_init_unlocked();
    CAM_UNLOCK();
    return e;
}

bool camera_driver_is_ready(void) { return s_initialized; }

/* ---- ランタイム調整API（ダッシュボードから呼ぶ） ---- */
esp_err_t camera_driver_set_quality(int q)
{
    if (q < 4)  q = 4;
    if (q > 63) q = 63;
    s_cur_quality = q;
    sensor_t *s = esp_camera_sensor_get();
    if (!s) return ESP_ERR_INVALID_STATE;
    s->set_quality(s, q);
    ESP_LOGI(TAG, "quality -> %d", q);
    return ESP_OK;
}

esp_err_t camera_driver_set_framesize_name(const char *name)
{
    framesize_t fs;
    if      (strcmp(name, "qvga") == 0) fs = FRAMESIZE_QVGA;
    else if (strcmp(name, "vga")  == 0) fs = FRAMESIZE_VGA;
    else if (strcmp(name, "svga") == 0) fs = FRAMESIZE_SVGA;
    else if (strcmp(name, "xga")  == 0) fs = FRAMESIZE_XGA;   /* 1024x768 */
    else if (strcmp(name, "sxga") == 0) fs = FRAMESIZE_SXGA;  /* 1280x1024 */
    else if (strcmp(name, "uxga") == 0) fs = FRAMESIZE_UXGA;  /* 1600x1200 フルセンサー */
    else return ESP_ERR_INVALID_ARG;

    sensor_t *s = esp_camera_sensor_get();
    if (!s) return ESP_ERR_INVALID_STATE;
    if (s->set_framesize(s, fs) != 0) return ESP_FAIL;
    s_cur_framesize = fs;
    ESP_LOGI(TAG, "framesize -> %s", name);
    return ESP_OK;
}

int camera_driver_get_quality(void) { return s_cur_quality; }

const char *camera_driver_get_framesize_name(void)
{
    switch (s_cur_framesize) {
        case FRAMESIZE_QVGA: return "qvga";
        case FRAMESIZE_SVGA: return "svga";
        case FRAMESIZE_XGA:  return "xga";
        case FRAMESIZE_SXGA: return "sxga";
        case FRAMESIZE_UXGA: return "uxga";
        default:             return "vga";
    }
}

/*
 * カメラを明示的に停止する。
 *
 * esp_camera_init() 後、OV3660はDVP+DMAで「フリーランニング」状態になり、
 * 誰もesp_camera_fb_get()で読み出さなくても継続的にフレームを生成し続ける。
 * UXGA(1600x1200)はSVGA時代より約4倍のDMA帯域を要求するため、
 * 起動時のプローブ(mimi.c)からそのまま放置するとWiFi接続処理やAgentループと
 * DMA/ISRを奪い合い、cam_hal: EV-EOF-OVF が継続発生してネットワークスタックの
 * 応答性を悪化させる(ダッシュボード ERR_ADDRESS_UNREACHABLE の主因と推定)。
 *
 * 起動時プローブの直後と、stream/snapshot/scan_area使用後に呼び、
 * 不要な期間はカメラを完全に止める(再度使うときはcamera_driver_init()が
 * 自動的に再初期化する)。
 */
static esp_err_t camera_deinit_unlocked(void)
{
    if (!s_initialized) return ESP_OK;
    esp_err_t err = esp_camera_deinit();
    s_initialized = false;
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_camera_deinit failed: 0x%x", err);
        return err;
    }
    ESP_LOGI(TAG, "Camera deinitialized (free-running DMA stopped); will re-init lazily on next use");
    return ESP_OK;
}

esp_err_t camera_driver_deinit(void)
{
    CAM_LOCK();
    esp_err_t e = camera_deinit_unlocked();
    CAM_UNLOCK();
    return e;
}

/* 共通キャプチャ: OV3660 UXGA JPEG → fb->buf をコピーして返す */
static esp_err_t do_capture(uint8_t **out_buf, size_t *out_len, int throwaway)
{
    for (int i = 0; i < throwaway; i++) {
        camera_fb_t *d = esp_camera_fb_get();
        if (d) esp_camera_fb_return(d);
        vTaskDelay(pdMS_TO_TICKS(30));
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb || fb->len == 0) { if (fb) esp_camera_fb_return(fb); return ESP_FAIL; }

    /* PIXFORMAT_JPEG: fb->buf はすでにJPEGデータ。fmt2jpg不要。 */
    uint8_t *jpeg_buf = malloc(fb->len);
    if (!jpeg_buf) { esp_camera_fb_return(fb); return ESP_FAIL; }
    memcpy(jpeg_buf, fb->buf, fb->len);
    size_t jpeg_len = fb->len;
    esp_camera_fb_return(fb);

    *out_buf = jpeg_buf;
    *out_len = jpeg_len;
    return ESP_OK;
}

esp_err_t camera_driver_capture_jpeg(uint8_t **out_buf, size_t *out_len)
{
    if (!out_buf || !out_len) return ESP_ERR_INVALID_ARG;
    *out_buf = NULL; *out_len = 0;
    if (!s_initialized) { esp_err_t e = camera_driver_init(); if (e != ESP_OK) return e; }

    esp_err_t ret = do_capture(out_buf, out_len, 3);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Captured UXGA JPEG: %d bytes", (int)*out_len);
        FILE *fp = fopen("/spiffs/last_cam.jpg", "wb");
        if (fp) { fwrite(*out_buf, 1, *out_len, fp); fclose(fp); }
    }

    /* scan_area は単発撮影なので、撮影後はカメラを止める。
     * フリーランニングDMAを継続させない(EOF-OVF対策)。
     * 次回呼び出し時はcamera_driver_init()が自動的に再初期化する
     * (POWER_N再投入+500ms settleで約0.6秒のオーバーヘッドはあるが、
     * 常時フリーランニングさせるリスクより安全)。 */
    camera_driver_deinit();

    return ret;
}

esp_err_t camera_driver_capture_stream_jpeg(uint8_t **out_buf, size_t *out_len)
{
    if (!out_buf || !out_len) return ESP_ERR_INVALID_ARG;
    *out_buf = NULL; *out_len = 0;
    if (!s_initialized) { esp_err_t e = camera_driver_init(); if (e != ESP_OK) return e; }
    return do_capture(out_buf, out_len, 0);
}

/* ゼロコピー版: malloc+memcpy なしでカメラフレームバッファを直接返す。
 * 高FPS ストリーミング用。呼び出し元は使用後に camera_driver_fb_return() を呼ぶこと。 */
esp_err_t camera_driver_fb_get(camera_fb_t **fb)
{
    if (!fb) return ESP_ERR_INVALID_ARG;
    if (!s_cam_mutex) s_cam_mutex = xSemaphoreCreateMutex();
    CAM_LOCK();
    if (!s_initialized) {
        esp_err_t e = camera_init_unlocked();
        if (e != ESP_OK) { CAM_UNLOCK(); return e; }
    }
    /* フレーム取得。esp_camera_fb_get() は内部で最大4秒待って初めてNULLを返す
     * (FB_GET_TIMEOUT=4000ms / cam_take)。通常は15fps=66ms間隔でフレームが来るので、
     * NULLが返る＝4秒間フレームが止まった＝DVP/センサーの停止（衝撃で接触が飛んだ、
     * XCLK/電源喪失でセンサーがリセット等）を意味する。過渡的な現象ではない。
     * よって1回のNULLで即 deinit して復旧する（リトライで4秒×N積み増しにしない）。
     * 衝撃でセンサーがリセットしていると設定(framesize/quality)を失っているので、
     * 次回 fb_get の lazy init が set_framesize/set_quality で設定ごと復元する。 */
    *fb = esp_camera_fb_get();
    if (!*fb || (*fb)->len == 0) {
        if (*fb) esp_camera_fb_return(*fb);
        *fb = NULL;
        ESP_LOGW(TAG, "fb_get stalled (>=4s no frame) -> deinit for fast recovery");
        camera_deinit_unlocked();
        CAM_UNLOCK();
        return ESP_FAIL;
    }
    CAM_UNLOCK();
    return ESP_OK;
}

void camera_driver_fb_return(camera_fb_t *fb)
{
    if (fb) esp_camera_fb_return(fb);
}
