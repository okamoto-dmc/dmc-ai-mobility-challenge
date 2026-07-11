#include "camera_driver.h"

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "esp_log.h"
#include "esp_camera.h"
#include "img_converters.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"

static const char *TAG = "camera";

/* ATOM S3R-CAM 系 DVP pin map（M12/非M12 共通レイアウト）
 * 公式ドキュメント: https://docs.m5stack.com/en/core/AtomS3R-M12
 *
 * ★このボードは2種類のカメラモジュールが載る:
 *   - ATOM S3R-CAM M12  … センサー OV3660 (3MP, addr 0x3C, HW JPEG対応)
 *   - ATOM S3R-CAM (無印)… センサー GC0308 (VGA, addr 0x21, HW JPEG非対応)
 * どちらもピン配置・SCCBバスは共通。起動時にSCCBを2アドレスとも
 * プローブして自動判別する（センサー交換だけでファーム再ビルド不要）。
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

#define OV3660_SCCB_ADDR   0x3C
#define GC0308_SCCB_ADDR   0x21

typedef enum {
    CAM_SENSOR_NONE = 0,
    CAM_SENSOR_OV3660,   /* HW JPEG対応・M12版 */
    CAM_SENSOR_GC0308,   /* HW JPEG非対応・無印版。RGB565→ソフトJPEGエンコード */
} cam_sensor_kind_t;

static cam_sensor_kind_t s_sensor_kind = CAM_SENSOR_NONE;
static bool s_sw_jpeg = false;   /* true: HW JPEG非対応センサー。fmt2jpgでソフトエンコード */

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
/* バッファ確保用の最大解像度はセンサーにより異なる（フレームバッファは init 時の
 * frame_size で確保され set_framesize では再確保されないため、センサーの最大解像度で
 * 確保しておく必要がある）:
 *   OV3660(M12) … SVGA(800x600)で確保。UXGA等それ以上はストリームで2.4GHz回線を
 *                 飽和させ ping 470ms超に崩壊する(実測)ためストリーム上限をSVGAに制限。
 *   GC0308(無印)… センサー自体の最大が VGA(640x480)。それ以上は指定不可。 */
#define CAM_FRAMESIZE_OV3660  FRAMESIZE_SVGA
#define CAM_FRAMESIZE_GC0308  FRAMESIZE_VGA
#define CAM_DEFAULT_FRAMESIZE FRAMESIZE_QVGA /* 起動時のデフォルト解像度。弱電界(RSSI-70台)でも
                                              * 12fps出る軽さを優先。リンク良好時はダッシュボードで
                                              * VGA/SVGAに上げられる。 */
#define CAM_QUALITY     22               /* JPEG品質 (低=高画質, 0-63)。OV3660はHWエンコーダ、
                                            * GC0308はfmt2jpgソフトエンコードのパラメータ。
                                            * ダッシュボードからランタイム変更可能。 */
/* 左右反転(hmirror)・上下反転(vflip)補正。センサー実装の物理的な向きが機種で異なるため
 * センサーごとに別値を持つ。方向が逆なら実機で見ながら調整すること。 */
#define CAM_HMIRROR_OV3660   1   /* M12版: 鏡写し補正のみ（実機確認済み） */
#define CAM_VFLIP_OV3660     0
#define CAM_HMIRROR_GC0308   1   /* 無印版: 180°回転相当(hmirror+vflip)。旧実装のソフトウェア
                                  * 180°回転をハードウェアレジスタで代替 */
#define CAM_VFLIP_GC0308     1

static bool s_initialized = false;

/* init/deinit/fb_get の排他。ストリーム(httpd)・先読み(preview)・snapshot の
 * 3タスクが同時にカメラを init/deinit するとSCCB/DMAがスタックするため必須。 */
static SemaphoreHandle_t s_cam_mutex = NULL;
#define CAM_LOCK()   do { if (s_cam_mutex) xSemaphoreTake(s_cam_mutex, portMAX_DELAY); } while (0)
#define CAM_UNLOCK() do { if (s_cam_mutex) xSemaphoreGive(s_cam_mutex); } while (0)

/* ランタイム調整状態（ダッシュボードから変更） */
static int          s_cur_quality   = CAM_QUALITY;
static framesize_t  s_cur_framesize = CAM_DEFAULT_FRAMESIZE;

/* OV3660(0x3C)またはGC0308(0x21)をプローブしてセンサー種別を自動判定する。
 * ★プローブ自体が必須の副作用: 電源投入直後のセンサーはこのダミートランザクションで
 *   I2Cが整定し、esp_camera_init のPID読みが通るようになる（省略すると
 *   "Detected camera not supported (0x106)" で失敗する実測問題）。
 * ★全アドレススキャン(0x08-0x77)は、deinit直後の再initでタイムアウト連発→
 *   数十秒ブロックするため、既知の2アドレスのみに限定する。
 *
 * 戻り値:
 *   CAM_SENSOR_OV3660 / CAM_SENSOR_GC0308 : 検出成功
 *   CAM_SENSOR_NONE                        : どちらも無応答（*out_bus_dead で断線か判別） */
static cam_sensor_kind_t probe_sccb_detect(bool *out_bus_dead)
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
    if (out_bus_dead) *out_bus_dead = false;
    if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) return CAM_SENSOR_NONE;

    esp_err_t r_ov = ESP_FAIL;
    for (int i = 0; i < 3 && r_ov != ESP_OK; i++) r_ov = i2c_master_probe(bus, OV3660_SCCB_ADDR, 40);
    ESP_LOGI(TAG, "SCCB probe 0x%02X (OV3660): %s", OV3660_SCCB_ADDR, esp_err_to_name(r_ov));
    if (r_ov == ESP_OK) { i2c_del_master_bus(bus); return CAM_SENSOR_OV3660; }

    esp_err_t r_gc = ESP_FAIL;
    for (int i = 0; i < 3 && r_gc != ESP_OK; i++) r_gc = i2c_master_probe(bus, GC0308_SCCB_ADDR, 40);
    ESP_LOGI(TAG, "SCCB probe 0x%02X (GC0308): %s", GC0308_SCCB_ADDR, esp_err_to_name(r_gc));
    i2c_del_master_bus(bus);
    if (r_gc == ESP_OK) return CAM_SENSOR_GC0308;

    /* 両方TIMEOUT＝バス自体が応答しない(コネクタ断/未接続)。NOT_FOUNDが混じる場合は
     * バスは生きているのでinitのリセット手順で起きる可能性がある（呼び出し元がリトライ判断）。 */
    if (out_bus_dead) *out_bus_dead = (r_ov == ESP_ERR_TIMEOUT && r_gc == ESP_ERR_TIMEOUT);
    return CAM_SENSOR_NONE;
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

    /* センサー種別を自動判定（SCCB整定の副作用も兼ねる）。
     * バス自体が死んでいる(コネクタ断/未接続)ときだけ重い esp_camera_init を回避して即バックオフ。
     * バスは生きているが両方無応答なら、esp_camera_init 内のリセット手順で起きることがあるので試行する。 */
    bool bus_dead = false;
    cam_sensor_kind_t kind = probe_sccb_detect(&bus_dead);
    if (kind == CAM_SENSOR_NONE && bus_dead) {
        ESP_LOGW(TAG, "SCCB bus dead (connector loose/absent) -> backoff 5s");
        s_init_fail_until = esp_timer_get_time() + 5000000LL;
        return ESP_ERR_NOT_FOUND;
    }
    /* 未検出でもバスが生きているなら OV3660 想定で試行（init内リセットで起きる可能性があるため） */
    if (kind == CAM_SENSOR_NONE) kind = CAM_SENSOR_OV3660;

    bool sw_jpeg = (kind == CAM_SENSOR_GC0308);
    framesize_t buf_max = (kind == CAM_SENSOR_GC0308) ? CAM_FRAMESIZE_GC0308 : CAM_FRAMESIZE_OV3660;

    /* init時のframe_size決定。
     * OV3660(HW JPEG): 可変長JPEGなのでバッファ上限(SVGA)で確保し、後で
     *   sensor->set_framesize() により動的に解像度変更できる（従来通り）。
     * GC0308(RAW/RGB565): esp_camera_init 時に指定した frame_size を
     *   cam_hal(DMA層)が「期待するフレームバイト数」として固定的に使う。
     *   後から sensor->set_framesize() でセンサーレジスタだけ変更しても
     *   cam_hal側の期待値は変わらず "FB-SIZE: 実サイズ != 期待サイズ" の
     *   不一致でフレームが永久に無効判定され続け fb_get が4秒タイムアウトする
     *   （実機で確認した不具合）。よってGC0308は要求解像度そのもので初期化する。
     *   解像度を変える場合は完全な再初期化（deinit→次回lazy init）が必要。 */
    framesize_t init_fs;
    if (kind == CAM_SENSOR_GC0308) {
        init_fs = (s_cur_framesize > buf_max) ? buf_max : s_cur_framesize;
    } else {
        init_fs = buf_max;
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
        /* HW JPEG非対応センサー(GC0308)はRGB565で取得しソフトエンコードする */
        .pixel_format  = sw_jpeg ? PIXFORMAT_RGB565 : PIXFORMAT_JPEG,
        .frame_size    = init_fs,
        .jpeg_quality  = CAM_QUALITY,
        .fb_count      = 3,   /* 2→3: ネットワーク瞬間遅延でもバッファ余裕を持たせDMA停止を防ぐ
                               *      (QVGA JPEGバッファは15KB×3で軽量) */
        .fb_location   = CAMERA_FB_IN_PSRAM,
        .grab_mode     = CAMERA_GRAB_LATEST,
        .sccb_i2c_port = 0,
    };

    esp_err_t err = esp_camera_init(&cfg);
    if (err != ESP_OK) {
        /* 再init時にセンサーが寝ぼけていることがあるため電源再投入して1回リトライ。
         * ★電源投入直後は両アドレスともNOT_FOUNDでセンサー種別を誤判定しうる
         *   （GC0308が整定に時間がかかる個体がある）。再プローブで種別が変わったら
         *   pixel_format/frame_size を作り直してから再試行する。これをせず同じ
         *   cfgのまま再試行すると、誤判定した設定のまま2回目も同じ理由で失敗する。 */
        ESP_LOGW(TAG, "esp_camera_init failed (0x%x), power-cycling and retrying once", err);
        gpio_set_level(CAM_PIN_PWDN, 1);
        vTaskDelay(pdMS_TO_TICKS(100));
        gpio_set_level(CAM_PIN_PWDN, 0);
        vTaskDelay(pdMS_TO_TICKS(500));
        cam_sensor_kind_t kind2 = probe_sccb_detect(NULL);
        if (kind2 != CAM_SENSOR_NONE && kind2 != kind) {
            ESP_LOGI(TAG, "sensor re-detected as %s (was assumed %s)",
                     kind2 == CAM_SENSOR_GC0308 ? "GC0308" : "OV3660",
                     kind == CAM_SENSOR_GC0308 ? "GC0308" : "OV3660");
            kind = kind2;
            sw_jpeg = (kind == CAM_SENSOR_GC0308);
            buf_max = (kind == CAM_SENSOR_GC0308) ? CAM_FRAMESIZE_GC0308 : CAM_FRAMESIZE_OV3660;
            init_fs = (kind == CAM_SENSOR_GC0308)
                          ? ((s_cur_framesize > buf_max) ? buf_max : s_cur_framesize)
                          : buf_max;
            cfg.pixel_format = sw_jpeg ? PIXFORMAT_RGB565 : PIXFORMAT_JPEG;
            cfg.frame_size   = init_fs;
        }
        err = esp_camera_init(&cfg);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_camera_init failed: 0x%x (camera absent? backoff 5s)", err);
        s_init_fail_until = esp_timer_get_time() + 5000000LL;  /* 5秒バックオフ */
        return err;
    }
    s_init_fail_until = 0;  /* 成功したらバックオフ解除 */
    s_sensor_kind = kind;
    s_sw_jpeg = sw_jpeg;

    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        ESP_LOGI(TAG, "Sensor PID=0x%04x kind=%s", s->id.PID,
                 kind == CAM_SENSOR_GC0308 ? "GC0308" : "OV3660");
        if (kind == CAM_SENSOR_OV3660) {
            /* HW JPEG: バッファはSVGA固定確保済みなので動的にset_framesizeできる。
             * 現在の解像度を復元（衝撃でセンサーがリセットして設定を失った後の
             * 再init時に、ユーザーが選んでいた解像度をQVGAに戻さないため）。 */
            framesize_t want = (s_cur_framesize > buf_max) ? buf_max : s_cur_framesize;
            s->set_framesize(s, want);
            s_cur_framesize = want;
        } else {
            /* GC0308: init_fs で既に要求解像度で初期化済み（動的set_framesizeは
             * cam_hal側のFB-SIZE期待値とずれてフレーム取得不能になるため行わない）。 */
            s_cur_framesize = init_fs;
        }
        s->set_quality(s, s_cur_quality);  /* GC0308ではダミー実装(無害) */
        /* 左右反転・上下反転補正。センサー側で直すのでストリーム/スナップ/録画/解析すべてに反映。
         * 機種ごとに物理実装の向きが異なるため別値を使う。 */
        if (kind == CAM_SENSOR_GC0308) {
            s->set_hmirror(s, CAM_HMIRROR_GC0308);
            s->set_vflip(s, CAM_VFLIP_GC0308);
        } else {
            s->set_hmirror(s, CAM_HMIRROR_OV3660);
            s->set_vflip(s, CAM_VFLIP_OV3660);
        }
    }

    s_initialized = true;
    ESP_LOGI(TAG, "Camera ready: %s (sw_jpeg=%d, buf_max=%d, q=%d, fb_count=3)",
             kind == CAM_SENSOR_GC0308 ? "GC0308" : "OV3660", sw_jpeg, buf_max, s_cur_quality);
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

    /* センサー最大解像度を超える指定はクランプする（GC0308はVGA上限。バッファも
     * その解像度で確保済みのため、これを超えるとcapture不能になる） */
    framesize_t buf_max = (s_sensor_kind == CAM_SENSOR_GC0308) ? CAM_FRAMESIZE_GC0308 : CAM_FRAMESIZE_OV3660;
    if (fs > buf_max) fs = buf_max;

    if (s_sensor_kind == CAM_SENSOR_GC0308) {
        /* GC0308(RAW)は esp_camera_init 時のframe_sizeをcam_halが固定的に期待するため、
         * 動的 set_framesize では "FB-SIZE mismatch" でフレーム取得が止まる（実機で確認）。
         * 解像度変更は deinit して次回 fb_get 時の lazy re-init で完全にやり直す。 */
        s_cur_framesize = fs;
        esp_err_t e = camera_driver_deinit();
        ESP_LOGI(TAG, "framesize -> %s (GC0308: deinit for re-init at new size)", name);
        return e;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (!s) return ESP_ERR_INVALID_STATE;
    if (s->set_framesize(s, fs) != 0) return ESP_FAIL;
    s_cur_framesize = fs;
    ESP_LOGI(TAG, "framesize -> %s (clamped to %d)", name, fs);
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

/* 外部APIのquality値は「小さいほど高画質」(OV3660 HWレジスタ COMPRESSION_CTRL07準拠, 0-63)。
 * GC0308のソフトJPEGエンコーダ(fmt2jpg → jpge)は逆に「大きいほど高画質」(1-100, デフォルト85)。
 * ダッシュボードUI・API仕様（小さい=高画質）を両センサーで統一するため、GC0308ではここで
 * 向きとスケールを変換してからfmt2jpgへ渡す。 */
static uint8_t sw_jpeg_quality_from_external(int q_ext)
{
    if (q_ext < 0)  q_ext = 0;
    if (q_ext > 63) q_ext = 63;
    int q = 100 - (q_ext * 99 / 63);   /* q_ext=0(最高画質)→100 / q_ext=63(最低画質)→1 */
    if (q < 1)   q = 1;
    if (q > 100) q = 100;
    return (uint8_t)q;
}

/* 共通キャプチャ: fb->buf → JPEGバイト列を確保して返す。
 * OV3660(HW JPEG)は fb->buf がすでにJPEGなのでコピーのみ。
 * GC0308(RGB565)は fmt2jpg() でソフトウェアJPEGエンコードする。 */
static esp_err_t do_capture(uint8_t **out_buf, size_t *out_len, int throwaway)
{
    for (int i = 0; i < throwaway; i++) {
        camera_fb_t *d = esp_camera_fb_get();
        if (d) esp_camera_fb_return(d);
        vTaskDelay(pdMS_TO_TICKS(30));
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb || fb->len == 0) { if (fb) esp_camera_fb_return(fb); return ESP_FAIL; }

    if (s_sw_jpeg) {
        uint8_t *jpeg_buf = NULL; size_t jpeg_len = 0;
        bool ok = fmt2jpg(fb->buf, fb->len, fb->width, fb->height, fb->format,
                           sw_jpeg_quality_from_external(s_cur_quality),
                           &jpeg_buf, &jpeg_len);
        esp_camera_fb_return(fb);
        if (!ok) return ESP_FAIL;
        *out_buf = jpeg_buf;
        *out_len = jpeg_len;
        return ESP_OK;
    }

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
    camera_fb_t *raw = esp_camera_fb_get();
    if (!raw || raw->len == 0) {
        if (raw) esp_camera_fb_return(raw);
        *fb = NULL;
        ESP_LOGW(TAG, "fb_get stalled (>=4s no frame) -> deinit for fast recovery");
        camera_deinit_unlocked();
        CAM_UNLOCK();
        return ESP_FAIL;
    }

    if (!s_sw_jpeg) {
        /* HW JPEG(OV3660): fb->buf がすでにJPEG。ゼロコピーでそのまま返す。 */
        *fb = raw;
        CAM_UNLOCK();
        return ESP_OK;
    }

    /* ソフトJPEG(GC0308等・HW JPEG非対応): RGB565 → fmt2jpg でJPEGへ変換し、
     * malloc'd バッファを指す合成 camera_fb_t を返す。元のDMAバッファは
     * 変換完了後すぐに esp_camera_fb_return して解放する（ゼロコピーではないが
     * VGA以下の低解像度なので許容範囲）。 */
    uint8_t *jpeg_buf = NULL; size_t jpeg_len = 0;
    bool ok = fmt2jpg(raw->buf, raw->len, raw->width, raw->height, raw->format,
                       sw_jpeg_quality_from_external(s_cur_quality),
                       &jpeg_buf, &jpeg_len);
    size_t w = raw->width, h = raw->height;
    esp_camera_fb_return(raw);
    if (!ok) {
        ESP_LOGW(TAG, "fmt2jpg failed");
        *fb = NULL;
        CAM_UNLOCK();
        return ESP_FAIL;
    }
    camera_fb_t *synth = (camera_fb_t *)calloc(1, sizeof(camera_fb_t));
    if (!synth) {
        free(jpeg_buf);
        *fb = NULL;
        CAM_UNLOCK();
        return ESP_ERR_NO_MEM;
    }
    synth->buf = jpeg_buf;
    synth->len = jpeg_len;
    synth->width = w;
    synth->height = h;
    synth->format = PIXFORMAT_JPEG;
    *fb = synth;
    CAM_UNLOCK();
    return ESP_OK;
}

void camera_driver_fb_return(camera_fb_t *fb)
{
    if (!fb) return;
    if (s_sw_jpeg) {
        /* fb_get() 側で malloc した合成バッファ(fmt2jpg出力+wrapper構造体)を解放する */
        free(fb->buf);
        free(fb);
    } else {
        esp_camera_fb_return(fb);
    }
}
