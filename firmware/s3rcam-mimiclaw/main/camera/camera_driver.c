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
#include "esp_heap_caps.h"
#include "esp_memory_utils.h"
#include "esp_jpeg_enc.h"
#include "esp_jpeg_common.h"

static const char *TAG = "camera";

/* ATOM S3R-CAM (無印) DVP pin map
 * 公式ドキュメント: https://docs.m5stack.com/en/core/AtomS3R-M12
 *
 * センサーは GC0308 (VGA, addr 0x21, HW JPEG非対応) 固定。
 * 旧M12版(OV3660)からGC0308版へハードウェア変更済みのため、
 * センサー自動判別・OV3660対応コードは撤去した。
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

#define GC0308_SCCB_ADDR   0x21

/* GC0308(VGA, HW JPEG非対応)固定。
 * ★エンコード経路: センサーから YUV422(Y Cb Y Cr) で受け、esp_new_jpeg の
 *   JPEG_PIXEL_FORMAT_YCbYCr へそのまま渡す。色空間変換が一切発生しない。
 *   （旧: RGB565 + esp32-camera同梱の fmt2jpg(jpge) は QVGA 1枚に約70ms[-O2]かかり、
 *     ストリームが約12fpsで頭打ちになっていた。実測の内訳は capture 1.4ms /
 *     encode 70ms / send 2ms で、エンコードが全体の96%を占めていた） */
#define CAM_FRAMESIZE_MAX     FRAMESIZE_VGA   /* センサー自体の最大解像度 */
#define CAM_DEFAULT_FRAMESIZE FRAMESIZE_QVGA  /* 起動時のデフォルト解像度。弱電界(RSSI-70台)でも
                                              * 12fps出る軽さを優先。リンク良好時はダッシュボードで
                                              * VGAに上げられる。 */
#define CAM_QUALITY     22               /* JPEG品質 (低=高画質, 0-63)。ソフトJPEGエンコードの
                                            * パラメータ。ダッシュボードからランタイム変更可能。 */
/* DVP XCLK。GC0308のフレームレートはXCLKに比例する（QVGAでもセンサーは
 * VGAウィンドウ全体を走査してsubsampleするため、実効fpsはVGA相当）。
 *   12MHz → センサー約12.5fps（実測: fb_get待ちが53.6ms）
 *   20MHz → センサー約21fps
 * ⚠️ トレードオフ: XCLKの高調波は2.4GHz帯のPCBアンテナ受信を妨害する（自己干渉）。
 *    弱電界(RSSI -70dBm台)では20MHzでカメラON時のみWiFiが崩壊した実績がある
 *    （別機体で カメラOFF=34KB/s, ON=3KB/s）。強電界では20MHzで問題なく、
 *    FPSを優先して20MHzを採用する。WiFiが不安定な設置環境では12MHzに戻すこと。 */
#define CAM_XCLK_HZ  24000000

/* 左右反転(hmirror)・上下反転(vflip)補正。
 * ★2026-07-28: カメラを機体に**上下逆さま(180°回転)で取り付けた**ため、
 *   hmirror=1 + vflip=1 の組み合わせ（=180°回転相当）で正立に戻す。
 *   （GC0308センサー自体は正立実装で、2026-07-26時点の取り付けでは 0,0 が正解だった。
 *     取り付け向きを変えたらここを直す、という関係）
 * ★センサーレジスタ側で補正するので、ダッシュボード表示・スナップショット・
 *   scan_area(Claude Vision送信画像)・カメラ先読み解析すべてに一括で反映される。
 * ⚠️ CSSの transform:rotate() で表示だけ回してはいけない。ダッシュボードは直っても
 *    Claude Visionに渡る画像と course_preview の解析(下=手前の前提)が逆さまのままになる。 */
/* ★2026-10-26 実機で判明: GC0308 の hmirror(CISCTL_MODE1 bit0) は**センサーでは効かない**。
 *   cam_flip で4通りを撮り比べると h0/h1 は同一画像、v0/v1 だけが上下反転した（reg0x14読み戻しも常に0x10）。
 *   そのため (hmirror=1,vflip=1)=180°回転 のつもりでも実際は vflip のみ=左右が鏡像になっていた。
 *   → 上下はセンサー(vflip)、左右は encode_frame() 内のソフトウェアで反転する。
 *   機体への取り付けは上下逆さ（=180°回転で正立）。 */
#define CAM_HMIRROR  0   /* センサー側。効かないので常に0 */
#define CAM_VFLIP    1   /* センサー側 上下反転 */
#define CAM_SW_HMIRROR 1 /* ソフト左右反転（YUV422を行内で入れ替え） */

/* デバッグ用の実行時上書き(-1=上の#defineを使う)。cam_flip CLI から設定する。
 * h はソフト左右反転、v はセンサー上下反転に適用する。 */
static int s_dbg_hmirror = -1;
static int s_dbg_vflip   = -1;
void camera_driver_debug_flip(int h, int v) { s_dbg_hmirror = h; s_dbg_vflip = v; }

/* YUV422(Y0 Cb Y1 Cr)の各行を左右反転する。2画素=1ワードなので、ワードの並びを逆順にし、
 * 各ワード内で Y0/Y1 を入れ替える（Cb/Cr は2画素共通なのでそのまま）。 */
static void yuv422_mirror_rows(uint8_t *buf, int width, int height)
{
    if (((uintptr_t)buf & 3) != 0 || (width & 1)) return;
    const int n = width / 2;
    for (int y = 0; y < height; y++) {
        uint32_t *row = (uint32_t *)(buf + (size_t)y * width * 2);
        for (int a = 0, b = n - 1; a <= b; a++, b--) {
            uint32_t wa = row[a], wb = row[b];
            row[a] = (wb & 0xFF00FF00u) | ((wb & 0xFFu) << 16) | ((wb >> 16) & 0xFFu);
            row[b] = (wa & 0xFF00FF00u) | ((wa & 0xFFu) << 16) | ((wa >> 16) & 0xFFu);
        }
    }
}

static bool s_initialized = false;

/* init/deinit/fb_get の排他。ストリーム(httpd)・先読み(preview)・snapshot の
 * 3タスクが同時にカメラを init/deinit するとSCCB/DMAがスタックするため必須。 */
static SemaphoreHandle_t s_cam_mutex = NULL;
#define CAM_LOCK()   do { if (s_cam_mutex) xSemaphoreTake(s_cam_mutex, portMAX_DELAY); } while (0)
#define CAM_UNLOCK() do { if (s_cam_mutex) xSemaphoreGive(s_cam_mutex); } while (0)

/* ランタイム調整状態（ダッシュボードから変更） */
static int          s_cur_quality   = CAM_QUALITY;
static framesize_t  s_cur_framesize = CAM_DEFAULT_FRAMESIZE;

/* ---- 性能計測（FPSボトルネック診断用。:81/perf が読む） ----
 * センサー待ち(esp_camera_fb_get)とソフトJPEGエンコードのどちらが律速かを
 * 実測で切り分けるための指数移動平均。読み取りでリセットしないので何度読んでも
 * 同じ値が得られる（ストリーム中は単一のhttpdタスクが送出ループを回しており
 * /perf リクエストがまとめて処理されるため、リセット方式だと2回目以降が0になる）。 */
#define PERF_EMA_SHIFT 3   /* 直近8フレーム相当の移動平均 */
static volatile uint32_t s_perf_frames     = 0;
static volatile uint32_t s_perf_capture_us = 0;
static volatile uint32_t s_perf_encode_us  = 0;

static inline uint32_t perf_ema(uint32_t ema, uint32_t sample)
{
    if (ema == 0) return sample;           /* 初回はそのまま採用 */
    return ema + ((int32_t)(sample - ema) >> PERF_EMA_SHIFT);
}

/* 外部APIのquality値は「小さいほど高画質」(0-63、OV3660のHWレジスタ由来の歴史的仕様)。
 * ソフトJPEGエンコーダは逆に「大きいほど高画質」(1-100)。ダッシュボードUI・API仕様
 * （小さい=高画質）を維持するため、ここで向きとスケールを変換してからエンコーダへ渡す。 */
static uint8_t sw_jpeg_quality_from_external(int q_ext)
{
    if (q_ext < 0)  q_ext = 0;
    if (q_ext > 63) q_ext = 63;
    int q = 100 - (q_ext * 99 / 63);   /* q_ext=0(最高画質)→100 / q_ext=63(最低画質)→1 */
    if (q < 1)   q = 1;
    if (q > 100) q = 100;
    return (uint8_t)q;
}

/* ---- esp_new_jpeg エンコーダ（ESP32-S3向けアセンブラ最適化） ----
 * ハンドルは解像度ごとに開き直す。CAM_LOCK 保持中にのみ触ること。 */
static jpeg_enc_handle_t s_enc   = NULL;
static int               s_enc_w = 0;
static int               s_enc_h = 0;

static void encoder_close(void)
{
    if (s_enc) { jpeg_enc_close(s_enc); s_enc = NULL; }
    s_enc_w = s_enc_h = 0;
}

static bool encoder_ensure(int w, int h)
{
    if (s_enc && s_enc_w == w && s_enc_h == h) return true;
    encoder_close();

    jpeg_enc_config_t cfg = DEFAULT_JPEG_ENC_CONFIG();
    cfg.width       = w;
    cfg.height      = h;
    /* GC0308 の YUV422 出力は "Y Cb Y Cr"(=YUYV) 順（sensors/gc0308.c set_pixformat 参照）
     * なので YCbYCr を指定する。センサー出力をそのまま食わせられるため色変換ゼロ。 */
    cfg.src_type    = JPEG_PIXEL_FORMAT_YCbYCr;
    cfg.subsampling = JPEG_SUBSAMPLE_420;   /* 色差を間引いてフレームを小さくする(WiFi帯域優先) */
    cfg.quality     = sw_jpeg_quality_from_external(s_cur_quality);
    /* ⚠️ task_enable=true（2コア並列モード）は両コアとも実機で失敗した。使用しないこと。
     *    hfm_task_core=1 → jpeg_enc_process から戻らずストリームhttpdごとハング(:81無応答)
     *    hfm_task_core=0 → 優先度13のヘルパーがWiFiスタック(コア0)を枯渇させ
     *                      send 2.7ms→856ms・25fps→3.1fps に悪化
     *    しかも **YCbYCr入力ではエンコード時間が全く改善しない**(21.1ms vs 21.9ms)。
     *    公式ベンチの高速化はRGB888の色変換を並列化した分であり、YUV422直結では
     *    元々その処理が無いため得るものが無い。 */
    cfg.task_enable = false;

    jpeg_error_t e = jpeg_enc_open(&cfg, &s_enc);
    if (e != JPEG_ERR_OK || !s_enc) {
        ESP_LOGE(TAG, "jpeg_enc_open failed: %d", (int)e);
        s_enc = NULL;
        return false;
    }
    s_enc_w = w; s_enc_h = h;
    ESP_LOGI(TAG, "JPEG encoder opened (%dx%d, YCbYCr->420, q=%d)", w, h, cfg.quality);
    return true;
}

void camera_driver_get_perf(uint32_t *frames, uint32_t *avg_capture_us, uint32_t *avg_encode_us)
{
    if (frames)         *frames         = s_perf_frames;
    if (avg_capture_us) *avg_capture_us = s_perf_capture_us;
    if (avg_encode_us)  *avg_encode_us  = s_perf_encode_us;
}

/* GC0308(0x21)をプローブしてセンサーの生存確認をする。
 * ★プローブ自体が必須の副作用: 電源投入直後のセンサーはこのダミートランザクションで
 *   I2Cが整定し、esp_camera_init のPID読みが通るようになる（省略すると
 *   "Detected camera not supported (0x106)" で失敗する実測問題）。
 * ★全アドレススキャン(0x08-0x77)は、deinit直後の再initでタイムアウト連発→
 *   数十秒ブロックするため、既知の1アドレスのみに限定する。
 *
 * 戻り値: true=検出成功 / false=無応答（*out_bus_dead で断線か判別） */
static bool probe_sccb_detect(bool *out_bus_dead)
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
    if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) return false;

    esp_err_t r = ESP_FAIL;
    for (int i = 0; i < 3 && r != ESP_OK; i++) r = i2c_master_probe(bus, GC0308_SCCB_ADDR, 40);
    ESP_LOGI(TAG, "SCCB probe 0x%02X (GC0308): %s", GC0308_SCCB_ADDR, esp_err_to_name(r));
    i2c_del_master_bus(bus);
    if (r == ESP_OK) return true;

    /* TIMEOUT＝バス自体が応答しない(コネクタ断/未接続)。NOT_FOUNDはセンサー未整定で
     * init内リセット手順で起きる可能性があるのでバスは生きている扱いとする。 */
    if (out_bus_dead) *out_bus_dead = (r == ESP_ERR_TIMEOUT);
    return false;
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

    /* センサー生存確認（SCCB整定の副作用も兼ねる）。
     * バス自体が死んでいる(コネクタ断/未接続)ときだけ重い esp_camera_init を回避して即バックオフ。
     * バスは生きているが無応答なら、esp_camera_init 内のリセット手順で起きることがあるので試行する。 */
    bool bus_dead = false;
    bool found = probe_sccb_detect(&bus_dead);
    if (!found && bus_dead) {
        ESP_LOGW(TAG, "SCCB bus dead (connector loose/absent) -> backoff 5s");
        s_init_fail_until = esp_timer_get_time() + 5000000LL;
        return ESP_ERR_NOT_FOUND;
    }

    /* GC0308(RAW/RGB565): esp_camera_init 時に指定した frame_size を
     * cam_hal(DMA層)が「期待するフレームバイト数」として固定的に使う。
     * 後から sensor->set_framesize() でセンサーレジスタだけ変更しても
     * cam_hal側の期待値は変わらず "FB-SIZE: 実サイズ != 期待サイズ" の
     * 不一致でフレームが永久に無効判定され続け fb_get が4秒タイムアウトする
     * （実機で確認した不具合）。よって要求解像度そのもので初期化する。
     * 解像度を変える場合は完全な再初期化（deinit→次回lazy init）が必要。 */
    framesize_t init_fs = (s_cur_framesize > CAM_FRAMESIZE_MAX) ? CAM_FRAMESIZE_MAX : s_cur_framesize;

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
        .xclk_freq_hz  = CAM_XCLK_HZ,
        .ledc_timer    = LEDC_TIMER_0,
        .ledc_channel  = LEDC_CHANNEL_0,
        .pixel_format  = PIXFORMAT_YUV422,  /* HW JPEG非対応。esp_new_jpegでソフトエンコードする。
                                             * YUV422で受けるとエンコーダ(YCbYCr)に無変換で渡せる */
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
        /* 再init時にセンサーが寝ぼけていることがあるため電源再投入して1回リトライ。 */
        ESP_LOGW(TAG, "esp_camera_init failed (0x%x), power-cycling and retrying once", err);
        gpio_set_level(CAM_PIN_PWDN, 1);
        vTaskDelay(pdMS_TO_TICKS(100));
        gpio_set_level(CAM_PIN_PWDN, 0);
        vTaskDelay(pdMS_TO_TICKS(500));
        probe_sccb_detect(NULL);
        err = esp_camera_init(&cfg);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_camera_init failed: 0x%x (camera absent? backoff 5s)", err);
        s_init_fail_until = esp_timer_get_time() + 5000000LL;  /* 5秒バックオフ */
        return err;
    }
    s_init_fail_until = 0;  /* 成功したらバックオフ解除 */
    s_cur_framesize = init_fs;

    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        ESP_LOGI(TAG, "Sensor PID=0x%04x (GC0308)", s->id.PID);
        s->set_quality(s, s_cur_quality);  /* GC0308ではダミー実装(無害) */
        /* 左右反転・上下反転補正。センサー側で直すのでストリーム/スナップ/録画/解析すべてに反映。 */
        int hm = CAM_HMIRROR;
        int vf = (s_dbg_vflip >= 0) ? s_dbg_vflip : CAM_VFLIP;
        int r1 = s->set_hmirror(s, hm);
        int r2 = s->set_vflip(s, vf);
        int reg14 = s->get_reg ? s->get_reg(s, 0x14, 0xff) : -1;
        ESP_LOGI(TAG, "flip設定 hmirror=%d(ret=%d) vflip=%d(ret=%d) reg0x14=0x%02x", hm, r1, vf, r2, reg14);
    }

    s_initialized = true;
    ESP_LOGI(TAG, "Camera ready: GC0308 (buf_max=%d, q=%d, fb_count=3)", CAM_FRAMESIZE_MAX, s_cur_quality);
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
    if (!s_cam_mutex) s_cam_mutex = xSemaphoreCreateMutex();

    /* エンコーダはストリームタスクが使用中なので CAM_LOCK 下で差し替える。
     * カメラ未起動でも s_cur_quality は覚えておき、次回 encoder_ensure() で反映する。 */
    CAM_LOCK();
    s_cur_quality = q;
    if (s_enc) jpeg_enc_set_quality(s_enc, sw_jpeg_quality_from_external(q));
    CAM_UNLOCK();

    ESP_LOGI(TAG, "quality -> %d", q);
    return ESP_OK;
}

esp_err_t camera_driver_set_framesize_name(const char *name)
{
    framesize_t fs;
    if      (strcmp(name, "qvga") == 0) fs = FRAMESIZE_QVGA;  /* 320x240 — 画角100%(1/2サブサンプル) */
    else if (strcmp(name, "cif")  == 0) fs = FRAMESIZE_CIF;   /* 400x296 — 画角94%(2/3サブサンプル) */
    else if (strcmp(name, "hvga") == 0) fs = FRAMESIZE_HVGA;  /* 480x320 — 中央クロップで画角75%×67% */
    else if (strcmp(name, "vga")  == 0) fs = FRAMESIZE_VGA;   /* 640x480 — 画角100%だがエンコードが重い */
    else return ESP_ERR_INVALID_ARG;

    /* センサー最大解像度(VGA)を超える指定はクランプする。バッファもその解像度で
     * 確保済みのため、これを超えるとcapture不能になる */
    if (fs > CAM_FRAMESIZE_MAX) fs = CAM_FRAMESIZE_MAX;

    /* GC0308(RAW)は esp_camera_init 時のframe_sizeをcam_halが固定的に期待するため、
     * 動的 set_framesize では "FB-SIZE mismatch" でフレーム取得が止まる（実機で確認）。
     * 解像度変更は deinit して次回 fb_get 時の lazy re-init で完全にやり直す。 */
    s_cur_framesize = fs;
    esp_err_t e = camera_driver_deinit();
    ESP_LOGI(TAG, "framesize -> %s (deinit for re-init at new size)", name);
    return e;
}

int camera_driver_get_quality(void) { return s_cur_quality; }

const char *camera_driver_get_framesize_name(void)
{
    switch (s_cur_framesize) {
        case FRAMESIZE_QVGA: return "qvga";
        case FRAMESIZE_CIF:  return "cif";
        case FRAMESIZE_HVGA: return "hvga";
        default:             return "vga";
    }
}

/*
 * カメラを明示的に停止する。
 *
 * esp_camera_init() 後、センサーはDVP+DMAで「フリーランニング」状態になり、
 * 誰もesp_camera_fb_get()で読み出さなくても継続的にフレームを生成し続ける。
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
    encoder_close();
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

/* raw(YUV422フレーム) → JPEG。成功時 *out_buf に malloc 済みバッファを返す（呼び出し元が free）。 */
static esp_err_t encode_frame(const camera_fb_t *raw, uint8_t **out_buf, size_t *out_len)
{
    if (!encoder_ensure(raw->width, raw->height)) return ESP_FAIL;

    if (raw->format == PIXFORMAT_YUV422 && ((s_dbg_hmirror >= 0) ? s_dbg_hmirror : CAM_SW_HMIRROR))
        yuv422_mirror_rows(raw->buf, raw->width, raw->height);

    /* esp_new_jpeg は ESP32-S3 のSIMD経路を使うために入力バッファが16バイト境界に
     * ある必要がある(公式: jpeg_calloc_align を使えとの記載)。カメラのフレームバッファが
     * 非整列だと遅い汎用経路に落ちるため、初回だけ実アドレスを記録して確認できるようにする。 */
    static bool s_align_logged = false;
    if (!s_align_logged) {
        s_align_logged = true;
        ESP_LOGI(TAG, "fb buf=%p align16=%s len=%u psram=%s",
                 raw->buf,
                 (((uintptr_t)raw->buf & 15) == 0) ? "YES" : "NO",
                 (unsigned)raw->len,
                 esp_ptr_external_ram(raw->buf) ? "YES" : "NO");
    }

    /* 出力バッファ。QVGA/420 で実測 5-15KB 程度だが、最高画質指定でも溢れないよう
     * 画素数の 1/2 バイト確保する。内部RAMを優先（エンコーダの出力書き込みと
     * 後段の TCP 送信がPSRAMより速い）。足りなければPSRAMへフォールバック。 */
    size_t cap = (size_t)raw->width * (size_t)raw->height / 2;
    if (cap < 8192) cap = 8192;
    uint8_t *buf = heap_caps_malloc(cap, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!buf) buf = heap_caps_malloc(cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) return ESP_ERR_NO_MEM;

    int jlen = 0;
    jpeg_error_t e = jpeg_enc_process(s_enc, raw->buf, (int)raw->len, buf, (int)cap, &jlen);
    if (e != JPEG_ERR_OK || jlen <= 0) {
        ESP_LOGW(TAG, "jpeg_enc_process failed: %d (len=%d)", (int)e, jlen);
        free(buf);
        return ESP_FAIL;
    }
    *out_buf = buf;
    *out_len = (size_t)jlen;
    return ESP_OK;
}

/* 共通キャプチャ: fb->buf(YUV422) → JPEGバイト列を確保して返す。 */
static esp_err_t do_capture(uint8_t **out_buf, size_t *out_len, int throwaway)
{
    for (int i = 0; i < throwaway; i++) {
        camera_fb_t *d = esp_camera_fb_get();
        if (d) esp_camera_fb_return(d);
        vTaskDelay(pdMS_TO_TICKS(30));
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb || fb->len == 0) { if (fb) esp_camera_fb_return(fb); return ESP_FAIL; }

    esp_err_t ret = encode_frame(fb, out_buf, out_len);
    esp_camera_fb_return(fb);
    return ret;
}

esp_err_t camera_driver_capture_jpeg(uint8_t **out_buf, size_t *out_len)
{
    if (!out_buf || !out_len) return ESP_ERR_INVALID_ARG;
    *out_buf = NULL; *out_len = 0;
    if (!s_initialized) { esp_err_t e = camera_driver_init(); if (e != ESP_OK) return e; }

    esp_err_t ret = do_capture(out_buf, out_len, 3);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Captured JPEG: %d bytes", (int)*out_len);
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

/* ストリーミング用フレーム取得。GC0308(RGB565)はHW JPEGを持たないため、DMAバッファを
 * ゼロコピーで返すことはできず、ソフトエンコードした合成 camera_fb_t を返す。
 * 呼び出し元は使用後に camera_driver_fb_return() を呼ぶこと。 */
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
    int64_t t_cap0 = esp_timer_get_time();
    camera_fb_t *raw = esp_camera_fb_get();
    int64_t t_cap1 = esp_timer_get_time();
    if (!raw || raw->len == 0) {
        if (raw) esp_camera_fb_return(raw);
        *fb = NULL;
        ESP_LOGW(TAG, "fb_get stalled (>=4s no frame) -> deinit for fast recovery");
        camera_deinit_unlocked();
        CAM_UNLOCK();
        return ESP_FAIL;
    }

    /* ソフトJPEG(HW JPEG非対応): YUV422 → JPEGへエンコードし、malloc'd バッファを
     * 指す合成 camera_fb_t を返す。元のDMAバッファは変換完了後すぐに esp_camera_fb_return
     * して解放する（ゼロコピーではないが VGA以下の低解像度なので許容範囲）。 */
    uint8_t *jpeg_buf = NULL; size_t jpeg_len = 0;
    esp_err_t enc = encode_frame(raw, &jpeg_buf, &jpeg_len);
    int64_t t_enc1 = esp_timer_get_time();
    size_t w = raw->width, h = raw->height;
    esp_camera_fb_return(raw);

    s_perf_frames++;
    s_perf_capture_us = perf_ema(s_perf_capture_us, (uint32_t)(t_cap1 - t_cap0));
    s_perf_encode_us  = perf_ema(s_perf_encode_us,  (uint32_t)(t_enc1 - t_cap1));

    if (enc != ESP_OK) {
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
    /* fb_get() 側で malloc した合成バッファ(JPEGエンコード出力+wrapper構造体)を解放する */
    free(fb->buf);
    free(fb);
}
