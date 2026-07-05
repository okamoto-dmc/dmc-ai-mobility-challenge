#include "camera_driver.h"

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_camera.h"
#include "img_converters.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Scan the SCCB I2C bus to identify what addresses respond. Call this
 * BEFORE esp_camera_init so we know whether the sensor is actually alive. */
static void scan_sccb_bus(int sda, int scl)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = -1,
        .sda_io_num = sda,
        .scl_io_num = scl,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus = NULL;
    if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) {
        ESP_LOGW("camera", "scan: i2c_new_master_bus failed");
        return;
    }

    ESP_LOGI("camera", "Scanning SCCB bus SDA=%d SCL=%d (50ms/addr timeout)...", sda, scl);
    int found = 0;
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        if (i2c_master_probe(bus, addr, 50) == ESP_OK) {
            ESP_LOGI("camera", "  i2c device found at 0x%02x", addr);
            found++;
        }
    }
    if (found == 0) {
        ESP_LOGW("camera", "  no I2C devices responded on SCCB bus");
    } else {
        ESP_LOGI("camera", "  %d device(s) found on SCCB bus", found);
    }
    i2c_del_master_bus(bus);
}

static const char *TAG = "camera";

/* Enable verbose probe logging on first init attempt so we can see what
 * sensor PID is reported (helps narrow down wrong sensor / wiring issues). */
static void enable_verbose_camera_logs(void)
{
    esp_log_level_set("camera",  ESP_LOG_VERBOSE);
    esp_log_level_set("sccb-ng", ESP_LOG_VERBOSE);
    esp_log_level_set("gc0308",  ESP_LOG_VERBOSE);
    esp_log_level_set("gc032a",  ESP_LOG_VERBOSE);
    esp_log_level_set("gc2145",  ESP_LOG_VERBOSE);
    esp_log_level_set("sensor",  ESP_LOG_VERBOSE);
}

/* M5Stack ATOMS3R Camera Kit (GC0308) pin map.
 * Reference: https://docs.m5stack.com/en/core/AtomS3R%20Cam (official pin table)
 * Note: GPIO18 (POWER_N) must be driven LOW to power-enable the camera;
 *       esp32-camera handles this via pin_pwdn (active-low). */
#define CAM_PIN_PWDN    18   /* POWER_N — active LOW to enable camera + status LED */
#define CAM_PIN_RESET   -1   /* No dedicated reset pin on AtomS3R Cam (uses POR) */
#define CAM_PIN_XCLK    21
#define CAM_PIN_SIOD    12   /* SCCB SDA */
#define CAM_PIN_SIOC     9   /* SCCB SCL */
/* Data lines: Y2..Y9 = D0..D7 */
#define CAM_PIN_D7      13   /* Y9 */
#define CAM_PIN_D6      11   /* Y8 */
#define CAM_PIN_D5      17   /* Y7 */
#define CAM_PIN_D4       4   /* Y6 */
#define CAM_PIN_D3      48   /* Y5 */
#define CAM_PIN_D2      46   /* Y4 */
#define CAM_PIN_D1      42   /* Y3  — was incorrectly 45 in earlier draft */
#define CAM_PIN_D0       3   /* Y2 */
#define CAM_PIN_VSYNC   10   /* — was incorrectly 42 in earlier draft */
#define CAM_PIN_HREF    14
#define CAM_PIN_PCLK    40

static bool s_initialized = false;

esp_err_t camera_driver_init(void)
{
    if (s_initialized) return ESP_OK;

    enable_verbose_camera_logs();

    /* Explicitly power on the camera by driving POWER_N (GPIO18) LOW.
     * The esp32-camera driver's pin_pwdn handling toggles HIGH→LOW which
     * doesn't give the GC0308 enough settle time before SCCB probing.
     * By doing it ourselves and passing pin_pwdn=-1, the camera stays
     * powered with a clean 100ms wait before the first SCCB transaction. */
    gpio_config_t pwr_cfg = {
        .pin_bit_mask = 1ULL << CAM_PIN_PWDN,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&pwr_cfg);
    gpio_set_level(CAM_PIN_PWDN, 1);   /* assert power-down (clean state) */
    vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level(CAM_PIN_PWDN, 0);   /* power on (active low) */
    vTaskDelay(pdMS_TO_TICKS(500));    /* generous wait for sensor boot */
    ESP_LOGI(TAG, "POWER_N (GPIO%d) toggled HIGH→LOW; camera should be powered (500ms settle)", CAM_PIN_PWDN);

    /* Diagnostic: scan SCCB bus for any responding device before camera init. */
    scan_sccb_bus(CAM_PIN_SIOD, CAM_PIN_SIOC);

    camera_config_t cfg = {
        .pin_pwdn       = -1,           /* we control it manually */
        .pin_reset      = CAM_PIN_RESET,
        .pin_xclk       = CAM_PIN_XCLK,
        .pin_sccb_sda   = CAM_PIN_SIOD,
        .pin_sccb_scl   = CAM_PIN_SIOC,
        .pin_d7         = CAM_PIN_D7,
        .pin_d6         = CAM_PIN_D6,
        .pin_d5         = CAM_PIN_D5,
        .pin_d4         = CAM_PIN_D4,
        .pin_d3         = CAM_PIN_D3,
        .pin_d2         = CAM_PIN_D2,
        .pin_d1         = CAM_PIN_D1,
        .pin_d0         = CAM_PIN_D0,
        .pin_vsync      = CAM_PIN_VSYNC,
        .pin_href       = CAM_PIN_HREF,
        .pin_pclk       = CAM_PIN_PCLK,

        .xclk_freq_hz   = 20000000,           /* 20 MHz; GC0308 supports 6–54 MHz; 20 MHz で高 FPS */
        .ledc_timer     = LEDC_TIMER_0,
        .ledc_channel   = LEDC_CHANNEL_0,

        /* GC0308 does NOT support hardware JPEG; capture RGB565 and software-encode. */
        .pixel_format   = PIXFORMAT_RGB565,
        .frame_size     = FRAMESIZE_QVGA,     /* 320x240 (VGA=640x480 は重すぎ) */
        .jpeg_quality   = 12,                 /* (unused for non-JPEG capture) */
        .fb_count       = 2,                  /* 2バッファで GRAB_LATEST が有効になる */
        .fb_location    = CAMERA_FB_IN_PSRAM,
        .grab_mode      = CAMERA_GRAB_LATEST, /* 常に最新フレームを返す（ストリーム向け） */
    };

    esp_err_t err = esp_camera_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_camera_init failed: 0x%x (%s)", err, esp_err_to_name(err));
        return err;
    }

    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor) {
        ESP_LOGI(TAG, "Camera sensor detected: PID=0x%04x", sensor->id.PID);
        /* GC0308 has its image upside-down on ATOMS3R-CAM in some mountings —
         * leave defaults; the user can adjust orientation via prompt if needed. */
    } else {
        ESP_LOGW(TAG, "Camera sensor handle is NULL");
    }

    s_initialized = true;
    ESP_LOGI(TAG, "Camera ready (GC0308, QVGA 320x240, XCLK=20MHz, fb=2, GRAB_LATEST)");
    return ESP_OK;
}

bool camera_driver_is_ready(void)
{
    return s_initialized;
}

esp_err_t camera_driver_capture_jpeg(uint8_t **out_buf, size_t *out_len)
{
    if (!out_buf || !out_len) return ESP_ERR_INVALID_ARG;
    *out_buf = NULL;
    *out_len = 0;

    if (!s_initialized) {
        esp_err_t err = camera_driver_init();
        if (err != ESP_OK) return err;
    }

    /* Discard the first few frames so the sensor's auto-exposure (AEC) and
     * white-balance (AWB) loops have time to settle. GC0308 in particular
     * produces a black/washed-out first frame on cold start. 3 throwaways is
     * usually enough; we also throw away one if it's been a while since the
     * last capture to handle scene changes.
     * NOTE: ストリーミング中は capture_stream_jpeg を使うこと（throwaway なし） */
    for (int i = 0; i < 3; i++) {
        camera_fb_t *throwaway = esp_camera_fb_get();
        if (throwaway) {
            esp_camera_fb_return(throwaway);
        }
        vTaskDelay(pdMS_TO_TICKS(30));
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        ESP_LOGE(TAG, "esp_camera_fb_get returned NULL");
        return ESP_FAIL;
    }
    if (fb->len == 0) {
        ESP_LOGE(TAG, "Frame buffer length is zero");
        esp_camera_fb_return(fb);
        return ESP_FAIL;
    }

    /* The GC0308 on ATOMS3R-CAM is physically mounted 180° from upright.
     * Apply 180° rotation (flip both axes) so people (and Claude) see the
     * scene upright. Output size stays the same: sW×sH (landscape). */
    uint16_t *src = (uint16_t *)fb->buf;
    const int sW = fb->width;
    const int sH = fb->height;
    const size_t rot_px = (size_t)sW * (size_t)sH;
    uint16_t *rot = heap_caps_malloc(rot_px * 2, MALLOC_CAP_SPIRAM);
    if (!rot) {
        ESP_LOGE(TAG, "PSRAM alloc failed for rotated frame (%d bytes)", (int)(rot_px*2));
        esp_camera_fb_return(fb);
        return ESP_ERR_NO_MEM;
    }
    /* 180°: src(x,y) → dst(sW-1-x, sH-1-y) */
    for (int y = 0; y < sH; y++) {
        for (int x = 0; x < sW; x++) {
            rot[(sH - 1 - y) * sW + (sW - 1 - x)] = src[y * sW + x];
        }
    }
    /* fb is no longer needed once rotated copy is made */
    pixformat_t src_format = fb->format;
    esp_camera_fb_return(fb);

    uint8_t *jpeg_buf = NULL;
    size_t   jpeg_len = 0;
    bool ok = fmt2jpg((uint8_t *)rot, rot_px * 2,
                      (uint16_t)sW, (uint16_t)sH,
                      src_format, 12, &jpeg_buf, &jpeg_len);
    free(rot);
    if (!ok || !jpeg_buf || jpeg_len == 0) {
        ESP_LOGE(TAG, "fmt2jpg failed after rotation (fmt=%d)", (int)src_format);
        if (jpeg_buf) free(jpeg_buf);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Captured JPEG: %d bytes (software-encoded, rotated CCW)",
             (int)jpeg_len);

    /* Save a copy to SPIFFS for offline inspection (overwrites on every call). */
    FILE *fp = fopen("/spiffs/last_cam.jpg", "wb");
    if (fp) {
        fwrite(jpeg_buf, 1, jpeg_len, fp);
        fclose(fp);
        ESP_LOGI(TAG, "Saved /spiffs/last_cam.jpg (%d bytes)", (int)jpeg_len);
    } else {
        ESP_LOGW(TAG, "Could not open /spiffs/last_cam.jpg for write");
    }

    *out_buf = jpeg_buf;
    *out_len = jpeg_len;
    return ESP_OK;
}

/* ---- ストリーミング専用 高速キャプチャ ---- */
/* throwaway なし / SPIFFS 書き込みなし / ソフトウェア回転なし（ブラウザ CSS で代替）
 * JPEG quality=20 (やや低品質) で小ファイル＝高 FPS を優先。                      */
esp_err_t camera_driver_capture_stream_jpeg(uint8_t **out_buf, size_t *out_len)
{
    if (!out_buf || !out_len) return ESP_ERR_INVALID_ARG;
    *out_buf = NULL;
    *out_len = 0;

    if (!s_initialized) {
        esp_err_t err = camera_driver_init();
        if (err != ESP_OK) return err;
    }

    /* GRAB_LATEST モードなので fb_get は直近の完成フレームを即返す */
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb || fb->len == 0) {
        if (fb) esp_camera_fb_return(fb);
        ESP_LOGW(TAG, "stream: fb_get returned empty");
        return ESP_FAIL;
    }

    /* 180° ソフトウェア回転: GC0308 は物理的に 180° ずれて実装されているため
     * 上下左右を反転する。出力サイズはネイティブと同じ 320×240 (landscape)。
     * src(x,y) → dst(sW-1-x, sH-1-y) */
    uint16_t *src = (uint16_t *)fb->buf;
    const int sW = fb->width;   // 320
    const int sH = fb->height;  // 240
    const size_t rot_px = (size_t)sW * (size_t)sH;
    pixformat_t fmt = fb->format;

    uint16_t *rot = heap_caps_malloc(rot_px * 2, MALLOC_CAP_SPIRAM);
    if (!rot) {
        esp_camera_fb_return(fb);
        ESP_LOGE(TAG, "stream: PSRAM alloc failed (%d bytes)", (int)(rot_px * 2));
        return ESP_ERR_NO_MEM;
    }

    for (int y = 0; y < sH; y++) {
        for (int x = 0; x < sW; x++) {
            /* 180°: src(x,y) → dst(sW-1-x, sH-1-y) */
            rot[(sH - 1 - y) * sW + (sW - 1 - x)] = src[y * sW + x];
        }
    }
    esp_camera_fb_return(fb);

    uint8_t *jpeg_buf = NULL;
    size_t   jpeg_len = 0;
    /* dest: width=sW=320, height=sH=240; quality=20 で小サイズ・高 FPS */
    bool ok = fmt2jpg((uint8_t *)rot, rot_px * 2,
                      (uint16_t)sW, (uint16_t)sH,
                      fmt, 20, &jpeg_buf, &jpeg_len);
    free(rot);

    if (!ok || !jpeg_buf || jpeg_len == 0) {
        if (jpeg_buf) free(jpeg_buf);
        ESP_LOGE(TAG, "stream: fmt2jpg failed");
        return ESP_FAIL;
    }

    *out_buf = jpeg_buf;
    *out_len = jpeg_len;
    return ESP_OK;
}
