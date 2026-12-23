#include "rc_server.h"
#include "rc_identity.h"
#include "setup_server.h"
#include "telemetry.h"
#include "cam_stream_server.h"
#include "tools/tool_robot.h"
#include "wifi/wifi_manager.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_heap_caps.h"
#include "esp_https_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

static const char *TAG = "rc";

/* CMakeLists の EMBED_TXTFILES で埋め込んだファイル（末尾にNULが1つ付く） */
extern const char rc_page_html_start[] asm("_binary_rc_page_html_start");
extern const char rc_page_html_end[]   asm("_binary_rc_page_html_end");

/* ============================================================================
 * デッドマン（走行中に指令が途絶えたら自動停止）
 *
 * スマホは通信断・画面スリープ・アプリ切替で突然送信が止まる。そのまま走り続けると
 * 危険なので、RCで走行中に RC_TIMEOUT_MS 指令が来なければ停止コマンドを送る。
 * 二重の保険: VoiceS3R側にも500msのウォッチドッグがある（こちらはその手前で止める）。
 *
 * ★アイドル時（停止中）に停止コマンドを送り続けない設計にしている。
 *   手動のSET_MOTORSはVoiceS3R側でライントレースを自動解除する仕様のため、
 *   RCページを開いているだけでライントレース走行を止めてしまうのを避けるため。
 *   → 停止コマンドを送るのは「RCで動かした後」だけ。
 * ========================================================================== */
#define RC_TIMEOUT_MS   350
#define RC_MAX_PWM      100

static SemaphoreHandle_t s_rc_mtx = NULL;
static bool     s_rc_active = false;        /* RCが最後に非ゼロ出力を指令した状態 */
static int64_t  s_rc_last_us = 0;

static void rc_apply(int l, int r)
{
    if (l >  RC_MAX_PWM) l =  RC_MAX_PWM;
    if (l < -RC_MAX_PWM) l = -RC_MAX_PWM;
    if (r >  RC_MAX_PWM) r =  RC_MAX_PWM;
    if (r < -RC_MAX_PWM) r = -RC_MAX_PWM;

    xSemaphoreTake(s_rc_mtx, portMAX_DELAY);
    tool_robot_motor_raw(l, r);
    s_rc_active  = (l != 0 || r != 0);
    s_rc_last_us = esp_timer_get_time();
    xSemaphoreGive(s_rc_mtx);
}

static void rc_watchdog_task(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(50));
        xSemaphoreTake(s_rc_mtx, portMAX_DELAY);
        if (s_rc_active &&
            (esp_timer_get_time() - s_rc_last_us) > (int64_t)RC_TIMEOUT_MS * 1000) {
            s_rc_active = false;
            /* ライントレース中なら、RCではなくそちらが走行を担当している。
             * 停止コマンドを送ってライントレースを止めてしまわない。 */
            if (!tool_robot_get_linefollow()) {
                tool_robot_motor_raw(0, 0);
                ESP_LOGW(TAG, "RC指令が%dms途絶 → 自動停止", RC_TIMEOUT_MS);
            }
        }
        xSemaphoreGive(s_rc_mtx);
    }
}

/* ============================================================================
 * ハンドラ
 * ========================================================================== */

static void set_json_headers(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
}

static bool query_int(const char *q, const char *key, int *out)
{
    char v[16];
    if (httpd_query_key_value(q, key, v, sizeof(v)) != ESP_OK) return false;
    char *end = NULL;
    long n = strtol(v, &end, 10);
    if (end == v) return false;
    *out = (int)n;
    return true;
}

/* GET /rcmd?l=<-100..100>&r=<-100..100>  左右モーター出力 */
static esp_err_t rcmd_handler(httpd_req_t *req)
{
    char q[48];
    int l = 0, r = 0;
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK ||
        !query_int(q, "l", &l) || !query_int(q, "r", &r)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "need l and r");
        return ESP_OK;
    }
    rc_apply(l, r);
    set_json_headers(req);
    char out[48];
    int n = snprintf(out, sizeof(out), "{\"ok\":1,\"l\":%d,\"r\":%d}", l, r);
    return httpd_resp_send(req, out, n);
}

/* GET /rcstat  センサー・電池・電波などの状態 */
static esp_err_t rcstat_handler(httpd_req_t *req)
{
    int tof = -1, tof2 = -1, vbat = -1;
    telemetry_get_rc(&tof, &tof2, &vbat);

    int rssi = 0;
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) rssi = ap.rssi;

    bool guard_en = true; uint16_t guard_dmin = 0;
    tool_robot_get_guard_cache(&guard_en, &guard_dmin);

    char out[256];
    int n = snprintf(out, sizeof(out),
        "{\"name\":\"%s\",\"tof\":%d,\"tof2\":%d,\"vbat\":%d,\"rssi\":%d,"
        "\"guard_en\":%d,\"guard_dmin\":%u,\"lf\":%d,"
        "\"int_free\":%u}",
        wifi_manager_get_robot_name(), tof, tof2, vbat, rssi, guard_en ? 1 : 0, (unsigned)guard_dmin,
        tool_robot_get_linefollow() ? 1 : 0,
        (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    set_json_headers(req);
    return httpd_resp_send(req, out, n);
}

/* GET /rcclaw?a=open|close  （サーボ移動に1秒近くかかる。連打はUI側で抑止する） */
static esp_err_t rcclaw_handler(httpd_req_t *req)
{
    char q[24], a[12];
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK ||
        httpd_query_key_value(q, "a", a, sizeof(a)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "need a=open|close");
        return ESP_OK;
    }
    char res[64];
    esp_err_t e;
    if      (strcmp(a, "open")  == 0) e = tool_claw_open_execute("{}", res, sizeof(res));
    else if (strcmp(a, "close") == 0) e = tool_claw_close_execute("{}", res, sizeof(res));
    else { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "a must be open|close"); return ESP_OK; }

    set_json_headers(req);
    return httpd_resp_send(req, e == ESP_OK ? "{\"ok\":1}" : "{\"ok\":0}", HTTPD_RESP_USE_STRLEN);
}

/* GET /rc  アプリ本体（埋め込みHTML） */
static esp_err_t rc_page_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, rc_page_html_start, rc_page_html_end - rc_page_html_start - 1);
}

/* HTTPSサーバの "/" は /rc へ転送する（https://<ip>/ だけで開けるように） */
static esp_err_t root_redirect_handler(httpd_req_t *req)
{
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", "/rc");
    return httpd_resp_send(req, NULL, 0);
}

esp_err_t rc_register_handlers(httpd_handle_t server)
{
    if (!s_rc_mtx) {
        s_rc_mtx = xSemaphoreCreateMutex();
        xTaskCreate(rc_watchdog_task, "rc_wdt", 3072, NULL, tskIDLE_PRIORITY + 4, NULL);
    }
    httpd_uri_t uris[] = {
        { .uri = "/rc",      .method = HTTP_GET, .handler = rc_page_handler },
        { .uri = "/rcmd",    .method = HTTP_GET, .handler = rcmd_handler },
        { .uri = "/rcstat",  .method = HTTP_GET, .handler = rcstat_handler },
        { .uri = "/rcclaw",  .method = HTTP_GET, .handler = rcclaw_handler },
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        esp_err_t e = httpd_register_uri_handler(server, &uris[i]);
        if (e != ESP_OK) {
            ESP_LOGE(TAG, "register %s failed: 0x%x", uris[i].uri, e);
            return e;
        }
    }
    return ESP_OK;
}

/* ============================================================================
 * HTTPSサーバ
 *
 * ★スマホブラウザは傾きセンサー(DeviceOrientation)をセキュアコンテキストでしか
 *   提供しない。ロボットのHTTP(80)から配信したページでは傾き操作が使えないため、
 *   自己署名証明書のHTTPSを追加する。初回アクセス時にブラウザが警告を出すので
 *   「詳細→続行」で進むこと。
 * ★鍵と証明書は1台ごとに端末内で作り、NVSに保存する（rc_identity.c）。
 *   配布物が公開されるため、全台共通の鍵をファームに埋め込んではいけない。
 * ★HTTPSページからHTTP(:81)のカメラを読むとmixed contentでブロックされるため、
 *   カメラ配信(/stream)もこのHTTPSサーバに載せる（非同期ハンドラ。cam_stream_server.c参照）。
 * ========================================================================== */
static httpd_handle_t s_https = NULL;

esp_err_t rc_https_start(void)
{
    rc_cert_t *id = NULL;
    esp_err_t err = rc_identity_get(&id);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "HTTPS用の鍵を用意できない: 0x%x（RCアプリのHTTP版は利用可能。傾き操作のみ不可）", err);
        return err;
    }

    httpd_ssl_config_t conf = HTTPD_SSL_CONFIG_DEFAULT();
    conf.servercert     = id->crt;       /* DER形式。httpd_ssl_start() が内部に複製する */
    conf.servercert_len = id->crt_len;
    conf.prvtkey_pem    = id->key;       /* 名前はpemだがDERも受け付ける */
    conf.prvtkey_len    = id->key_len;

    conf.httpd.ctrl_port         = 32791;   /* 80(32768)・81(32781)と重複させない */
    conf.httpd.max_open_sockets  = 6;       /* ページ + 配信 + 操作 + 状態 + 余裕 */
    conf.httpd.max_uri_handlers  = 12;
    conf.httpd.lru_purge_enable  = true;
    /* session_tickets は CONFIG_MBEDTLS_CLIENT_SSL_SESSION_TICKETS 等が必要で、現在のsdkconfigでは
     * ESP_ERR_NOT_SUPPORTED になり起動に失敗する（実機で確認）。再接続時のハンドシェイクは
     * 毎回フルで行うが、RCページはkeep-aliveで1接続を使い回すので実害は小さい。 */

    err = httpd_ssl_start(&s_https, &conf);
    rc_identity_free(id);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "HTTPSサーバ起動失敗: 0x%x（RCアプリのHTTP版は利用可能。傾き操作のみ不可）", err);
        s_https = NULL;
        return err;
    }

    httpd_uri_t root = { .uri = "/", .method = HTTP_GET, .handler = root_redirect_handler };
    httpd_register_uri_handler(s_https, &root);
    rc_register_handlers(s_https);
    cam_stream_register_https(s_https);
    setup_register_handlers(s_https);       /* /setup（鍵を扱うのでHTTPSだけ） */

    ESP_LOGI(TAG, "HTTPSサーバ起動 (port 443)  https://<ip>/rc  内部RAM空き=%u",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    return ESP_OK;
}
