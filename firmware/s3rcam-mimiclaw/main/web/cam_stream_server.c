#include "cam_stream_server.h"
#include "stream_pace.h"
#include "../camera/camera_driver.h"
#include "../vision/course_preview.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <string.h>
#include <sys/socket.h>
#include <netinet/tcp.h>

static const char *TAG = "cam_stream";

/* ============================================================================
 * MJPEG multipart ストリーム (Espressif 公式 CameraWebServer 方式)
 *
 * ブラウザは <img src=":81/stream"> で受信し、デコード・描画をネイティブ実行する。
 * JS canvasポーリング方式 (fetch→blob→Image→drawImage) の per-frame
 * オーバーヘッドを完全に排除し、単一の永続TCP接続でフレームを流し続けるため
 * 大幅にFPSが向上する。
 * ========================================================================== */

/* MJPEGストリームの目標FPS（等間隔ペーシング）。不安定リンクでの安定化用。
 * パイプラインの自然な上限は QVGA で約26fps（capture約16ms + encode約18ms + send約1-14ms）
 * なので、25 はわずかに絞る値＝スロットルとして機能しつつ目標の20fpsを余裕で満たす。
 * これを自然上限より上（30等）にするとペーシングが一切効かなくなり、
 * 弱いリンクでバースト→TCP再送storm→FPS乱高下を招くため上げないこと。 */
#define STREAM_TARGET_FPS 25
/* 現在の送信間隔。混雑時は stream_pace_next() が広げる（複数台の同時利用対策）。 */
static volatile int32_t s_pace_us = 1000000 / STREAM_TARGET_FPS;

#define PART_BOUNDARY "123456789000000000000987654321"
static const char *STREAM_CONTENT_TYPE =
    "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART =
    "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

/* 直近のストリームFPS (ダッシュボード /telemetry が読む) */
static volatile float s_cam_fps = 0.0f;
float cam_stream_get_fps(void) { return s_cam_fps; }

static volatile bool s_stream_active = false;
bool cam_stream_is_active(void) { return s_stream_active; }

/* シングルストリーム強制: クライアントが再接続するたび世代番号を進め、
 * 旧ストリームタスクをループ先頭で自主終了させる。
 * (切断検知が遅い httpd 送信タイムアウト待ちの「ゾンビストリーム」が
 *  帯域とカメラを食い続け、再接続後のFPSを崩壊させるのを防ぐ) */
static volatile uint32_t s_stream_gen = 0;

/* /perf — FPSボトルネック診断用。1フレームあたりの所要時間を
 * capture=センサー/DMA待ち, encode=ソフトJPEG, send=HTTP送出 に分けて記録する。
 * WiFi経由で読めるのでシリアル監視が不要＝測定自体がストリームを乱さない。
 * camera_driver 側と同じく指数移動平均（読み取りでリセットしない）。 */
static volatile uint32_t s_send_us = 0;

/* MJPEG配信の本体。req に対してクライアントが切断するか新しい接続に追い出されるまで
 * フレームを送り続ける（ブロッキング）。
 * 同期ハンドラ(ポート81・stream_handler)と非同期ハンドラ(HTTPS・stream_handler_async)の
 * 両方から呼ばれる。配信ロジックを1箇所に保つことで、単一ストリーム強制・ペーシング・
 * カメラdeinit条件が両経路で必ず同じ挙動になる。 */
static esp_err_t stream_serve(httpd_req_t *req) {
    uint32_t my_gen = ++s_stream_gen;   /* 自分の世代。新規接続が来たら古い方が退く */

    // Nagle 無効化 (フレームを即時送出してレイテンシ削減)
    int sockfd = httpd_req_to_sockfd(req);
    if (sockfd >= 0) {
        int nodelay = 1;
        setsockopt(sockfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
        /* 送信タイムアウト3秒: 死んだソケットで長時間ブロックしない */
        struct timeval tv = { .tv_sec = 3, .tv_usec = 0 };
        setsockopt(sockfd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    }

    esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    if (res != ESP_OK) return res;
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    ESP_LOGI(TAG, "MJPEG stream started (gen=%u)", (unsigned)my_gen);
    s_stream_active = true;
    s_send_us = 0;   /* 前セッション（別解像度・切断時のスパイク）の平均を持ち越さない */

    char part_buf[64];
    int64_t fps_t0 = esp_timer_get_time();
    int fps_frames = 0;

    /* フレームペーシング: 目標FPSの等間隔で送出する。
     * 不安定なWiFiリンクで、無制限に速く送ると「バースト→TCP再送storm→崩壊」を
     * 繰り返してFPSが2〜15fpsに乱高下する。一定間隔に抑えるとリンクに余裕ができ、
     * 安定した~目標FPSになる。良好リンクでも目標FPSで頭打ちになる（FPVには十分滑らか）。 */
    const int32_t min_interval_us = 1000000 / STREAM_TARGET_FPS;
    s_pace_us = min_interval_us;
    int64_t next_frame_us = esp_timer_get_time();

    while (true) {
        /* 新しいストリーム接続が来たら旧タスクは即終了（ゾンビ化防止） */
        if (s_stream_gen != my_gen) {
            ESP_LOGI(TAG, "stream gen=%u superseded by gen=%u, exiting",
                     (unsigned)my_gen, (unsigned)s_stream_gen);
            res = ESP_OK;
            break;
        }

        camera_fb_t *fb = NULL;
        if (camera_driver_fb_get(&fb) != ESP_OK || !fb) {
            res = ESP_FAIL;
            break;
        }

        // boundary → part header → JPEG (ゼロコピーで fb->buf を直接送出)
        res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
        if (res == ESP_OK) {
            int hlen = snprintf(part_buf, sizeof(part_buf), STREAM_PART, (unsigned)fb->len);
            res = httpd_resp_send_chunk(req, part_buf, hlen);
        }
        if (res == ESP_OK) {
            int64_t t_send0 = esp_timer_get_time();
            res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
            uint32_t dt = (uint32_t)(esp_timer_get_time() - t_send0);
            /* 1秒超は定常状態ではなく「死にかけソケットが SO_SNDTIMEO(3秒)まで
             * ブロックしている」ケース。移動平均に入れると数百フレーム分汚染されるので捨てる。 */
            if (dt < 1000000) {
                s_send_us = s_send_us ? s_send_us + (((int32_t)(dt - s_send_us)) >> 3) : dt;
            }
            s_pace_us = stream_pace_next(s_pace_us, dt, min_interval_us);
        }
        camera_driver_fb_return(fb);

        if (res != ESP_OK) break;  // クライアント切断

        // 目標間隔まで待つ（送出が間隔より速かった分だけ寝かせる）
        next_frame_us += s_pace_us;
        int64_t now = esp_timer_get_time();
        if (next_frame_us > now) {
            vTaskDelay(pdMS_TO_TICKS((next_frame_us - now) / 1000));
        } else {
            // 遅れている場合はリセット（蓄積防止）
            next_frame_us = now;
        }

        // FPS 計測 (約30フレームごとに更新し /telemetry の cam_fps に反映)
        if (++fps_frames >= 30) {
            int64_t now = esp_timer_get_time();
            s_cam_fps = (float)fps_frames * 1000000.0f / (float)(now - fps_t0);
            fps_t0 = now;
            fps_frames = 0;
        }
    }

    /* カメラ停止・FPSクリアは「自分が最新世代のまま終わる場合」のみ。
     * 新ストリームに追い出された旧タスクが deinit すると新ストリームの
     * カメラを殺してしまうため。
     * また先読み解析(course_preview)が有効な間は deinit しない（消費者が残っている）。 */
    if (s_stream_gen == my_gen) {
        s_cam_fps = 0.0f;
        s_stream_active = false;
        if (!course_preview_get_enabled()) {
            camera_driver_deinit();
        }
    }
    ESP_LOGI(TAG, "MJPEG stream ended (gen=%u)", (unsigned)my_gen);
    return res;
}

/* ポート81用（従来どおり）。専用httpdが配信ループを回す。 */
static esp_err_t stream_handler(httpd_req_t *req) {
    return stream_serve(req);
}

/* ---- HTTPS用の非同期配信 ----
 * ★httpdは1タスクで全接続を処理するため、配信ループをハンドラ内で回すと、
 *   配信中は同じサーバ上の他のリクエスト（RCの操作コマンド）が全く処理されない。
 *   （ポート81で配信中に /perf が応答しなかったのと同じ現象。RCでは致命的）
 *   → httpd_req_async_handler_begin() でリクエストを切り離し、別タスクで配信する。
 *     ハンドラ自体は即座に返るので、サーバタスクは制御リクエストを処理し続けられる。 */
static void stream_async_task(void *arg) {
    httpd_req_t *areq = (httpd_req_t *)arg;
    stream_serve(areq);
    httpd_req_async_handler_complete(areq);
    vTaskDelete(NULL);
}

static esp_err_t stream_handler_async(httpd_req_t *req) {
    httpd_req_t *areq = NULL;
    esp_err_t e = httpd_req_async_handler_begin(req, &areq);
    if (e != ESP_OK) return e;
    /* スタックは配信ループ＋TLS送信を賄える大きさ。内部RAMの消費を抑えるため8KB。 */
    if (xTaskCreate(stream_async_task, "stream_tls", 8192, areq, tskIDLE_PRIORITY + 5, NULL) != pdPASS) {
        httpd_req_async_handler_complete(areq);
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

/* /snapshot — JPEG 1枚 (scan_area デバッグ・手動取得用) */
static esp_err_t snapshot_handler(httpd_req_t *req) {
    int sockfd = httpd_req_to_sockfd(req);
    if (sockfd >= 0) {
        int nodelay = 1;
        setsockopt(sockfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
    }

    camera_fb_t *fb = NULL;
    if (camera_driver_fb_get(&fb) != ESP_OK || !fb) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t ret = httpd_resp_send(req, (const char *)fb->buf, fb->len);
    camera_driver_fb_return(fb);
    return ret;
}

static esp_err_t perf_handler(httpd_req_t *req) {
    uint32_t frames = 0, cap_us = 0, enc_us = 0;
    camera_driver_get_perf(&frames, &cap_us, &enc_us);
    uint32_t su = s_send_us;

    char json[256];
    int n = snprintf(json, sizeof(json),
                     "{\"frames\":%u,\"capture_us\":%u,\"encode_us\":%u,\"send_us\":%u,"
                     "\"fps\":%.2f,\"target_fps\":%d}",
                     (unsigned)frames, (unsigned)cap_us, (unsigned)enc_us, (unsigned)su,
                     s_cam_fps, (int)(1000000 / s_pace_us));
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, json, n);
}

static httpd_handle_t s_cam_server = NULL;

esp_err_t cam_stream_server_start(void) {
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port      = 81;
    cfg.ctrl_port        = 32781;
    cfg.max_open_sockets = 3;
    cfg.stack_size       = 8192;
    cfg.task_priority    = tskIDLE_PRIORITY + 5;
    cfg.lru_purge_enable = true;   // ソケット枯渇時に古い接続を切る

    esp_err_t ret = httpd_start(&s_cam_server, &cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "cam_stream httpd_start failed: %s", esp_err_to_name(ret));
        return ret;
    }

    httpd_uri_t stream_uri = {
        .uri = "/stream", .method = HTTP_GET, .handler = stream_handler,
    };
    httpd_register_uri_handler(s_cam_server, &stream_uri);

    httpd_uri_t snap_uri = {
        .uri = "/snapshot", .method = HTTP_GET, .handler = snapshot_handler,
    };
    httpd_register_uri_handler(s_cam_server, &snap_uri);

    httpd_uri_t perf_uri = {
        .uri = "/perf", .method = HTTP_GET, .handler = perf_handler,
    };
    httpd_register_uri_handler(s_cam_server, &perf_uri);

    ESP_LOGI(TAG, "Camera stream server started on port 81 (native MJPEG)");
    ESP_LOGI(TAG, "  Stream:   http://<IP>:81/stream");
    ESP_LOGI(TAG, "  Snapshot: http://<IP>:81/snapshot");
    return ret;
}

/* HTTPSサーバ(RCアプリ用)に /stream を非同期版で登録する。
 * HTTPSページから http://...:81/stream を読むとmixed contentでブロックされるため、
 * 同一オリジンのHTTPSで配信する必要がある。 */
esp_err_t cam_stream_register_https(httpd_handle_t server) {
    httpd_uri_t u = { .uri = "/stream", .method = HTTP_GET, .handler = stream_handler_async };
    return httpd_register_uri_handler(server, &u);
}

void cam_stream_server_stop(void) {
    if (s_cam_server) { httpd_stop(s_cam_server); s_cam_server = NULL; }
}
