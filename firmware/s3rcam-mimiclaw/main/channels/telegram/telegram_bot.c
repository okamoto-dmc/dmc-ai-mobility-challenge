#include "telegram_bot.h"
#include "telegram_owner.h"
#include "telegram_cmd.h"
#include "mimi_config.h"
#include "bus/message_bus.h"
#include "proxy/http_proxy.h"
#include "wifi/wifi_manager.h"
#include "telemetry.h"
#include "llm/llm_models.h"
#include "llm/llm_proxy.h"
#include "setup_server.h"
#include "memory/session_mgr.h"

#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"
#include "cJSON.h"
#include "mbedtls/base64.h"

/* Max raw photo bytes we accept for vision (Anthropic limit is 5MB on base64) */
#define TG_PHOTO_MAX_BYTES   (1024 * 1024)

static const char *TAG = "telegram";

static char s_bot_token[128] = MIMI_SECRET_TG_TOKEN;
static int64_t s_update_offset = 0;
static int64_t s_last_saved_offset = -1;
static int64_t s_last_offset_save_us = 0;

#define TG_OFFSET_NVS_KEY            "update_offset"
#define TG_OWNER_NVS_KEY             "owner_chat"   /* owner's chat id (string) */
#define TG_TOKHASH_NVS_KEY           "tok_hash"     /* FNV-1a of the token the owner/offset belong to */
#define TG_DEDUP_CACHE_SIZE          64
#define TG_OFFSET_SAVE_INTERVAL_US   (5LL * 1000 * 1000)
#define TG_OFFSET_SAVE_STEP          10

static uint64_t s_seen_msg_keys[TG_DEDUP_CACHE_SIZE] = {0};
static size_t s_seen_msg_idx = 0;

/* Owner binding: only the chat that claimed the bot with /start is served. */
static tg_owner_state_t s_owner_state;
static SemaphoreHandle_t s_owner_lock = NULL;
/* Telegram keeps unread messages for up to 24h. While there is no owner, the
 * first poll after boot / token change only drains that backlog, so a stranger's
 * old /start (sent before the real owner set up the robot) cannot claim it. */
static volatile bool s_backlog_checked = false;
static bool s_draining = false;

/* 同じトークンを2台以上で使うと、Telegramは片方の getUpdates を 409 で切り、メッセージは
 * どちらか一方にしか届かない＝どのロボットが動くか決まらない。409が続いたら指示を実行しない。
 * 再起動直後などの単発の409は正常なので、回数で判定する。 */
#define TG_CONFLICT_HITS       5
#define TG_CONFLICT_WINDOW_US  (60LL * 1000 * 1000)
static int     s_conflict_hits = 0;
static int64_t s_conflict_last_us = 0;

/* HTTP response accumulator */
typedef struct {
    char *buf;
    size_t len;
    size_t cap;
} http_resp_t;

static uint64_t fnv1a64(const char *s)
{
    uint64_t h = 1469598103934665603ULL;
    if (!s) {
        return h;
    }
    while (*s) {
        h ^= (unsigned char)(*s++);
        h *= 1099511628211ULL;
    }
    return h;
}

static uint64_t make_msg_key(const char *chat_id, int msg_id)
{
    uint64_t h = fnv1a64(chat_id);
    return (h << 16) ^ (uint64_t)(msg_id & 0xFFFF) ^ ((uint64_t)msg_id << 32);
}

static bool seen_msg_contains(uint64_t key)
{
    for (size_t i = 0; i < TG_DEDUP_CACHE_SIZE; i++) {
        if (s_seen_msg_keys[i] == key) {
            return true;
        }
    }
    return false;
}

static void seen_msg_insert(uint64_t key)
{
    s_seen_msg_keys[s_seen_msg_idx] = key;
    s_seen_msg_idx = (s_seen_msg_idx + 1) % TG_DEDUP_CACHE_SIZE;
}

/* ── Owner persistence ─────────────────────────────────────────── */

static void owner_lock(void)
{
    if (s_owner_lock) xSemaphoreTake(s_owner_lock, portMAX_DELAY);
}

static void owner_unlock(void)
{
    if (s_owner_lock) xSemaphoreGive(s_owner_lock);
}

static void owner_save_nvs(const char *chat_id)
{
    nvs_handle_t nvs;
    if (nvs_open(MIMI_NVS_TG, NVS_READWRITE, &nvs) != ESP_OK) {
        ESP_LOGE(TAG, "Cannot open NVS to save Telegram owner");
        return;
    }
    if (chat_id && chat_id[0]) {
        nvs_set_str(nvs, TG_OWNER_NVS_KEY, chat_id);
    } else {
        nvs_erase_key(nvs, TG_OWNER_NVS_KEY);
    }
    nvs_set_u64(nvs, TG_TOKHASH_NVS_KEY, fnv1a64(s_bot_token));
    nvs_commit(nvs);
    nvs_close(nvs);
}

/* Called when the bot token differs from the one the stored owner/offset
 * belong to: a new bot starts unclaimed, and update offsets are per bot. */
static void owner_forget_for_new_token(void)
{
    owner_lock();
    tg_owner_state_init(&s_owner_state, NULL);
    owner_unlock();

    s_update_offset = 0;
    s_last_saved_offset = -1;
    s_backlog_checked = false;

    nvs_handle_t nvs;
    if (nvs_open(MIMI_NVS_TG, NVS_READWRITE, &nvs) == ESP_OK) {
        nvs_erase_key(nvs, TG_OWNER_NVS_KEY);
        nvs_erase_key(nvs, TG_OFFSET_NVS_KEY);
        nvs_set_u64(nvs, TG_TOKHASH_NVS_KEY, fnv1a64(s_bot_token));
        nvs_commit(nvs);
        nvs_close(nvs);
    }
}

static void save_update_offset_if_needed(bool force)
{
    if (s_update_offset <= 0) {
        return;
    }

    int64_t now = esp_timer_get_time();
    bool should_save = force;
    if (!should_save && s_last_saved_offset >= 0) {
        if ((s_update_offset - s_last_saved_offset) >= TG_OFFSET_SAVE_STEP) {
            should_save = true;
        } else if ((now - s_last_offset_save_us) >= TG_OFFSET_SAVE_INTERVAL_US) {
            should_save = true;
        }
    } else if (!should_save) {
        should_save = true;
    }

    if (!should_save) {
        return;
    }

    nvs_handle_t nvs;
    if (nvs_open(MIMI_NVS_TG, NVS_READWRITE, &nvs) != ESP_OK) {
        return;
    }

    if (nvs_set_i64(nvs, TG_OFFSET_NVS_KEY, s_update_offset) == ESP_OK) {
        if (nvs_commit(nvs) == ESP_OK) {
            s_last_saved_offset = s_update_offset;
            s_last_offset_save_us = now;
        }
    }
    nvs_close(nvs);
}

static esp_err_t http_event_handler(esp_http_client_event_t *evt)
{
    http_resp_t *resp = (http_resp_t *)evt->user_data;
    if (evt->event_id == HTTP_EVENT_ON_DATA) {
        if (resp->len + evt->data_len >= resp->cap) {
            size_t new_cap = resp->cap * 2;
            if (new_cap < resp->len + evt->data_len + 1) {
                new_cap = resp->len + evt->data_len + 1;
            }
            char *tmp = realloc(resp->buf, new_cap);
            if (!tmp) return ESP_ERR_NO_MEM;
            resp->buf = tmp;
            resp->cap = new_cap;
        }
        memcpy(resp->buf + resp->len, evt->data, evt->data_len);
        resp->len += evt->data_len;
        resp->buf[resp->len] = '\0';
    }
    return ESP_OK;
}

/* ── Proxy path: manual HTTP over CONNECT tunnel ────────────── */

static char *tg_api_call_via_proxy(const char *path, const char *post_data)
{
    proxy_conn_t *conn = proxy_conn_open("api.telegram.org", 443,
                                          (MIMI_TG_POLL_TIMEOUT_S + 5) * 1000);
    if (!conn) return NULL;

    /* Build HTTP request */
    char header[512];
    int hlen;
    if (post_data) {
        hlen = snprintf(header, sizeof(header),
            "POST /bot%s/%s HTTP/1.1\r\n"
            "Host: api.telegram.org\r\n"
            "Content-Type: application/json\r\n"
            "Content-Length: %d\r\n"
            "Connection: close\r\n\r\n",
            s_bot_token, path, (int)strlen(post_data));
    } else {
        hlen = snprintf(header, sizeof(header),
            "GET /bot%s/%s HTTP/1.1\r\n"
            "Host: api.telegram.org\r\n"
            "Connection: close\r\n\r\n",
            s_bot_token, path);
    }

    if (proxy_conn_write(conn, header, hlen) < 0) {
        proxy_conn_close(conn);
        return NULL;
    }
    if (post_data && proxy_conn_write(conn, post_data, strlen(post_data)) < 0) {
        proxy_conn_close(conn);
        return NULL;
    }

    /* Read response — accumulate until connection close */
    size_t cap = 4096, len = 0;
    char *buf = calloc(1, cap);
    if (!buf) { proxy_conn_close(conn); return NULL; }

    int timeout = (MIMI_TG_POLL_TIMEOUT_S + 5) * 1000;
    while (1) {
        if (len + 1024 >= cap) {
            cap *= 2;
            char *tmp = realloc(buf, cap);
            if (!tmp) break;
            buf = tmp;
        }
        int n = proxy_conn_read(conn, buf + len, cap - len - 1, timeout);
        if (n <= 0) break;
        len += n;
    }
    buf[len] = '\0';
    proxy_conn_close(conn);

    /* Skip HTTP headers — find \r\n\r\n */
    char *body = strstr(buf, "\r\n\r\n");
    if (!body) { free(buf); return NULL; }
    body += 4;

    /* Return just the body */
    char *result = strdup(body);
    free(buf);
    return result;
}

/* ── Direct path: esp_http_client ───────────────────────────── */

static char *tg_api_call_direct(const char *method, const char *post_data)
{
    char url[256];
    snprintf(url, sizeof(url), "https://api.telegram.org/bot%s/%s", s_bot_token, method);

    http_resp_t resp = {
        .buf = calloc(1, 4096),
        .len = 0,
        .cap = 4096,
    };
    if (!resp.buf) return NULL;

    esp_http_client_config_t config = {
        .url = url,
        .event_handler = http_event_handler,
        .user_data = &resp,
        .timeout_ms = (MIMI_TG_POLL_TIMEOUT_S + 5) * 1000,
        .buffer_size = 2048,
        .buffer_size_tx = 2048,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) {
        free(resp.buf);
        return NULL;
    }

    if (post_data) {
        esp_http_client_set_method(client, HTTP_METHOD_POST);
        esp_http_client_set_header(client, "Content-Type", "application/json");
        esp_http_client_set_post_field(client, post_data, strlen(post_data));
    }

    esp_err_t err = esp_http_client_perform(client);
    esp_http_client_cleanup(client);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "HTTP request failed: %s", esp_err_to_name(err));
        free(resp.buf);
        return NULL;
    }

    return resp.buf;
}

static char *tg_api_call(const char *method, const char *post_data)
{
    if (http_proxy_is_enabled()) {
        return tg_api_call_via_proxy(method, post_data);
    }
    return tg_api_call_direct(method, post_data);
}

static bool tg_response_is_ok(const char *resp, const char **out_desc)
{
    if (out_desc) {
        *out_desc = NULL;
    }
    if (!resp) {
        return false;
    }

    cJSON *root = cJSON_Parse(resp);
    if (root) {
        cJSON *ok_field = cJSON_GetObjectItem(root, "ok");
        bool ok = cJSON_IsTrue(ok_field);
        if (!ok && out_desc) {
            cJSON *desc = cJSON_GetObjectItem(root, "description");
            if (desc && cJSON_IsString(desc)) {
                *out_desc = desc->valuestring;
            }
        }
        cJSON_Delete(root);
        return ok;
    }

    /* Proxy or gateway can occasionally return non-standard payload framing. */
    if (strstr(resp, "\"ok\":true") != NULL) {
        return true;
    }

    return false;
}

/* ── Binary file download (for photos) ──────────────────────────
 * Downloads from https://api.telegram.org/file/bot<TOKEN>/<file_path>
 * into a PSRAM buffer. Returns NULL on error.
 * Caller must free *out_buf.
 */
typedef struct {
    uint8_t *buf;        /* PSRAM */
    size_t len;
    size_t cap;
    size_t max_bytes;
    bool overflow;
} binary_resp_t;

static esp_err_t binary_http_event_handler(esp_http_client_event_t *evt)
{
    binary_resp_t *rb = (binary_resp_t *)evt->user_data;
    if (evt->event_id == HTTP_EVENT_ON_DATA && rb && !rb->overflow) {
        size_t needed = rb->len + evt->data_len;
        if (needed > rb->max_bytes) {
            rb->overflow = true;
            return ESP_OK;
        }
        if (needed > rb->cap) {
            size_t new_cap = rb->cap ? rb->cap : 8192;
            while (new_cap < needed) new_cap *= 2;
            if (new_cap > rb->max_bytes) new_cap = rb->max_bytes;
            uint8_t *tmp = heap_caps_realloc(rb->buf, new_cap, MALLOC_CAP_SPIRAM);
            if (!tmp) {
                rb->overflow = true;
                return ESP_OK;
            }
            rb->buf = tmp;
            rb->cap = new_cap;
        }
        memcpy(rb->buf + rb->len, evt->data, evt->data_len);
        rb->len += evt->data_len;
    }
    return ESP_OK;
}

static esp_err_t tg_download_file(const char *file_path,
                                  uint8_t **out_buf, size_t *out_len)
{
    if (!file_path || !out_buf || !out_len) return ESP_ERR_INVALID_ARG;
    *out_buf = NULL;
    *out_len = 0;

    char url[512];
    snprintf(url, sizeof(url),
             "https://api.telegram.org/file/bot%s/%s", s_bot_token, file_path);

    binary_resp_t rb = {
        .buf = heap_caps_calloc(1, 16 * 1024, MALLOC_CAP_SPIRAM),
        .len = 0,
        .cap = 16 * 1024,
        .max_bytes = TG_PHOTO_MAX_BYTES,
        .overflow = false,
    };
    if (!rb.buf) {
        ESP_LOGE(TAG, "PSRAM alloc failed for photo buffer");
        return ESP_ERR_NO_MEM;
    }

    esp_http_client_config_t config = {
        .url = url,
        .event_handler = binary_http_event_handler,
        .user_data = &rb,
        .timeout_ms = 30000,
        .buffer_size = 4096,
        .buffer_size_tx = 1024,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) {
        free(rb.buf);
        return ESP_FAIL;
    }

    esp_err_t err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Photo download HTTP failed: %s", esp_err_to_name(err));
        free(rb.buf);
        return err;
    }
    if (status != 200) {
        ESP_LOGE(TAG, "Photo download status %d", status);
        free(rb.buf);
        return ESP_FAIL;
    }
    if (rb.overflow) {
        ESP_LOGW(TAG, "Photo too large (>%d bytes), skipping", (int)TG_PHOTO_MAX_BYTES);
        free(rb.buf);
        return ESP_ERR_INVALID_SIZE;
    }
    if (rb.len == 0) {
        free(rb.buf);
        return ESP_FAIL;
    }

    *out_buf = rb.buf;
    *out_len = rb.len;
    return ESP_OK;
}

/* Choose a sensible photo size from message.photo[].
 * Telegram delivers same image at multiple resolutions; pick the largest
 * <= TG_PHOTO_MAX_BYTES, falling back to smallest if all too large. */
static cJSON *pick_photo_size(cJSON *photo_arr)
{
    cJSON *best = NULL;
    int best_size = -1;
    cJSON *smallest = NULL;
    int smallest_size = INT32_MAX;

    cJSON *item;
    cJSON_ArrayForEach(item, photo_arr) {
        cJSON *fs = cJSON_GetObjectItem(item, "file_size");
        if (!cJSON_IsNumber(fs)) continue;
        int sz = (int)fs->valuedouble;
        if (sz <= 0) continue;

        if (sz < smallest_size) {
            smallest_size = sz;
            smallest = item;
        }
        if (sz <= (int)TG_PHOTO_MAX_BYTES && sz > best_size) {
            best_size = sz;
            best = item;
        }
    }
    return best ? best : smallest;
}

/* getFile method: returns malloc'd file_path string or NULL */
static char *tg_get_file_path(const char *file_id)
{
    char params[256];
    snprintf(params, sizeof(params), "getFile?file_id=%s", file_id);

    char *resp = tg_api_call(params, NULL);
    if (!resp) return NULL;

    char *path_out = NULL;
    cJSON *root = cJSON_Parse(resp);
    if (root) {
        cJSON *ok = cJSON_GetObjectItem(root, "ok");
        if (cJSON_IsTrue(ok)) {
            cJSON *result = cJSON_GetObjectItem(root, "result");
            cJSON *fp = result ? cJSON_GetObjectItem(result, "file_path") : NULL;
            if (cJSON_IsString(fp) && fp->valuestring) {
                path_out = strdup(fp->valuestring);
            }
        }
        cJSON_Delete(root);
    }
    free(resp);
    return path_out;
}

/* Encode raw bytes to base64. Allocates PSRAM. */
static char *base64_encode_psram(const uint8_t *data, size_t len)
{
    size_t need = 4 * ((len + 2) / 3) + 1;
    char *out = heap_caps_calloc(1, need, MALLOC_CAP_SPIRAM);
    if (!out) return NULL;
    size_t olen = 0;
    int r = mbedtls_base64_encode((unsigned char *)out, need, &olen, data, len);
    if (r != 0) {
        free(out);
        return NULL;
    }
    out[olen] = '\0';
    return out;
}

/* Attempt to fetch a Telegram photo. On success, fills msg->image_b64 and
 * msg->image_media_type. Logs and returns gracefully on failure. */
static void try_attach_photo(cJSON *photo_arr, mimi_msg_t *msg)
{
    if (!photo_arr || !cJSON_IsArray(photo_arr)) return;

    cJSON *photo = pick_photo_size(photo_arr);
    if (!photo) return;

    cJSON *fid = cJSON_GetObjectItem(photo, "file_id");
    if (!cJSON_IsString(fid)) return;

    ESP_LOGI(TAG, "Fetching photo file_id=%.20s...", fid->valuestring);

    char *file_path = tg_get_file_path(fid->valuestring);
    if (!file_path) {
        ESP_LOGW(TAG, "getFile failed");
        return;
    }
    ESP_LOGI(TAG, "Photo file_path=%s", file_path);

    uint8_t *bytes = NULL;
    size_t blen = 0;
    esp_err_t err = tg_download_file(file_path, &bytes, &blen);
    free(file_path);
    if (err != ESP_OK || !bytes) {
        ESP_LOGW(TAG, "Photo download failed: %s", esp_err_to_name(err));
        return;
    }
    ESP_LOGI(TAG, "Photo downloaded: %d bytes", (int)blen);

    char *b64 = base64_encode_psram(bytes, blen);
    free(bytes);
    if (!b64) {
        ESP_LOGW(TAG, "base64 encode failed");
        return;
    }

    msg->image_b64 = b64;
    msg->image_media_type = strdup("image/jpeg");
    ESP_LOGI(TAG, "Photo attached to message (base64 %d bytes)", (int)strlen(b64));
}

static bool tg_conflict_active(void)
{
    return s_conflict_hits >= TG_CONFLICT_HITS &&
           (esp_timer_get_time() - s_conflict_last_us) < TG_CONFLICT_WINDOW_US;
}

static void tg_note_conflict(void)
{
    int64_t now = esp_timer_get_time();
    if (now - s_conflict_last_us >= TG_CONFLICT_WINDOW_US) s_conflict_hits = 0;
    s_conflict_last_us = now;
    if (s_conflict_hits < TG_CONFLICT_HITS && ++s_conflict_hits == TG_CONFLICT_HITS) {
        ESP_LOGE(TAG, "This bot token is also used by another robot/program (HTTP 409). "
                      "Use one bot per robot. Telegram commands are refused until it stops.");
    }
}

/* ── AIを使わないコマンド（/model /settings）──────────────────── */

static esp_err_t send_message_impl(const char *chat_id, const char *text, bool record);

#define PORTAL_HINT \
    "電源を「入れて3秒待って切る」を2回くり返し、3回目は入れたままにすると、" \
    "最初と同じ設定用Wi-Fi（%s）が出ます。"

static void cmd_model(const char *chat_id, const char *arg)
{
    char cur[LLM_MODEL_ID_MAX];
    char out[768];
    int n = 0;

    if (arg[0]) {
        const char *id = llm_model_pick(arg);
        if (id) {
            esp_err_t err = llm_set_model(id);
            if (err == ESP_OK) {
                snprintf(out, sizeof(out), "✅ AIモデルを %s に変えました。次のメッセージから使います。", id);
            } else {
                snprintf(out, sizeof(out), "⚠️ 保存できませんでした。ロボットの電源を入れ直して、もう一度試してください。");
            }
            send_message_impl(chat_id, out, true);
            return;
        }
        n = snprintf(out, sizeof(out), "⚠️ そのモデルは一覧にありません。\n\n");
    }

    llm_get_model(cur, sizeof(cur));
    size_t count = 0;
    const llm_model_info_t *m = llm_models_list(&count);
    n += snprintf(out + n, sizeof(out) - n, "今のAIモデル: %s\n\n変えるときは、下の青い文字をタップしてください。\n", cur);
    for (size_t i = 0; i < count && n < (int)sizeof(out); i++) {
        n += snprintf(out + n, sizeof(out) - n, "\n/model%u %s%s\n%s\n",
                      (unsigned)(i + 1), m[i].name,
                      strcmp(cur, m[i].id) == 0 ? "（今はこれ）" : "", m[i].note);
    }
    send_message_impl(chat_id, out, true);
}

static void cmd_settings(const char *chat_id)
{
    char model[LLM_MODEL_ID_MAX];
    char url[128];
    const size_t cap = 2048;
    char *out = malloc(cap);      /* 日本語で1KBを超えるのでスタックに置かない */
    if (!out) return;
    const char *robot = wifi_manager_get_robot_name();
    llm_get_model(model, sizeof(model));

    int n = snprintf(out, cap,
        "⚙️ %s の設定\nAIモデル: %s\nAIキー: %s\n\n"
        "■ AIモデルを変える\n/model をタップしてください。\n\n"
        "■ AIキーやTelegramのトークンを変える\n",
        robot, model, llm_has_api_key() ? "入っています" : "入っていません");
    if (setup_issue_link(url, sizeof(url))) {
        n += snprintf(out + n, cap - n,
            "%s\n"
            "⚠️ ここでタップすると、白いページのままになります。"
            "リンクを長押ししてコピーし、Safari（AndroidはChrome）に貼り付けて開いてください。\n"
            "・ロボットと同じWi-Fiにつないで、10分以内に開きます。\n"
            "・警告が出たら「詳細」から進みます。\n"
            "・このリンクは人に送らないでください。\n\n", url);
        memset(url, 0, sizeof(url));
    } else {
        n += snprintf(out + n, cap - n, "今は設定ページを開けません。下の方法を使ってください。\n\n");
    }
    n += snprintf(out + n, cap - n, "■ ダッシュボード\nhttp://%s/\n\n", wifi_manager_get_ip());
    snprintf(out + n, cap - n, "■ Wi-Fiを変える、設定ページを開けない\n" PORTAL_HINT, robot);
    send_message_impl(chat_id, out, false);
    memset(out, 0, cap);
    free(out);
}


static void cmd_reset(const char *chat_id)
{
    esp_err_t err = session_clear(chat_id);
    if (err == ESP_OK || err == ESP_ERR_NOT_FOUND) {   /* NOT_FOUND = もともと履歴が無い */
        telegram_send_message(chat_id,
            "🧹 会話をリセットしました。ここからは新しい会話です。\n"
            "「うちのやり方」（SOUL.md）と、ロボットが自分で書いたメモ（MEMORY.md）は残っています。");
    } else {
        telegram_send_message(chat_id,
            "⚠️ 会話をリセットできませんでした。電源を入れ直して、もう一度 /reset を送ってください。");
    }
}

/* 処理したら true（AIには渡さない） */
static bool handle_local_command(const char *chat_id, const char *text)
{
    const char *arg;
    switch (tg_cmd_parse(text, &arg)) {
    case TG_CMD_MODEL:    cmd_model(chat_id, arg); return true;
    case TG_CMD_SETTINGS: cmd_settings(chat_id);   return true;
    case TG_CMD_RESET:    cmd_reset(chat_id);      return true;
    default:              return false;
    }
}

/* Returns the number of updates in the response, or -1 if it was not a
 * valid getUpdates result. */
static int process_updates(const char *json_str)
{
    cJSON *root = cJSON_Parse(json_str);
    if (!root) return -1;

    cJSON *ok = cJSON_GetObjectItem(root, "ok");
    if (!cJSON_IsTrue(ok)) {
        cJSON *code = cJSON_GetObjectItem(root, "error_code");
        if (cJSON_IsNumber(code) && code->valueint == 409) tg_note_conflict();
        cJSON_Delete(root);
        return -1;
    }

    cJSON *result = cJSON_GetObjectItem(root, "result");
    if (!cJSON_IsArray(result)) {
        cJSON_Delete(root);
        return -1;
    }
    int n_updates = cJSON_GetArraySize(result);

    cJSON *update;
    cJSON_ArrayForEach(update, result) {
        /* Track offset and skip stale/duplicate updates */
        cJSON *update_id = cJSON_GetObjectItem(update, "update_id");
        int64_t uid = -1;
        if (cJSON_IsNumber(update_id)) {
            uid = (int64_t)update_id->valuedouble;
        }
        if (uid >= 0) {
            if (uid < s_update_offset) {
                continue;
            }
            s_update_offset = uid + 1;
            save_update_offset_if_needed(false);
        }

        /* Extract message */
        cJSON *message = cJSON_GetObjectItem(update, "message");
        if (!message) continue;

        cJSON *text = cJSON_GetObjectItem(message, "text");
        cJSON *photo = cJSON_GetObjectItem(message, "photo");
        cJSON *caption = cJSON_GetObjectItem(message, "caption");

        bool has_text = (text && cJSON_IsString(text));
        bool has_photo = (photo && cJSON_IsArray(photo) && cJSON_GetArraySize(photo) > 0);
        bool has_caption = (caption && cJSON_IsString(caption));

        if (!has_text && !has_photo) continue;

        cJSON *chat = cJSON_GetObjectItem(message, "chat");
        if (!chat) continue;

        cJSON *chat_id = cJSON_GetObjectItem(chat, "id");
        if (!chat_id) continue;

        int msg_id_val = -1;
        cJSON *message_id = cJSON_GetObjectItem(message, "message_id");
        if (cJSON_IsNumber(message_id)) {
            msg_id_val = (int)message_id->valuedouble;
        }

        char chat_id_str[32];
        if (cJSON_IsString(chat_id) && chat_id->valuestring) {
            strncpy(chat_id_str, chat_id->valuestring, sizeof(chat_id_str) - 1);
            chat_id_str[sizeof(chat_id_str) - 1] = '\0';
        } else if (cJSON_IsNumber(chat_id)) {
            snprintf(chat_id_str, sizeof(chat_id_str), "%.0f", chat_id->valuedouble);
        } else {
            continue;
        }

        if (msg_id_val >= 0) {
            uint64_t msg_key = make_msg_key(chat_id_str, msg_id_val);
            if (seen_msg_contains(msg_key)) {
                ESP_LOGW(TAG, "Drop duplicate message update_id=%" PRId64 " chat=%s message_id=%d",
                         uid, chat_id_str, msg_id_val);
                continue;
            }
            seen_msg_insert(msg_key);
        }

        const char *body_text = has_text ? text->valuestring
                              : (has_caption ? caption->valuestring
                                 : "[画像]");

        /* Owner binding: decide before downloading photos or calling the LLM,
         * so strangers cannot spend the owner's API credits. */
        cJSON *chat_type = cJSON_GetObjectItem(chat, "type");
        const char *chat_type_str = cJSON_IsString(chat_type) ? chat_type->valuestring : NULL;

        if (s_draining) {
            /* Sent before this boot while nobody owned the robot: never claim. */
            if (has_text && tg_owner_is_start_cmd(text->valuestring) &&
                chat_type_str && strcmp(chat_type_str, "private") == 0) {
                ESP_LOGW(TAG, "Backlog /start from chat %s not used for owner registration", chat_id_str);
                telegram_send_message(chat_id_str,
                    "ロボットの起動前に届いたメッセージなので、まだ登録していません。"
                    "もう一度 /start を送ってください。");
            } else {
                ESP_LOGW(TAG, "Dropping backlog message from chat %s (no owner yet)", chat_id_str);
            }
            continue;
        }

        if (tg_conflict_active() && chat_type_str && strcmp(chat_type_str, "private") == 0) {
            char owner[TG_OWNER_ID_MAX];
            if (!telegram_get_owner(owner, sizeof(owner)) || strcmp(owner, chat_id_str) == 0) {
                char warn[640];
                snprintf(warn, sizeof(warn),
                    "⚠️ 指示は実行していません（受信: %s）。\n"
                    "このボットのトークンが、ほかのロボットでも使われています。どのロボットが動くか決められません。\n"
                    "ロボット1台につき1つ、BotFatherで別のボットを作り、それぞれのトークンを入れてください。"
                    "直したあと、1分ほど待ってから送り直してください。",
                    wifi_manager_get_robot_name());
                telegram_send_message(chat_id_str, warn);
                continue;
            }
        }
        owner_lock();
        tg_owner_action_t action = tg_owner_decide(&s_owner_state, chat_id_str, chat_type_str,
                                                   has_text ? text->valuestring
                                                   : (has_caption ? caption->valuestring : NULL));
        owner_unlock();

        if (action == TG_OWNER_CLAIMED) {
            owner_save_nvs(chat_id_str);
            ESP_LOGW(TAG, "Telegram owner registered: chat %s", chat_id_str);
            char hello[896];
            snprintf(hello, sizeof(hello),
                "✅ 登録しました。このロボット（%s）は、これからはこのチャットのメッセージだけに応答します。\n"
                "ダッシュボード: http://%s/\n"
                "操縦ページ: http://%s/rc\n"
                "（SafariやChromeで開いてください）\n"
                "AIモデルを変える: /model\n"
                "AIキーなどの設定: /settings\n"
                "会話を最初からやり直す: /reset\n"
                "持ち主を変えるときは、電源を3回入れて出る設定画面で"
                "「Telegramの持ち主をリセット」を選びます（出し方は /settings）。",
                wifi_manager_get_robot_name(), wifi_manager_get_ip(), wifi_manager_get_ip());
            telegram_send_message(chat_id_str, hello);
            continue;
        }
        if (action == TG_OWNER_NEED_START) {
            ESP_LOGW(TAG, "No owner yet; chat %s sent a message without /start", chat_id_str);
            telegram_send_message(chat_id_str,
                "まだ持ち主が登録されていません。/start を送ると、このチャットを持ち主として登録します。");
            continue;
        }
        if (action == TG_OWNER_NOT_PRIVATE) {
            ESP_LOGW(TAG, "Ignoring /start from non-private chat %s (%s)",
                     chat_id_str, chat_type_str ? chat_type_str : "?");
            telegram_send_message(chat_id_str,
                "持ち主の登録は、ボットとの1対1のチャットで /start を送ってください（グループでは登録できません）。");
            continue;
        }
        if (action == TG_OWNER_REFUSE) {
            ESP_LOGW(TAG, "Refusing chat %s (not the owner)", chat_id_str);
            telegram_send_message(chat_id_str,
                "ごめんなさい、このロボットは持ち主専用です。ほかの人のメッセージには応答しません。");
            continue;
        }
        if (action == TG_OWNER_IGNORE) {
            ESP_LOGW(TAG, "Dropping message from non-owner chat %s", chat_id_str);
            continue;
        }

        ESP_LOGI(TAG, "Message update_id=%" PRId64 " message_id=%d from chat %s%s: %.40s...",
                 uid, msg_id_val, chat_id_str,
                 has_photo ? " [+photo]" : "",
                 body_text);

        if (has_text && handle_local_command(chat_id_str, text->valuestring)) continue;

        /* Push to inbound bus */
        mimi_msg_t msg = {0};
        strncpy(msg.channel, MIMI_CHAN_TELEGRAM, sizeof(msg.channel) - 1);
        strncpy(msg.chat_id, chat_id_str, sizeof(msg.chat_id) - 1);
        msg.content = strdup(body_text);
        if (has_photo) {
            try_attach_photo(photo, &msg);
        }
        if (msg.content) {
            telemetry_set_msg_in(body_text);
            if (message_bus_push_inbound(&msg) != ESP_OK) {
                ESP_LOGW(TAG, "Inbound queue full, drop telegram message");
                free(msg.content);
                mimi_msg_free_image(&msg);
            }
        } else {
            mimi_msg_free_image(&msg);
        }
    }

    cJSON_Delete(root);
    return n_updates;
}

/* One getUpdates round trip. Returns false on a transport/API error. */
static bool telegram_poll_once(void)
{
    /* No owner yet and the backlog not checked: fetch it with timeout=0
     * (only what is already waiting) and drain it. */
    bool drain = false;
    if (!s_backlog_checked) {
        char owner[TG_OWNER_ID_MAX];
        drain = !telegram_get_owner(owner, sizeof(owner));
        if (!drain) s_backlog_checked = true;
    }

    char params[128];
    snprintf(params, sizeof(params),
             "getUpdates?offset=%" PRId64 "&timeout=%d",
             s_update_offset, drain ? 0 : MIMI_TG_POLL_TIMEOUT_S);

    char *resp = tg_api_call(params, NULL);
    if (!resp) return false;

    s_draining = drain;
    int n = process_updates(resp);
    s_draining = false;
    free(resp);
    if (n < 0) return false;

    if (drain) {
        save_update_offset_if_needed(true);
        /* getUpdates returns at most 100 updates: a full page means more
         * may be waiting, so drain again on the next round. */
        if (n < 100) {
            s_backlog_checked = true;
            ESP_LOGI(TAG, "Telegram backlog checked; waiting for the owner's /start");
        }
    }
    return true;
}

static void telegram_poll_task(void *arg)
{
    ESP_LOGI(TAG, "Telegram polling task started");

    while (1) {
        if (s_bot_token[0] == '\0') {
            ESP_LOGW(TAG, "No bot token configured, waiting...");
            vTaskDelay(pdMS_TO_TICKS(5000));
            continue;
        }

        if (!telegram_poll_once()) {
            /* Back off on error */
            vTaskDelay(pdMS_TO_TICKS(3000));
        }
    }
}

/* --- Public API --- */

esp_err_t telegram_bot_init(void)
{
    uint64_t stored_tok_hash = 0;
    bool have_tok_hash = false;

    /* NVS overrides take highest priority (set via CLI) */
    nvs_handle_t nvs;
    if (nvs_open(MIMI_NVS_TG, NVS_READONLY, &nvs) == ESP_OK) {
        char tmp[128] = {0};
        size_t len = sizeof(tmp);
        if (nvs_get_str(nvs, MIMI_NVS_KEY_TG_TOKEN, tmp, &len) == ESP_OK && tmp[0]) {
            strncpy(s_bot_token, tmp, sizeof(s_bot_token) - 1);
        }

        int64_t offset = 0;
        if (nvs_get_i64(nvs, TG_OFFSET_NVS_KEY, &offset) == ESP_OK && offset > 0) {
            s_update_offset = offset;
            s_last_saved_offset = offset;
            ESP_LOGI(TAG, "Loaded Telegram update offset: %" PRId64, s_update_offset);
        }

        char owner[TG_OWNER_ID_MAX] = {0};
        len = sizeof(owner);
        if (nvs_get_str(nvs, TG_OWNER_NVS_KEY, owner, &len) == ESP_OK && owner[0]) {
            tg_owner_state_init(&s_owner_state, owner);
        }
        if (nvs_get_u64(nvs, TG_TOKHASH_NVS_KEY, &stored_tok_hash) == ESP_OK) {
            have_tok_hash = true;
        }
        nvs_close(nvs);
    }

    if (!s_owner_lock) {
        s_owner_lock = xSemaphoreCreateMutex();
    }

    /* A different bot token means a different bot: forget the old owner and
     * the old bot's update offset. */
    if (s_bot_token[0] && (!have_tok_hash || stored_tok_hash != fnv1a64(s_bot_token))) {
        if (s_owner_state.owner[0] || s_update_offset > 0) {
            ESP_LOGW(TAG, "Bot token changed: clearing Telegram owner and update offset");
        }
        owner_forget_for_new_token();
    }

    if (s_owner_state.owner[0]) {
        ESP_LOGI(TAG, "Telegram owner: chat %s (others are refused)", s_owner_state.owner);
    } else if (s_bot_token[0]) {
        ESP_LOGW(TAG, "Telegram owner not registered yet: the first private chat that sends /start becomes the owner");
    }

    /* s_bot_token is already initialized from MIMI_SECRET_TG_TOKEN as fallback */

    if (s_bot_token[0]) {
        ESP_LOGI(TAG, "Telegram bot token loaded (len=%d)", (int)strlen(s_bot_token));
    } else {
        ESP_LOGW(TAG, "No Telegram bot token. Use CLI: set_tg_token <TOKEN>");
    }
    return ESP_OK;
}

esp_err_t telegram_bot_start(void)
{
    BaseType_t ret = xTaskCreatePinnedToCore(
        telegram_poll_task, "tg_poll",
        MIMI_TG_POLL_STACK, NULL,
        MIMI_TG_POLL_PRIO, NULL, MIMI_TG_POLL_CORE);

    return (ret == pdPASS) ? ESP_OK : ESP_FAIL;
}

/* record=false: 設定リンクなど、ダッシュボードの「最後のメッセージ」に出してはいけないもの */
static esp_err_t send_message_impl(const char *chat_id, const char *text, bool record)
{
    if (s_bot_token[0] == '\0') {
        ESP_LOGW(TAG, "Cannot send: no bot token");
        return ESP_ERR_INVALID_STATE;
    }

    /* Split long messages at 4096-char boundary */
    size_t text_len = strlen(text);
    size_t offset = 0;
    int all_ok = 1;

    while (offset < text_len) {
        size_t chunk = text_len - offset;
        if (chunk > MIMI_TG_MAX_MSG_LEN) {
            chunk = MIMI_TG_MAX_MSG_LEN;
        }

        /* Build JSON body */
        cJSON *body = cJSON_CreateObject();
        cJSON_AddStringToObject(body, "chat_id", chat_id);

        /* Create null-terminated chunk */
        char *segment = malloc(chunk + 1);
        if (!segment) {
            cJSON_Delete(body);
            return ESP_ERR_NO_MEM;
        }
        memcpy(segment, text + offset, chunk);
        segment[chunk] = '\0';

        cJSON_AddStringToObject(body, "text", segment);
        cJSON_AddStringToObject(body, "parse_mode", "Markdown");

        char *json_str = cJSON_PrintUnformatted(body);
        cJSON_Delete(body);
        free(segment);

        if (!json_str) {
            all_ok = 0;
            offset += chunk;
            continue;
        }

        ESP_LOGI(TAG, "Sending telegram chunk to %s (%d bytes)", chat_id, (int)chunk);
        if (offset == 0 && record) telemetry_set_msg_out(text);  // record once per message
        char *resp = tg_api_call("sendMessage", json_str);
        free(json_str);

        int sent_ok = 0;
        bool markdown_failed = false;
        if (resp) {
            const char *desc = NULL;
            sent_ok = tg_response_is_ok(resp, &desc);
            if (!sent_ok) {
                markdown_failed = true;
                ESP_LOGI(TAG, "Markdown rejected by Telegram for %s: %s",
                         chat_id, desc ? desc : "unknown");
            }
        }

        if (!sent_ok) {
            /* Retry without parse_mode */
            cJSON *body2 = cJSON_CreateObject();
            cJSON_AddStringToObject(body2, "chat_id", chat_id);
            char *seg2 = malloc(chunk + 1);
            if (seg2) {
                memcpy(seg2, text + offset, chunk);
                seg2[chunk] = '\0';
                cJSON_AddStringToObject(body2, "text", seg2);
                free(seg2);
            }
            char *json2 = cJSON_PrintUnformatted(body2);
            cJSON_Delete(body2);
            if (json2) {
                char *resp2 = tg_api_call("sendMessage", json2);
                free(json2);
                if (resp2) {
                    const char *desc2 = NULL;
                    sent_ok = tg_response_is_ok(resp2, &desc2);
                    if (!sent_ok) {
                        ESP_LOGE(TAG, "Plain send failed: %s", desc2 ? desc2 : "unknown");
                        ESP_LOGE(TAG, "Telegram raw response: %.300s", resp2);
                    }
                    free(resp2);
                } else {
                    ESP_LOGE(TAG, "Plain send failed: no HTTP response");
                }
            } else {
                ESP_LOGE(TAG, "Plain send failed: no JSON body");
            }
        }

        if (!sent_ok) {
            all_ok = 0;
        } else {
            if (markdown_failed) {
                ESP_LOGI(TAG, "Plain-text fallback succeeded for %s", chat_id);
            }
            ESP_LOGI(TAG, "Telegram send success to %s (%d bytes)", chat_id, (int)chunk);
        }

        free(resp);
        offset += chunk;
    }

    return all_ok ? ESP_OK : ESP_FAIL;
}

esp_err_t telegram_send_message(const char *chat_id, const char *text)
{
    return send_message_impl(chat_id, text, true);
}

/* ── sendPhoto via multipart/form-data ────────────────────────── */

esp_err_t telegram_send_photo(const char *chat_id,
                              const uint8_t *jpeg_buf, size_t jpeg_len,
                              const char *caption)
{
    if (!s_bot_token[0]) {
        ESP_LOGW(TAG, "Cannot sendPhoto: no bot token");
        return ESP_ERR_INVALID_STATE;
    }
    if (!chat_id || !jpeg_buf || jpeg_len == 0) return ESP_ERR_INVALID_ARG;

    const char *boundary = "----MimiClawBoundary7Z";
    char prologue[768];
    char epilogue[64];

    int plen = snprintf(prologue, sizeof(prologue),
        "--%s\r\n"
        "Content-Disposition: form-data; name=\"chat_id\"\r\n\r\n"
        "%s\r\n"
        "--%s\r\n"
        "Content-Disposition: form-data; name=\"%s\"\r\n\r\n"
        "%s\r\n"
        "--%s\r\n"
        "Content-Disposition: form-data; name=\"photo\"; filename=\"cam.jpg\"\r\n"
        "Content-Type: image/jpeg\r\n\r\n",
        boundary,
        chat_id,
        boundary,
        (caption && caption[0]) ? "caption" : "disable_notification",
        (caption && caption[0]) ? caption : "false",
        boundary);
    int elen = snprintf(epilogue, sizeof(epilogue),
        "\r\n--%s--\r\n", boundary);
    if (plen < 0 || elen < 0 || (size_t)plen >= sizeof(prologue)) {
        return ESP_ERR_INVALID_SIZE;
    }

    size_t total = (size_t)plen + jpeg_len + (size_t)elen;
    uint8_t *body = heap_caps_malloc(total, MALLOC_CAP_SPIRAM);
    if (!body) {
        ESP_LOGE(TAG, "PSRAM alloc failed for sendPhoto body (%d bytes)", (int)total);
        return ESP_ERR_NO_MEM;
    }
    memcpy(body, prologue, plen);
    memcpy(body + plen, jpeg_buf, jpeg_len);
    memcpy(body + plen + jpeg_len, epilogue, elen);

    char url[256];
    snprintf(url, sizeof(url),
             "https://api.telegram.org/bot%s/sendPhoto", s_bot_token);

    http_resp_t resp = { .buf = calloc(1, 4096), .len = 0, .cap = 4096 };
    if (!resp.buf) { free(body); return ESP_ERR_NO_MEM; }

    esp_http_client_config_t config = {
        .url = url,
        .event_handler = http_event_handler,
        .user_data = &resp,
        .timeout_ms = 30000,
        .buffer_size = 4096,
        .buffer_size_tx = 4096,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) { free(body); free(resp.buf); return ESP_FAIL; }

    esp_http_client_set_method(client, HTTP_METHOD_POST);
    char ct[96];
    snprintf(ct, sizeof(ct), "multipart/form-data; boundary=%s", boundary);
    esp_http_client_set_header(client, "Content-Type", ct);
    esp_http_client_set_post_field(client, (const char *)body, total);

    ESP_LOGI(TAG, "sendPhoto to %s (%d bytes)", chat_id, (int)jpeg_len);
    esp_err_t err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    free(body);

    bool ok = (err == ESP_OK) && (status == 200) && tg_response_is_ok(resp.buf, NULL);
    if (!ok) {
        ESP_LOGE(TAG, "sendPhoto failed: err=%s status=%d body=%.200s",
                 esp_err_to_name(err), status, resp.buf ? resp.buf : "(null)");
    } else {
        ESP_LOGI(TAG, "sendPhoto success");
    }
    free(resp.buf);
    return ok ? ESP_OK : ESP_FAIL;
}

esp_err_t telegram_set_token(const char *token)
{
    bool changed = strcmp(token, s_bot_token) != 0;
    nvs_handle_t nvs;
    ESP_ERROR_CHECK(nvs_open(MIMI_NVS_TG, NVS_READWRITE, &nvs));
    ESP_ERROR_CHECK(nvs_set_str(nvs, MIMI_NVS_KEY_TG_TOKEN, token));
    ESP_ERROR_CHECK(nvs_commit(nvs));
    nvs_close(nvs);

    strncpy(s_bot_token, token, sizeof(s_bot_token) - 1);
    ESP_LOGI(TAG, "Telegram bot token saved");
    if (changed) {
        ESP_LOGW(TAG, "New bot token: Telegram owner cleared, send /start to register");
        owner_forget_for_new_token();
    }
    return ESP_OK;
}

esp_err_t telegram_owner_reset(void)
{
    owner_lock();
    tg_owner_state_init(&s_owner_state, NULL);
    owner_unlock();

    nvs_handle_t nvs;
    esp_err_t err = nvs_open(MIMI_NVS_TG, NVS_READWRITE, &nvs);
    if (err != ESP_OK) return err;
    err = nvs_erase_key(nvs, TG_OWNER_NVS_KEY);
    if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    nvs_commit(nvs);
    nvs_close(nvs);
    ESP_LOGW(TAG, "Telegram owner reset: the next private chat that sends /start becomes the owner");
    return err;
}

bool telegram_get_owner(char *buf, size_t buf_len)
{
    if (!buf || buf_len == 0) return false;
    char owner[TG_OWNER_ID_MAX] = {0};
    if (s_owner_lock) {
        owner_lock();
        strncpy(owner, s_owner_state.owner, sizeof(owner) - 1);
        owner_unlock();
    } else {
        /* Before telegram_bot_init() (e.g. onboarding portal): read NVS. */
        nvs_handle_t nvs;
        if (nvs_open(MIMI_NVS_TG, NVS_READONLY, &nvs) == ESP_OK) {
            size_t len = sizeof(owner);
            if (nvs_get_str(nvs, TG_OWNER_NVS_KEY, owner, &len) != ESP_OK) owner[0] = '\0';
            nvs_close(nvs);
        }
    }
    strncpy(buf, owner, buf_len - 1);
    buf[buf_len - 1] = '\0';
    return owner[0] != '\0';
}
