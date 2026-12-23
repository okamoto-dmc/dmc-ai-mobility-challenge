#include "setup_server.h"
#include "setup_check.h"
#include "llm/llm_models.h"
#include "llm/llm_proxy.h"
#include "mimi_config.h"
#include "tools/tool_robot.h"
#include "wifi/wifi_manager.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cJSON.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

static const char *TAG = "setup";

extern const char setup_page_html_start[] asm("_binary_setup_page_html_start");
extern const char setup_page_html_end[]   asm("_binary_setup_page_html_end");

#define LINK_VALID_US   (10LL * 60 * 1000 * 1000)
#define LINK_KEY_BYTES  16
#define BODY_MAX        1536

static SemaphoreHandle_t s_lock = NULL;
static char    s_link_key[LINK_KEY_BYTES * 2 + 1] = "";   /* "" = 有効なリンクなし */
static int64_t s_link_until_us = 0;

bool setup_issue_link(char *url, size_t url_len)
{
    if (!s_lock) return false;    /* HTTPSサーバが起動していない */

    uint8_t rnd[LINK_KEY_BYTES];
    esp_fill_random(rnd, sizeof(rnd));
    char key[sizeof(s_link_key)];
    for (int i = 0; i < LINK_KEY_BYTES; i++) snprintf(key + i * 2, 3, "%02x", rnd[i]);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    memcpy(s_link_key, key, sizeof(s_link_key));
    s_link_until_us = esp_timer_get_time() + LINK_VALID_US;
    xSemaphoreGive(s_lock);

    int n = snprintf(url, url_len, "https://%s/setup#%s", wifi_manager_get_ip(), key);
    return n > 0 && (size_t)n < url_len;
}

static bool link_key_ok(const char *key)
{
    bool ok = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_link_key[0] && esp_timer_get_time() < s_link_until_us) {
        ok = setup_key_equal(key, s_link_key);
    }
    xSemaphoreGive(s_lock);
    return ok;
}

static void link_expire(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    memset(s_link_key, 0, sizeof(s_link_key));
    xSemaphoreGive(s_lock);
}

static esp_err_t send_json(httpd_req_t *req, cJSON *root)
{
    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!json) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t e = httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
    free(json);
    return e;
}

static esp_err_t send_error(httpd_req_t *req, const char *code)
{
    cJSON *r = cJSON_CreateObject();
    cJSON_AddBoolToObject(r, "ok", false);
    cJSON_AddStringToObject(r, "error", code);
    return send_json(req, r);
}

/* POSTの本文を読んでJSONにし、リンクの合言葉を確かめる。だめなら応答を返して NULL */
static cJSON *read_checked(httpd_req_t *req, esp_err_t *ret)
{
    *ret = ESP_OK;
    if (req->content_len == 0 || req->content_len > BODY_MAX) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad length");
        *ret = ESP_FAIL;          /* 読み残した本文ごと接続を閉じる */
        return NULL;
    }
    char *buf = calloc(1, req->content_len + 1);
    if (!buf) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");
        *ret = ESP_FAIL;
        return NULL;
    }
    size_t got = 0;
    while (got < req->content_len) {
        int n = httpd_req_recv(req, buf + got, req->content_len - got);
        if (n <= 0) {
            free(buf);
            *ret = ESP_FAIL;
            return NULL;
        }
        got += n;
    }
    cJSON *root = cJSON_Parse(buf);
    memset(buf, 0, got);
    free(buf);

    cJSON *k = cJSON_GetObjectItem(root, "k");
    if (!cJSON_IsString(k) || !link_key_ok(k->valuestring)) {
        cJSON_Delete(root);
        ESP_LOGW(TAG, "設定ページ: リンクが無効");
        *ret = send_error(req, "link");
        return NULL;
    }
    return root;
}

/* GET /setup  ページ本体。ここには設定の中身を何も含まない */
static esp_err_t page_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Referrer-Policy", "no-referrer");
    httpd_resp_set_hdr(req, "X-Frame-Options", "DENY");
    return httpd_resp_send(req, setup_page_html_start, setup_page_html_end - setup_page_html_start - 1);
}

/* POST /setup/info  {k} → 今の状態（鍵とトークンは「入っているか」だけ） */
static esp_err_t info_handler(httpd_req_t *req)
{
    esp_err_t ret;
    cJSON *in = read_checked(req, &ret);
    if (!in) return ret;
    cJSON_Delete(in);

    char model[LLM_MODEL_ID_MAX];
    llm_get_model(model, sizeof(model));

    cJSON *r = cJSON_CreateObject();
    cJSON_AddBoolToObject(r, "ok", true);
    cJSON_AddStringToObject(r, "name", wifi_manager_get_robot_name());
    cJSON_AddStringToObject(r, "model", model);
    cJSON_AddBoolToObject(r, "key_set", llm_has_api_key());
    cJSON *arr = cJSON_AddArrayToObject(r, "models");
    size_t n = 0;
    const llm_model_info_t *m = llm_models_list(&n);
    for (size_t i = 0; i < n; i++) {
        cJSON *o = cJSON_CreateObject();
        cJSON_AddStringToObject(o, "id", m[i].id);
        cJSON_AddStringToObject(o, "name", m[i].name);
        cJSON_AddStringToObject(o, "note", m[i].note);
        cJSON_AddItemToArray(arr, o);
    }
    return send_json(req, r);
}

static void restart_task(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(1500));      /* 応答が届くのを待つ */
    tool_robot_motor_raw(0, 0);           /* 走行中（ライントレースを含む）なら止めてから再起動 */
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}

static esp_err_t save_tg_token(const char *token)
{
    /* 持ち主の登録は、再起動時に telegram_bot_init() がトークンの変化を見て消す */
    nvs_handle_t nvs;
    esp_err_t e = nvs_open(MIMI_NVS_TG, NVS_READWRITE, &nvs);
    if (e != ESP_OK) return e;
    e = nvs_set_str(nvs, MIMI_NVS_KEY_TG_TOKEN, token);
    if (e == ESP_OK) e = nvs_commit(nvs);
    nvs_close(nvs);
    return e;
}

static char *field(cJSON *root, const char *key)
{
    cJSON *it = cJSON_GetObjectItem(root, key);
    if (!cJSON_IsString(it)) return NULL;
    char *s = setup_trim(it->valuestring);
    return s[0] ? s : NULL;
}

/* POST /setup/save  {k, model?, api_key?, tg_token?}  空欄・省略は「変えない」 */
static esp_err_t save_handler(httpd_req_t *req)
{
    esp_err_t ret;
    cJSON *in = read_checked(req, &ret);
    if (!in) return ret;

    const char *model = field(in, "model");
    const char *key   = field(in, "api_key");
    const char *token = field(in, "tg_token");

    /* 全部を確かめてから保存する（一部だけ変わった状態を作らない） */
    char fixed[LLM_MODEL_ID_MAX];
    const char *bad = NULL;
    if (model && !llm_model_normalize(model, fixed, sizeof(fixed))) bad = "model";
    else if (key && !setup_api_key_ok(key)) bad = "api_key";
    else if (token && !setup_tg_token_ok(token)) bad = "tg_token";
    if (bad) {
        cJSON_Delete(in);
        return send_error(req, bad);
    }

    esp_err_t e = ESP_OK;
    if (model) e = llm_set_model(fixed);
    if (e == ESP_OK && key) e = llm_set_api_key(key);
    if (e == ESP_OK && token) e = save_tg_token(token);
    bool restart = (e == ESP_OK && token != NULL);
    ESP_LOGI(TAG, "設定ページから保存: model=%d key=%d token=%d → %s",
             model != NULL, key != NULL, token != NULL, esp_err_to_name(e));
    cJSON_Delete(in);
    if (e != ESP_OK) return send_error(req, "nvs");

    link_expire();
    cJSON *r = cJSON_CreateObject();
    cJSON_AddBoolToObject(r, "ok", true);
    cJSON_AddBoolToObject(r, "restart", restart);
    ret = send_json(req, r);
    if (restart) xTaskCreate(restart_task, "setup_rst", 3072, NULL, tskIDLE_PRIORITY + 3, NULL);
    return ret;
}

esp_err_t setup_register_handlers(httpd_handle_t https_server)
{
    httpd_uri_t uris[] = {
        { .uri = "/setup",      .method = HTTP_GET,  .handler = page_handler },
        { .uri = "/setup/info", .method = HTTP_POST, .handler = info_handler },
        { .uri = "/setup/save", .method = HTTP_POST, .handler = save_handler },
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        esp_err_t e = httpd_register_uri_handler(https_server, &uris[i]);
        if (e != ESP_OK) {
            ESP_LOGE(TAG, "register %s failed: 0x%x", uris[i].uri, e);
            return e;
        }
    }
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    return s_lock ? ESP_OK : ESP_ERR_NO_MEM;
}
