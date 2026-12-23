#include "rc_identity.h"

#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "mbedtls/platform_util.h"
#include "nvs.h"
#include "wifi/wifi_manager.h"

static const char *TAG = "rc_id";

#define RC_ID_NVS_NS     "rc_tls"
#define RC_ID_NVS_KEY    "identity"     /* 鍵と証明書を1つのblobで保存（片方だけ古い状態を作らない） */
#define RC_ID_ATTEMPTS   2
/* 鍵生成・署名はスタックを多く使い、mainタスク(3.5KB)では足りないため専用タスクで行う。
 * NVS(フラッシュ)へ書くので、スタックは内部RAMに置く（xTaskCreateの既定）。 */
#define RC_ID_STACK      10240

typedef struct {
    rc_cert_t        *cert;
    esp_err_t         err;
    SemaphoreHandle_t done;
} rc_id_job_t;

static int hw_rng(void *ctx, unsigned char *buf, size_t len)
{
    (void)ctx;
    esp_fill_random(buf, len);
    return 0;
}

static esp_err_t identity_load(rc_cert_t *c)
{
    nvs_handle_t h;
    esp_err_t e = nvs_open(RC_ID_NVS_NS, NVS_READONLY, &h);
    if (e != ESP_OK) return e;
    size_t len = sizeof(*c);
    e = nvs_get_blob(h, RC_ID_NVS_KEY, c, &len);
    nvs_close(h);
    if (e != ESP_OK) return e;
    if (len != sizeof(*c)) return ESP_ERR_INVALID_SIZE;
    return rc_cert_check(c, hw_rng, NULL) == 0 ? ESP_OK : ESP_ERR_INVALID_CRC;
}

static esp_err_t identity_save(const rc_cert_t *c)
{
    nvs_handle_t h;
    esp_err_t e = nvs_open(RC_ID_NVS_NS, NVS_READWRITE, &h);
    if (e != ESP_OK) return e;
    nvs_erase_key(h, RC_ID_NVS_KEY);    /* 壊れた値や古い値を先に消す（無ければ何もしない） */
    e = nvs_set_blob(h, RC_ID_NVS_KEY, c, sizeof(*c));
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    return e;
}

static esp_err_t identity_get_or_create(rc_cert_t *c)
{
    esp_err_t e = identity_load(c);
    if (e == ESP_OK) {
        ESP_LOGI(TAG, "保存済みのHTTPS証明書を使用");
        return ESP_OK;
    }
    if (e == ESP_ERR_NVS_NOT_FOUND) ESP_LOGI(TAG, "HTTPS証明書が無いため、このロボット専用に作成");
    else ESP_LOGW(TAG, "保存済みのHTTPS証明書が使えない(%s) → 作り直し", esp_err_to_name(e));

    for (int i = 1; i <= RC_ID_ATTEMPTS; i++) {
        int64_t t0 = esp_timer_get_time();
        int ret = rc_cert_generate(c, wifi_manager_get_robot_name(), hw_rng, NULL);
        if (ret != 0) {
            ESP_LOGW(TAG, "証明書の作成に失敗 (%d/%d): -0x%04x", i, RC_ID_ATTEMPTS, (unsigned)-ret);
            e = ESP_FAIL;
            continue;
        }
        e = identity_save(c);
        if (e == ESP_OK) e = identity_load(c);   /* 読み戻して検査してから使う */
        if (e == ESP_OK) {
            ESP_LOGI(TAG, "HTTPS証明書を作成・保存 (%d ms)",
                     (int)((esp_timer_get_time() - t0) / 1000));
            return ESP_OK;
        }
        ESP_LOGW(TAG, "証明書の保存に失敗 (%d/%d): %s", i, RC_ID_ATTEMPTS, esp_err_to_name(e));
    }
    return e;
}

static void identity_task(void *arg)
{
    rc_id_job_t *job = arg;
    job->err = identity_get_or_create(job->cert);
    ESP_LOGI(TAG, "スタック残り最小 %u / %u バイト",
             (unsigned)uxTaskGetStackHighWaterMark(NULL), (unsigned)RC_ID_STACK);
    xSemaphoreGive(job->done);
    vTaskDelete(NULL);
}

esp_err_t rc_identity_get(rc_cert_t **out)
{
    *out = NULL;

    /* RFが動いていないとハードウェア乱数が十分にランダムでない。その状態では鍵を作らない。 */
    wifi_mode_t mode = WIFI_MODE_NULL;
    if (esp_wifi_get_mode(&mode) != ESP_OK || mode == WIFI_MODE_NULL) {
        ESP_LOGE(TAG, "Wi-Fi起動前のため鍵を用意できない");
        return ESP_ERR_INVALID_STATE;
    }

    rc_id_job_t job = { .cert = calloc(1, sizeof(rc_cert_t)), .err = ESP_ERR_NO_MEM };
    job.done = xSemaphoreCreateBinary();
    if (job.cert && job.done &&
        xTaskCreate(identity_task, "rc_id", RC_ID_STACK, &job, tskIDLE_PRIORITY + 2, NULL) == pdPASS) {
        xSemaphoreTake(job.done, portMAX_DELAY);
    }
    if (job.done) vSemaphoreDelete(job.done);
    if (job.err != ESP_OK) {
        rc_identity_free(job.cert);
        return job.err;
    }
    *out = job.cert;
    return ESP_OK;
}

void rc_identity_free(rc_cert_t *c)
{
    if (!c) return;
    mbedtls_platform_zeroize(c, sizeof(*c));
    free(c);
}
