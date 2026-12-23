#include "tool_tof.h"
#include "tool_robot.h"
#include "telemetry.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "tool_tof";

static bool s_tof_inited = false;

/* tool_tof_init: VL53L0X は VoiceS3R 側で初期化済み。
 * S3R-CAM 側での I2C 初期化は不要。tool_robot_init() が完了していれば準備完了。 */
esp_err_t tool_tof_init(void) {
    if (s_tof_inited) return ESP_OK;
    ESP_LOGI(TAG, "ToF via UART bridge (CMD_GET_TOF 0xFE → VoiceS3R → VL53L0X)");
    s_tof_inited = true;
    return ESP_OK;
}

esp_err_t tool_tof_get_distance(uint16_t *distance_mm) {
    if (!distance_mm) return ESP_ERR_INVALID_ARG;
    if (!s_tof_inited) {
        esp_err_t e = tool_tof_init();
        if (e != ESP_OK) return e;
    }
    return bridge_get_tof(distance_mm);
}

esp_err_t tool_tof_heartbeat(void) {
    uint16_t mm;
    esp_err_t e = bridge_get_tof(&mm);
    return (e == ESP_OK || e == ESP_ERR_NOT_FOUND) ? ESP_OK : e;
}

static void tof_polling_task(void *arg) {
    (void)arg;
    int log_interval = 0;
    for (;;) {
        uint16_t mm = 0;
        esp_err_t err = bridge_get_tof(&mm);
        /* telemetry tof_mm の意味づけ（ダッシュボード表示と対応）:
         *    >=0   … 実測距離[mm]
         *    -1    … センサー検出不可（未接続・故障・ブリッジ通信不可）→ "---"
         *    -2    … センサーは動作中だが視野内に対象なし（測定値なし）→ "***"
         * -1と-2を分けることで、現場で「壊れている」のか「何も無いだけ」なのかを
         * 表示だけで判別できるようにしている。 */
        if (err == ESP_OK && mm == TOF_RAW_NO_TARGET) {
            telemetry_set_tof(-2);
            if (log_interval++ % 5 == 0)
                ESP_LOGI(TAG, "tof: 対象なし(センサーは動作中)");
        } else if (err == ESP_OK) {
            telemetry_set_tof((int)mm);
            if (log_interval++ % 5 == 0)
                ESP_LOGI(TAG, "tof=%u mm", (unsigned)mm);
        } else {
            telemetry_set_tof(-1);
            if (log_interval++ % 3 == 0)
                ESP_LOGW(TAG, "bridge_get_tof failed: %s", esp_err_to_name(err));
        }

        /* 2台目ToF（上段/VL53L0X）。tof_mm と同じ -1/-2 の規約で反映する。 */
        uint16_t mm2 = 0;
        esp_err_t err2 = bridge_get_tof2(&mm2);
        if (err2 == ESP_OK && mm2 == TOF_RAW_NO_TARGET)      telemetry_set_tof2(-2);
        else if (err2 == ESP_OK)                              telemetry_set_tof2((int)mm2);
        else                                                  telemetry_set_tof2(-1);

        /* トライアル: M5Stack Chain ToF (UARTデイジーチェーン) を読んで telemetry に反映 */
        uint16_t chain_mm = 0;
        esp_err_t chain_err = bridge_get_chain_tof(&chain_mm);
        if (chain_err == ESP_OK) {
            telemetry_set_chain_tof((int)chain_mm);
        } else {
            telemetry_set_chain_tof(-1);
        }

        /* ラインセンサ(0x49)4ch を読んで telemetry とターミナルに反映（約1秒ごと） */
        if (log_interval % 2 == 0) {
            uint8_t ln[4] = {0xFF,0xFF,0xFF,0xFF};
            esp_err_t le = bridge_get_line(ln);
            if (le == ESP_OK) {
                telemetry_set_line(ln[0], ln[1], ln[2], ln[3]);
                ESP_LOGI(TAG, "line(0x49): %3u %3u %3u %3u",
                         ln[0], ln[1], ln[2], ln[3]);
            } else {
                telemetry_set_line(-1, -1, -1, -1);
            }
        }

        /* バッテリー電圧(INA226)を約2秒ごとに読む */
        if (log_interval % 4 == 0) {
            uint16_t mv = 0;
            esp_err_t ve = bridge_get_vbat(&mv);
            if (ve == ESP_OK) {
                telemetry_set_vbat((int)mv);
                ESP_LOGI(TAG, "vbat=%u mV", (unsigned)mv);
            } else {
                telemetry_set_vbat(-1);   /* INA226非搭載 or 読み取り失敗 */
            }
        }

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

esp_err_t tool_tof_start_polling_task(void) {
    esp_err_t err = tool_tof_init();
    if (err != ESP_OK) return err;

    BaseType_t ok = xTaskCreate(tof_polling_task, "tof_poll", 4096, NULL, 3, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "Failed to create tof_poll task");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "ToF polling task started (500ms interval, via UART bridge)");
    return ESP_OK;
}

esp_err_t tool_scan_distance_exec(const cJSON *args, char *out_json, size_t out_len) {
    (void)args;

    uint16_t mm;
    esp_err_t err = bridge_get_tof(&mm);

    telemetry_set_last_tool("scan_distance");

    if (err == ESP_OK) {
        telemetry_set_tof((int)mm);
        snprintf(out_json, out_len, "{\"distance_mm\":%u}", (unsigned)mm);
        return ESP_OK;
    }

    const char *reason = (err == ESP_ERR_NOT_FOUND) ? "not_found" :
                         (err == ESP_ERR_TIMEOUT)   ? "timeout"   : "unknown";
    snprintf(out_json, out_len, "{\"error\":\"%s\"}", reason);
    return err;
}
