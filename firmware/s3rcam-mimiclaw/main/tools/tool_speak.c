#include "tool_speak.h"
#include "tool_robot.h"

#include <string.h>
#include "esp_log.h"
#include "cJSON.h"

static const char *TAG = "tool_speak";

/* B-2 PoC: AquesTalk頒布ライセンス未取得のため、任意テキストではなく
 * 事前録音した定型WAVフレーズのみ再生できる。phrase="konnichiwa" のみ対応。
 * ガード停止時の発話（「まえが、ちかいです。とまります。」）はVoiceS3R側が
 * 自動再生するため、このツールから明示的に呼ぶ必要はない。 */
esp_err_t tool_speak_execute(const char *input_json, char *output, size_t output_size)
{
    cJSON *root = cJSON_Parse(input_json ? input_json : "{}");
    if (!root) {
        snprintf(output, output_size, "Error: invalid JSON");
        return ESP_ERR_INVALID_ARG;
    }
    cJSON *phrase_obj = cJSON_GetObjectItem(root, "phrase");
    const char *phrase = cJSON_IsString(phrase_obj) ? phrase_obj->valuestring : "konnichiwa";

    uint8_t phrase_id;
    if (strcmp(phrase, "konnichiwa") == 0) {
        phrase_id = 0;
    } else {
        snprintf(output, output_size,
                 "Error: unsupported phrase '%s'. Only 'konnichiwa' is available in this PoC.", phrase);
        cJSON_Delete(root);
        return ESP_ERR_INVALID_ARG;
    }
    cJSON_Delete(root);

    esp_err_t err = bridge_speak(phrase_id);
    if (err == ESP_OK) {
        snprintf(output, output_size, "Spoke phrase '%s'", phrase);
        ESP_LOGI(TAG, "Spoke phrase '%s'", phrase);
    } else {
        snprintf(output, output_size, "Error: speak failed (%s)", esp_err_to_name(err));
        ESP_LOGW(TAG, "bridge_speak failed: %s", esp_err_to_name(err));
    }
    return err;
}
