#include "tool_sensors.h"
#include "tool_robot.h"
#include "sensors/imu_mpu6886.h"

#include "esp_log.h"
#include "cJSON.h"

static const char *TAG = "tool_sensors";

/* B-3: ToF・ラインセンサ・バッテリー電圧・IMUを1回のツール呼び出しで集約取得する。
 * 個別ツール(将来のtool_tof等)を都度呼ぶより、エージェントのツール選択ミスを減らせる。 */
esp_err_t tool_read_sensors_execute(const char *input_json, char *output, size_t output_size)
{
    (void)input_json;

    uint16_t tof_mm = 0;
    esp_err_t tof_err = bridge_get_tof(&tof_mm);

    uint8_t line[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    esp_err_t line_err = bridge_get_line(line);

    uint16_t vbat_mv = 0;
    esp_err_t vbat_err = bridge_get_vbat(&vbat_mv);

    uint16_t chain_tof_mm = 0;
    esp_err_t chain_tof_err = bridge_get_chain_tof(&chain_tof_mm);

    imu_data_t imu = {0};
    bool imu_ok = imu_mpu6886_is_ready() && (imu_mpu6886_read(&imu) == ESP_OK);

    cJSON *root = cJSON_CreateObject();
    if (tof_err == ESP_OK) {
        cJSON_AddNumberToObject(root, "tof_mm", tof_mm);
    } else {
        cJSON_AddNullToObject(root, "tof_mm");
    }

    if (line_err == ESP_OK) {
        cJSON *line_arr = cJSON_CreateIntArray((const int[]){line[0], line[1], line[2], line[3]}, 4);
        cJSON_AddItemToObject(root, "line", line_arr);
    } else {
        cJSON_AddNullToObject(root, "line");
    }

    if (vbat_err == ESP_OK) {
        cJSON_AddNumberToObject(root, "vbat_mv", vbat_mv);
    } else {
        cJSON_AddNullToObject(root, "vbat_mv");
    }

    if (chain_tof_err == ESP_OK) {
        cJSON_AddNumberToObject(root, "chain_tof_mm", chain_tof_mm);
    } else {
        cJSON_AddNullToObject(root, "chain_tof_mm");
    }

    cJSON *imu_obj = cJSON_CreateObject();
    cJSON_AddBoolToObject(imu_obj, "ok", imu_ok);
    if (imu_ok) {
        cJSON_AddNumberToObject(imu_obj, "ax", imu.ax);
        cJSON_AddNumberToObject(imu_obj, "ay", imu.ay);
        cJSON_AddNumberToObject(imu_obj, "az", imu.az);
        cJSON_AddNumberToObject(imu_obj, "gx", imu.gx);
        cJSON_AddNumberToObject(imu_obj, "gy", imu.gy);
        cJSON_AddNumberToObject(imu_obj, "gz", imu.gz);
    }
    cJSON_AddItemToObject(root, "imu", imu_obj);

    char *json_str = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!json_str) {
        snprintf(output, output_size, "Error: failed to build sensor JSON");
        return ESP_FAIL;
    }
    snprintf(output, output_size, "%s", json_str);
    free(json_str);

    ESP_LOGI(TAG, "read_sensors: %s", output);
    return ESP_OK;
}
