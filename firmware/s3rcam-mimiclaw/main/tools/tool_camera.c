#include "tool_camera.h"
#include "camera/camera_driver.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "mbedtls/base64.h"

static const char *TAG = "tool_camera";

esp_err_t tool_scan_area_execute(const char *input_json, char *output, size_t output_size)
{
    (void)input_json;
    if (!output || output_size < 64) return ESP_ERR_INVALID_ARG;
    output[0] = '\0';

    uint8_t *jpeg = NULL;
    size_t jpeg_len = 0;
    esp_err_t err = camera_driver_capture_jpeg(&jpeg, &jpeg_len);
    if (err != ESP_OK || !jpeg) {
        snprintf(output, output_size,
                 "Camera capture failed (err=0x%x). The robot's on-board camera "
                 "may not be initialized or wired correctly.", (unsigned)err);
        return ESP_OK;  /* return text result, don't break tool loop */
    }

    /* Base64-encode in PSRAM */
    size_t b64_cap = 4 * ((jpeg_len + 2) / 3) + 1;
    char *b64 = heap_caps_malloc(b64_cap, MALLOC_CAP_SPIRAM);
    if (!b64) {
        free(jpeg);
        snprintf(output, output_size, "Out of memory encoding camera frame.");
        return ESP_OK;
    }
    size_t b64_len = 0;
    int rc = mbedtls_base64_encode((unsigned char *)b64, b64_cap, &b64_len,
                                   jpeg, jpeg_len);
    free(jpeg);
    if (rc != 0) {
        free(b64);
        snprintf(output, output_size, "Base64 encode failed (rc=%d).", rc);
        return ESP_OK;
    }
    b64[b64_len] = '\0';

    /* The output buffer is fixed-size (TOOL_OUTPUT_SIZE = 8 KiB). A VGA JPEG
     * base64 typically ranges 30–120 KiB which won't fit. So we publish the
     * full base64 payload via a global slot that the agent_loop drains, and
     * write only the sigil + length into `output`. */
    extern void tool_camera_publish_pending(char *b64_owned, size_t b64_len);
    tool_camera_publish_pending(b64, b64_len);

    int n = snprintf(output, output_size,
                     TOOL_IMG_SIGIL_JPEG "%u",
                     (unsigned)b64_len);
    if (n < 0 || (size_t)n >= output_size) {
        output[output_size - 1] = '\0';
    }
    ESP_LOGI(TAG, "scan_area produced %u-byte base64 JPEG (sigil written)",
             (unsigned)b64_len);
    return ESP_OK;
}

/* --- Pending image slot ---
 * The tool produces a base64 string too large for the agent's fixed tool_output
 * buffer. We hold it in a single-slot global, owned/freed by agent_loop. */

static char *s_pending_b64 = NULL;
static size_t s_pending_len = 0;

void tool_camera_publish_pending(char *b64_owned, size_t b64_len)
{
    if (s_pending_b64) {
        ESP_LOGW(TAG, "Overwriting previous pending camera image");
        free(s_pending_b64);
    }
    s_pending_b64 = b64_owned;
    s_pending_len = b64_len;
}

char *tool_camera_take_pending(size_t *out_len)
{
    if (!s_pending_b64) {
        if (out_len) *out_len = 0;
        return NULL;
    }
    char *p = s_pending_b64;
    if (out_len) *out_len = s_pending_len;
    s_pending_b64 = NULL;
    s_pending_len = 0;
    return p;
}
