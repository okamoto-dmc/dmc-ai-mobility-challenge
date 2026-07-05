#pragma once
#include "esp_err.h"
#include <stddef.h>

/* scan_area: Capture one frame from the on-board camera and return it as
 * a base64-encoded JPEG image, prefixed with the sigil "__IMG_B64_JPEG__:".
 * The agent_loop parses the sigil and rewrites the tool_result as an image
 * content block for the LLM (Claude Vision). */
esp_err_t tool_scan_area_execute(const char *input_json, char *output, size_t output_size);

/* Sigil used to mark image output. Keep in sync with agent_loop. */
#define TOOL_IMG_SIGIL_JPEG  "__IMG_B64_JPEG__:"

/* Take ownership of the most recent pending camera image (NULL if none).
 * Caller must free() the returned pointer. Sets *out_len if non-NULL. */
char *tool_camera_take_pending(size_t *out_len);

/* Internal: publish a pending image. Called by tool_scan_area_execute only. */
void tool_camera_publish_pending(char *b64_owned, size_t b64_len);
