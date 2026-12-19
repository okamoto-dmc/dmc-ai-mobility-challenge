#pragma once

#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * Initialize the Telegram bot.
 */
esp_err_t telegram_bot_init(void);

/**
 * Start the Telegram polling task (long polling on Core 0).
 */
esp_err_t telegram_bot_start(void);

/**
 * Send a text message to a Telegram chat.
 * Automatically splits messages longer than 4096 chars.
 * @param chat_id  Telegram chat ID (numeric string)
 * @param text     Message text (supports Markdown)
 */
esp_err_t telegram_send_message(const char *chat_id, const char *text);

/**
 * Save the Telegram bot token to NVS.
 */
esp_err_t telegram_set_token(const char *token);

/**
 * Send a JPEG photo to a Telegram chat via multipart/form-data upload.
 * @param chat_id   Numeric chat id
 * @param jpeg_buf  JPEG bytes
 * @param jpeg_len  Length of JPEG
 * @param caption   Optional caption text (NULL or "" for no caption)
 */
esp_err_t telegram_send_photo(const char *chat_id,
                              const uint8_t *jpeg_buf, size_t jpeg_len,
                              const char *caption);


/**
 * Forget the Telegram owner (NVS + memory). The next private chat that sends
 * /start becomes the new owner.
 */
esp_err_t telegram_owner_reset(void);

/**
 * Copy the owner's chat id into buf. Returns false (buf = "") if unclaimed.
 */
bool telegram_get_owner(char *buf, size_t buf_len);
