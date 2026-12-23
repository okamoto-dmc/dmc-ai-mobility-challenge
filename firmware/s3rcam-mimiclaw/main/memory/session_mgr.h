#pragma once

#include "esp_err.h"
#include <stddef.h>
#include <stdint.h>

/**
 * Initialize session manager.
 */
esp_err_t session_mgr_init(void);

/**
 * Append a message to a session file (JSONL format).
 * @param chat_id   Session identifier (e.g., "12345")
 * @param role      "user" or "assistant"
 * @param content   Message text
 */
esp_err_t session_append(const char *chat_id, const char *role, const char *content);

/**
 * Load session history as a JSON array string suitable for LLM messages.
 * Returns the last max_msgs messages as:
 * [{"role":"user","content":"..."},{"role":"assistant","content":"..."},...]
 *
 * @param chat_id   Session identifier
 * @param buf       Output buffer (caller allocates)
 * @param size      Buffer size
 * @param max_msgs  Maximum number of messages to return
 */
esp_err_t session_get_history_json(const char *chat_id, char *buf, size_t size, int max_msgs);

/**
 * 1往復分（ユーザーとAI）をまとめて保存する。
 * gen は、その往復を始める前に session_generation() で取った値。
 * 途中で session_clear() されていたら保存せず ESP_ERR_INVALID_STATE を返す
 * （AIの返事待ちの間に /reset しても、古い会話が書き戻されないように）。
 */
uint32_t session_generation(void);
esp_err_t session_append_turn(const char *chat_id, uint32_t gen,
                              const char *user, const char *assistant);

/**
 * Clear a session (delete the file).
 * @return ESP_OK / ESP_ERR_NOT_FOUND（履歴なし） / ESP_FAIL（消せなかった）
 */
esp_err_t session_clear(const char *chat_id);

/**
 * List all session files (prints to log).
 */
void session_list(void);
