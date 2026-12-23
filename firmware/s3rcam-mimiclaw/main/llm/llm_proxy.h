#pragma once

#include "esp_err.h"
#include "cJSON.h"
#include <stddef.h>
#include <stdbool.h>

#include "mimi_config.h"
#include "llm/llm_error.h"

#define LLM_ERROR_TEXT_MAX 640

/**
 * Initialize the LLM proxy. Reads API key and model from build-time secrets, then NVS.
 */
esp_err_t llm_proxy_init(void);

/**
 * Save the LLM API key to NVS. Takes effect from the next request.
 */
esp_err_t llm_set_api_key(const char *api_key);

/**
 * Save the LLM provider to NVS. Only "anthropic" is supported (returns
 * ESP_ERR_NOT_SUPPORTED otherwise, unless built with MIMI_ENABLE_OPENAI=1).
 */
esp_err_t llm_set_provider(const char *provider);

/**
 * Save the model identifier to NVS. Takes effect from the next request.
 * Surrounding spaces and capital letters are corrected; returns
 * ESP_ERR_INVALID_ARG if it cannot be a Claude model ID.
 */
esp_err_t llm_set_model(const char *model);

/** Copy the model in use. */
void llm_get_model(char *buf, size_t buf_len);

/** True if an API key is set (the key itself is never exposed). */
bool llm_has_api_key(void);

/* ── Tool Use Support ──────────────────────────────────────────── */

typedef struct {
    char id[64];        /* "toolu_xxx" */
    char name[32];      /* "web_search" */
    char *input;        /* heap-allocated JSON string */
    size_t input_len;
} llm_tool_call_t;

typedef struct {
    char *text;                                  /* accumulated text blocks */
    size_t text_len;
    llm_tool_call_t calls[MIMI_MAX_TOOL_CALLS];
    int call_count;
    bool tool_use;                               /* stop_reason == "tool_use" */
    cJSON *content;                              /* Anthropic: content blocks as received (thinking included) */
    llm_fail_t fail;                             /* why there is no usable answer (NONE if fine) */
    char error_text[LLM_ERROR_TEXT_MAX];         /* explanation for the user when fail != NONE */
} llm_response_t;

void llm_response_free(llm_response_t *resp);

/**
 * Send a chat completion request with tools to the configured LLM API (non-streaming).
 *
 * @param system_prompt  System prompt string
 * @param messages       cJSON array of messages (caller owns)
 * @param tools_json     Pre-built JSON string of tools array, or NULL for no tools
 * @param resp           Output: structured response with text and tool calls
 * @return ESP_OK on success. On failure resp->fail and resp->error_text say why.
 */
esp_err_t llm_chat_tools(const char *system_prompt,
                         cJSON *messages,
                         const char *tools_json,
                         llm_response_t *resp);
