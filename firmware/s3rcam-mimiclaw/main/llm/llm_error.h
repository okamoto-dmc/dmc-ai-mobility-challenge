#pragma once

/*
 * AIの呼び出しに失敗したとき、参加者に見せる日本語の説明を作る
 * （ESP-IDFに依存しない純粋なロジック。Mac上でテストできる）。
 */

#include <stddef.h>

typedef enum {
    LLM_FAIL_NONE = 0,
    LLM_FAIL_NO_KEY,       /* AIキーが未設定 */
    LLM_FAIL_CONNECT,      /* AIのサーバに接続できない */
    LLM_FAIL_TIMEOUT,      /* 時間切れ */
    LLM_FAIL_NO_MEM,       /* メモリ不足 */
    LLM_FAIL_HTTP,         /* サーバがエラーを返した（http_status と body を見る） */
    LLM_FAIL_PARSE,        /* 返事を読み取れない */
    LLM_FAIL_MAX_TOKENS,   /* 返事が長すぎて途中で切れ、本文が無い */
    LLM_FAIL_REFUSAL,      /* AIが回答を控えた */
    LLM_FAIL_EMPTY,        /* 本文の無い返事 */
    LLM_FAIL_TOO_MANY_STEPS, /* ツールの使用回数が上限に達した */
} llm_fail_t;

/*
 * 説明文を out に書く（必ずNUL終端。途中で切れてもUTF-8は壊さない）。
 *   body   サーバの応答本文。LLM_FAIL_HTTP 以外では無視。NULL可
 *   model  今のモデルID
 */
void llm_error_describe(llm_fail_t fail, int http_status, const char *body,
                        const char *model, char *out, size_t out_len);
