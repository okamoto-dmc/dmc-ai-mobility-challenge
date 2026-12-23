#include "llm/llm_error.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "cJSON.h"

#define HEAD "⚠️ AIから返事をもらえませんでした。\n"

/* out の末尾が文字の途中で切れていたら、その文字を取り除く */
static void trim_utf8(char *s)
{
    size_t n = strlen(s);
    size_t i = n;
    while (i > 0 && ((unsigned char)s[i - 1] & 0xC0) == 0x80) i--;
    if (i == 0) return;
    unsigned char lead = (unsigned char)s[i - 1];
    size_t need = lead < 0x80 ? 1 : (lead & 0xE0) == 0xC0 ? 2 : (lead & 0xF0) == 0xE0 ? 3 : 4;
    if (n - (i - 1) < need) s[i - 1] = '\0';
}

static const char *str_of(cJSON *obj, const char *key)
{
    cJSON *it = cJSON_GetObjectItem(obj, key);
    return cJSON_IsString(it) ? it->valuestring : "";
}

static bool has(const char *s, const char *word)
{
    return strstr(s, word) != NULL;
}

void llm_error_describe(llm_fail_t fail, int http_status, const char *body,
                        const char *model, char *out, size_t out_len)
{
    if (!out || out_len == 0) return;
    out[0] = '\0';
    if (!model) model = "";

    const char *text = NULL;
    switch (fail) {
    case LLM_FAIL_NO_KEY:
        text = HEAD "理由: AIキーが入っていません。\n"
               "直し方: /settings と送り、届いたリンクからAIキーを入れてください。";
        break;
    case LLM_FAIL_CONNECT:
        text = HEAD "理由: AIのサーバに接続できませんでした。\n"
               "直し方: インターネットの調子を確かめ、1分ほど待ってからもう一度送ってください。";
        break;
    case LLM_FAIL_TIMEOUT:
        text = HEAD "理由: 返事に時間がかかりすぎました。\n"
               "直し方: 少し待ってから、もう一度送ってください。";
        break;
    case LLM_FAIL_NO_MEM:
        text = HEAD "理由: ロボットのメモリが足りなくなりました。\n"
               "直し方: ロボットの電源を入れ直してください。";
        break;
    case LLM_FAIL_PARSE:
        text = HEAD "理由: 返事を読み取れませんでした。\n"
               "直し方: もう一度送ってください。";
        break;
    case LLM_FAIL_MAX_TOKENS:
        text = HEAD "理由: 考える量が多すぎて、返事の前に上限に達しました。\n"
               "直し方: お願いを短く分けて、もう一度送ってください。";
        break;
    case LLM_FAIL_REFUSAL:
        text = "⚠️ AIがこのお願いへの回答を控えました。\n"
               "直し方: 言い方を変えて、もう一度送ってください。";
        break;
    case LLM_FAIL_TOO_MANY_STEPS:
        text = "⚠️ 手順が多すぎて、最後まで終わりませんでした（途中までは動いていることがあります）。\n"
               "直し方: お願いを短く分けて、もう一度送ってください。";
        break;
    case LLM_FAIL_HTTP:
        break;
    case LLM_FAIL_EMPTY:
    case LLM_FAIL_NONE:
    default:
        text = HEAD "理由: 返事の中身が空でした。\n"
               "直し方: もう一度送ってください。";
        break;
    }
    if (text) {
        snprintf(out, out_len, "%s", text);
        trim_utf8(out);
        return;
    }

    /* ── サーバがエラーを返した場合 ── */
    cJSON *root = body ? cJSON_Parse(body) : NULL;
    cJSON *err = cJSON_GetObjectItem(root, "error");
    const char *type = str_of(err, "type");
    const char *msg = str_of(err, "message");
    const char *code = str_of(cJSON_GetObjectItem(err, "details"), "error_code");

    const char *why = NULL, *fix = NULL;
    bool show_model = false, show_detail = false;

    if (http_status == 402 || strcmp(type, "billing_error") == 0 ||
        has(code, "credit") || has(msg, "credit balance")) {
        why = "AIの残高が足りません。";
        fix = "Claude Console（platform.claude.com）の Billing で残高を追加してください。";
    } else if (strcmp(code, "enforced_spend_limit_reached") == 0 || has(msg, "usage limits")) {
        why = "AIの利用額が、決めてある上限に達しました。";
        fix = "Claude Console（platform.claude.com）で上限を見直すか、上限が戻る日まで待ってください。";
    } else if (http_status == 401) {
        why = "AIキーが正しくないか、使えなくなっています。";
        fix = "/settings と送り、届いたリンクからAIキーを入れ直してください。";
    } else if (http_status == 403) {
        why = "このAIキーでは使えない設定になっています。";
        fix = "/model で別のモデルを選ぶか、Claude Console（platform.claude.com）でAIキーを作り直してください。";
        show_model = true;
    } else if (http_status == 404) {
        why = "AIのモデル名が正しくないか、もう使えないモデルです。";
        fix = "/model と送って、一覧から選び直してください。";
        show_model = true;
    } else if (http_status == 429) {
        why = "短い時間にたくさん使いすぎました。";
        fix = "1分ほど待ってから、もう一度送ってください。";
    } else if (http_status == 413) {
        why = "送る内容が大きすぎました。";
        fix = "写真を小さくするか、文章を短くしてください。";
    } else if (http_status == 504 || strcmp(type, "timeout_error") == 0) {
        why = "返事に時間がかかりすぎました。";
        fix = "少し待ってから、もう一度送ってください。";
    } else if (http_status >= 500) {
        why = "AIのサーバが混み合っているか、調子が悪いようです。";
        fix = "数分待ってから、もう一度送ってください。";
    } else {
        why = "AIがロボットからの送信内容を受け付けませんでした。";
        fix = "もう一度送ってください。続くときは、この画面を運営に見せてください。";
        show_model = true;
        show_detail = true;
    }

    int n = snprintf(out, out_len, HEAD "理由: %s\n", why);
    if (show_model && n > 0 && (size_t)n < out_len) {
        n += snprintf(out + n, out_len - n, "今のモデル: %s\n", model);
    }
    if (n > 0 && (size_t)n < out_len) {
        n += snprintf(out + n, out_len - n, "直し方: %s\n（番号 %d）", fix, http_status);
    }
    /* 英語の原文は、運営が原因を調べるためのもの。鍵らしい文字列を含むときは出さない。 */
    if (show_detail && msg[0] && !has(msg, "sk-ant") && n > 0 && (size_t)n < out_len) {
        snprintf(out + n, out_len - n, "\n詳細: %.160s", msg);
    }
    trim_utf8(out);
    cJSON_Delete(root);
}
