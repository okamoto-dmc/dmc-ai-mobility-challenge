#include "llm/llm_models.h"
#include "mimi_config.h"

#include <ctype.h>
#include <string.h>

/* 料金の目安は、2026-12-20時点の公開価格（100万トークンあたりの入力/出力）の比較:
 *   Haiku 5.5 $0.10/$0.50、Sonnet 5.5 $2/$10、Opus 5.5 $4/$20 */
static const llm_model_info_t s_models[] = {
    { MIMI_LLM_DEFAULT_MODEL, "Haiku 5.5",  "速い・いちばん安い（おすすめ）" },
    { "claude-sonnet-5-5",    "Sonnet 5.5", "よく考える・料金はHaikuの約20倍" },
    { "claude-opus-5-5",      "Opus 5.5",   "さらに高性能・料金はHaikuの約40倍" },
};
#define MODEL_COUNT (sizeof(s_models) / sizeof(s_models[0]))

const llm_model_info_t *llm_models_list(size_t *count)
{
    if (count) *count = MODEL_COUNT;
    return s_models;
}

bool llm_model_is_listed(const char *id)
{
    if (!id) return false;
    for (size_t i = 0; i < MODEL_COUNT; i++) {
        if (strcmp(id, s_models[i].id) == 0) return true;
    }
    return false;
}

bool llm_model_normalize(const char *in, char *out, size_t out_len)
{
    if (!out || out_len == 0) return false;
    out[0] = '\0';
    if (!in) return false;

    while (*in && isspace((unsigned char)*in)) in++;
    size_t n = strlen(in);
    while (n > 0 && isspace((unsigned char)in[n - 1])) n--;
    if (n == 0 || n >= out_len || n >= LLM_MODEL_ID_MAX) return false;

    for (size_t i = 0; i < n; i++) {
        unsigned char c = (unsigned char)in[i];
        if (c >= 'A' && c <= 'Z') c = (unsigned char)(c - 'A' + 'a');
        if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-' || c == '.')) {
            out[0] = '\0';
            return false;
        }
        out[i] = (char)c;
    }
    out[n] = '\0';
    if (strncmp(out, "claude-", 7) != 0 || out[7] == '\0') {
        out[0] = '\0';
        return false;
    }
    return true;
}

const char *llm_model_pick(const char *arg)
{
    if (!arg) return NULL;
    while (*arg && isspace((unsigned char)*arg)) arg++;
    size_t n = strlen(arg);
    while (n > 0 && isspace((unsigned char)arg[n - 1])) n--;

    int num = -1;
    if (n == 1 && arg[0] >= '0' && arg[0] <= '9') {
        num = arg[0] - '0';
    } else if (n == 3 && (unsigned char)arg[0] == 0xEF && (unsigned char)arg[1] == 0xBC &&
               (unsigned char)arg[2] >= 0x90 && (unsigned char)arg[2] <= 0x99) {
        num = (unsigned char)arg[2] - 0x90;      /* 全角数字 ０〜９ */
    }
    if (num >= 0) {
        return (num >= 1 && num <= (int)MODEL_COUNT) ? s_models[num - 1].id : NULL;
    }

    char id[LLM_MODEL_ID_MAX];
    if (!llm_model_normalize(arg, id, sizeof(id))) return NULL;
    for (size_t i = 0; i < MODEL_COUNT; i++) {
        if (strcmp(id, s_models[i].id) == 0) return s_models[i].id;
    }
    return NULL;
}
