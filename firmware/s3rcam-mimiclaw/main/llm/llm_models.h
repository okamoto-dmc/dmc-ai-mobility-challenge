#pragma once

/*
 * 選べるAIモデルの一覧（ESP-IDFに依存しない純粋なロジック。Mac上でテストできる）。
 *
 * モデルを増やす・入れ替えるときは llm_models.c の表だけを直す。
 * 初期設定ページ・/setup ページ・Telegramの /model は、すべてこの表から作られる。
 */

#include <stdbool.h>
#include <stddef.h>

#define LLM_MODEL_ID_MAX 64

typedef struct {
    const char *id;      /* APIに送るモデルID（必ず小文字） */
    const char *name;    /* 表示名 */
    const char *note;    /* 選ぶときの目安 */
} llm_model_info_t;

/* 一覧。先頭が標準のモデル。 */
const llm_model_info_t *llm_models_list(size_t *count);

/* 一覧にあるモデルなら true */
bool llm_model_is_listed(const char *id);

/*
 * 入力されたモデル名を整える: 前後の空白を除き、小文字にする。
 * "claude-" で始まり、英小文字・数字・'-'・'.' だけなら true（outに結果）。
 * 一覧に無い名前も、形が正しければ受け付ける（シリアルから新しいモデルを試せるように）。
 */
bool llm_model_normalize(const char *in, char *out, size_t out_len);

/*
 * Telegramの /model の引数を読む。"2"、全角の"２"、モデルID のどれでもよい。
 * 一覧にあるモデルのIDを返す。分からなければ NULL。
 */
const char *llm_model_pick(const char *arg);
