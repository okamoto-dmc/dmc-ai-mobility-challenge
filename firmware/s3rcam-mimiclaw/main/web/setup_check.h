#pragma once
/*
 * 設定の入力チェックと、電源の入れ直し回数の判定
 * （ESP-IDFに依存しない純粋なロジック。Mac上でテストできる）。
 */
#include <stdbool.h>
#include <stdint.h>

/* 前後の空白・改行を取り除く（その場で書き換え） */
char *setup_trim(char *s);

/* 長さと中身が一致するか（かかる時間から中身を推測されない比べ方） */
bool setup_key_equal(const char *a, const char *b);

/* AnthropicのAPIキーの形か: "sk-ant-" で始まる英数字・'-'・'_'、320文字未満 */
bool setup_api_key_ok(const char *s);

/* Telegramのボットトークンの形か: 数字 ':' 英数字・'-'・'_' を30文字以上、全体128文字未満 */
bool setup_tg_token_ok(const char *s);

/*
 * 電源を素早く入れ直したら初期設定ページを開く。
 *   prev      前回までの「すぐ切られた」回数（長く動いたら0に戻っている）
 *   power_on  今回の起動が電源投入か（リセットボタンも含む）
 *   next      保存すべき新しい回数
 * 戻り値: true なら初期設定ページを開く（回数は0に戻る）
 */
#define SETUP_QUICK_BOOTS 3
bool setup_quick_boot(uint8_t prev, bool power_on, uint8_t *next);
