#pragma once

/*
 * AIを使わずにロボット自身が答えるTelegramコマンドの読み取り
 * （ESP-IDFに依存しない純粋なロジック。Mac上でテストできる）。
 * AIキーやモデル名が間違っていても動くように、AIより前で処理する。
 */

typedef enum {
    TG_CMD_NONE = 0,   /* コマンドではない → AIに渡す */
    TG_CMD_MODEL,      /* /model [番号|モデルID]、/model1 のような続け書きも可 */
    TG_CMD_SETTINGS,   /* /settings */
    TG_CMD_RESET,      /* /reset 会話の履歴を消す */
} tg_cmd_t;

/* arg には、コマンドの後ろの文字列（前の空白を除く。無ければ ""）を指すポインタが入る */
tg_cmd_t tg_cmd_parse(const char *text, const char **arg);
