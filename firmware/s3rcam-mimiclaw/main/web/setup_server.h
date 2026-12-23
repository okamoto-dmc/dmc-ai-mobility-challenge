#pragma once
// setup_server.h
// 初期設定のあとから、AIキー・AIモデル・Telegramトークンを直すページ（HTTPSの /setup）。
//   - 持ち主がTelegramで /settings を送ったときだけ、10分間有効な使い捨てリンクを発行する。
//   - リンクの合言葉は # の後ろに置く（サーバのURLやログに残らない）。
//   - 保存済みの鍵やトークンは、ページにもAPIにも決して返さない。

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "esp_http_server.h"

// HTTPSサーバに登録する
esp_err_t setup_register_handlers(httpd_handle_t https_server);

// 新しいリンクを発行する（前のリンクは無効になる）。HTTPSサーバが動いていなければ false
bool setup_issue_link(char *url, size_t url_len);
