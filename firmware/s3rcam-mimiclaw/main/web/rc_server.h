#pragma once
// rc_server.h
// スマホ向けRCアプリ（/rc）のサーバ側。
//   - 操作用エンドポイント(/rcmd /rcstat /rcclaw /rc)を任意のhttpdに登録する
//   - HTTPSサーバ(443)を起動する。傾きセンサー(DeviceOrientation)はスマホブラウザが
//     セキュアコンテキスト(HTTPS)でしか提供しないため、傾き操作にはHTTPSが必須。

#include "esp_err.h"
#include "esp_http_server.h"

// 操作用エンドポイントを server に登録する（HTTP(80)・HTTPS(443)の両方で使う）
esp_err_t rc_register_handlers(httpd_handle_t server);

// HTTPSサーバを起動し、RCアプリ＋カメラ配信を載せる。
// 失敗しても他の機能に影響しない（RCのHTTP版は引き続き使える）ため、戻り値は参考情報。
esp_err_t rc_https_start(void);
