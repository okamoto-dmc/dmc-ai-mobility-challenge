#pragma once
// dashboard_server.h
// Port 80 — HTML ダッシュボード配信 + WebSocket テレメトリブロードキャスト

#include "esp_err.h"

// サーバ起動（WiFi接続後に呼ぶ）
esp_err_t dashboard_server_start(void);

// サーバ停止
void dashboard_server_stop(void);
