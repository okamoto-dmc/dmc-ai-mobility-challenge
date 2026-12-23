#pragma once
// cam_stream_server.h
// Port 81 — MJPEG カメラストリーム専用サーバ
// カメラの帯域は大きいため、テレメトリ通信（port 80）と分離している

#include <stdbool.h>
#include "esp_err.h"
#include "esp_http_server.h"

// サーバ起動（camera_driver_init() 完了後に呼ぶ）
esp_err_t cam_stream_server_start(void);

// サーバ停止
void cam_stream_server_stop(void);

// 直近のMJPEGストリームFPS（ダッシュボード表示用、ストリーム未接続時は0）
float cam_stream_get_fps(void);

// MJPEGストリームが現在アクティブか（カメラdeinitの可否判断用）
bool cam_stream_is_active(void);

// HTTPSサーバ（RCアプリ用）に /stream を非同期版で登録する。
// 非同期なので、配信中も同じサーバ上の制御リクエストが処理され続ける。
esp_err_t cam_stream_register_https(httpd_handle_t server);
