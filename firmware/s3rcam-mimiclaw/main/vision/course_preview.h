#pragma once
// course_preview.h — カメラによるコース先読み速度調整
//
// カメラ画像から前方のライン形状を解析し、直進なら加速・カーブ前なら減速の
// 速度スケール(%)を VoiceS3R の LFエンジンへ送る (CMD_LF_SPEED 0xF8)。
//
// 安全設計（いつでも「純粋ライントレース」へ戻る）:
//  - 解析の信頼度が低い(ライン不明)ときはスケール100%（＝現状制御と同一）
//  - VoiceS3R側は 800ms 更新が無ければ自動で100%へ復帰
//  - ダッシュボードのトグルでOFF → 即時100%送信＋解析停止
//  - 有効時でもライントレースOFF中は解析のみ（速度送信しない）

#include <stdbool.h>
#include "esp_err.h"

esp_err_t course_preview_start(void);          // タスク起動 (mimi.c から1回)
void course_preview_set_enabled(bool on);      // ダッシュボードのトグル
bool course_preview_get_enabled(void);
int  course_preview_get_scale(void);           // 直近の速度スケール% (telemetry表示用)
