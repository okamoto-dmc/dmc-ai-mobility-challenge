#pragma once
/* 映像の送信間隔の自動調整（ESP-IDF非依存。PC上で単体テストできる）。
 *
 * 1家庭で2〜4台を同時に動かすと、各ロボットの映像が同じ2.4GHzを取り合い、
 * 操縦の指令(/rcmd)まで遅れて自動停止(350ms)が頻発しうる。
 * 送信が詰まり始めたら映像のほうを間引き、空いたら元のFPSへ少しずつ戻す。 */
#include <stdint.h>

#define STREAM_PACE_MAX_US   100000   /* 間引いても10fpsは保つ */
#define STREAM_PACE_SLOW_US   30000   /* 1枚の送信がこれより長い=混雑 */
#define STREAM_PACE_FAST_US   15000   /* これより短い=余裕あり(良好時の実測は1〜14ms) */
#define STREAM_PACE_STEP_US     500   /* 1枚ごとに戻す量 */

static inline int32_t stream_pace_next(int32_t interval_us, uint32_t send_us, int32_t min_us)
{
    if (send_us > STREAM_PACE_SLOW_US)      interval_us += interval_us / 4;
    else if (send_us < STREAM_PACE_FAST_US) interval_us -= STREAM_PACE_STEP_US;
    if (interval_us > STREAM_PACE_MAX_US) interval_us = STREAM_PACE_MAX_US;
    if (interval_us < min_us)             interval_us = min_us;
    return interval_us;
}
