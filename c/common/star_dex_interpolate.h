/**
 * @file star_dex_interpolate.h
 * @brief 时间/速度插值辅助
 *
 * star_dex 只提供单点 sdex_set_joint_state。本文件在示例层把两点之间的运动拆成
 * 若干步，按周期下发，实现按时间或按速度的平滑移动。
 */

#ifndef SDEX_EXAMPLE_INTERPOLATE_H
#define SDEX_EXAMPLE_INTERPOLATE_H

#include "star_dex_common.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

struct MoveResult {
    sdex_status status = success;
    int steps = 0;
};

/**
 * @brief 从 from 线性移动到 to（均为 0~1000 归一化位置）
 *
 * @param duration_ms 总时长（毫秒），<=0 时按 20ms 单步
 * @param period_ms   下发周期（毫秒），<=0 时使用 20ms
 */
inline MoveResult move_positions(const DeviceContext& ctx,
                                 const float* from,
                                 const float* to,
                                 size_t count,
                                 int duration_ms,
                                 int period_ms = 20) {
    MoveResult result;
    if (from == nullptr || to == nullptr || count == 0) {
        result.status = invalid_input_argument;
        return result;
    }

    const size_t n = std::min(count, ctx.joint_count);
    if (period_ms <= 0) {
        period_ms = 20;
    }
    if (duration_ms <= 0) {
        duration_ms = period_ms;
    }
    const int steps = std::max(1, duration_ms / period_ms);

    float current[SDEX_MAX_JOINTS]{};
    for (int step = 1; step <= steps; ++step) {
        if (is_interrupted()) {
            return result;
        }
        const float t = static_cast<float>(step) / static_cast<float>(steps);
        for (size_t j = 0; j < n; ++j) {
            current[j] = from[j] + (to[j] - from[j]) * t;
        }
        result.status = set_positions_normalized(ctx, current, n);
        result.steps = step;
        if (result.status != success) {
            return result;
        }
        if (step < steps) {
            interruptible_sleep_ms(period_ms);
        }
    }
    return result;
}

/**
 * @brief 按速度（归一化位置值/秒）把单关节从 from 移动到 to
 */
inline MoveResult move_position_with_speed(const DeviceContext& ctx,
                                           const float* from,
                                           const float* to,
                                           size_t count,
                                           float speed_per_sec,
                                           int period_ms = 20) {
    MoveResult result;
    if (from == nullptr || to == nullptr || count == 0) {
        result.status = invalid_input_argument;
        return result;
    }
    if (speed_per_sec <= 0.0f) {
        result.status = invalid_parameter;
        return result;
    }
    float max_delta = 0.0f;
    for (size_t j = 0; j < std::min(count, ctx.joint_count); ++j) {
        max_delta = std::max(max_delta, std::fabs(to[j] - from[j]));
    }
    const int duration_ms =
        static_cast<int>(std::ceil(max_delta / speed_per_sec * 1000.0f));
    return move_positions(ctx, from, to, count, duration_ms, period_ms);
}

#endif  // SDEX_EXAMPLE_INTERPOLATE_H
