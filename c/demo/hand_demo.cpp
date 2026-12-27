/**
 * @file hand_demo.cpp
 * @brief 灵巧手综合控制示例（位置/插值/手势/信息/力觉/交互/双手）
 *
 * 说明：
 * - 通过 hand_side_t + sdex_dof 适配 star_dex_l（7 关节，位置值 0~1000）和
 *   star_dex_p（多关节，角度单位“度”），无硬件型号分支与 slave_id 参数。
 * - 速度/力/角度控制统一由 sdex_set_joint_state 表达
 *   （P 支持角度/力/角速度；L 的 CANFD/RS485 后端实际只下发位置值）。
 * - 动作序列由 sdex_play_gesture(name, period_ms) 播放。
 * - 无对应能力的接口（PWM、每指单位模式、turbo、自动校准开关等）打印 [N/A]。
 */

#include "star_dex_common.h"
#include "star_dex_interpolate.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

constexpr int kMaxDemos = 8;

float closed_normalized(const DeviceContext& ctx) {
    // star_dex_l 位置值 0~1000；star_dex_p 以 90° 作为归一化上限，取 70° 留余量
    return ctx.is_star_dex_l ? 1000.0f : 700.0f;
}

void print_usage(const char* prog_name) {
    print_common_usage(prog_name);
    std::printf("\nDemo IDs:\n");
    std::printf("    1 - Basic position control\n");
    std::printf("    2 - Speed / force control（star_dex 统一关节状态接口）\n");
    std::printf("    3 - Advanced control（时间/速度插值）\n");
    std::printf("    4 - Action sequences（yaml 手势）\n");
    std::printf("    5 - Device info & parameters\n");
    std::printf("    6 - Force / tactile sensors\n");
    std::printf("    7 - Interactive loop\n");
    std::printf("    8 - Dual hand control\n");
    std::printf("    0 - Run all demos (default)\n");
}

void print_status(const char* what, sdex_status st) {
    if (st == success) {
        std::printf("  %-28s OK\n", what);
    } else if (st == not_implemented) {
        std::printf("  %-28s [N/A] (%s)\n", what, status_name(st));
    } else {
        std::printf("  %-28s FAIL %d (%s)\n", what,
                    static_cast<int>(st), status_name(st));
    }
}

bool read_current_normalized(const DeviceContext& ctx, float* out, size_t count) {
    float raw[SDEX_MAX_ANGLES]{};
    size_t n = 0;
    if (read_positions(ctx, raw, SDEX_MAX_ANGLES, &n) != success) {
        return false;
    }
    for (size_t i = 0; i < count && i < n; ++i) {
        out[i] = to_normalized_position(ctx, raw[i]);
    }
    return true;
}

void move_single_joint(const DeviceContext& ctx, size_t joint, float normalized,
                       int duration_ms) {
    if (joint >= ctx.joint_count) {
        std::printf("  joint %zu out of range (0..%zu)\n", joint, ctx.joint_count - 1);
        return;
    }
    float current[SDEX_MAX_JOINTS]{};
    if (!read_current_normalized(ctx, current, ctx.joint_count)) {
        std::memset(current, 0, sizeof(current));
    }
    float target[SDEX_MAX_JOINTS]{};
    std::memcpy(target, current, sizeof(current));
    target[joint] = normalized;

    const MoveResult res =
        move_positions(ctx, current, target, ctx.joint_count, duration_ms);
    std::printf("  move joint %zu -> %.0f: %s, steps=%d\n",
                joint, normalized, status_name(res.status), res.steps);
}

void print_feedback(const DeviceContext& ctx) {
    const size_t n = ctx.joint_count;

    float positions[SDEX_MAX_ANGLES]{};
    size_t position_count = 0;
    const sdex_status st_pos =
        read_positions(ctx, positions, SDEX_MAX_ANGLES, &position_count);
    if (st_pos == success) {
        std::printf("  positions (%s): ", position_unit_name(ctx));
        for (size_t i = 0; i < position_count && i < ctx.angle_count; ++i) {
            std::printf("%.1f ", positions[i]);
        }
        std::printf("\n");
    } else {
        std::printf("  positions: %d (%s)\n", static_cast<int>(st_pos), status_name(st_pos));
    }

    float velocities[SDEX_MAX_ANGLES]{};
    sdex_status st = sdex_get_angle_velocities(ctx.side, velocities, SDEX_MAX_ANGLES);
    if (st == success) {
        std::printf("  velocities: ");
        for (size_t i = 0; i < ctx.angle_count; ++i) {
            std::printf("%.1f ", velocities[i]);
        }
        std::printf("\n");
    } else {
        std::printf("  velocities: [N/A] %d (%s)\n", static_cast<int>(st), status_name(st));
    }

    float torques[SDEX_MAX_JOINTS]{};
    st = sdex_get_joint_torques(ctx.side, torques, n);
    if (st == success) {
        std::printf("  torques(N): ");
        for (size_t i = 0; i < n; ++i) {
            std::printf("%.3f ", torques[i]);
        }
        std::printf("\n");
    } else {
        std::printf("  torques: [N/A] %d (%s)\n", static_cast<int>(st), status_name(st));
    }

    float currents[SDEX_MAX_JOINTS]{};
    st = sdex_get_motor_currents(ctx.side, currents, n);
    if (st == success) {
        std::printf("  currents(mA): ");
        for (size_t i = 0; i < n; ++i) {
            std::printf("%.1f ", currents[i]);
        }
        std::printf("\n");
    } else {
        std::printf("  currents: [N/A] %d (%s)\n", static_cast<int>(st), status_name(st));
    }

    float temperatures[SDEX_MAX_JOINTS]{};
    st = sdex_get_temperature(ctx.side, temperatures, n);
    if (st == success) {
        std::printf("  temperature(C): ");
        for (size_t i = 0; i < n; ++i) {
            std::printf("%.1f ", temperatures[i]);
        }
        std::printf("\n");
    } else {
        std::printf("  temperature: [N/A] %d (%s)\n", static_cast<int>(st), status_name(st));
    }

    health_status_t health[SDEX_MAX_JOINTS]{};
    st = sdex_get_joints_status(ctx.side, health, n);
    if (st == success) {
        std::printf("  joint_health: ");
        for (size_t i = 0; i < n; ++i) {
            std::printf("%d ", static_cast<int>(health[i]));
        }
        std::printf("\n");
    } else {
        std::printf("  joint_health: [N/A] %d (%s)\n", static_cast<int>(st), status_name(st));
    }
}

// ---------------------------------------------------------------------------
// Demo 1: 位置控制
// ---------------------------------------------------------------------------
void demo_basic_position(const DeviceContext& ctx) {
    std::printf("\n=== Demo 1: Basic Position Control ===\n");

    std::printf("Opening all joints...\n");
    const sdex_status st_open = set_all_positions_normalized(ctx, 0.0f);
    print_status("open all", st_open);
    interruptible_sleep_ms(800);

    std::printf("Closing all joints (normalized %.0f)...\n", closed_normalized(ctx));
    const sdex_status st_close = set_all_positions_normalized(ctx, closed_normalized(ctx));
    print_status("close all", st_close);
    interruptible_sleep_ms(800);

    const size_t joint = ctx.joint_count > 1 ? 1 : 0;
    std::printf("Closing single joint %zu...\n", joint);
    move_single_joint(ctx, joint, closed_normalized(ctx), 500);
    interruptible_sleep_ms(300);

    std::printf("Opening single joint %zu...\n", joint);
    move_single_joint(ctx, joint, 0.0f, 500);
    interruptible_sleep_ms(300);

    std::printf("Opening all joints...\n");
    print_status("open all", set_all_positions_normalized(ctx, 0.0f));
    interruptible_sleep_ms(400);

    std::printf("\nFinal feedback:\n");
    print_feedback(ctx);
}

// ---------------------------------------------------------------------------
// Demo 2: 速度/力控制
// ---------------------------------------------------------------------------
void demo_speed_current(const DeviceContext& ctx) {
    std::printf("\n=== Demo 2: Speed / Force Control ===\n");

    print_status("open all", set_all_positions_normalized(ctx, 0.0f));
    interruptible_sleep_ms(600);

    std::printf("Speed-style motion (linear interpolation, 500 norm/s)...\n");
    float current[SDEX_MAX_JOINTS]{};
    if (!read_current_normalized(ctx, current, ctx.joint_count)) {
        std::memset(current, 0, sizeof(current));
    }
    float target[SDEX_MAX_JOINTS]{};
    for (size_t i = 0; i < ctx.joint_count; ++i) {
        target[i] = closed_normalized(ctx) * 0.5f;
    }
    const MoveResult res =
        move_position_with_speed(ctx, current, target, ctx.joint_count, 500.0f);
    std::printf("  speed move: %s, steps=%d\n", status_name(res.status), res.steps);
    interruptible_sleep_ms(300);

    std::printf("Direct joint_state targets (angle + force + angular_velocity)...\n");
    joint_state_t states[SDEX_MAX_JOINTS]{};
    const float scale = max_position_value(ctx) / 1000.0f;
    for (size_t i = 0; i < ctx.joint_count; ++i) {
        states[i].angle = target[i] * scale;
        states[i].force = 0.05f;               // N·m（仅 star_dex_p 下发）
        states[i].angular_velocity = 10.0f;    // deg/s（仅 star_dex_p 下发）
    }
    const uint64_t motion_id = sdex_get_motion_id(ctx.side) + 1;
    const sdex_status st =
        sdex_set_joint_state(ctx.side, motion_id, states, ctx.joint_count);
    print_status("set_joint_state", st);
    if (ctx.is_star_dex_l) {
        std::printf("  [说明] star_dex_l 的 CANFD/RS485 后端只下发 angle 位置值，"
                    "force/angular_velocity 被忽略。\n");
    }
    interruptible_sleep_ms(500);

    std::printf("Open all joints...\n");
    print_status("open all", set_all_positions_normalized(ctx, 0.0f));
    interruptible_sleep_ms(400);

    std::printf("\n[接口说明]\n");
    std::printf("  逐指 PWM / 电流指令      : [N/A] star_dex 无对应接口，"
                "力/速度通过 sdex_set_joint_state 表达\n");
    std::printf("  每指单位模式 / turbo     : [N/A] star_dex 无对应接口\n");
}

// ---------------------------------------------------------------------------
// Demo 3: 高级控制（时间/速度插值）
// ---------------------------------------------------------------------------
void demo_advanced_control(const DeviceContext& ctx) {
    std::printf("\n=== Demo 3: Advanced Control (position + duration/speed) ===\n");

    float current[SDEX_MAX_JOINTS]{};
    if (!read_current_normalized(ctx, current, ctx.joint_count)) {
        std::memset(current, 0, sizeof(current));
    }

    float target[SDEX_MAX_JOINTS]{};
    for (size_t i = 0; i < ctx.joint_count; ++i) {
        target[i] = (i % 2 == 0) ? closed_normalized(ctx) * 0.5f : 0.0f;
    }

    std::printf("Position with duration (1000ms)...\n");
    MoveResult res = move_positions(ctx, current, target, ctx.joint_count, 1000);
    std::printf("  duration move: %s, steps=%d\n", status_name(res.status), res.steps);
    interruptible_sleep_ms(300);

    std::printf("Position with speed (500 norm/s)...\n");
    float back[SDEX_MAX_JOINTS]{};
    res = move_position_with_speed(ctx, target, back, ctx.joint_count, 500.0f);
    std::printf("  speed move: %s, steps=%d\n", status_name(res.status), res.steps);
    interruptible_sleep_ms(300);

    std::printf("motion_id semantics: 每次 sdex_set_joint_state 递增 1，"
                "当前 motion_id=%llu\n",
                static_cast<unsigned long long>(sdex_get_motion_id(ctx.side)));
    print_feedback(ctx);
}

// ---------------------------------------------------------------------------
// Demo 4: 手势序列
// ---------------------------------------------------------------------------
void demo_action_sequences(const DeviceContext& ctx) {
    std::printf("\n=== Demo 4: Gesture Sequences ===\n");
    std::printf("sdex_play_gesture 读取 <product>.yaml 的 gesture 段（仅 mode=position）。\n");

    const char* gestures[] = {"open", "ok", "fist", "victory", "finger_dance", "num_dance"};
    for (const char* name : gestures) {
        if (is_interrupted()) {
            break;
        }

        int period_ms = 0;
        float angles[SDEX_MAX_JOINTS * 64]{};
        size_t steps = 0;
        size_t joints = 0;
        const sdex_status read_st =
            sdex_get_gesture_position(ctx.side, name, &period_ms, angles,
                                      static_cast<size_t>(64), &steps, &joints);
        if (read_st != success) {
            std::printf("  %-14s: %s (%d) - 当前产品 yaml 未配置或非纯位置手势\n",
                        name, status_name(read_st), static_cast<int>(read_st));
            continue;
        }
        std::printf("  %-14s: %zu steps x %zu joints, period=%dms -> playing...\n",
                    name, steps, joints, period_ms);
        const sdex_status play_st = sdex_play_gesture(ctx.side, name, 0);
        if (play_st != success) {
            std::printf("    play failed: %d (%s)\n",
                        static_cast<int>(play_st), status_name(play_st));
        }
        interruptible_sleep_ms(300);
    }

    std::printf("Open all joints...\n");
    print_status("open all", set_all_positions_normalized(ctx, 0.0f));
}

// ---------------------------------------------------------------------------
// Demo 5: 配置与参数信息
// ---------------------------------------------------------------------------
void demo_device_info(const DeviceContext& ctx) {
    std::printf("\n=== Demo 5: Device Info & Parameters ===\n");

    print_device_info(ctx, true);

    const size_t n = ctx.joint_count;
    int16_t max_currents[SDEX_MAX_JOINTS]{};
    sdex_status st = sdex_get_max_currents(ctx.side, max_currents, n);
    if (st == success) {
        std::printf("  max_currents: ");
        for (size_t i = 0; i < n; ++i) {
            std::printf("%d ", max_currents[i]);
        }
        std::printf("\n");
    } else {
        std::printf("  max_currents: [N/A] %d (%s)\n", static_cast<int>(st), status_name(st));
    }

    uint16_t acceleration[SDEX_MAX_JOINTS]{};
    st = sdex_get_acceleration(ctx.side, acceleration, n);
    if (st == success) {
        std::printf("  acceleration: ");
        for (size_t i = 0; i < n; ++i) {
            std::printf("%u ", acceleration[i]);
        }
        std::printf("\n");
    } else {
        std::printf("  acceleration: [N/A] %d (%s)\n", static_cast<int>(st), status_name(st));
    }

    int16_t payload[SDEX_MAX_JOINTS]{};
    st = sdex_get_payload(ctx.side, payload, n);
    if (st == success) {
        std::printf("  payload: ");
        for (size_t i = 0; i < n; ++i) {
            std::printf("%d ", payload[i]);
        }
        std::printf("\n");
    } else {
        std::printf("  payload: [N/A] %d (%s)\n", static_cast<int>(st), status_name(st));
    }

    uint16_t voltage[SDEX_MAX_JOINTS]{};
    st = sdex_get_voltage(ctx.side, voltage, n);
    if (st == success) {
        std::printf("  voltage: ");
        for (size_t i = 0; i < n; ++i) {
            std::printf("%u ", voltage[i]);
        }
        std::printf("\n");
    } else {
        std::printf("  voltage: [N/A] %d (%s)\n", static_cast<int>(st), status_name(st));
    }

    uint16_t motor_state[SDEX_MAX_JOINTS]{};
    st = sdex_get_motors_state(ctx.side, motor_state, n);
    if (st == success) {
        std::printf("  motors_state: ");
        for (size_t i = 0; i < n; ++i) {
            std::printf("%u ", motor_state[i]);
        }
        std::printf("\n");
    } else {
        std::printf("  motors_state: [N/A] %d (%s)\n", static_cast<int>(st), status_name(st));
    }

    can_config_t can_cfg{};
    st = sdex_get_can_config(ctx.side, &can_cfg);
    if (st == success) {
        std::printf("  can_config: bitrate=%u dbitrate=%u fd=%d\n",
                    can_cfg.bitrate, can_cfg.dbitrate, can_cfg.enable_fd ? 1 : 0);
    } else {
        std::printf("  can_config: [N/A] %d (%s)\n", static_cast<int>(st), status_name(st));
    }

    std::printf("  [N/A] 每指 max/min position、max speed、protected current、"
                "auto calibration 无对应读取接口；\n"
                "        star_dex 提供 sdex_get_max_currents / acceleration / payload / voltage / "
                "motors_state 与 sdex_set_limit_position。\n");
}

// ---------------------------------------------------------------------------
// Demo 6: 力觉/触觉
// ---------------------------------------------------------------------------
void demo_touch_sensor(const DeviceContext& ctx) {
    std::printf("\n=== Demo 6: Force / Tactile Sensors ===\n");

    if (ctx.tactile_count == 0) {
        std::printf("  [N/A] 当前产品未配置触觉传感器\n");
        return;
    }

    force6d_t forces[SDEX_MAX_TACTILES]{};
    const sdex_status st =
        sdex_get_forced(ctx.side, forces, SDEX_MAX_TACTILES);
    if (st == success) {
        std::printf("  forces (sensor 0..%zu):\n", ctx.tactile_count - 1);
        for (size_t i = 0; i < ctx.tactile_count; ++i) {
            std::printf("    [%zu] Fx=%.3f Fy=%.3f Fz=%.3f Mx=%.3f My=%.3f Mz=%.3f\n",
                        i, forces[i].Fx, forces[i].Fy, forces[i].Fz,
                        forces[i].Mx, forces[i].My, forces[i].Mz);
        }
    } else {
        std::printf("  sdex_get_forced: [N/A] %d (%s)\n",
                    static_cast<int>(st), status_name(st));
    }

    sensor_status_pdo_t sensor_status{};
    sdex_status status_st = sdex_get_sensor_status(ctx.side, &sensor_status);
    if (status_st == success) {
        std::printf("  sensor_status: offline=0x%016llX crc_error=0x%016llX\n",
                    static_cast<unsigned long long>(sensor_status.offline),
                    static_cast<unsigned long long>(sensor_status.crc_error));
    } else {
        std::printf("  sensor_status: [N/A] %d (%s)\n",
                    static_cast<int>(status_st), status_name(status_st));
    }

    uint32_t proximities[SDEX_MAX_PROXIMITIES]{};
    status_st = sdex_get_proximities(ctx.side, proximities, SDEX_MAX_PROXIMITIES);
    if (status_st == success) {
        std::printf("  proximities: ");
        for (size_t i = 0; i < SDEX_MAX_PROXIMITIES; ++i) {
            std::printf("%u ", proximities[i]);
        }
        std::printf("\n");
    } else {
        std::printf("  proximities: [N/A] %d (%s)\n",
                    static_cast<int>(status_st), status_name(status_st));
    }

    sensor_profile_model_info_t model{};
    status_st = sdex_get_sensor_model_info(ctx.side, &model);
    if (status_st == success) {
        std::printf("  sensor_model: magic=0x%08X schema=%u.%u total_size=%u groups=%u\n",
                    model.magic, model.schema_major, model.schema_minor,
                    model.total_size, model.group_count);
    } else {
        std::printf("  sensor_model: [N/A] %d (%s)\n",
                    static_cast<int>(status_st), status_name(status_st));
    }

    uint8_t meta[32]{};
    uint8_t data[256]{};
    status_st = sdex_get_sensor_frame_pdo(ctx.side, meta, data);
    if (status_st == success) {
        std::printf("  frame_pdo: meta[0..7]=");
        for (size_t i = 0; i < 8; ++i) {
            std::printf("%02X ", meta[i]);
        }
        std::printf("data[0..7]=");
        for (size_t i = 0; i < 8; ++i) {
            std::printf("%02X ", data[i]);
        }
        std::printf("\n");
    } else {
        std::printf("  frame_pdo: [N/A] %d (%s)\n",
                    static_cast<int>(status_st), status_name(status_st));
    }

    std::printf("  [说明] 电容触摸/压力阵列/3D 阵列与 star_dex 的六维力/原始帧"
                "不是同一传感器模型，本示例仅演示六维力与原始帧接口。\n");
}

// ---------------------------------------------------------------------------
// Demo 7: 交互环
// ---------------------------------------------------------------------------
void demo_interactive_loop(const DeviceContext& ctx) {
    std::printf("\n=== Demo 7: Interactive Loop ===\n");
    std::printf("输入格式：\n");
    std::printf("  j <index> <value>   设置单个关节（value 0~1000 归一化位置）\n");
    std::printf("  a <value>           设置全部关节\n");
    std::printf("  s                   显示当前反馈\n");
    std::printf("  q                   退出\n");

    float current[SDEX_MAX_JOINTS]{};
    if (!read_current_normalized(ctx, current, ctx.joint_count)) {
        std::memset(current, 0, sizeof(current));
    }

    char line[128];
    while (g_keep_running.load()) {
        std::printf("> ");
        std::fflush(stdout);
        if (std::fgets(line, sizeof(line), stdin) == nullptr) {
            break;
        }
        if (line[0] == 'q' || line[0] == 'Q') {
            break;
        }
        if (line[0] == 's' || line[0] == 'S') {
            print_feedback(ctx);
            continue;
        }
        if (line[0] == 'a' || line[0] == 'A') {
            float value = 0.0f;
            if (std::sscanf(line + 1, "%f", &value) != 1) {
                std::printf("用法: a <value>\n");
                continue;
            }
            for (size_t i = 0; i < ctx.joint_count; ++i) {
                current[i] = value;
            }
            const sdex_status st =
                set_positions_normalized(ctx, current, ctx.joint_count);
            std::printf("set all -> %.1f: %s\n", value, status_name(st));
            continue;
        }
        if (line[0] == 'j' || line[0] == 'J') {
            unsigned index = 0;
            float value = 0.0f;
            if (std::sscanf(line + 1, "%u %f", &index, &value) != 2 ||
                index >= ctx.joint_count) {
                std::printf("用法: j <index 0..%zu> <value>\n", ctx.joint_count - 1);
                continue;
            }
            current[index] = value;
            const sdex_status st =
                set_positions_normalized(ctx, current, ctx.joint_count);
            std::printf("set joint %u -> %.1f: %s\n",
                        index, value, status_name(st));
            continue;
        }
        std::printf("未知命令，请输入 j/a/s/q\n");
    }
}

// ---------------------------------------------------------------------------
// Demo 8: 双手控制
// ---------------------------------------------------------------------------
void demo_multi_device(const DeviceContext& ctx) {
    std::printf("\n=== Demo 8: Dual Hand Control ===\n");
    std::printf("star_dex 使用同一会话下的 left/right 两个 hand_side_t，无需扫描多个句柄。\n");

    DeviceContext left_ctx;
    DeviceContext right_ctx;
    fill_side_context(&left_ctx, left);
    fill_side_context(&right_ctx, right);

    const size_t left_joints = left_ctx.joint_count;
    std::printf("left:  id=%d dof=%zu\n", sdex_id(left), left_ctx.dof);
    std::printf("right: id=%d dof=%zu\n", sdex_id(right), right_ctx.dof);

    const float closed = closed_normalized(ctx);
    const sdex_status st1 = set_all_positions_normalized(left_ctx, 0.0f);
    const sdex_status st2 = set_all_positions_normalized(right_ctx, 0.0f);
    std::printf("open both: left=%s right=%s\n",
                status_name(st1), status_name(st2));
    interruptible_sleep_ms(700);

    std::printf("left close / right open...\n");
    print_status("left close", set_all_positions_normalized(left_ctx, closed));
    print_status("right open", set_all_positions_normalized(right_ctx, 0.0f));
    interruptible_sleep_ms(700);

    std::printf("left open / right close...\n");
    print_status("left open", set_all_positions_normalized(left_ctx, 0.0f));
    print_status("right close", set_all_positions_normalized(right_ctx, closed));
    interruptible_sleep_ms(700);

    std::printf("open both...\n");
    print_status("left open", set_all_positions_normalized(left_ctx, 0.0f));
    print_status("right open", set_all_positions_normalized(right_ctx, 0.0f));
    interruptible_sleep_ms(400);

    float positions[SDEX_MAX_ANGLES]{};
    size_t count = 0;
    for (hand_side_t side : {left, right}) {
        const sdex_status st = read_positions(side == left ? left_ctx : right_ctx,
                                              positions, SDEX_MAX_ANGLES, &count);
        std::printf("%s final positions (%s): %s", side_name(side),
                    position_unit_name(ctx), status_name(st));
        if (st == success) {
            std::printf(" ");
            for (size_t i = 0; i < count && i < left_joints; ++i) {
                std::printf("%.1f ", positions[i]);
            }
        }
        std::printf("\n");
    }
}

}  // namespace

int main(int argc, char** argv) {
    setup_signal_handlers();

    hand_side_t side = right;
    const char* config_path = nullptr;
    int demo_id = 0;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "-h") == 0 || std::strcmp(argv[i], "--help") == 0) {
            print_usage(argv[0]);
            return 0;
        }
        if (std::strcmp(argv[i], "--side") == 0 && i + 1 < argc) {
            if (!parse_side(argv[++i], &side)) {
                std::fprintf(stderr, "Invalid --side value\n");
                return 1;
            }
        } else if (std::strcmp(argv[i], "--star_dex_conf") == 0) {
            if (i + 1 >= argc || argv[i + 1][0] == '-' || argv[i + 1][0] == '\0') {
                std::fprintf(stderr, "Missing value for --star_dex_conf\n");
                print_usage(argv[0]);
                return 1;
            }
            config_path = argv[++i];
        } else if (std::strncmp(argv[i], "--star_dex_conf=", 16) == 0) {
            if (argv[i][16] == '\0') {
                std::fprintf(stderr, "Missing value for --star_dex_conf=\n");
                print_usage(argv[0]);
                return 1;
            }
            config_path = argv[i] + 16;
        } else if (argv[i][0] != '-') {
            demo_id = std::atoi(argv[i]);
        } else {
            std::fprintf(stderr, "Unknown argument: %s\n", argv[i]);
            print_usage(argv[0]);
            return 1;
        }
    }

    if (demo_id < 0 || demo_id > kMaxDemos) {
        print_usage(argv[0]);
        return 1;
    }

    std::printf("=== star_dex Hand Control - Complete Demo ===\n\n");

    DeviceContext ctx;
    if (!init_device(&ctx, side, config_path)) {
        return 1;
    }

    print_device_info(ctx, true);
    std::printf("\n[INFO] Product family: %s\n",
                ctx.is_star_dex_l ? "star_dex_l (7 joints, 0~1000 position)"
                              : "star_dex_p (multi-joint, degree)");
    std::printf("[INFO] Position unit: %s (max=%.1f)\n",
                position_unit_name(ctx), max_position_value(ctx));

    const bool run_all = demo_id == 0;
    auto should_run = [&](int id) { return run_all || demo_id == id; };

    if (should_run(1)) demo_basic_position(ctx);
    if (g_keep_running.load() && should_run(2)) demo_speed_current(ctx);
    if (g_keep_running.load() && should_run(3)) demo_advanced_control(ctx);
    if (g_keep_running.load() && should_run(4)) demo_action_sequences(ctx);
    if (g_keep_running.load() && should_run(5)) demo_device_info(ctx);
    if (g_keep_running.load() && should_run(6)) demo_touch_sensor(ctx);
    if (g_keep_running.load() && should_run(7)) demo_interactive_loop(ctx);
    if (g_keep_running.load() && should_run(8)) demo_multi_device(ctx);

    cleanup_device_context(&ctx);
    std::printf("\n[INFO] Done!\n");
    return 0;
}
