/**
 * @file star_dex_common.cpp
 * @brief 示例公共层实现：初始化、能力判定、位置归一化与插值
 */

#include "star_dex_common.h"

#include <algorithm>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>
#include <sys/time.h>
#include <unistd.h>

std::atomic<bool> g_keep_running{true};

namespace {

void handle_signal(int) {
    g_keep_running.store(false);
}

size_t clamp_count(const DeviceContext& ctx, size_t count) {
    return std::min(count, ctx.joint_count);
}

}  // namespace

void setup_signal_handlers() {
    g_keep_running.store(true);
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);
}

void interruptible_sleep_ms(int ms) {
    if (ms <= 0) {
        return;
    }
    const int64_t deadline = monotonic_time_ms() + ms;
    while (g_keep_running.load() && monotonic_time_ms() < deadline) {
        const int64_t remain = deadline - monotonic_time_ms();
        const int step = static_cast<int>(std::min<int64_t>(remain, 20));
        if (step > 0) {
            usleep(static_cast<useconds_t>(step * 1000));
        }
    }
}

int64_t monotonic_time_ms() {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000 + ts.tv_nsec / 1000000;
}

int get_current_time_ms() {
    struct timeval tv{};
    gettimeofday(&tv, nullptr);
    return static_cast<int>(static_cast<int64_t>(tv.tv_sec) * 1000 + tv.tv_usec / 1000);
}

bool is_interrupted() {
    return !g_keep_running.load();
}

const char* status_name(sdex_status st) {
    switch (st) {
    case success: return "success";
    case error: return "error";
    case invalid_input_argument: return "invalid_input_argument";
    case invalid_output_argument: return "invalid_output_argument";
    case invalid_parameter: return "invalid_parameter";
    case invalid_handle: return "invalid_handle";
    case invalid_pointer: return "invalid_pointer";
    case out_of_memory: return "out_of_memory";
    case runtime_error: return "runtime_error";
    case out_of_range: return "out_of_range";
    case timeout: return "timeout";
    case failed_to_open: return "failed_to_open";
    case network_failure: return "network_failure";
    case invalid_resource: return "invalid_resource";
    case could_not_find: return "could_not_find";
    case version_mismatch: return "version_mismatch";
    case created_resource_failed: return "created_resource_failed";
    case config_failure: return "config_failure";
    case receieved_failure: return "receieved_failure";
    case send_failure: return "send_failure";
    case invalid_operation: return "invalid_operation";
    case invliad_commit: return "invliad_commit";
    case destroy_resource_failed: return "destroy_resource_failed";
    case read_failure: return "read_failure";
    case write_failure: return "write_failure";
    case not_implemented: return "not_implemented";
    case busy_wait_again: return "busy_wait_again";
    case fw_update_failure: return "fw_update_failure";
    case file_not_found: return "file_not_found";
    case overflow: return "overflow";
    case terminated: return "terminated";
    case progress: return "progress";
    default: return "unknown";
    }
}

const char* side_name(hand_side_t side) {
    return side == left ? "left" : "right";
}

const char* protocol_name(uint8_t type) {
    switch (type) {
    case 1: return "EtherCAT";
    case 2: return "CAN/CANFD";
    case 3: return "RS485";
    default: return "unknown";
    }
}

bool parse_side(const char* text, hand_side_t* side) {
    if (text == nullptr || side == nullptr) {
        return false;
    }
    if (std::strcmp(text, "left") == 0 || std::strcmp(text, "l") == 0) {
        *side = left;
        return true;
    }
    if (std::strcmp(text, "right") == 0 || std::strcmp(text, "r") == 0) {
        *side = right;
        return true;
    }
    return false;
}

void fill_side_context(DeviceContext* ctx, hand_side_t side) {
    if (ctx == nullptr) {
        return;
    }

    *ctx = DeviceContext{};
    ctx->side = side;
    ctx->dof = sdex_dof(side);
    ctx->is_star_dex_l = ctx->dof <= SDEX_L_MAX_DOF;
    ctx->joint_count = ctx->is_star_dex_l ? SDEX_L_MAX_JOINTS : SDEX_MAX_JOINTS;
    ctx->angle_count = ctx->is_star_dex_l ? SDEX_L_MAX_ANGLES : SDEX_MAX_ANGLES;
    ctx->tactile_count = ctx->is_star_dex_l ? SDEX_L_MAX_TACTILES : 6;

    sdex_vendor(side, ctx->vendor, sizeof(ctx->vendor));
    sdex_software_version(side, ctx->firmware_version, sizeof(ctx->firmware_version));
    sdex_hardware_version(side, ctx->hardware_version, sizeof(ctx->hardware_version));
    sdex_barcode(side, ctx->barcode, sizeof(ctx->barcode));
    ctx->work_mode = sdex_workmode(side);

    uint8_t protocol = 0;
    if (sdex_get_protocol_type(side, &protocol) == success) {
        ctx->protocol_type = protocol;
    }
}

bool init_device(DeviceContext* ctx, hand_side_t side, const char* config_path) {
    if (ctx == nullptr) {
        return false;
    }

    if (config_path != nullptr && config_path[0] != '\0') {
        sdex_set_config_path(config_path);
    }

    const sdex_status st = sdex_init_no_para();
    if (st != success) {
        std::fprintf(stderr,
                     "[ERROR] sdex_init_no_para failed: %d (%s)\n"
                     "        请确认已用 --star_dex_conf <yaml> 或 SDEX_CONFIG_PATH 指定存在的 yaml 文件"
                     "（含合法 product:），且设备/总线可用。\n",
                     static_cast<int>(st), status_name(st));
        return false;
    }

    fill_side_context(ctx, side);
    return true;
}

void cleanup_device_context(DeviceContext* ctx) {
    if (ctx == nullptr) {
        return;
    }
    sdex_quiesce_motion(ctx->side);
    if (sdex_rs485_is_open(ctx->side) == 1) {
        sdex_rs485_close(ctx->side);
    }
}

void print_device_info(const DeviceContext& ctx, bool extended) {
    std::printf("--- Device Info (%s) ---\n", side_name(ctx.side));
    std::printf("  id:               %d\n", sdex_id(ctx.side));
    std::printf("  dof:              %zu (%s)\n", ctx.dof,
                ctx.is_star_dex_l ? "star_dex_l low-dof" : "star_dex_p multi-dof");
    std::printf("  vendor:           %s\n", ctx.vendor);
    std::printf("  firmware:         %s\n", ctx.firmware_version);
    std::printf("  hardware:         %s\n", ctx.hardware_version);
    std::printf("  barcode:          %s\n", ctx.barcode);
    std::printf("  work_mode:        %u\n", ctx.work_mode);
    std::printf("  protocol:         %u (%s)\n", ctx.protocol_type,
                protocol_name(ctx.protocol_type));

    if (!extended) {
        return;
    }

    version_info_t ver{};
    const sdex_status st_ver = sdex_get_version_info(ctx.side, &ver);
    if (st_ver == success) {
        std::printf("  boot_ver:         %u\n", ver.boot_ver);
        std::printf("  app_ver:          %s\n", ver.app_ver);
        std::printf("  app_ts:           %u (backup %u)\n",
                    ver.app_current_timestamp, ver.app_backup_timestamp);
    } else {
        std::printf("  version_info:     [N/A] %d (%s)\n",
                    static_cast<int>(st_ver), status_name(st_ver));
    }

    vendor_info_t vinfo{};
    const sdex_status st_vendor = sdex_get_vendor_info(ctx.side, &vinfo);
    if (st_vendor == success) {
        std::printf("  vendor_info:      id=%u mode=%u dof=%u born=%ld\n",
                    vinfo.id, vinfo.work_mode, vinfo.dof,
                    static_cast<long>(vinfo.born_time));
    } else {
        std::printf("  vendor_info:      [N/A] %d (%s)\n",
                    static_cast<int>(st_vendor), status_name(st_vendor));
    }

    uint32_t rs485_baud = 0;
    const sdex_status st_baud = sdex_get_rs485_baudrate(ctx.side, &rs485_baud);
    if (st_baud == success) {
        std::printf("  rs485_baudrate:   %u\n", rs485_baud);
    } else {
        std::printf("  rs485_baudrate:   [N/A] %d (%s)\n",
                    static_cast<int>(st_baud), status_name(st_baud));
    }

    const int slaves = sdex_slaves_status(ctx.side);
    std::printf("  slaves_status:    %d\n", slaves);
    std::printf("  motion_id:        %llu\n",
                static_cast<unsigned long long>(sdex_get_motion_id(ctx.side)));
    std::printf("  position_unit:    %s (max=%.1f)\n",
                position_unit_name(ctx), max_position_value(ctx));
}

void print_common_usage(const char* prog_name) {
    std::printf("Usage: %s [options] [args]\n\n", prog_name);
    std::printf("Common options:\n");
    std::printf("  --side <left|right>    目标手（默认 right）\n");
    std::printf("  --star_dex_conf <path>     指定 star_dex 产品 yaml 文件，也支持 --star_dex_conf=<path>；\n");
    std::printf("                         未指定时读取 SDEX_CONFIG_PATH，两者都未设置则初始化失败\n");
    std::printf("  -h, --help             显示帮助\n");
    std::printf("\n说明：传输/从站由 <product>.yaml 决定（star_dex_l: CANFD/RS485，star_dex_p: EtherCAT）。\n");
    std::printf("      yaml 内必填 product: 字段；传输/从站等参数统一由 yaml 配置，无需额外初始化参数。\n");
}

float max_position_value(const DeviceContext& ctx) {
    // star_dex_l 位置值 0~1000；star_dex_p 为角度（度），示例以 90° 作为闭合上限
    return ctx.is_star_dex_l ? 1000.0f : 90.0f;
}

const char* position_unit_name(const DeviceContext& ctx) {
    return ctx.is_star_dex_l ? "position(0-1000)" : "degree";
}

float to_normalized_position(const DeviceContext& ctx, float raw) {
    const float max_value = max_position_value(ctx);
    if (max_value <= 0.0f) {
        return 0.0f;
    }
    return raw * 1000.0f / max_value;
}

sdex_status set_positions_normalized(const DeviceContext& ctx,
                                     const float* normalized, size_t count) {
    if (normalized == nullptr || count == 0) {
        return invalid_input_argument;
    }

    const size_t n = clamp_count(ctx, count);
    if (n == 0) {
        return invalid_parameter;
    }

    const float scale = max_position_value(ctx) / 1000.0f;
    joint_state_t states[SDEX_MAX_JOINTS]{};
    for (size_t i = 0; i < n; ++i) {
        states[i].angle = normalized[i] * scale;
        states[i].force = 0.0f;
        states[i].angular_velocity = 0.0f;
    }

    const uint64_t motion_id = sdex_get_motion_id(ctx.side) + 1;
    return sdex_set_joint_state(ctx.side, motion_id, states, n);
}

sdex_status set_all_positions_normalized(const DeviceContext& ctx, float normalized) {
    float values[SDEX_MAX_JOINTS]{};
    for (size_t i = 0; i < ctx.joint_count; ++i) {
        values[i] = normalized;
    }
    return set_positions_normalized(ctx, values, ctx.joint_count);
}

sdex_status read_positions(const DeviceContext& ctx, float* positions,
                           size_t capacity, size_t* out_count) {
    if (positions == nullptr || capacity < ctx.angle_count) {
        return invalid_output_argument;
    }
    float buffer[SDEX_MAX_ANGLES]{};
    const sdex_status st = sdex_get_angles(ctx.side, buffer, SDEX_MAX_ANGLES);
    if (st != success) {
        if (out_count != nullptr) {
            *out_count = 0;
        }
        return st;
    }
    const size_t n = std::min(capacity, ctx.angle_count);
    for (size_t i = 0; i < n; ++i) {
        positions[i] = buffer[i];
    }
    if (out_count != nullptr) {
        *out_count = n;
    }
    return success;
}
