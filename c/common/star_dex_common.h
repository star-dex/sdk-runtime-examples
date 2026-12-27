/**
 * @file star_dex_common.h
 * @brief 示例公共层：初始化、能力判定、位置归一化与插值
 *
 * 设计说明：
 * - 传输方式与从站由产品 yaml 决定（sdex_init 内部完成），上层只选择左手/右手
 *   （hand_side_t），不暴露 slave_id 或传输参数。
 * - 角度/位置单位随产品不同：star_dex_l 为 0~1000 位置值，star_dex_p 为角度（度）。
 *   示例层统一使用 0~1000 归一化位置，由本层负责换算。
 */

#ifndef SDEX_EXAMPLE_COMMON_H
#define SDEX_EXAMPLE_COMMON_H

#include <star_dex.h>

#include <atomic>
#include <cstddef>
#include <cstdint>

struct DeviceContext {
    hand_side_t side = right;
    size_t dof = 0;                 // sdex_dof 返回值
    size_t joint_count = 0;         // 下发给 sdex_set_joint_state 的关节数
    size_t angle_count = 0;         // 读取 sdex_get_angles 时展示的个数
    size_t tactile_count = 0;       // 展示的触觉传感器数（star_dex_l 最多 3，star_dex_p 常见 6）
    bool is_star_dex_l = true;          // dof <= SDEX_L_MAX_DOF 视为 7 关节 star_dex_l
    uint8_t work_mode = 0;
    uint8_t protocol_type = 0;
    char vendor[64] = {0};
    char firmware_version[64] = {0};
    char hardware_version[64] = {0};
    char barcode[128] = {0};
};

extern std::atomic<bool> g_keep_running;

void setup_signal_handlers();
void interruptible_sleep_ms(int ms);
int64_t monotonic_time_ms();
int get_current_time_ms();

const char* status_name(sdex_status st);
const char* side_name(hand_side_t side);
const char* protocol_name(uint8_t type);
bool parse_side(const char* text, hand_side_t* side);
bool is_interrupted();

/**
 * @brief 解析 --side / --star_dex_conf 后调用 sdex_init_no_para()
 *
 * 配置路径需为 yaml 文件路径：config_path 非空时调用 sdex_set_config_path()，
 * 为空时由 SDK 读取环境变量 SDEX_CONFIG_PATH；两者都未提供时初始化失败。
 * 初始化失败返回 false，并打印状态码含义。
 */
bool init_device(DeviceContext* ctx, hand_side_t side, const char* config_path);
// sdex_init 已完成后，为另一只手填充上下文（用于双手示例）
void fill_side_context(DeviceContext* ctx, hand_side_t side);
void cleanup_device_context(DeviceContext* ctx);
void print_device_info(const DeviceContext& ctx, bool extended = true);
void print_common_usage(const char* prog_name);

// ---- 位置/指令换算与辅助 ----
float max_position_value(const DeviceContext& ctx);
const char* position_unit_name(const DeviceContext& ctx);

// 归一化位置 0~1000 -> 产品单位后调用 sdex_set_joint_state
sdex_status set_positions_normalized(const DeviceContext& ctx,
                                     const float* normalized, size_t count);
sdex_status set_all_positions_normalized(const DeviceContext& ctx, float normalized);

// 读取位置（产品原始单位），out_count 返回 ctx.angle_count
sdex_status read_positions(const DeviceContext& ctx, float* positions,
                           size_t capacity, size_t* out_count);

// 将产品原始位置换算回 0~1000 归一化值
float to_normalized_position(const DeviceContext& ctx, float raw);

#endif  // SDEX_EXAMPLE_COMMON_H
