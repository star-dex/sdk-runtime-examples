/**
 * @file auto_detect.cpp
 * @brief 设备发现/连通性冒烟示例
 *
 * 说明：
 * - star_dex 不提供跨协议自动扫描：产品型号与传输通道由
 *   star_dex_l.yaml / star_dex_p.yaml 决定，sdex_init_no_para() 按配置建立连接。
 * - 演示 RS485 独立探测（sdex_rs485_auto_detect）和寄存器读取。
 */

#include "star_dex_common.h"
#include "star_dex_interpolate.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace {

void print_usage(const char* prog_name) {
    print_common_usage(prog_name);
    std::printf("\nDemo-specific options:\n");
    std::printf("  --rs485-detect <port>   调用 sdex_rs485_auto_detect 扫描 RS485 波特率/从站号\n");
    std::printf("  --rs485-quick           RS485 探测使用 quick 模式（115200/460800/5M × 63/64）\n");
    std::printf("  --rs485-probe           用探测结果打开 RS485 并读取寄存器 1000/1006/1082\n");
    std::printf("  --no-motion             跳过末尾的关节动作冒烟\n");
}

void test_finger_control(const DeviceContext& ctx) {
    std::printf("\n=== Testing Joint Control ===\n");

    const size_t joint = ctx.joint_count > 0 ? ctx.joint_count - 1 : 0;
    float current[SDEX_MAX_JOINTS]{};
    size_t count = 0;
    if (read_positions(ctx, current, SDEX_MAX_ANGLES, &count) == success) {
        for (size_t i = 0; i < ctx.joint_count; ++i) {
            current[i] = to_normalized_position(ctx, current[i]);
        }
    } else {
        std::memset(current, 0, sizeof(current));
    }

    float target[SDEX_MAX_JOINTS]{};
    std::memcpy(target, current, sizeof(current));

    // 连通性冒烟使用小幅度动作（归一化 300，约量程 30%），降低真机风险
    const float closed = 300.0f;
    std::printf("Closing joint %zu to normalized %.0f...\n", joint, closed);
    target[joint] = closed;

    float from[SDEX_MAX_JOINTS]{};
    std::memcpy(from, current, sizeof(current));
    const MoveResult close_res =
        move_positions(ctx, from, target, ctx.joint_count, 1000);
    std::printf("  move result: %d (%s), steps=%d\n",
                static_cast<int>(close_res.status), status_name(close_res.status),
                close_res.steps);
    interruptible_sleep_ms(500);

    std::printf("Opening joint %zu...\n", joint);
    std::memcpy(from, target, sizeof(target));
    float open_target[SDEX_MAX_JOINTS]{};
    std::memcpy(open_target, target, sizeof(target));
    open_target[joint] = 0.0f;
    const MoveResult open_res =
        move_positions(ctx, from, open_target, ctx.joint_count, 1000);
    std::printf("  move result: %d (%s), steps=%d\n",
                static_cast<int>(open_res.status), status_name(open_res.status),
                open_res.steps);
    interruptible_sleep_ms(500);

    float positions[SDEX_MAX_ANGLES]{};
    size_t position_count = 0;
    const sdex_status st = read_positions(ctx, positions, SDEX_MAX_ANGLES, &position_count);
    if (st == success) {
        std::printf("Final positions (%s):\n", position_unit_name(ctx));
        for (size_t i = 0; i < position_count; ++i) {
            std::printf("  angle[%zu] = %.2f (normalized %.1f)\n",
                        i, positions[i], to_normalized_position(ctx, positions[i]));
        }
    } else {
        std::printf("read_positions failed: %d (%s)\n", static_cast<int>(st), status_name(st));
    }
}

void rs485_detect_demo(hand_side_t side, const char* port, bool quick, bool probe) {
    std::printf("\n=== RS485 Auto Detect ===\n");
    std::printf("port=%s quick=%d\n", port, quick ? 1 : 0);

    uint32_t baudrate = 0;
    uint8_t slave_id = 0;
    const sdex_status st = sdex_rs485_auto_detect(port, quick ? 1 : 0,
                                                  &baudrate, &slave_id);
    if (st != success) {
        std::printf("sdex_rs485_auto_detect failed: %d (%s)\n",
                    static_cast<int>(st), status_name(st));
        return;
    }
    std::printf("detected: baudrate=%u slave_id=%u\n", baudrate, slave_id);

    if (!probe) {
        return;
    }

    if (slave_id == 63) {
        side = left;
    } else if (slave_id == 64) {
        side = right;
    }

    const sdex_status open_st = sdex_rs485_open(side, port, baudrate);
    std::printf("sdex_rs485_open(%s, %s, %u) = %d (%s)\n",
                side_name(side), port, baudrate,
                static_cast<int>(open_st), status_name(open_st));
    if (open_st != success) {
        return;
    }

    const uint16_t registers[] = {1000, 1006, 1082};
    for (uint16_t address : registers) {
        uint8_t data[16]{};
        size_t size = sizeof(data);
        const sdex_status read_st =
            sdex_rs485_read_registers(side, address, data, &size);
        std::printf("reg %u: st=%d (%s) size=%zu data=", address,
                    static_cast<int>(read_st), status_name(read_st), size);
        for (size_t i = 0; i < size; ++i) {
            std::printf("%02X", data[i]);
        }
        std::printf("\n");
    }
}

}  // namespace

int main(int argc, char** argv) {
    setup_signal_handlers();

    hand_side_t side = right;
    const char* config_path = nullptr;
    const char* rs485_port = nullptr;
    bool rs485_quick = false;
    bool rs485_probe = false;
    bool no_motion = false;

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
        } else if (std::strcmp(argv[i], "--rs485-detect") == 0 && i + 1 < argc) {
            rs485_port = argv[++i];
        } else if (std::strcmp(argv[i], "--rs485-quick") == 0) {
            rs485_quick = true;
        } else if (std::strcmp(argv[i], "--rs485-probe") == 0) {
            rs485_probe = true;
        } else if (std::strcmp(argv[i], "--no-motion") == 0) {
            no_motion = true;
        } else {
            std::fprintf(stderr, "Unknown argument: %s\n", argv[i]);
            print_usage(argv[0]);
            return 1;
        }
    }

    std::printf("=== star_dex Device Discovery Example ===\n\n");

    // RS485 探测独立于 sdex_init：先探测，初始化失败时也能看到结果。
    if (rs485_port != nullptr) {
        rs485_detect_demo(side, rs485_port, rs485_quick, rs485_probe);
    }

    DeviceContext ctx;
    if (!init_device(&ctx, side, config_path)) {
        return 1;
    }

    print_device_info(ctx, true);

    if (!no_motion) {
        test_finger_control(ctx);
    }

    cleanup_device_context(&ctx);
    std::printf("\n=== Example completed ===\n");
    return 0;
}
