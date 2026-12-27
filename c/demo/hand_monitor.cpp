/**
 * @file hand_monitor.cpp
 * @brief 实时数据监控示例
 *
 * 说明：
 * - 本示例用单调时钟定周期轮询，屏幕刷新频率与采样频率解耦。
 * - 模式对应关系：
 *     motor          -> 角度/角速度/电流/温度/力矩
 *     touch/summary/detailed/array_pressure -> force（六维力，sdex_get_forced）
 *     proximity      -> 接近觉（sdex_get_proximities）
 *     sensor_status  -> 传感器离线/CRC 位图（sdex_get_sensor_status）
 *     frame_pdo      -> 0x60B0/0x60B1 原始帧（sdex_get_sensor_frame_pdo）
 */

#include "star_dex_common.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

enum class Mode { motor, force, proximity, sensor_status, frame_pdo };

struct Options {
    Mode mode = Mode::motor;
    hand_side_t side = right;
    const char* config_path = nullptr;
    int hz = 100;
    int duration_s = 0;
    bool mode_explicit = false;
};

void print_usage(const char* prog_name) {
    print_common_usage(prog_name);
    std::printf("\nMonitor options:\n");
    std::printf("  --mode <mode> / [mode]   采集模式（默认 motor）\n");
    std::printf("      motor          角度/角速度/电流/温度\n");
    std::printf("      force          六维力（兼容 touch/summary/detailed/array_pressure 别名）\n");
    std::printf("      proximity      指尖接近觉\n");
    std::printf("      sensor_status  传感器离线/CRC 位图\n");
    std::printf("      frame_pdo      传感器原始帧 PDO\n");
    std::printf("  --hz <n>                 采样频率（默认 100，范围 1~1000）\n");
    std::printf("  --duration <seconds>     采集时长（默认 0 表示持续到 Ctrl+C）\n");
    std::printf("\nExamples:\n");
    std::printf("  %s --side right motor\n", prog_name);
    std::printf("  %s --side right --mode force --hz 10 --duration 5\n", prog_name);
}

bool parse_mode(const char* text, Mode* mode) {
    if (std::strcmp(text, "motor") == 0) {
        *mode = Mode::motor;
    } else if (std::strcmp(text, "force") == 0 ||
               std::strcmp(text, "touch") == 0 ||
               std::strcmp(text, "summary") == 0 ||
               std::strcmp(text, "detailed") == 0 ||
               std::strcmp(text, "array_pressure") == 0) {
        *mode = Mode::force;
    } else if (std::strcmp(text, "proximity") == 0) {
        *mode = Mode::proximity;
    } else if (std::strcmp(text, "sensor_status") == 0) {
        *mode = Mode::sensor_status;
    } else if (std::strcmp(text, "frame_pdo") == 0) {
        *mode = Mode::frame_pdo;
    } else {
        return false;
    }
    return true;
}

const char* mode_name(Mode mode) {
    switch (mode) {
    case Mode::motor: return "motor";
    case Mode::force: return "force";
    case Mode::proximity: return "proximity";
    case Mode::sensor_status: return "sensor_status";
    case Mode::frame_pdo: return "frame_pdo";
    }
    return "unknown";
}

sdex_status sample_motor(const DeviceContext& ctx, const Options& opt, bool print) {
    float positions[SDEX_MAX_ANGLES]{};
    size_t count = 0;
    sdex_status st = read_positions(ctx, positions, SDEX_MAX_ANGLES, &count);
    if (st != success) {
        return st;
    }
    if (print) {
        std::printf("[%8lld ms] pos=", static_cast<long long>(monotonic_time_ms()));
        for (size_t i = 0; i < count; ++i) {
            std::printf("%.1f ", positions[i]);
        }
    }

    float velocities[SDEX_MAX_ANGLES]{};
    st = sdex_get_angle_velocities(ctx.side, velocities, SDEX_MAX_ANGLES);
    if (print) {
        if (st == success) {
            std::printf(" vel=");
            for (size_t i = 0; i < ctx.angle_count; ++i) {
                std::printf("%.1f ", velocities[i]);
            }
        } else {
            std::printf(" vel=[N/A]");
        }
    }

    float currents[SDEX_MAX_JOINTS]{};
    st = sdex_get_motor_currents(ctx.side, currents, ctx.joint_count);
    if (print) {
        if (st == success) {
            std::printf(" cur=");
            for (size_t i = 0; i < ctx.joint_count; ++i) {
                std::printf("%.0f ", currents[i]);
            }
        } else {
            std::printf(" cur=[N/A]");
        }
    }

    float temps[SDEX_MAX_JOINTS]{};
    st = sdex_get_temperature(ctx.side, temps, ctx.joint_count);
    if (print) {
        if (st == success) {
            std::printf(" temp=");
            for (size_t i = 0; i < ctx.joint_count; ++i) {
                std::printf("%.1f ", temps[i]);
            }
        } else {
            std::printf(" temp=[N/A]");
        }
        std::printf("\n");
    }
    (void)opt;
    return success;
}

sdex_status sample_force(const DeviceContext& ctx, const Options&, bool print) {
    force6d_t forces[SDEX_MAX_TACTILES]{};
    const sdex_status st = sdex_get_forced(ctx.side, forces, SDEX_MAX_TACTILES);
    if (st != success) {
        return st;
    }
    if (print) {
        std::printf("[%8lld ms] force=", static_cast<long long>(monotonic_time_ms()));
        for (size_t i = 0; i < ctx.tactile_count; ++i) {
            std::printf("{%.2f,%.2f,%.2f|%.2f,%.2f,%.2f} ",
                        forces[i].Fx, forces[i].Fy, forces[i].Fz,
                        forces[i].Mx, forces[i].My, forces[i].Mz);
        }
        std::printf("\n");
    }
    return success;
}

sdex_status sample_proximity(const DeviceContext& ctx, const Options&, bool print) {
    uint32_t values[SDEX_MAX_PROXIMITIES]{};
    const sdex_status st =
        sdex_get_proximities(ctx.side, values, SDEX_MAX_PROXIMITIES);
    if (st != success) {
        return st;
    }
    if (print) {
        std::printf("[%8lld ms] proximity=", static_cast<long long>(monotonic_time_ms()));
        for (size_t i = 0; i < SDEX_MAX_PROXIMITIES; ++i) {
            std::printf("%u ", values[i]);
        }
        std::printf("\n");
    }
    return success;
}

sdex_status sample_sensor_status(const DeviceContext& ctx, const Options&, bool print) {
    sensor_status_pdo_t status{};
    const sdex_status st = sdex_get_sensor_status(ctx.side, &status);
    if (st != success) {
        return st;
    }
    if (print) {
        std::printf("[%8lld ms] offline=0x%016llX crc_error=0x%016llX\n",
                    static_cast<long long>(monotonic_time_ms()),
                    static_cast<unsigned long long>(status.offline),
                    static_cast<unsigned long long>(status.crc_error));
    }
    return success;
}

sdex_status sample_frame_pdo(const DeviceContext& ctx, const Options&, bool print) {
    uint8_t meta[32]{};
    uint8_t data[256]{};
    const sdex_status st = sdex_get_sensor_frame_pdo(ctx.side, meta, data);
    if (st != success) {
        return st;
    }
    sensor_frame_pdo_read_status_t last{};
    const sdex_status last_st = sdex_get_sensor_frame_pdo_last_status(ctx.side, &last);

    if (print) {
        std::printf("[%8lld ms] meta=", static_cast<long long>(monotonic_time_ms()));
        for (size_t i = 0; i < 8; ++i) {
            std::printf("%02X", meta[i]);
        }
        std::printf(" data=");
        for (size_t i = 0; i < 8; ++i) {
            std::printf("%02X", data[i]);
        }
        if (last_st == success) {
            std::printf(" (meta_st=%d data_st=%d)",
                        static_cast<int>(last.meta_status),
                        static_cast<int>(last.data_status));
        }
        std::printf("\n");
    }
    return success;
}

}  // namespace

int main(int argc, char** argv) {
    setup_signal_handlers();

    Options opt;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "-h") == 0 || std::strcmp(argv[i], "--help") == 0) {
            print_usage(argv[0]);
            return 0;
        }
        if (std::strcmp(argv[i], "--side") == 0 && i + 1 < argc) {
            if (!parse_side(argv[++i], &opt.side)) {
                std::fprintf(stderr, "Invalid --side value\n");
                return 1;
            }
        } else if (std::strcmp(argv[i], "--star_dex_conf") == 0) {
            if (i + 1 >= argc || argv[i + 1][0] == '-' || argv[i + 1][0] == '\0') {
                std::fprintf(stderr, "Missing value for --star_dex_conf\n");
                print_usage(argv[0]);
                return 1;
            }
            opt.config_path = argv[++i];
        } else if (std::strncmp(argv[i], "--star_dex_conf=", 16) == 0) {
            if (argv[i][16] == '\0') {
                std::fprintf(stderr, "Missing value for --star_dex_conf=\n");
                print_usage(argv[0]);
                return 1;
            }
            opt.config_path = argv[i] + 16;
        } else if (std::strcmp(argv[i], "--mode") == 0 && i + 1 < argc) {
            if (!parse_mode(argv[++i], &opt.mode)) {
                std::fprintf(stderr, "Invalid --mode value\n");
                return 1;
            }
            opt.mode_explicit = true;
        } else if (std::strcmp(argv[i], "--hz") == 0 && i + 1 < argc) {
            opt.hz = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--duration") == 0 && i + 1 < argc) {
            opt.duration_s = std::atoi(argv[++i]);
        } else if (argv[i][0] != '-') {
            if (opt.mode_explicit || !parse_mode(argv[i], &opt.mode)) {
                std::fprintf(stderr, "Invalid mode: %s\n", argv[i]);
                return 1;
            }
        } else {
            std::fprintf(stderr, "Unknown argument: %s\n", argv[i]);
            print_usage(argv[0]);
            return 1;
        }
    }

    opt.hz = std::clamp(opt.hz, 1, 1000);
    if (opt.duration_s < 0) {
        opt.duration_s = 0;
    }
    const int period_ms = std::max(1, 1000 / opt.hz);

    std::printf("=== star_dex Hand Data Monitor ===\n\n");

    DeviceContext ctx;
    if (!init_device(&ctx, opt.side, opt.config_path)) {
        return 1;
    }

    print_device_info(ctx, false);
    std::printf("\n[INFO] mode=%s hz=%d period=%dms duration=%s\n",
                mode_name(opt.mode), opt.hz, period_ms,
                opt.duration_s > 0 ? "bounded" : "unlimited (Ctrl+C to stop)");

    sdex_status (*sampler)(const DeviceContext&, const Options&, bool) = sample_motor;
    switch (opt.mode) {
    case Mode::motor: sampler = sample_motor; break;
    case Mode::force: sampler = sample_force; break;
    case Mode::proximity: sampler = sample_proximity; break;
    case Mode::sensor_status: sampler = sample_sensor_status; break;
    case Mode::frame_pdo: sampler = sample_frame_pdo; break;
    }

    const int display_every = std::max(1, opt.hz / 10);
    const int64_t start_ms = monotonic_time_ms();
    const int64_t end_ms =
        opt.duration_s > 0 ? start_ms + static_cast<int64_t>(opt.duration_s) * 1000
                           : INT64_MAX;
    int64_t next_ms = start_ms;
    uint64_t samples = 0;
    uint64_t errors = 0;
    sdex_status last_error = success;

    while (g_keep_running.load()) {
        const int64_t now = monotonic_time_ms();
        if (now >= end_ms) {
            break;
        }

        if (now >= next_ms) {
            const bool display = (samples % static_cast<uint64_t>(display_every)) == 0;
            // 非显示帧也执行采样以统计接口稳定性，只是不打印
            const sdex_status st = sampler(ctx, opt, display);
            if (st == success) {
                ++samples;
            } else {
                ++errors;
                last_error = st;
            }

            if (samples == 0 && errors == 1) {
                if (last_error == not_implemented) {
                    std::printf("[N/A] 当前产品/通道不支持该模式（not_implemented）\n");
                    cleanup_device_context(&ctx);
                    return 1;
                }
                if (opt.duration_s > 0 || errors >= 10) {
                    std::printf("[ERROR] 采样失败: %d (%s)\n",
                                static_cast<int>(last_error), status_name(last_error));
                    break;
                }
            }

            next_ms += period_ms;
            if (next_ms < now - period_ms) {
                // 落后时重新对齐，避免追赶风暴
                next_ms = now + period_ms;
            }
        }

        const int64_t sleep_ms = next_ms - monotonic_time_ms();
        if (sleep_ms > 0) {
            interruptible_sleep_ms(static_cast<int>(std::min<int64_t>(sleep_ms, 50)));
        }
    }

    const int64_t elapsed_ms = monotonic_time_ms() - start_ms;
    std::printf("\n[SUMMARY] mode=%s samples=%llu errors=%llu elapsed=%lldms avg=%.1fHz\n",
                mode_name(opt.mode),
                static_cast<unsigned long long>(samples),
                static_cast<unsigned long long>(errors),
                static_cast<long long>(elapsed_ms),
                elapsed_ms > 0 ? static_cast<double>(samples) * 1000.0 / elapsed_ms : 0.0);

    cleanup_device_context(&ctx);
    return errors == 0 ? 0 : 1;
}
