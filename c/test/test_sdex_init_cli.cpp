/**
 * @file test_sdex_init_cli.cpp
 * @brief 直接调用 sdex_init(argc, argv) 验证 --star_dex_conf 参数解析。
 *
 * 默认通过 SDEX_CONFIG_PATH 指向不存在的路径（外部已设置环境变量时沿用，便于测试
 * 未设置配置），确保初始化因配置缺失返回 config_failure；参数被正确识别/忽略均不崩溃。
 * 等号、空格、缺失值、空值、目录路径、未设置配置以及宿主 --config 不抢占等场景由
 * CTest 分别传参/环境变量运行。
 */

#include <star_dex.h>

#include <cstdio>
#include <cstdlib>

int main(int argc, char** argv)
{
    if (std::getenv("SDEX_CONFIG_PATH") == nullptr) {
        setenv("SDEX_CONFIG_PATH", "/nonexistent/star_dex_config_path", 1);
    }
    const sdex_status st = sdex_init(argc, argv);
    if (st != config_failure) {
        std::fprintf(stderr, "expected config_failure, got %d\n",
                     static_cast<int>(st));
        return 1;
    }
    return 0;
}
