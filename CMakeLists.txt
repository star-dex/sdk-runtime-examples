cmake_minimum_required(VERSION 3.16)
project(star_dex_examples LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 只依赖已安装的 star_dex SDK（include/star_dex/star_dex.h、libstar_dex、star_dexConfig.cmake）
find_package(star_dex CONFIG REQUIRED)

add_library(star_dex_example_common STATIC c/common/star_dex_common.cpp)
target_include_directories(star_dex_example_common PUBLIC c/common)
target_link_libraries(star_dex_example_common PUBLIC star_dex::shared)
target_compile_options(star_dex_example_common PRIVATE -Wall -Wextra)

# 三个核心示例：设备发现、综合控制、实时监控
set(STAR_DEX_EXAMPLE_DEMOS auto_detect hand_demo hand_monitor)
foreach(demo IN LISTS STAR_DEX_EXAMPLE_DEMOS)
  add_executable(star_dex_${demo} c/demo/${demo}.cpp)
  target_link_libraries(star_dex_${demo} PRIVATE star_dex_example_common)
  target_compile_options(star_dex_${demo} PRIVATE -Wall -Wextra)
endforeach()

enable_testing()
foreach(demo IN LISTS STAR_DEX_EXAMPLE_DEMOS)
  add_test(NAME example_${demo}_help COMMAND star_dex_${demo} --help)
  add_test(NAME example_${demo}_bad_config
           COMMAND star_dex_${demo} --star_dex_conf /nonexistent/star_dex_l.yaml)
  set_tests_properties(example_${demo}_bad_config PROPERTIES WILL_FAIL TRUE)
endforeach()

# sdex_init(argc, argv) 配置参数（等号/空格/缺失值/不抢占宿主 --config）
add_executable(star_dex_example_cli_init c/test/test_sdex_init_cli.cpp)
target_link_libraries(star_dex_example_cli_init PRIVATE star_dex::shared)
target_compile_options(star_dex_example_cli_init PRIVATE -Wall -Wextra)
add_test(NAME example_sdex_init_cli_eq
         COMMAND star_dex_example_cli_init --star_dex_conf=/nonexistent/star_dex_l.yaml)
add_test(NAME example_sdex_init_cli_space
         COMMAND star_dex_example_cli_init --star_dex_conf /nonexistent/star_dex_l.yaml)
add_test(NAME example_sdex_init_cli_missing
         COMMAND star_dex_example_cli_init --star_dex_conf)
add_test(NAME example_sdex_init_cli_empty
         COMMAND star_dex_example_cli_init --star_dex_conf=)
add_test(NAME example_sdex_init_cli_host_config
         COMMAND star_dex_example_cli_init --config /nonexistent/star_dex_l.yaml)
add_test(NAME example_sdex_init_cli_dir
         COMMAND star_dex_example_cli_init --star_dex_conf ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME example_sdex_init_cli_unset_env
         COMMAND star_dex_example_cli_init)
set_tests_properties(example_sdex_init_cli_unset_env
                     PROPERTIES ENVIRONMENT "SDEX_CONFIG_PATH=")
