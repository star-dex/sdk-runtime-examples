# star_dex 示例工程（sdex C API）

本目录提供基于 `star_dex` C API（公共头 `star_dex.h`）的三个可执行示例，覆盖设备发现、
综合控制与实时监控。工程只依赖已安装的 SDK（`find_package(star_dex CONFIG REQUIRED)`）。

```
examples/
├── c/common/      star_dex 公共层：初始化、能力判定、位置归一化、插值
├── c/demo/        auto_detect / hand_demo / hand_monitor
├── CMakeLists.txt
└── README.md
```

三个可执行程序：

| 程序 | 说明 |
|---|---|
| `star_dex_auto_detect` | `sdex_init` 后打印设备信息、可选 RS485 探测、单关节连通性冒烟 |
| `star_dex_hand_demo` | 位置/速度力控/插值/手势/参数/力觉/交互/双手共 8 个场景 |
| `star_dex_hand_monitor` | motor / force / proximity / sensor_status / frame_pdo 周期采集 |

## 1. 准备 SDK

示例只依赖**安装后的 SDK**，安装前缀目录需包含：

```
<sdk-prefix>/
├── include/star_dex/star_dex.h
├── lib/libstar_dex.so、libstar_dex.a、cmake/star_dex/
└── share/star_dex/star_dex_l.yaml、star_dex_p.yaml    # 产品配置（yaml 文件，运行时需显式指定路径）
```

SDK 发布包解压后的目录（统一发布包如 `star_dex-<版本>-Linux-arm64/`，开发/测试预设包如
`star_dex_l-<版本>-Linux-arm64/`）即可直接作为安装前缀使用。

`libstar_dex.so` 不硬链接 `libethercat`：使用 `star_dex_l` 时无需安装 IgH；使用 `star_dex_p`
时，初始化会在运行期按需加载 `libethercat.so.1` / `libethercat.so`，缺失时返回明确错误。

| 产品 | 传输 | 默认配置 | 位置单位 |
|---|---|---|---|
| `star_dex_l` | CANFD / RS485 | `star_dex_l.yaml` | 0~1000 归一化位置值 |
| `star_dex_p` | EtherCAT | `star_dex_p.yaml` | 角度（度） |

## 2. 编译并测试示例

```bash
cd examples
cmake -S . -B build -DCMAKE_PREFIX_PATH=<sdk-prefix>
cmake --build build -j8
ctest --test-dir build --output-on-failure
```

- `-DCMAKE_PREFIX_PATH` 必须指向上述 SDK 安装前缀目录，不是构建目录。
  `-B` 是本次示例的构建目录，不要把它指向 SDK 目录。
- `ctest` 无需硬件：包含每个程序的 `--help` 测试，以及错误配置失败路径测试
  （`--star_dex_conf /nonexistent/star_dex_l.yaml` 应返回非 0）；另覆盖 `sdex_init(argc, argv)`
  的 `--star_dex_conf` 等号/空格/缺失值/空值、目录路径与未设置配置等场景。
- 产物位于 `build/`：`star_dex_auto_detect`、`star_dex_hand_demo`、`star_dex_hand_monitor`。
- 统一发布包（`star_dex-...`）同时包含 `star_dex_l` / `star_dex_p` 两种配置，运行期由 yaml 的
  `product:` 字段选择产品，`-DCMAKE_PREFIX_PATH` 始终指向同一个解压目录即可；不需要按产品切换
  安装前缀。`star_dex_p` 预设是开发/测试构建，不是独立产品包。

## 3. 运行示例

SDK 不再自动搜索配置文件，运行前需显式指定 yaml 文件路径（见第 4 节）：

```bash
export SDEX_CONFIG_PATH=<sdk-prefix>/share/star_dex/star_dex_l.yaml
# 或每条命令加 --star_dex_conf <sdk-prefix>/share/star_dex/star_dex_l.yaml
```

```bash
cd build
```

公共参数（三个程序都支持）：

| 参数 | 说明 |
|---|---|
| `--side <left\|right>` | 目标手，默认 `right` |
| `--star_dex_conf <path>` | star_dex 产品 yaml **文件**，也支持 `--star_dex_conf=<path>`；未指定时读取 `SDEX_CONFIG_PATH`，两者都未设置则初始化失败 |
| `-h`, `--help` | 显示帮助 |

传输与从站完全由 yaml 决定（`star_dex_l` 走 CANFD/RS485，`star_dex_p` 走 EtherCAT），
无需通过命令行额外指定传输方式或从站参数。配置缺失/无效或设备不可用时返回非 0
并打印 `sdex_status` 含义。

### 3.1 star_dex_auto_detect — 设备发现 / 连通性冒烟

```bash
# 配置决定传输，默认右手；末尾会做关节动作冒烟
./star_dex_auto_detect --side right

# 只读信息，不驱动关节
./star_dex_auto_detect --side right --no-motion

# RS485 扫描波特率/从站号并探测寄存器
./star_dex_auto_detect --side right --rs485-detect /dev/ttyS5 --rs485-quick --rs485-probe
```

专用参数：

- `--rs485-detect <port>`：扫描 RS485 波特率/从站号。
- `--rs485-quick`：quick 模式（115200/460800/5M × 63/64）。
- `--rs485-probe`：用探测结果打开 RS485 并读取寄存器 1000/1006/1082。
- `--no-motion`：跳过末尾的关节动作冒烟。

> `--rs485-detect` 探测在 `sdex_init` 之前独立执行，不依赖配置文件。

### 3.2 star_dex_hand_demo — 综合控制（1~8 单场景，0 全部）

```bash
./star_dex_hand_demo --side right 1
```

| ID | 场景 |
|---|---|
| 1 | 基础位置控制 |
| 2 | 速度 / 力控制（统一关节状态接口） |
| 3 | 高级控制（时间 / 速度插值） |
| 4 | 动作序列（yaml 手势） |
| 5 | 设备信息与参数 |
| 6 | 力 / 触觉传感器 |
| 7 | 交互循环 |
| 8 | 双手控制 |
| 0 | 运行全部（默认） |

### 3.3 star_dex_hand_monitor — 实时监控

```bash
./star_dex_hand_monitor --side right --mode motor --hz 100 --duration 5
./star_dex_hand_monitor --side right --mode force --hz 10 --duration 5
```

| 参数 | 说明 |
|---|---|
| `--mode <mode>` / `[mode]` | 采集模式，默认 `motor` |
| `--hz <n>` | 采样频率，默认 100，范围 1~1000 |
| `--duration <seconds>` | 采集时长，默认 0（持续到 Ctrl+C） |

采集模式：

| 模式 | 内容 |
|---|---|
| `motor` | 角度 / 角速度 / 电流 / 温度 |
| `force` | 六维力（兼容 `touch`/`summary`/`detailed`/`array_pressure` 别名） |
| `proximity` | 指尖接近觉 |
| `sensor_status` | 传感器离线 / CRC 位图 |
| `frame_pdo` | 传感器原始帧 PDO |

> 同一只手/串口上不要同时运行两个示例（例如 `star_dex_hand_monitor` 与
> `star_dex_hand_demo`）：串口没有进程级独占锁，两个进程的通信请求/应答会互相干扰。
> 需要边动边看数据时请在同一进程内完成。

## 4. 配置文件（yaml）

示例自身不携带 yaml。运行期配置由 SDK 提供，安装后在
`<sdk-prefix>/share/star_dex/<product>.yaml`。SDK **不再自动搜索**配置，必须通过
`--star_dex_conf`、`SDEX_CONFIG_PATH` 或 `sdex_set_config_path()` 显式给出 yaml 文件路径；
三者都未设置时初始化返回 `config_failure (-17)`。

| 概念 | 说明 |
|---|---|
| `<product>.yaml` | 产品配置文件名（`star_dex_l` → `star_dex_l.yaml`，`star_dex_p` → `star_dex_p.yaml`）；yaml 内必填 `product:` 字段，仅接受 `star_dex_l` / `star_dex_p` |
| `<sdk-prefix>/share/star_dex/<product>.yaml` | SDK 安装后的产品配置；运行时需显式传入该文件路径 |
| `--star_dex_conf <path>` / `SDEX_CONFIG_PATH` | 指定 yaml **文件**路径（不支持目录）；`--star_dex_conf` 优先于环境变量 |

yaml 决定产品类型（`product:` 字段）与通信传输（CAN 接口名/波特率、RS485 串口/波特率、
从站号和左右手映射）、手势定义（`gesture` 段）等。

### `--star_dex_conf` 与配置路径解析

`--star_dex_conf <path>` / `--star_dex_conf=<path>` 等价于调用 `sdex_set_config_path(<path>)`。
SDK 只按以下优先级解析配置路径，**没有其他自动搜索兜底**：

1. `sdex_set_config_path()` 显式设置 / `--star_dex_conf`
2. 环境变量 `SDEX_CONFIG_PATH`

两者都必须是 **yaml 文件路径**：传入目录会直接报错（提示需要文件路径）；未指定时返回
`config_failure (-17)` 并提示使用 `--star_dex_conf` / `SDEX_CONFIG_PATH` /
`sdex_set_config_path()`；不存在的路径同样导致初始化失败（`ctest` 的 `bad_config` 用例即
验证这一点）。显式配置的文件中 `product:` 缺失或非法也返回 `config_failure (-17)`。

需要临时修改配置时，可复制后显式覆盖：

```bash
mkdir -p config
cp <sdk-prefix>/share/star_dex/star_dex_l.yaml config/
./star_dex_hand_demo --side right --star_dex_conf ./config/star_dex_l.yaml 1
```

**RS485 设备**：`star_dex_l.yaml` 默认 `RS485.*.enable: 1`、CAN `enable: 1`。若设备走 RS485
且本机无 CAN 接口，启动时会打印 `can0/can1 if_nametoindex error`，属无害日志（数据实际走
RS485），可忽略。如需彻底消除可复制一份 yaml 将 `CANFD.*.slave_config.*.enable` 置 0，
运行时用 `--star_dex_conf <yaml>` 指定。

## 5. 功能与接口对照

| 能力 | star_dex 示例做法 |
|---|---|
| 初始化与设备选择 | `sdex_init_no_para()` + `hand_side_t left/right`；产品与传输/从站由 yaml 的 `product:` 与配置决定，`--star_dex_conf` / `SDEX_CONFIG_PATH` 仅指定 yaml 文件路径 |
| 设备信息 | `sdex_id / sdex_dof / sdex_vendor / sdex_software_version / sdex_hardware_version / sdex_barcode / sdex_get_version_info / sdex_get_vendor_info` |
| 关节位置控制 | `sdex_set_joint_state`（示例层归一化 0~1000 位置：`star_dex_l` 原样 0~1000，`star_dex_p` 换算为角度） |
| 定时 / 速度插值 | 示例层 `star_dex_interpolate.h` 线性插值，按周期下发 `sdex_set_joint_state` |
| 速度 / 力控制 | `sdex_set_joint_state` 的 `angular_velocity` / `force`（`star_dex_p` 生效；`star_dex_l` 后端只下发位置） |
| 动作序列 | `sdex_play_gesture(side, name, period_ms)` + `sdex_get_gesture_position`，手势名来自 yaml 的 `gesture` 段（如 `open`/`ok`/`fist`/`victory`/`finger_dance`/`num_dance`） |
| 电机状态 | `sdex_get_angles` / `sdex_get_angle_velocities` / `sdex_get_joint_torques` / `sdex_get_motor_currents` / `sdex_get_temperature` / `sdex_get_joints_status` |
| 触觉 / 压力 / 接近觉 | `sdex_get_forced`（`force6d_t`）、`sdex_get_sensor_status`、`sdex_get_proximities`、`sdex_get_sensor_model_info`、`sdex_get_sensor_frame_pdo`；示例层轮询循环 |
| 双手 / 多设备 | 同一会话内 `left` / `right` 两个 `hand_side_t` |

## 6. 注意事项

- **命令工作目录**：第 3 节命令假设当前目录在构建输出目录 `build/`
  （或把 `./star_dex_*` 换成绝对路径）。
- **无硬件环境**：若配置走 CAN 而本机没有 CAN 接口，程序会持续报
  `can0/can1 if_nametoindex error` 并等待设备上线，需要 Ctrl+C 结束；走 CAN 的真机
  运行前应先起接口，例如 `sudo ip link set can0 up type can bitrate 1000000`，
  或接好 RS485 设备并使用默认启用 RS485 的 yaml。
- **安全**：`hand_demo` 的 4（手势）、7（交互）、8（双手）会驱动关节，运行前确认
  手周围无障碍；固件升级前确认固件镜像匹配。
- **`star_dex_l` 与 `star_dex_p` 单位差异**：前者是 0~1000 位置值，后者是角度（度）。
  示例统一使用 0~1000 归一化位置，`star_dex_p` 以 90° 作为归一化上限（`closed_normalized`
  取 70° 留余量），可按实际机构调整 `c/common/star_dex_common.cpp` 中的换算。
- **`[N/A]` 输出**：`star_dex_p` 上部分接口返回 `not_implemented`（如力矩/温度/电流/限位
  参数），示例统一打印 `[N/A] <status>` 后继续，不伪造数据。
