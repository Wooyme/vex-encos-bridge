# vex_encos_bridge

[English](README.md) | 简体中文

`vex_encos_bridge` 是一个独立的 C++17 硬件桥接进程，默认以 **500 Hz** 运行。它通过 Encos 驱动控制关节、读取 YIS130 IMU，并通过 Eclipse CycloneDDS 与 `Vex/policy` 交换控制指令和状态。整个过程无需 ROS 2。

| DDS 话题 | 桥接进程的动作 | 消息类型 | 内容 |
| --- | --- | --- | --- |
| `rt/lowcmd` | 订阅 | `LowCmd_` | 关节目标值、控制增益、指令序号和操作码 |
| `rt/lowstate` | 发布 | `LowState_` | 关节反馈、IMU 数据和运行状态 |

消息采用 `unitree_hg` 格式。策略端使用 `RobotType::CUSTOM` 和 `MessageType::HG`。协议最多容纳 35 个关节，随项目提供的 Hunter130 测试配置使用其中 25 个。

## 快速开始

### 1. 编译并运行测试

面向 Linux x86_64 和 aarch64。准备好 CMake 3.24 或更高版本、C 编译器、支持 C++17 的 C++ 编译器、GNU Make 和 Python 3。即使主工程使用 Ninja，编译 libcap 仍需 GNU Make。

首次配置需要联网访问 GitHub、GitLab 和 kernel.org。CMake 会自动下载并校验依赖，无需预装 Encos 驱动、关节 SDK 或 CycloneDDS，也无需设置 `CMAKE_PREFIX_PATH`。在项目根目录执行以下命令。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 4
ctest --test-dir build --output-on-failure
```

默认启用 5 项测试，覆盖配置解析、IMU 换算、CRC 校验、Fake 适配器下的状态切换和 DDS 回环通信。测试无需连接机器人。

### 2. 不连接硬件试运行

以下命令使用 Fake 适配器和模拟 IMU，通过本机回环接口 `lo` 收发 DDS 消息。

```bash
./build/vex_encos_dds_daemon \
  --plugin-path ./build/plugins \
  --control-json tests/data/control.json \
  --adapter Fake \
  --ethercat-interface fake0 \
  --dds-interface lo \
  --domain-id 0 \
  --no-mlock \
  --fake-imu
```

启动成功后，日志中应出现 `joints=25` 和 `initial_state=DAMPING`。未收到有效的主动控制指令时，进程会保持阻尼状态。按 `Ctrl+C` 退出，正常关闭后会输出 `Clean shutdown complete.`。

## 按架构构建

[CMake 预设](CMakePresets.json)使用 Ninja，每个预设独立使用 `build/<预设名>/` 下的构建目录和依赖缓存。上面的通用命令仍适用于 x86_64 或 AArch64 主机上的原生构建。

| 预设 | 用途 | 测试 | 安装前缀 |
| --- | --- | --- | --- |
| `x86_64-release` | 本机 GCC，Release | 开启 | `/usr/local` |
| `x86_64-debug` | 本机 GCC，Debug（`-Og -g`） | 开启 | `/usr/local` |
| `aarch64-release` | 交叉编译，Release | 关闭 | `/opt/vex-encos` |
| `aarch64-qemu` | 交叉编译，Release | QEMU | `/opt/vex-encos` |

在 x86_64 Linux 上运行原生测试时，调试版可将以下三条命令中的预设名都换成 `x86_64-debug`。

```bash
cmake --preset x86_64-release
cmake --build --preset x86_64-release
ctest --preset x86_64-release
```

### 交叉编译到 Jetson Thor

以 JetPack 7 的 Ubuntu 24.04 用户空间为目标，建议使用 Ubuntu 24.04 x86_64 构建环境。除原生构建依赖外，安装 Ninja、GCC 13 交叉编译器和 ARM64 开发库。

```bash
sudo apt install ninja-build gcc-13-aarch64-linux-gnu g++-13-aarch64-linux-gnu libc6-dev-arm64-cross
cmake --preset aarch64-release
cmake --build --preset aarch64-release
DESTDIR="$PWD/build/aarch64-release/stage" cmake --install build/aarch64-release
```

将 `build/aarch64-release/stage/opt/vex-encos/` 整个目录复制到目标机的 `/opt/vex-encos/`，保留符号链接。更改目标路径时，配置阶段传入 `-DCMAKE_INSTALL_PREFIX=...` 并重新构建，使插件和服务路径一致。暂存安装不会启动服务或设置权限。

[AArch64 工具链](cmake/toolchains/aarch64-linux-gnu.cmake)默认在 `PATH` 中查找 `aarch64-linux-gnu-gcc-13` 和 `aarch64-linux-gnu-g++-13`。可在首次配置时用 `-DCMAKE_C_COMPILER=...`、`-DCMAKE_CXX_COMPILER=...` 和 `-DCMAKE_SYSROOT=...` 指定其他 GCC 13 工具链和匹配的目标系统文件，也可写进本地 `CMakeUserPresets.json`。在较新的发行版上，请确保所用 ARM64 glibc 和 libstdc++ 与目标机兼容。libcap 的生成器使用宿主机编译器，可通过 `-DVEX_HOST_CC=/path/to/cc` 指定。

可选的 QEMU 测试需要 `qemu-user` 和本机回环接口 `lo`。若 ARM64 运行库不在默认位置，配置时传入 `-DCMAKE_CROSSCOMPILING_EMULATOR="qemu-aarch64;-L;/path/to/arm64-root"`，该目录下应有 `lib/ld-linux-aarch64.so.1`。

```bash
cmake --preset aarch64-qemu
cmake --build --preset aarch64-qemu
ctest --preset aarch64-qemu
```

## 依赖与离线构建

[依赖配置](cmake/CMakeLists.txt)使用 CMake `FetchContent` 固定上游版本或提交，并用 SHA-256 校验下载的归档文件。默认缓存目录为 `build/_deps/`。

| 依赖 | 固定版本或提交 | 用途 |
| --- | --- | --- |
| `EncosTech/encos_driver` | 4.5.2 | 驱动核心和 Ethercat、Can、Fake 动态插件 |
| `EncosTech/joint_sdk` | 1.6.8 | 关节控制，包含耦合关节求解器和 Boost.Preprocessor |
| `amazon-far/unitree_sdk2` | `e7102a43` | 提供 CycloneDDS 和 HG 消息定义 |
| Eigen | 3.4.0 | 关节求解与 IMU 姿态计算 |
| zstd、libcap | 1.5.6、2.73 | 静态链接到驱动，分别用于日志压缩和 Linux 权限管理 |
| GoogleTest | 1.14.0 | 仅在启用测试时下载和构建 |

### 为什么会下载 Unitree SDK

CMake 下载 `unitree_sdk2` 的完整源码归档，以便取得同一提交中配套的 DDS 库和消息定义。构建时跳过 SDK 自身的 CMake 工程，只使用下列资源。

- `thirdparty/include/` 中的 CycloneDDS 头文件。
- `thirdparty/lib/<架构>/` 中的 `libddsc.so` 和 `libddscxx.so`。
- `include/unitree/idl/hg/` 中的 `LowCmd_.hpp`、`LowState_.hpp`、`MotorCmd_.hpp`、`MotorState_.hpp` 和 `IMUState_.hpp`。

[主构建脚本](CMakeLists.txt)将这 5 个 BSD-3-Clause 消息头文件单独复制到 `build/generated_idl_include/`，不把 SDK 的整个头文件目录加入搜索路径，也不链接闭源库 `libunitree_sdk2.a`。

Encos 驱动核心和 joint_sdk 采用 MIT 许可。EtherCAT 插件 `libEthercatPlugin.so` 采用 GPL-3.0-or-later 许可。各组件的许可文件见安装目录下的 `share/vex_encos_bridge/licenses/`。

### 常用 CMake 选项

将所需选项追加到 `cmake -S . -B build` 命令中。

| 选项 | 作用 |
| --- | --- |
| `-DVEX_ENCOS_BUILD_TESTS=OFF` | 跳过 GoogleTest 和测试目标 |
| `-DFETCHCONTENT_FULLY_DISCONNECTED=ON` | 禁止下载。需先在同一构建目录中备齐本次构建所需的依赖 |
| `-DFETCHCONTENT_SOURCE_DIR_UNITREE_SDK2=/path/to/unitree_sdk2` | 改用已解压的 Unitree SDK 源码目录 |
| `-DVEX_HUNTER130_CONTROL_JSON=/path/to/control.json` | 替换测试使用的 Hunter130 配置，不影响守护进程的命令行参数 |

[测试配置](tests/data/control.json)取自 `HunterOpensource/hunter130_deploy` 的提交 `a727eb9454cf8eca405fdeb9b8ae7d5bf0b134a2`，原路径为 `src/ec_description/config/control.json`。安装程序不会将它部署为真机配置。

## 连接 Hunter130 真机

**请使用与机器人匹配的 `control.json`，并核对关节顺序和网卡名称。** 下例中的 `enp86s0` 连接 EtherCAT 总线，`lo` 用于同一台主机上的 DDS 通信。若策略进程位于另一台主机，请将 `--dds-interface` 改为连接策略主机的网络接口，并确保两端的 `--domain-id` 一致。

```bash
./build/vex_encos_dds_daemon \
  --plugin-path ./build/plugins \
  --control-json /etc/vex_encos/control.json \
  --adapter Ethercat \
  --ethercat-interface enp86s0 \
  --dds-interface lo \
  --domain-id 0 \
  --damping-kd 0.5 \
  --cmd-timeout-ms 150 \
  --imu-bus 7 \
  --imu-pitch-offset-deg 0.0
```

从构建目录运行时，用 `--plugin-path ./build/plugins` 加载本次编译的插件。安装后，驱动默认从配置的安装目录加载插件。运行 `./build/vex_encos_dds_daemon --help` 可查看全部参数。

### 关节映射与 IMU

- 加载配置时，程序将嵌套字段中的 `plugin-replace-me-0` 替换为 `--adapter` 的值，将 `enx-replace-me-0` 替换为 `--ethercat-interface` 的值。
- **DDS 数组下标与 `control.json` 中的关节顺序一致**，不按关节名排序。`RJoint` 使用 `MotorPVT (0)`，`DoubleCoupleJoint` 使用 `HostKpMotorKd (2)`。
- 关节和 IMU 共用同一个适配器。IMU 默认地址为从站 `0`、总线 `7`、设备 `0`，可通过 `--imu-slave`、`--imu-bus` 和 `--imu-idx` 修改。
- 程序归一化 WXYZ 四元数，将角速度从度每秒转换为弧度每秒，并按 ZYX 顺序计算欧拉角。`--imu-pitch-offset-deg` 可补偿绕局部 +Y 轴的安装偏角。若仅缺少加速度，程序保留姿态和角速度，并将加速度填零。

## DDS 协议与控制状态

### 策略端如何发送指令

`LowCmd_.motor_cmd[i]` 包含 `q`、`dq`、`tau`、`kp` 和 `kd`。桥接进程会拒绝 CRC 校验失败、包含非有限数值或增益为负的指令。收发两端计算 CRC 时都需要将结构体填充字节清零。

| 字段 | 含义 |
| --- | --- |
| `reserve[0]` | 指令序号 `cmd_seq`。从正整数开始，每次发送新指令时递增 |
| `reserve[1]` | 操作码 `cmd_op`。`1` 请求主动控制，`2` 请求阻尼，`3` 为 `ESTOP` |

**超时判断依据是指令序号的推进时间。** 即使 DDS 线程持续重发同一个序号，也不会刷新看门狗。默认超时时间为 150 ms，可通过 `--cmd-timeout-ms` 调整。策略切换时短暂中断 20 ms，进程会在超时前保持上一条有效指令。

### 如何解读状态反馈

`LowState_.mode_machine` 表示当前运行状态。

| 值 | 状态 | 行为 |
| --- | --- | --- |
| 1 | `DAMPING` | 激活后首先进入阻尼状态。目标位置取当前关节位置，`kp=0`，`kd` 默认为 0.5，目标速度和前馈力矩为零 |
| 2 | `ACTIVE` | 收到序号推进且未超时的主动控制指令，成功释放适用的机械制动器后，执行关节控制 |
| 3 | `FAULT` | 适配器异常、关节反馈缺失或无效、IMU 反馈无效等情况会触发故障处理 |
| 4 | `STOPPING` | 正在停止控制循环并释放资源 |

在 `ACTIVE` 状态下，指令超时、收到 `DAMPING` 或 `ESTOP` 都会让程序回到 `DAMPING`。**这里的 `ESTOP` 只触发软件阻尼，不执行硬件断电。** 恢复主动控制需要新的有效指令。

`LowState_` 还提供以下反馈。

- `tick` 以毫秒计时。
- `motor_state[i]` 包含位置 `q`、速度 `dq`、估计力矩 `tau_est` 和电机错误码 `motorstate`。`temperature[0]` 为电机温度，`temperature[1]` 为 MOS 管温度。
- `imu_state` 包含单位四元数 `quaternion`、角速度 `gyroscope`（rad/s）、加速度 `accelerometer`（m/s²）和欧拉角 `rpy`（rad）。

### 控制周期与退出

激活阶段先检查关节反馈，再等待 IMU 数据，随后切换到同步模式。运行时使用单调时钟和绝对时间调度，默认每 2 ms 执行一个周期。正常情况下，每个周期通过一次 `adapter_->Commit()` 批量提交关节指令。

收到 `SIGINT` 或 `SIGTERM` 后，程序停止实时循环，按当前状态执行阻尼、停机和制动操作，关闭日志，先销毁关节句柄和关节管理器，最后释放共享适配器。

## 安装与 systemd 服务

将程序安装到当前用户目录可运行以下命令。

```bash
./scripts/install_system.sh --prefix "$HOME/.local"
```

[安装脚本](scripts/install_system.sh)依次执行配置、编译、测试和安装。默认安装前缀为 `/usr/local`，可用 `--skip-tests` 跳过测试。旧版的 `--encos-prefix` 和 `--unitree-sdk2-dir` 参数已移除。

安装内容包括守护进程、Encos 和 CycloneDDS 共享库、适配器插件及辅助程序。手动构建时，请在 **CMake 配置阶段** 设置 `-DCMAKE_INSTALL_PREFIX=...`，使驱动的插件路径和 [systemd 服务文件](deploy/vex-encos-daemon.service.in)中的可执行文件路径与安装位置一致。

可选参数 `--install-service` 需要 root 权限，会将生成的服务文件复制到 `/etc/systemd/system/`。脚本不会自动授予 Linux capabilities 或启动服务。启用服务前，请准备好 `/etc/vex_encos/control.json`，核对服务文件中的网卡与 DDS 参数，并按需使用安装前缀下 `lib/encosPlugins/` 中的权限配置脚本。
