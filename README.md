# `vex_encos_bridge`

English | [简体中文](README.zh-CN.md)

Standalone **ROS2-free** C++17 500 Hz real-time hardware bridge daemon connecting Encos actuators + YIS130 IMU (`encos_driver` + `joint_sdk`) to `Vex/policy` over standard Eclipse CycloneDDS (`rt/lowstate` / `rt/lowcmd`).

## Local H180 integration

Build the daemon, start a dedicated simulation MQTT broker, and run
`./scripts/run_h180_sim.py --robot h180_head_flex` from this checkout.
The supervisor expects `../vex/vex-sim`, `../vex/vex-policy` and uv. It defaults to
`h180`, DDS domain 42 on `lo` and MQTT at `mqtt://localhost:1883`. Override the
broker with `--mqtt-broker` if that endpoint is shared with hardware.
Use `--headless --duration 600` for a timed run. The supervisor sends no motion commands.
Use the usual MQTT panel to select policies.

The daemon's `--backend mujoco --profile h180 --sim-socket PATH` connects to
`vex-sim --robot h180 --encos-bridge --sim-socket PATH` on Linux. It runs the
same DDS and safety loop with joint-level PVT and simulated IMU feedback.
Hardware remains the default backend. [Local setup and tests](README.zh-CN.md#h180-三进程仿真联调).

## Architecture & Strict Open-Source License Boundary

This daemon isolates the real-time hardware transport and safety loop in a dedicated native C++ process while speaking 100% wire-compatible `unitree_hg` DDS messages (`RobotType::CUSTOM`, `MessageType::HG`, up to 35 DOF — 25 DOF for Hunter130, 29 for H180).

**Strict license boundary:**
- Links **ONLY** open-source components:
  - `Encos::encos_driver` (MIT core + dynamic plugins; `libEthercatPlugin.so` is GPL-3.0-or-later)
  - `joint_sdk::joint_sdk` (MIT, plus its bundled `couple_joint_solver` & `Eigen3`)
  - zstd and libcap (built statically into the driver)
  - **Eclipse CycloneDDS** (`libddsc.so`, `libddscxx.so` — dual-licensed EPL-2.0 OR EDL-1.0 / BSD-3-Clause)
  - The 5 generated BSD-3-Clause `unitree_hg` IDL headers (`LowCmd_`, `LowState_`, `MotorCmd_`, `MotorState_`, `IMUState_`), staged into an isolated build include directory
- **NEVER links closed-source `libunitree_sdk2.a`** and has **ZERO ROS2** dependencies.

## Key Runtime & Safety Features

1. **Config Loader (`config_loader`)**:
   - Loads `control.json` and recursively substitutes `"plugin-replace-me-0"` -> `--adapter` and `"enx-replace-me-0"` -> `--ethercat-interface`.
   - Auto-maps `DoubleCoupleJoint` -> `PVTControlMode::HostKpMotorKd (2)` and `RJoint` -> `PVTControlMode::MotorPVT (0)`.
2. **Shared Adapter & Deterministic Ordering (`EncosRuntime`)**:
   - Always sets `ENCOS_DISABLE_PRIORITY_GUI=1` before adapter init; `--no-mlock` sets `ENCOS_MEMORY_LOCK=none` for offline/Fake testing while real EtherCAT runs keep `mlockall`.
   - Stores joints in a fixed vector in `control.json` order by default or policy order with `--profile h180` (never calls `JointManager::GetStatus()`, avoiding alphabetical-order coupled-joint watchdog asymmetry).
   - Acquires the IMU on the **same `BaseAdapter*`** via the 4-argument `encos::MakeAdapter(type, iface)` overload (no `extend` JSON), using slave 0 and device 0 on bus 7 by default, or bus 0 for H180.
   - Explicit activation handshake (`SetAdaptersSyncMode(false)` -> up to 20×2 ms `CurControl(0,1)` + finite joint status -> ≤1000 ms IMU poll -> `SetAdaptersSyncMode(true)` -> `RuntimeState::Damping`).
   - Single atomic **`adapter_->Commit()`** per 500 Hz `CLOCK_MONOTONIC` `TIMER_ABSTIME` cycle.
3. **IMU Normalization & Units (`imu_math`)**:
   - Gates on `quaternion && angular_velocity` (does not drop frames when `acceleration` is absent).
   - Validates finiteness and `norm > 1e-12`, normalizes WXYZ quaternion, converts `angular_velocity` from **deg/s to rad/s**, computes ZYX `rpy`, and applies optional local `+Y` mounting pitch offset (`--imu-pitch-offset-deg`).
4. **3-Layer Safety FSM**:
   - Starts in `Damping` (`kp=0, kd=--damping-kd`, `pos=q_curr, spd=0, tau=0`, using per-joint `pvt_mode`).
   - Transitions `Damping -> Active` only on a fresh advancing `cmd_seq > 0` with `cmd_op == 1 (PVT_ACTIVE)` (releasing mechanical brakes safely via `SetAdaptersSyncMode(false) -> PosControl(q_curr) -> Brake(false) -> SetAdaptersSyncMode(true)` if present).
   - Holds the last valid command across `Vex/policy`'s 20 ms `SWITCHING` gap, but automatically drops to `Damping` on `cmd_op == 2 (DAMPING)` / `3 (ESTOP)` OR if `cmd_seq` fails to advance for `> --cmd-timeout-ms` (default 150 ms) — protecting against hung clients even if a background DDS thread republishes stale frames.
   - Enters `Fault` on missing feedback or `!adapter_->Ok()`.
5. **Wire Protocol (`rt/lowstate` & `rt/lowcmd`)**:
   - Every `LowState_` and decoded `LowCmd_` uses explicit `std::memset(&msg, 0, sizeof(msg))` before `Crc32Core` so struct padding bytes are always deterministic.
   - `LowState_`: `tick` (ms), `mode_machine` (`1=DAMPING, 2=ACTIVE, 3=FAULT, 4=STOPPING`), `motor_state[i]` (`q, dq, tau_est, temperature[0]=motor_temp, temperature[1]=mos_temp, motorstate=motor_error`), `imu_state` (unit WXYZ `quaternion`, rad/s `gyroscope`, m/s² `accelerometer`, rad `rpy`).
   - `LowCmd_`: `reserve[0] = cmd_seq`, `reserve[1] = cmd_op` (`1=PVT_ACTIVE`, `2=DAMPING`, `3=ESTOP`).
6. **Clean Shutdown Order**:
   - Stops RT loop -> sends damping / `Stop(FullBrake)` / engages brakes -> `DisableLog()` -> destroys all joint handles and `DefaultJointManager` **before** single-owner `encos::DeleteAdapter(adapter_)`.

## Build & Test

Build on Linux x86_64 or aarch64 with CMake 3.24+, a C/C++17 toolchain, GNU Make
and Python 3. GNU Make builds libcap even when the main generator is Ninja.
From the project root, run

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 4
ctest --test-dir build --output-on-failure
```

The first configure downloads pinned archives from GitHub, GitLab and kernel.org
and verifies their SHA-256 hashes. [Dependency definitions](cmake/CMakeLists.txt)
select Encos driver 4.5.2 (Ethercat, Can and Fake), joint_sdk 1.6.8, Eigen 3.4.0,
zstd 1.5.6, libcap 2.73 and GoogleTest 1.14.0. Only the CycloneDDS binaries,
headers and five HG message headers are used from the Unitree SDK archive.
No SDK install or `CMAKE_PREFIX_PATH` is needed.

- Use `-DVEX_ENCOS_BUILD_TESTS=OFF` to skip GoogleTest and all tests.
- Reuse the same build directory for offline rebuilds. After a successful first
  configure, `-DFETCHCONTENT_FULLY_DISCONNECTED=ON` disables downloads.
  To supply an unpacked source tree, use a FetchContent override such as
  `-DFETCHCONTENT_SOURCE_DIR_UNITREE_SDK2=/path/to/unitree_sdk2`.
- [The offline fixture](tests/data/control.json) comes from
  `HunterOpensource/hunter130_deploy` at `a727eb9454cf8eca405fdeb9b8ae7d5bf0b134a2`
  (`src/ec_description/config/control.json`). Override it for tests with
  `-DVEX_HUNTER130_CONTROL_JSON=/path/to/control.json`. It is never installed.

### Architecture presets

The [CMake presets](CMakePresets.json) use Ninja. Each keeps its build and
dependency cache under `build/<preset>/`. The generic commands above still
work for native builds on both x86_64 and AArch64.

| Preset | Build | Tests | Install prefix |
| --- | --- | --- | --- |
| `h180-release` | Native Release, H180 Ethernet plugin and launcher | On | `/opt/vex-encos` |
| `x86_64-release` | Native GCC, Release | On | `/usr/local` |
| `x86_64-debug` | Native GCC, Debug (`-Og -g`) | On | `/usr/local` |
| `h180-thor` | Cross, Jetson Thor ARM64 with H180 Ethernet | Off | `/opt/vex-encos` |
| `aarch64-release` | Cross, Release | Off | `/opt/vex-encos` |
| `aarch64-qemu` | Cross, Release | QEMU | `/opt/vex-encos` |

On x86_64 Linux, use the same preset for all three steps. Substitute
`x86_64-debug` for a debug build.

```bash
cmake --preset x86_64-release
cmake --build --preset x86_64-release
ctest --preset x86_64-release
```

### Cross-compiling H180 for Jetson Thor

Use Ubuntu 24.04 x86_64 to target JetPack 7 / Ubuntu 24.04 ARM64. Install the host prerequisites once, including Clang with BPF support.

```bash
sudo apt install build-essential cmake ninja-build python3 pkg-config clang ubuntu-keyring
./scripts/build_h180_thor.sh
```

The [build script](scripts/build_h180_thor.sh) uses the `h180-thor` preset. If the GCC 13 cross compiler is missing, the script extracts the toolchain under `build/thor-tools/`. The [sysroot script](scripts/prepare_thor_sysroot.sh) downloads ARM64 headers and libraries from Ubuntu Ports into `build/thor-sysroot/` with a separate APT index. It leaves host architectures and sources unchanged. Set `UBUNTU_PORTS_MIRROR` to select a mirror. Rerun the build script for incremental builds.

Copy **`build/h180-thor/vex-encos-h180-thor.tar.gz`** to the Thor and run the offline check there.

```bash
sudo tar -xzf vex-encos-h180-thor.tar.gz -C /opt
/opt/vex-encos/bin/run_h180 --adapter Fake --ethercat-interface fake0 --fake-imu --no-mlock
```

Look for `joints=29`, `adapter=Fake`, `imu_bus=0` and `initial_state=DAMPING`. Press Ctrl+C to exit. Check the dedicated NIC `enP2p1s0` and the H180 permissions below before starting hardware with `/opt/vex-encos/bin/run_h180`. Extraction leaves permissions and service activation to the operator. The service file is under `/opt/vex-encos/share/vex_encos_bridge/`.

With a system GCC 13 cross toolchain, the manual steps are below. If you already have a target root filesystem containing the ARM64 Ethernet development packages, skip the first line and pass `-DCMAKE_SYSROOT=/path/to/rootfs` at configure time.

```bash
./scripts/prepare_thor_sysroot.sh
cmake --preset h180-thor
cmake --build --preset h180-thor
DESTDIR="$PWD/build/h180-thor/stage" cmake --install build/h180-thor
```

### Generic AArch64 cross build without H180 Ethernet

For JetPack 7's Ubuntu 24.04 user space, use an Ubuntu 24.04 x86_64 build
environment. In addition to the native prerequisites, install Ninja, the
GCC 13 cross compilers and ARM64 development libraries.

```bash
sudo apt install ninja-build gcc-13-aarch64-linux-gnu g++-13-aarch64-linux-gnu libc6-dev-arm64-cross
cmake --preset aarch64-release
cmake --build --preset aarch64-release
DESTDIR="$PWD/build/aarch64-release/stage" cmake --install build/aarch64-release
```

Copy the entire `build/aarch64-release/stage/opt/vex-encos/` tree to
`/opt/vex-encos/` on the target, preserving symlinks. To change the target
path, configure with `-DCMAKE_INSTALL_PREFIX=...` and rebuild so the plugin
and service paths match. Staging leaves capabilities and services untouched.

The [AArch64 toolchain](cmake/toolchains/aarch64-linux-gnu.cmake) looks for
`aarch64-linux-gnu-gcc-13` and `aarch64-linux-gnu-g++-13` on `PATH`. For a
custom GCC 13 installation, set `CMAKE_C_COMPILER`, `CMAKE_CXX_COMPILER`
and, if needed, `CMAKE_SYSROOT` using `-D` on the first configure or in
`CMakeUserPresets.json`. On newer distributions, check that the ARM64 glibc
and libstdc++ versions are compatible with the target. Set `-DVEX_HOST_CC=/path/to/cc`
to override the host compiler for libcap's code generator.

Optional tests require `qemu-user` and the host loopback interface `lo`.
For a custom runtime, configure with
`-DCMAKE_CROSSCOMPILING_EMULATOR="qemu-aarch64;-L;/path/to/arm64-root"`.
That root should contain `lib/ld-linux-aarch64.so.1`.

```bash
cmake --preset aarch64-qemu
cmake --build --preset aarch64-qemu
ctest --preset aarch64-qemu
```

## Running

Offline smoke run with Encos `Fake` adapter + loopback DDS (`lo`):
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

For real Hunter130 hardware, use the machine’s own configuration and network interface.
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

## H180

Build natively on x86_64 or AArch64. The [supplier configuration](data/h180_control.json) requires the Ethernet plugin. On Ubuntu 24.04 install the additional dependencies, including Clang with BPF support, and run the offline check.

```bash
sudo apt install ninja-build pkg-config clang libxdp-dev libbpf-dev libsystemd-dev libcap-dev libelf-dev zlib1g-dev libzstd-dev
cmake --preset h180-release
cmake --build --preset h180-release
ctest --preset h180-release
./build/h180-release/run_h180 --adapter Fake --ethercat-interface fake0 --fake-imu --no-mlock
```

Expect `joints=29`, `adapter=Fake`, `imu_bus=0` and `initial_state=DAMPING`. Press Ctrl+C to exit. The Fake adapter replaces the literal hardware adapter in memory. Using only `--fake-imu` still connects to physical motors.

For hardware, verify the dedicated NIC and permissions before running `./build/h180-release/run_h180`. The driver configures `enP2p1s0` from the JSON. The placeholder flag `--ethercat-interface` cannot change this literal name.

- The launcher reads the supplier file directly and sets **`--profile h180`**. The IMU uses slave 0, bus 0 and device 0. Explicit `--imu-bus` values take precedence.
- Keep the profile enabled. The file starts with the waist. The profile maps commands and feedback by name to the FsmPrior `h180_head_flex@v1` and Vex/policy order of left leg, right leg, waist, left arm and right arm. The two passive head joints have no DDS slots. Missing or duplicate names fail before the adapter opens.
- Both arms specify 37.5944 rad/s and 42 N·m for the three shoulder axes, elbow and wrist roll. The SDK clamps PVT speed and feedforward torque commands to the motor ranges of ±30 rad/s and ±30 N·m. Confirm those ranges with the supplier against the firmware.
- After `cmake --install build/h180-release`, the generated service calls `/opt/vex-encos/bin/run_h180`, which reads `share/vex_encos_bridge/h180_control.json` under the install prefix. The Ethernet capability scripts are `set_ethernet_capabilities.sh` and `set_ethernet_network_capabilities.sh` in `lib/encosPlugins/`. Both take the install prefix as their argument. Installation leaves permissions and service activation to the operator.

## System Installation

For a user-local install with tests, run

```bash
./scripts/install_system.sh --prefix "$HOME/.local"
```

The script configures, builds, tests and runs `cmake --install build`.
Use `--skip-tests` to omit tests. The old `--encos-prefix` and
`--unitree-sdk2-dir` options have been removed. For manual builds, set
`-DCMAKE_INSTALL_PREFIX=...` at configure time so the driver and
[systemd unit](deploy/vex-encos-daemon.service.in) use the desired prefix.

CMake installs the Encos and CycloneDDS shared libraries, plugins and helper
programs alongside the daemon. The installed daemon uses the configured plugin
directory automatically. Installing does not grant capabilities or start services.
The optional `--install-service` flag copies the configured unit into
`/etc/systemd/system/` and requires root. Review the interface and provide
`/etc/vex_encos/control.json` before enabling it.
