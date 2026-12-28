# `vex_encos_bridge`

Standalone **ROS2-free** C++17 500 Hz real-time hardware bridge daemon connecting Encos actuators + YIS130 IMU (`encos_driver` + `joint_sdk`) to `Vex/policy` over standard Eclipse CycloneDDS (`rt/lowstate` / `rt/lowcmd`).

## Architecture & Strict Open-Source License Boundary

This daemon isolates the real-time EtherCAT/SOEM transport and safety loop in a dedicated native C++ process while speaking 100% wire-compatible `unitree_hg` DDS messages (`RobotType::CUSTOM`, `MessageType::HG`, up to 35 DOF — 25 DOF for Hunter130).

**Strict license boundary:**
- Links **ONLY** open-source components:
  - `Encos::encos_driver` (MIT core + dynamic plugins; `libEthercatPlugin.so` is GPL-3.0-or-later)
  - `joint_sdk::joint_sdk` (MIT, plus `couple_joint::couple_joint_solver` & `Eigen3`)
  - **Eclipse CycloneDDS** (`libddsc.so`, `libddscxx.so` — dual-licensed EPL-2.0 OR EDL-1.0 / BSD-3-Clause)
  - The 5 generated BSD-3-Clause `unitree_hg` IDL headers (`LowCmd_`, `LowState_`, `MotorCmd_`, `MotorState_`, `IMUState_`), staged into an isolated build include directory
- **NEVER links closed-source `libunitree_sdk2.a`** and has **ZERO ROS2** dependencies.

## Key Runtime & Safety Features

1. **Config Loader (`config_loader`)**:
   - Loads `control.json` and recursively substitutes `"plugin-replace-me-0"` -> `--adapter` and `"enx-replace-me-0"` -> `--ethercat-interface`.
   - Auto-maps `DoubleCoupleJoint` -> `PVTControlMode::HostKpMotorKd (2)` and `RJoint` -> `PVTControlMode::MotorPVT (0)`.
2. **Shared Adapter & Deterministic Ordering (`EncosRuntime`)**:
   - Always sets `ENCOS_DISABLE_PRIORITY_GUI=1` before adapter init; `--no-mlock` sets `ENCOS_MEMORY_LOCK=none` for offline/Fake testing while real EtherCAT runs keep `mlockall`.
   - Stores all joints in a fixed vector in exact `control.json` order (never calls `JointManager::GetStatus()`, avoiding alphabetical-order coupled-joint watchdog asymmetry).
   - Acquires the IMU on the **same `BaseAdapter*`** via the 4-argument `encos::MakeAdapter(type, iface)` overload (no `extend` JSON), addressing `(slave=0, bus=7, imu=0)` by default.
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

```bash
cmake -S /home/wooyme/robot/Encos/vex_encos_bridge \
      -B /home/wooyme/robot/Encos/vex_encos_bridge/build \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_PREFIX_PATH=/home/wooyme/robot/Encos/install
cmake --build /home/wooyme/robot/Encos/vex_encos_bridge/build -j$(nproc)
ctest --test-dir /home/wooyme/robot/Encos/vex_encos_bridge/build --output-on-failure
```

## Running

Offline smoke run with Encos `Fake` adapter + loopback DDS (`lo`):
```bash
./build/vex_encos_dds_daemon \
  --control-json /home/wooyme/robot/Encos/hunter130_deploy/src/ec_description/config/control.json \
  --adapter Fake \
  --ethercat-interface fake0 \
  --dds-interface lo \
  --domain-id 0 \
  --no-mlock \
  --fake-imu
```

Real Hunter130 EtherCAT run:
```bash
./build/vex_encos_dds_daemon \
  --control-json /home/wooyme/robot/Encos/hunter130_deploy/src/ec_description/config/control.json \
  --adapter Ethercat \
  --ethercat-interface enp86s0 \
  --dds-interface lo \
  --domain-id 0 \
  --damping-kd 0.5 \
  --cmd-timeout-ms 150 \
  --imu-bus 7 \
  --imu-pitch-offset-deg 0.0
```

## System Installation

See [install_system.sh](scripts/install_system.sh) and [vex-encos-daemon.service](deploy/vex-encos-daemon.service).
