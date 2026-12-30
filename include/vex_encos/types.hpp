#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace vex_encos {

inline constexpr std::size_t kMaxHgMotors = 35;

/// Runtime safety FSM state exposed via LowState_.mode_machine().
enum class RuntimeState : uint8_t {
    Uninitialized = 0,
    Damping = 1,
    Active = 2,
    Fault = 3,
    Stopping = 4,
};

inline const char* RuntimeStateName(RuntimeState state) noexcept {
    switch (state) {
        case RuntimeState::Uninitialized:
            return "UNINITIALIZED";
        case RuntimeState::Damping:
            return "DAMPING";
        case RuntimeState::Active:
            return "ACTIVE";
        case RuntimeState::Fault:
            return "FAULT";
        case RuntimeState::Stopping:
            return "STOPPING";
    }
    return "UNKNOWN";
}

/// Wire command opcode carried in LowCmd_.reserve()[1] for RobotType::CUSTOM.
enum class CmdOp : uint32_t {
    None = 0,
    PvtActive = 1,
    Damping = 2,
    Estop = 3,
};

inline const char* CmdOpName(CmdOp op) noexcept {
    switch (op) {
        case CmdOp::None:
            return "NONE";
        case CmdOp::PvtActive:
            return "PVT_ACTIVE";
        case CmdOp::Damping:
            return "DAMPING";
        case CmdOp::Estop:
            return "ESTOP";
    }
    return "UNKNOWN";
}

/// IMU source selection for EncosRuntime.
enum class ImuMode : uint8_t {
    Hardware = 0,
    FakeIdentity = 1,
};

/// Normalized SI IMU state (pelvis Z-up frame).
struct ImuSample {
    std::array<float, 4> quaternion{1.0f, 0.0f, 0.0f, 0.0f};  // WXYZ, unit norm
    std::array<float, 3> gyroscope{0.0f, 0.0f, 0.0f};         // rad/s
    std::array<float, 3> accelerometer{0.0f, 0.0f, 0.0f};     // m/s^2
    std::array<float, 3> rpy{0.0f, 0.0f, 0.0f};               // rad (roll, pitch, yaw)
    bool valid{false};
};

/// Per-joint SI feedback snapshot.
struct JointFeedback {
    float q{0.0f};
    float dq{0.0f};
    float ddq{0.0f};
    float tau_est{0.0f};
    float motor_temp{0.0f};
    float mos_temp{0.0f};
    uint32_t motor_error{0};
    bool valid{false};
};

/// Atomic state snapshot published at 500 Hz.
struct LowStateSnapshot {
    uint32_t tick_ms{0};
    int64_t timestamp_ns{0};
    uint64_t cycle_count{0};
    RuntimeState state{RuntimeState::Uninitialized};
    ImuSample imu{};
    std::vector<JointFeedback> joints;
};

/// Incoming command parsed from rt/lowcmd (or submitted directly in tests).
struct LowCmdTarget {
    uint32_t cmd_seq{0};
    CmdOp cmd_op{CmdOp::None};
    std::vector<float> q;
    std::vector<float> dq;
    std::vector<float> tau;
    std::vector<float> kp;
    std::vector<float> kd;
};

/// Configuration for EncosRuntime.
struct RuntimeConfig {
    std::string control_json_path;
    std::string adapter_type{"Ethercat"};
    std::string ethercat_interface{"enp86s0"};
    int status_max_life_cycle{10};
    double rate_hz{500.0};
    float damping_kd{0.5f};
    int cmd_timeout_ms{150};
    int imu_slave_idx{0};
    int imu_bus_idx{7};
    int imu_idx{0};
    ImuMode imu_mode{ImuMode::Hardware};
    double imu_pitch_offset_deg{0.0};
    std::string sdk_log_dir;
    std::string plugin_path;
    bool no_mlock{false};
    int rt_thread_priority{48};
    bool fake_disable_position_error{true};
    int activation_joint_max_attempts{20};
    int activation_joint_retry_delay_ms{2};
    int activation_imu_timeout_ms{1000};
    int activation_imu_poll_delay_ms{5};
    bool h180_joint_order{false};
    bool mujoco{false};
    std::string sim_socket;

    void UseH180Profile() noexcept {
        h180_joint_order = true;
        imu_bus_idx = 0;
    }
};

}  // namespace vex_encos
