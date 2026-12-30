#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "JointManager.h"
#include "adapter/base_adapter.h"
#include "device/imu/imu.h"
#include "vex_encos/config_loader.hpp"
#include "vex_encos/types.hpp"

namespace vex_encos {

/// Returns current CLOCK_MONOTONIC timestamp in nanoseconds.
int64_t MonotonicNowNs() noexcept;

/// Standalone ROS2-free 500 Hz real-time Encos runtime owning both joint_sdk
/// (DefaultJointManager) and encos_driver IMU on a single shared BaseAdapter*.
class EncosRuntime {
public:
    using StateCallback = std::function<void(const LowStateSnapshot&)>;

    enum class BrakeState : uint8_t {
        Unsupported = 0,
        Engaged = 1,
        Released = 2,
    };

    struct JointEntry {
        std::string name;
        std::string type;
        encos::PVTControlMode pvt_mode{encos::PVTControlMode::MotorPVT};
        encos::BaseJointPtr ptr;
        BrakeState brake_state{BrakeState::Unsupported};
        JointFeedback last_feedback{};
    };

    explicit EncosRuntime(RuntimeConfig config);
    ~EncosRuntime();

    EncosRuntime(const EncosRuntime&) = delete;
    EncosRuntime& operator=(const EncosRuntime&) = delete;

    /// Initializes environment guards, DefaultJointManager, shared BaseAdapter*,
    /// all joints in DDS order, mechanical brakes (if present),
    /// IMU handle, and optional SDK Zstd CSV logging.
    void Init();

    /// Runs non-sync activation handshake:
    ///   SetAdaptersSyncMode(false) -> up to 20x2ms CurControl(0,1) + finite joint check
    ///   -> <=1000ms IMU poll -> explicitly SetAdaptersSyncMode(true) -> enter Damping.
    void Activate();

    /// Starts the 500 Hz CLOCK_MONOTONIC TIMER_ABSTIME RT control thread.
    void Start();

    /// Stops the RT control thread (if running), without tearing down hardware yet.
    void StopLoop();

    /// Clean shutdown: stops RT thread -> damping / Stop(FullBrake) / EngageBrake ->
    /// DisableLog -> destroys joints & JointManager BEFORE single-owner DeleteAdapter.
    void Shutdown();

    /// Executes a single deterministic control tick at monotonic timestamp `now_ns`.
    /// Intended to be called either by the 500 Hz RT thread or directly in unit tests
    /// (when the RT thread is not running).
    void StepOnce(int64_t now_ns);

    /// Thread-safe command ingestion (called from DDS reader or unit tests).
    /// Returns true if accepted (valid sizes & finite values); refreshes
    /// `last_seq_change_ns` ONLY when `cmd_seq` actually advances!
    bool SubmitCommand(const LowCmdTarget& cmd, int64_t now_ns = 0);

    /// Registers a non-blocking state callback invoked at the end of each 500 Hz cycle.
    void SetStateCallback(StateCallback callback);

    /// Returns a thread-safe copy of the most recent LowStateSnapshot.
    LowStateSnapshot GetLatestState() const;

    /// Current FSM state (atomic read).
    RuntimeState GetState() const noexcept {
        return state_.load(std::memory_order_acquire);
    }

    /// Last fault reason string (empty if no fault).
    std::string GetFaultReason() const;

    /// Number of configured joints (DDS order).
    std::size_t NumJoints() const noexcept { return joints_.size(); }

    /// Joint metadata in DDS order.
    const std::vector<JointMeta>& GetJointMeta() const noexcept {
        return control_config_.joint_meta;
    }

    const std::string& GetAdapterType() const noexcept { return control_config_.primary_adapter_type; }
    const std::string& GetAdapterName() const noexcept { return control_config_.primary_adapter_name; }

    /// Non-owning access to the shared BaseAdapter* (for diagnostics / Fake test inspection).
    encos::BaseAdapter* GetAdapter() const noexcept { return adapter_; }

    /// Total 500 Hz ticks executed.
    uint64_t GetCycleCount() const noexcept {
        return cycle_count_.load(std::memory_order_acquire);
    }

    /// Count of rejected/invalid commands.
    uint64_t GetRejectedCommandCount() const noexcept {
        return rejected_cmd_count_.load(std::memory_order_acquire);
    }

private:
    struct CommandSlot {
        LowCmdTarget cmd;
        uint32_t last_seen_seq{0};
        int64_t last_seq_change_ns{0};
        int64_t last_rx_ns{0};
        bool has_received{false};
    };

    void RunRtLoop();
    bool EngageBrake(JointEntry& joint);
    bool ReleaseBrake(JointEntry& joint);
    bool ReleaseAllEngagedBrakes();
    void EngageAllReleasedBrakes();
    void TransitionToFault(const std::string& reason);
    void DispatchDampingCommands();
    void DispatchFaultCommands(const std::vector<bool>& joint_feedback_ok);
    void DispatchActiveCommands(const LowCmdTarget& cmd);

    RuntimeConfig config_;
    ControlConfig control_config_;

    std::unique_ptr<encos::DefaultJointManager> manager_;
    encos::BaseAdapter* adapter_{nullptr};
    encos::Imu* imu_{nullptr};
    std::vector<JointEntry> joints_;

    bool initialized_{false};
    bool activated_{false};
    bool sdk_log_enabled_{false};
    int64_t start_ns_{0};

    std::atomic<RuntimeState> state_{RuntimeState::Uninitialized};
    std::atomic<bool> running_{false};
    std::atomic<uint64_t> cycle_count_{0};
    std::atomic<uint64_t> rejected_cmd_count_{0};
    int64_t damping_entry_change_ns_{0};

    ImuSample last_imu_{};

    mutable std::mutex cmd_mutex_;
    CommandSlot cmd_slot_{};

    mutable std::mutex state_mutex_;
    LowStateSnapshot latest_state_{};
    std::string fault_reason_;

    mutable std::mutex callback_mutex_;
    StateCallback state_callback_;

    std::thread rt_thread_;
};

}  // namespace vex_encos
