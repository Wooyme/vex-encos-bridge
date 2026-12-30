#include "vex_encos/encos_runtime.hpp"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <utility>

#include "adapter/fake_adapter_control.h"
#include "bus/bus.h"
#include "encos/encos_driver.h"
#include "utils/thread_priority.h"
#include "vex_encos/imu_math.hpp"

namespace vex_encos {
namespace {

constexpr int64_t kNsPerSec = 1'000'000'000LL;
constexpr int64_t kNsPerMs = 1'000'000LL;

bool IsFiniteJointStatus(const encos::JointStatus& s) noexcept {
    return std::isfinite(s.pos) && std::isfinite(s.spd) && std::isfinite(s.tor) &&
           std::isfinite(s.mosTemperature) && std::isfinite(s.motorTemperature);
}

void AddNs(timespec& ts, int64_t delta_ns) noexcept {
    const int64_t total_ns = static_cast<int64_t>(ts.tv_nsec) + delta_ns;
    ts.tv_sec += static_cast<time_t>(total_ns / kNsPerSec);
    int64_t rem = total_ns % kNsPerSec;
    if (rem < 0) {
        rem += kNsPerSec;
        ts.tv_sec -= 1;
    }
    ts.tv_nsec = static_cast<long>(rem);
}

int64_t TimespecToNs(const timespec& ts) noexcept {
    return static_cast<int64_t>(ts.tv_sec) * kNsPerSec + static_cast<int64_t>(ts.tv_nsec);
}

}  // namespace

int64_t MonotonicNowNs() noexcept {
    timespec ts{};
    ::clock_gettime(CLOCK_MONOTONIC, &ts);
    return TimespecToNs(ts);
}

EncosRuntime::EncosRuntime(RuntimeConfig config) : config_(std::move(config)) {}

EncosRuntime::~EncosRuntime() {
    Shutdown();
}

void EncosRuntime::Init() {
    if (initialized_) {
        throw std::logic_error("EncosRuntime::Init() called more than once");
    }

    if (config_.status_max_life_cycle <= 0) {
        throw std::invalid_argument("status_max_life_cycle must be positive");
    }
    if (!std::isfinite(config_.rate_hz) || config_.rate_hz <= 0.0) {
        throw std::invalid_argument("rate_hz must be finite and positive");
    }
    if (!std::isfinite(config_.damping_kd) || config_.damping_kd < 0.0f) {
        throw std::invalid_argument("damping_kd must be finite and non-negative");
    }
    if (config_.cmd_timeout_ms <= 0) {
        throw std::invalid_argument("cmd_timeout_ms must be positive");
    }
    if (!std::isfinite(config_.imu_pitch_offset_deg)) {
        throw std::invalid_argument("imu_pitch_offset_deg must be finite");
    }

    // Always disable GUI pkexec prompt on headless hosts before any adapter creation.
    ::setenv("ENCOS_DISABLE_PRIORITY_GUI", "1", 1);
    if (config_.no_mlock) {
        ::setenv("ENCOS_MEMORY_LOCK", "none", 1);
    }
    if (!config_.plugin_path.empty()) {
        encos::SetPluginPath(config_.plugin_path);
    }

    control_config_ = LoadControlConfig(config_.control_json_path,
                                        config_.adapter_type,
                                        config_.ethercat_interface);
    if (config_.h180_joint_order) {
        ApplyH180JointOrder(control_config_);
    }

    try {
        manager_ = std::make_unique<encos::DefaultJointManager>();

        for (const auto& adapter_json : control_config_.adapters) {
            manager_->CreateAdapter(adapter_json);
        }

        // Reuse the EXACT same BaseAdapter* created by JointManager via the 4-arg
        // MakeAdapter overload (NO extend JSON -> zero side effects / no UpdateBusExtend).
        adapter_ = encos::MakeAdapter(control_config_.primary_adapter_type,
                                      control_config_.primary_adapter_name);
        if (!adapter_) {
            throw std::runtime_error("Failed to acquire shared BaseAdapter* for '" +
                                     control_config_.primary_adapter_type + "' / '" +
                                     control_config_.primary_adapter_name + "'");
        }

        // For Fake adapter (offline testing), enable auto-created motors BEFORE AddJoint()
        // so DoubleCoupleJoint MasterJoint initial position probing succeeds.
        if (auto* fake_ctrl = adapter_->GetFakeAdapterControl()) {
            fake_ctrl->EnableAutoCreateMotor();
            fake_ctrl->SetReplyMode(encos::FakeReplyMode::Automatic);
            if (config_.fake_disable_position_error) {
                fake_ctrl->EnablePositionError(false);
            }
        }

        manager_->SetAdaptersStatusMaxLifeCycle(config_.status_max_life_cycle);

        // Add all joints in DDS order into fixed joints_ vector.
        // NEVER use manager_->GetStatus() (std::map alphabetical watchdog asymmetry bug).
        joints_.clear();
        joints_.reserve(control_config_.joints.size());
        for (std::size_t i = 0; i < control_config_.joints.size(); ++i) {
            const auto& joint_json = control_config_.joints[i];
            const auto& meta = control_config_.joint_meta[i];
            encos::BaseJointPtr ptr = manager_->AddJoint(joint_json);
            if (!ptr) {
                throw std::runtime_error("JointManager::AddJoint returned null for '" +
                                         meta.name + "'");
            }
            JointEntry entry;
            entry.name = meta.name;
            entry.type = meta.type;
            entry.pvt_mode = meta.pvt_mode;
            entry.ptr = std::move(ptr);
            entry.brake_state = BrakeState::Unsupported;
            joints_.push_back(std::move(entry));
        }

        // Query mechanical brakes only after all joints (including coupled pairs) are bound.
        for (auto& joint : joints_) {
            if (!joint.ptr->HasBrake()) {
                continue;
            }
            joint.brake_state = BrakeState::Released;
            if (!EngageBrake(joint)) {
                throw std::runtime_error("Failed to engage mechanical brake on joint '" +
                                         joint.name + "' during Init()");
            }
        }

        // Acquire IMU on the exact same shared BaseAdapter*.
        if (config_.imu_mode == ImuMode::Hardware) {
            encos::Bus* imu_bus = adapter_->GetBus(config_.imu_slave_idx, config_.imu_bus_idx);
            if (!imu_bus) {
                throw std::runtime_error("Failed to get IMU bus (" +
                                         std::to_string(config_.imu_slave_idx) + ":" +
                                         std::to_string(config_.imu_bus_idx) + ")");
            }
            imu_ = imu_bus->GetImu(config_.imu_idx);
            if (!imu_) {
                throw std::runtime_error("Failed to get IMU device index " +
                                         std::to_string(config_.imu_idx));
            }
        } else {
            imu_ = nullptr;
            last_imu_ = MakeFakeIdentityImu(config_.imu_pitch_offset_deg);
        }

        if (!config_.sdk_log_dir.empty()) {
            manager_->EnableLog(std::filesystem::path(config_.sdk_log_dir));
            sdk_log_enabled_ = true;
        }

        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            latest_state_.joints.assign(joints_.size(), JointFeedback{});
            latest_state_.state = RuntimeState::Uninitialized;
            latest_state_.imu = last_imu_;
            fault_reason_.clear();
        }

        initialized_ = true;
    } catch (...) {
        // Ensure clean reverse destruction order on Init failure.
        if (sdk_log_enabled_ && manager_) {
            try {
                manager_->DisableLog();
            } catch (...) {
            }
            sdk_log_enabled_ = false;
        }
        joints_.clear();
        manager_.reset();
        imu_ = nullptr;
        if (adapter_) {
            encos::DeleteAdapter(adapter_);
            adapter_ = nullptr;
        }
        throw;
    }
}

void EncosRuntime::Activate() {
    if (!initialized_) {
        throw std::logic_error("EncosRuntime::Activate() called before Init()");
    }
    if (activated_) {
        return;
    }

    // Activation handshake runs in non-sync mode so feedback probes transmit immediately.
    manager_->SetAdaptersSyncMode(false);

    bool all_joints_valid = false;
    std::vector<encos::JointStatus> initial_statuses(joints_.size());

    for (int attempt = 0; attempt < config_.activation_joint_max_attempts; ++attempt) {
        // Issue zero-current probe for all joints in DDS order first
        // (so coupled Slave+Master pairs complete their 2-call batch before status read).
        for (const auto& joint : joints_) {
            joint.ptr->CurControl(0.0f, 1);
        }

        std::size_t valid_count = 0;
        for (std::size_t i = 0; i < joints_.size(); ++i) {
            const auto status = joints_[i].ptr->GetStatus(false, 1);
            if (status && IsFiniteJointStatus(*status)) {
                initial_statuses[i] = *status;
                ++valid_count;
            }
        }

        if (valid_count == joints_.size()) {
            all_joints_valid = true;
            break;
        }

        if (attempt + 1 < config_.activation_joint_max_attempts) {
            std::this_thread::sleep_for(
                std::chrono::milliseconds(config_.activation_joint_retry_delay_ms));
        }
    }

    if (!all_joints_valid) {
        throw std::runtime_error("Activation timed out waiting for finite feedback from all " +
                                 std::to_string(joints_.size()) + " joints");
    }

    for (std::size_t i = 0; i < joints_.size(); ++i) {
        const auto& s = initial_statuses[i];
        joints_[i].last_feedback.q = s.pos;
        joints_[i].last_feedback.dq = s.spd;
        joints_[i].last_feedback.ddq = 0.0f;
        joints_[i].last_feedback.tau_est = s.tor;
        joints_[i].last_feedback.motor_temp = s.motorTemperature;
        joints_[i].last_feedback.mos_temp = s.mosTemperature;
        joints_[i].last_feedback.motor_error = static_cast<uint32_t>(s.error);
        joints_[i].last_feedback.valid = true;
    }

    // IMU activation poll (<= 1000 ms by default) for Hardware mode.
    if (config_.imu_mode == ImuMode::Hardware) {
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(config_.activation_imu_timeout_ms);
        bool imu_ready = false;
        while (true) {
            ImuSample sample;
            if (ConvertImuStatus(imu_->GetStatus(), config_.imu_pitch_offset_deg, sample)) {
                last_imu_ = sample;
                imu_ready = true;
                break;
            }
            if (std::chrono::steady_clock::now() >= deadline) {
                break;
            }
            std::this_thread::sleep_for(
                std::chrono::milliseconds(config_.activation_imu_poll_delay_ms));
        }
        if (!imu_ready) {
            throw std::runtime_error(
                "Activation timed out waiting for valid IMU feedback (quaternion + angular_velocity)");
        }
    } else {
        last_imu_ = MakeFakeIdentityImu(config_.imu_pitch_offset_deg);
    }

    // Explicitly enable soft-sync mode across all buses after activation so the
    // 500 Hz loop batches all commands into a single atomic adapter_->Commit().
    manager_->SetAdaptersSyncMode(true);
    adapter_->SetSyncMode(true);

    start_ns_ = MonotonicNowNs();
    damping_entry_change_ns_ = 0;
    state_.store(RuntimeState::Damping, std::memory_order_release);
    activated_ = true;

    LowStateSnapshot snap;
    snap.tick_ms = 0;
    snap.timestamp_ns = start_ns_;
    snap.cycle_count = 0;
    snap.state = RuntimeState::Damping;
    snap.imu = last_imu_;
    snap.joints.reserve(joints_.size());
    for (const auto& j : joints_) {
        snap.joints.push_back(j.last_feedback);
    }
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        latest_state_ = snap;
    }
}

void EncosRuntime::Start() {
    if (!activated_) {
        throw std::logic_error("EncosRuntime::Start() called before Activate()");
    }
    if (running_.exchange(true, std::memory_order_acq_rel)) {
        return;
    }
    rt_thread_ = std::thread(&EncosRuntime::RunRtLoop, this);
}

void EncosRuntime::StopLoop() {
    if (running_.exchange(false, std::memory_order_acq_rel)) {
        if (rt_thread_.joinable()) {
            rt_thread_.join();
        }
    } else if (rt_thread_.joinable()) {
        rt_thread_.join();
    }
}

void EncosRuntime::Shutdown() {
    StopLoop();

    if (!initialized_) {
        return;
    }

    const RuntimeState prev_state =
        state_.exchange(RuntimeState::Stopping, std::memory_order_acq_rel);

    if (adapter_ && !joints_.empty()) {
        // 1. Send one damping frame if activated and not already faulted, then Stop(FullBrake)
        //    and engage any mechanical brakes.
        if (prev_state != RuntimeState::Fault) {
            try {
                if (activated_ && adapter_->Ok()) {
                    DispatchDampingCommands();
                    adapter_->Commit();
                }
            } catch (const std::exception& ex) {
                std::cerr << "[vex_encos] Shutdown damping warning: " << ex.what() << "\n";
            } catch (...) {
            }
        }

        try {
            manager_->SetAdaptersSyncMode(false);
        } catch (...) {
        }

        for (auto& joint : joints_) {
            if (!joint.ptr) {
                continue;
            }
            try {
                joint.ptr->Stop(encos::MotorStopMode::FullBrake, 0.0f, 1);
            } catch (const std::exception& ex) {
                std::cerr << "[vex_encos] Shutdown Stop(FullBrake) warning on '" << joint.name
                          << "': " << ex.what() << "\n";
            } catch (...) {
            }
        }

        EngageAllReleasedBrakes();
    }

    // 2. Flush & disable SDK Zstd CSV logs before tearing down joints.
    if (sdk_log_enabled_ && manager_) {
        try {
            manager_->DisableLog();
        } catch (const std::exception& ex) {
            std::cerr << "[vex_encos] Shutdown DisableLog warning: " << ex.what() << "\n";
        } catch (...) {
        }
        sdk_log_enabled_ = false;
    }

    // 3. CRITICAL DESTRUCTION ORDER:
    //    Drop all BaseJointPtr handles and destroy DefaultJointManager (which unregisters
    //    motor RX callbacks) BEFORE single-owner encos::DeleteAdapter(adapter_).
    joints_.clear();
    manager_.reset();
    imu_ = nullptr;

    if (adapter_) {
        encos::DeleteAdapter(adapter_);
        adapter_ = nullptr;
    }

    activated_ = false;
    initialized_ = false;
}

bool EncosRuntime::SubmitCommand(const LowCmdTarget& cmd, int64_t now_ns) {
    const std::size_t n = joints_.size();
    if (n == 0 || cmd.q.size() < n || cmd.dq.size() < n || cmd.tau.size() < n ||
        cmd.kp.size() < n || cmd.kd.size() < n) {
        rejected_cmd_count_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }

    for (std::size_t i = 0; i < n; ++i) {
        if (!std::isfinite(cmd.q[i]) || !std::isfinite(cmd.dq[i]) || !std::isfinite(cmd.tau[i]) ||
            !std::isfinite(cmd.kp[i]) || !std::isfinite(cmd.kd[i]) || cmd.kp[i] < 0.0f ||
            cmd.kd[i] < 0.0f) {
            rejected_cmd_count_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
    }

    const int64_t ts_ns = (now_ns > 0) ? now_ns : MonotonicNowNs();
    const int64_t timeout_ns = static_cast<int64_t>(config_.cmd_timeout_ms) * kNsPerMs;

    std::lock_guard<std::mutex> lock(cmd_mutex_);
    const bool stream_was_stale =
        !cmd_slot_.has_received || ((ts_ns - cmd_slot_.last_seq_change_ns) > timeout_ns);
    const bool stream_was_silent =
        !cmd_slot_.has_received || ((ts_ns - cmd_slot_.last_rx_ns) > timeout_ns);

    bool seq_advanced = false;
    if (cmd.cmd_seq > 0) {
        if (!cmd_slot_.has_received) {
            seq_advanced = true;
        } else {
            const int32_t seq_delta =
                static_cast<int32_t>(cmd.cmd_seq - cmd_slot_.last_seen_seq);
            if (seq_delta > 0) {
                seq_advanced = true;
            } else if (stream_was_stale &&
                       (cmd.cmd_seq != cmd_slot_.last_seen_seq || stream_was_silent)) {
                // Allow a restarted policy client (e.g. restarting cmd_seq from 1)
                // to take over cleanly after the previous stream timed out.
                seq_advanced = true;
            }
        }
    }

    cmd_slot_.last_rx_ns = ts_ns;

    // CRITICAL SAFETY RULE: ONLY refresh last_seq_change_ns when cmd_seq actually advances!
    // If a client hangs and its background writer republishes the same cmd_seq forever,
    // last_seq_change_ns does NOT move and the watchdog transitions to Damping.
    if (seq_advanced) {
        cmd_slot_.cmd = cmd;
        cmd_slot_.last_seen_seq = cmd.cmd_seq;
        cmd_slot_.last_seq_change_ns = ts_ns;
        cmd_slot_.has_received = true;
    }

    return true;
}

void EncosRuntime::SetStateCallback(StateCallback callback) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    state_callback_ = std::move(callback);
}

LowStateSnapshot EncosRuntime::GetLatestState() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return latest_state_;
}

std::string EncosRuntime::GetFaultReason() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return fault_reason_;
}

void EncosRuntime::RunRtLoop() {
    // Best-effort SCHED_FIFO priority (48 < driver comms 50).
    // Fails gracefully in unprivileged environments or tests.
    if (config_.rt_thread_priority > 0) {
        const bool ok = encos::utils::SetCurrentThreadPriority(config_.rt_thread_priority);
        if (!ok) {
            std::cerr << "[vex_encos] Note: SetCurrentThreadPriority(" << config_.rt_thread_priority
                      << ") unavailable (running with normal scheduling)\n";
        }
    }

    const int64_t period_ns =
        std::max<int64_t>(100'000LL, static_cast<int64_t>(std::llround(1.0e9 / config_.rate_hz)));

    timespec next_wake{};
    ::clock_gettime(CLOCK_MONOTONIC, &next_wake);

    while (running_.load(std::memory_order_acquire)) {
        const int64_t now_ns = MonotonicNowNs();
        StepOnce(now_ns);

        AddNs(next_wake, period_ns);
        const int64_t after_ns = MonotonicNowNs();
        if (after_ns > TimespecToNs(next_wake) + period_ns) {
            // Resync schedule after severe stall to avoid burst catch-up ticks.
            ::clock_gettime(CLOCK_MONOTONIC, &next_wake);
            AddNs(next_wake, period_ns);
        }

        while (running_.load(std::memory_order_acquire)) {
            const int rc = ::clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_wake, nullptr);
            if (rc == 0) {
                break;
            }
            if (rc != EINTR) {
                break;
            }
        }
    }
}

void EncosRuntime::StepOnce(int64_t now_ns) {
    if (!activated_) {
        return;
    }

    const uint64_t cycle = cycle_count_.fetch_add(1, std::memory_order_acq_rel) + 1;

    // 1. Check adapter health.
    const bool adapter_ok = (adapter_ != nullptr) && adapter_->Ok();
    if (!adapter_ok) {
        TransitionToFault("Adapter reported !Ok()");
    }

    // 2. Read all joints in fixed DDS order (NEVER manager_->GetStatus()).
    std::vector<bool> joint_ok(joints_.size(), false);
    std::string missing_joint_name;
    for (std::size_t i = 0; i < joints_.size(); ++i) {
        auto& joint = joints_[i];
        try {
            const auto status = joint.ptr->GetStatus(false, 1);
            if (status && IsFiniteJointStatus(*status)) {
                joint.last_feedback.q = status->pos;
                joint.last_feedback.dq = status->spd;
                joint.last_feedback.ddq = 0.0f;
                joint.last_feedback.tau_est = status->tor;
                joint.last_feedback.motor_temp = status->motorTemperature;
                joint.last_feedback.mos_temp = status->mosTemperature;
                joint.last_feedback.motor_error = static_cast<uint32_t>(status->error);
                joint.last_feedback.valid = true;
                joint_ok[i] = true;
            } else {
                joint.last_feedback.valid = false;
                if (missing_joint_name.empty()) {
                    missing_joint_name = joint.name;
                }
                if (joint.brake_state == BrakeState::Released) {
                    EngageBrake(joint);
                }
            }
        } catch (const std::exception& ex) {
            joint.last_feedback.valid = false;
            if (missing_joint_name.empty()) {
                missing_joint_name = joint.name + " (" + ex.what() + ")";
            }
        }
    }

    if (!missing_joint_name.empty()) {
        TransitionToFault("Missing or non-finite feedback on joint '" + missing_joint_name + "'");
    }

    // 3. Read IMU.
    if (config_.imu_mode == ImuMode::Hardware) {
        ImuSample sample;
        if (imu_ && ConvertImuStatus(imu_->GetStatus(), config_.imu_pitch_offset_deg, sample)) {
            last_imu_ = sample;
        } else {
            last_imu_.valid = false;
            TransitionToFault("Missing or invalid IMU feedback");
        }
    } else {
        last_imu_ = MakeFakeIdentityImu(config_.imu_pitch_offset_deg);
    }

    // 4. Evaluate 3-layer safety FSM.
    CommandSlot slot;
    {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        slot = cmd_slot_;
    }

    RuntimeState current_state = state_.load(std::memory_order_acquire);
    const int64_t timeout_ns = static_cast<int64_t>(config_.cmd_timeout_ms) * kNsPerMs;
    const bool cmd_fresh = slot.has_received && (slot.cmd.cmd_seq > 0) &&
                           ((now_ns - slot.last_seq_change_ns) <= timeout_ns);

    if (current_state == RuntimeState::Damping) {
        const bool is_new_active_cmd = cmd_fresh && (slot.cmd.cmd_op == CmdOp::PvtActive) &&
                                       (slot.last_seq_change_ns > damping_entry_change_ns_);
        if (is_new_active_cmd) {
            if (ReleaseAllEngagedBrakes()) {
                current_state = RuntimeState::Active;
                state_.store(current_state, std::memory_order_release);
            } else {
                TransitionToFault("Failed to release mechanical brake when entering Active");
                current_state = RuntimeState::Fault;
            }
        }
    } else if (current_state == RuntimeState::Active) {
        if (!cmd_fresh || slot.cmd.cmd_op == CmdOp::Damping || slot.cmd.cmd_op == CmdOp::Estop ||
            slot.cmd.cmd_op != CmdOp::PvtActive) {
            damping_entry_change_ns_ = slot.last_seq_change_ns;
            current_state = RuntimeState::Damping;
            state_.store(current_state, std::memory_order_release);
        }
    }

    // 5. Dispatch commands according to FSM state + single atomic adapter_->Commit().
    try {
        if (current_state == RuntimeState::Active) {
            DispatchActiveCommands(slot.cmd);
        } else if (current_state == RuntimeState::Damping) {
            DispatchDampingCommands();
        } else {
            DispatchFaultCommands(joint_ok);
        }

        if (adapter_) {
            adapter_->Commit();
        }
    } catch (const std::exception& ex) {
        TransitionToFault(std::string("Command dispatch/commit failed: ") + ex.what());
        current_state = RuntimeState::Fault;
        try {
            // Pass empty feedback vector so fault fallback immediately issues
            // non-blocking Stop(FullBrake) instead of blocking PVT retries.
            DispatchFaultCommands({});
            if (adapter_) {
                adapter_->Commit();
            }
        } catch (...) {
        }
    }

    // 6. Build and publish LowStateSnapshot.
    LowStateSnapshot snap;
    const int64_t elapsed_ms = std::max<int64_t>(0, (now_ns - start_ns_) / kNsPerMs);
    snap.tick_ms = static_cast<uint32_t>(elapsed_ms);
    snap.timestamp_ns = now_ns;
    snap.cycle_count = cycle;
    snap.state = current_state;
    snap.imu = last_imu_;
    snap.joints.reserve(joints_.size());
    for (const auto& j : joints_) {
        snap.joints.push_back(j.last_feedback);
    }

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        latest_state_ = snap;
    }

    StateCallback cb;
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        cb = state_callback_;
    }
    if (cb) {
        cb(snap);
    }
}

void EncosRuntime::TransitionToFault(const std::string& reason) {
    const RuntimeState prev = state_.exchange(RuntimeState::Fault, std::memory_order_acq_rel);
    if (prev != RuntimeState::Fault) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        fault_reason_ = reason;
        std::cerr << "[vex_encos] FAULT latched: " << reason << "\n";
    }
}

void EncosRuntime::DispatchDampingCommands() {
    for (auto& joint : joints_) {
        const float q_curr = joint.last_feedback.q;
        joint.ptr->PVTControl(0.0f, config_.damping_kd, q_curr, 0.0f, 0.0f, joint.pvt_mode);
    }
}

void EncosRuntime::DispatchActiveCommands(const LowCmdTarget& cmd) {
    for (std::size_t i = 0; i < joints_.size(); ++i) {
        auto& joint = joints_[i];
        joint.ptr->PVTControl(cmd.kp[i], cmd.kd[i], cmd.q[i], cmd.dq[i], cmd.tau[i], joint.pvt_mode);
    }
}

void EncosRuntime::DispatchFaultCommands(const std::vector<bool>& joint_feedback_ok) {
    EngageAllReleasedBrakes();
    for (std::size_t i = 0; i < joints_.size(); ++i) {
        auto& joint = joints_[i];
        if (!joint.ptr) {
            continue;
        }
        try {
            if (i < joint_feedback_ok.size() && joint_feedback_ok[i] && adapter_ && adapter_->Ok()) {
                joint.ptr->PVTControl(0.0f, config_.damping_kd, joint.last_feedback.q, 0.0f, 0.0f,
                                      joint.pvt_mode);
            } else {
                joint.ptr->Stop(encos::MotorStopMode::FullBrake, 0.0f, 1);
            }
        } catch (...) {
        }
    }
}

bool EncosRuntime::EngageBrake(JointEntry& joint) {
    if (joint.brake_state != BrakeState::Released) {
        return joint.brake_state == BrakeState::Engaged ||
               joint.brake_state == BrakeState::Unsupported;
    }
    manager_->SetAdaptersSyncMode(false);
    const bool ok = joint.ptr->Brake(true);
    manager_->SetAdaptersSyncMode(true);
    if (adapter_) {
        adapter_->SetSyncMode(true);
    }
    if (!ok) {
        return false;
    }
    joint.brake_state = BrakeState::Engaged;
    return true;
}

bool EncosRuntime::ReleaseBrake(JointEntry& joint) {
    if (joint.brake_state != BrakeState::Engaged) {
        return true;
    }
    manager_->SetAdaptersSyncMode(false);
    auto status = joint.ptr->GetStatus(true, 0);
    for (int attempt = 1; !status && attempt < 5; ++attempt) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        status = joint.ptr->GetStatus(true, 0);
    }
    if (!status || !std::isfinite(status->pos)) {
        manager_->SetAdaptersSyncMode(true);
        if (adapter_) {
            adapter_->SetSyncMode(true);
        }
        return false;
    }
    joint.ptr->PosControl(status->pos, 0.0f, 0.0f, 1);
    const bool ok = joint.ptr->Brake(false);
    manager_->SetAdaptersSyncMode(true);
    if (adapter_) {
        adapter_->SetSyncMode(true);
    }
    if (!ok) {
        return false;
    }
    joint.brake_state = BrakeState::Released;
    return true;
}

bool EncosRuntime::ReleaseAllEngagedBrakes() {
    for (auto& joint : joints_) {
        if (joint.brake_state == BrakeState::Engaged) {
            if (!ReleaseBrake(joint)) {
                return false;
            }
        }
    }
    return true;
}

void EncosRuntime::EngageAllReleasedBrakes() {
    for (auto& joint : joints_) {
        if (joint.brake_state == BrakeState::Released) {
            try {
                EngageBrake(joint);
            } catch (...) {
            }
        }
    }
}

}  // namespace vex_encos
