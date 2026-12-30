#include "vex_encos/encos_runtime.hpp"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <ctime>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <utility>

#include "hardware_backend.hpp"
#include "utils/thread_priority.h"

namespace vex_encos {
namespace {

constexpr int64_t kNsPerSec = 1'000'000'000LL;
constexpr int64_t kNsPerMs = 1'000'000LL;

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

    if (config_.mujoco && (!config_.h180_joint_order || config_.sim_socket.empty())) {
        throw std::invalid_argument("MuJoCo requires --profile h180 and --sim-socket");
    }
    if (!config_.mujoco && !config_.sim_socket.empty()) {
        throw std::invalid_argument("--sim-socket requires --backend mujoco");
    }
    control_config_ = LoadControlConfig(config_.control_json_path,
                                        config_.adapter_type,
                                        config_.ethercat_interface);
    if (config_.h180_joint_order) {
        ApplyH180JointOrder(control_config_);
    }

    if (config_.mujoco) {
        control_config_.primary_adapter_type = "MuJoCo";
        control_config_.primary_adapter_name = config_.sim_socket;
    }
    auto device = config_.mujoco ? MakeMujocoBackend(config_, control_config_)
                                 : MakeEncosBackend(config_, control_config_);
    device->Init();
    backend_ = std::move(device);
    initialized_ = true;
    feedback_ = {};
    cmd_slot_ = {};
    std::lock_guard<std::mutex> lock(state_mutex_);
    latest_state_ = {};
    latest_state_.joints.resize(NumJoints());
    fault_reason_.clear();
}

encos::BaseAdapter* EncosRuntime::GetAdapter() const noexcept {
    return backend_ ? backend_->Adapter() : nullptr;
}

void EncosRuntime::Activate() {
    if (!initialized_) {
        throw std::logic_error("EncosRuntime::Activate() called before Init()");
    }
    if (activated_) {
        return;
    }

    backend_->Activate(feedback_);
    start_ns_ = MonotonicNowNs();
    damping_entry_change_ns_ = 0;
    state_.store(RuntimeState::Damping, std::memory_order_release);
    activated_ = true;

    LowStateSnapshot snap = feedback_;
    snap.timestamp_ns = start_ns_;
    snap.state = RuntimeState::Damping;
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

    backend_->Shutdown(prev_state, activated_);
    backend_.reset();
    activated_ = false;
    initialized_ = false;
}

bool EncosRuntime::SubmitCommand(const LowCmdTarget& cmd, int64_t now_ns) {
    const std::size_t n = NumJoints();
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

    bool reset = false;
    const auto fault = backend_->Read(feedback_, reset);
    if (!fault.empty()) TransitionToFault(fault);
    if (reset && GetState() != RuntimeState::Fault) {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        // Retain the sequence watermark so SDK retransmissions cannot re-arm.
        damping_entry_change_ns_ = cmd_slot_.last_seq_change_ns;
        cmd_slot_.cmd = {};
        state_.store(RuntimeState::Damping, std::memory_order_release);
    }

    // Evaluate the same command watchdog and safety FSM for both backends.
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
        const bool is_new_active_cmd = !reset && cmd_fresh && (slot.cmd.cmd_op == CmdOp::PvtActive) &&
                                       (slot.last_seq_change_ns > damping_entry_change_ns_);
        if (is_new_active_cmd) {
            if (backend_->ReleaseAllEngagedBrakes()) {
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

    try {
        backend_->Write(current_state, slot.cmd);
    } catch (const std::exception& ex) {
        TransitionToFault(std::string("Command dispatch/commit failed: ") + ex.what());
        current_state = RuntimeState::Fault;
        try {
            backend_->Write(RuntimeState::Fault, {}, true);
        } catch (...) {
        }
    }

    // Build and publish LowStateSnapshot.
    LowStateSnapshot snap;
    const int64_t elapsed_ms = std::max<int64_t>(0, (now_ns - start_ns_) / kNsPerMs);
    snap.tick_ms = static_cast<uint32_t>(elapsed_ms);
    snap.timestamp_ns = now_ns;
    snap.cycle_count = cycle;
    snap.state = current_state;
    snap.imu = feedback_.imu;
    snap.joints = feedback_.joints;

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

}  // namespace vex_encos
