#include "hardware_backend.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <utility>

#include "adapter/fake_adapter_control.h"
#include "bus/bus.h"
#include "encos/encos_driver.h"
#include "vex_encos/imu_math.hpp"

namespace vex_encos {
namespace {

bool IsFiniteJointStatus(const encos::JointStatus& s) noexcept {
    return std::isfinite(s.pos) && std::isfinite(s.spd) && std::isfinite(s.tor) &&
           std::isfinite(s.mosTemperature) && std::isfinite(s.motorTemperature);
}

using JointEntry = EncosRuntime::JointEntry;
using BrakeState = EncosRuntime::BrakeState;

class EncosHardwareBackend final : public IHardwareBackend {
public:
    EncosHardwareBackend(const RuntimeConfig& config, const ControlConfig& control)
        : config_(config), control_config_(control) {}
    void Init() override;
    void Activate(LowStateSnapshot& feedback) override;
    std::string Read(LowStateSnapshot& feedback, bool&) override;
    bool ReleaseAllEngagedBrakes() override;
    void Write(RuntimeState state, const LowCmdTarget& cmd, bool emergency) override;
    void Shutdown(RuntimeState previous, bool activated) override;
    encos::BaseAdapter* Adapter() const override { return adapter_; }

private:
    bool EngageBrake(JointEntry& joint);
    bool ReleaseBrake(JointEntry& joint);
    void EngageAllReleasedBrakes();
    void DispatchDampingCommands();
    void DispatchActiveCommands(const LowCmdTarget& cmd);
    void DispatchFaultCommands(const std::vector<bool>& joint_ok);
    void CopyFeedback(LowStateSnapshot& feedback) const {
        feedback.imu = last_imu_;
        feedback.joints.clear();
        for (const auto& joint : joints_) feedback.joints.push_back(joint.last_feedback);
    }

    const RuntimeConfig& config_;
    const ControlConfig& control_config_;
    std::unique_ptr<encos::DefaultJointManager> manager_;
    encos::BaseAdapter* adapter_{nullptr};
    encos::Imu* imu_{nullptr};
    std::vector<JointEntry> joints_;
    std::vector<bool> joint_ok_;
    bool sdk_log_enabled_{false};
    ImuSample last_imu_{};
};

void EncosHardwareBackend::Init() {
    // Always disable GUI pkexec prompt on headless hosts before any adapter creation.
    ::setenv("ENCOS_DISABLE_PRIORITY_GUI", "1", 1);
    if (config_.no_mlock) {
        ::setenv("ENCOS_MEMORY_LOCK", "none", 1);
    }
    if (!config_.plugin_path.empty()) {
        encos::SetPluginPath(config_.plugin_path);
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

void EncosHardwareBackend::Activate(LowStateSnapshot& feedback) {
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

    CopyFeedback(feedback);
}

void EncosHardwareBackend::Shutdown(RuntimeState prev_state, bool activated) {
    if (adapter_ && !joints_.empty()) {
        // 1. Send one damping frame if activated and not already faulted, then Stop(FullBrake)
        //    and engage any mechanical brakes.
        if (prev_state != RuntimeState::Fault) {
            try {
                if (activated && adapter_->Ok()) {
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

}

std::string EncosHardwareBackend::Read(LowStateSnapshot& feedback, bool&) {
    std::string fault;
    // 1. Check adapter health.
    const bool adapter_ok = (adapter_ != nullptr) && adapter_->Ok();
    if (!adapter_ok) {
        fault = "Adapter reported !Ok()";
    }

    // 2. Read all joints in fixed DDS order (NEVER manager_->GetStatus()).
    joint_ok_.assign(joints_.size(), false);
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
                joint_ok_[i] = true;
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

    if (fault.empty() && !missing_joint_name.empty()) {
        fault = "Missing or non-finite feedback on joint '" + missing_joint_name + "'";
    }

    // 3. Read IMU.
    if (config_.imu_mode == ImuMode::Hardware) {
        ImuSample sample;
        if (imu_ && ConvertImuStatus(imu_->GetStatus(), config_.imu_pitch_offset_deg, sample)) {
            last_imu_ = sample;
        } else {
            last_imu_.valid = false;
            if (fault.empty()) fault = "Missing or invalid IMU feedback";
        }
    } else {
        last_imu_ = MakeFakeIdentityImu(config_.imu_pitch_offset_deg);
    }

    CopyFeedback(feedback);
    return fault;
}

void EncosHardwareBackend::Write(RuntimeState state, const LowCmdTarget& cmd, bool emergency) {
    if (state == RuntimeState::Active) {
        DispatchActiveCommands(cmd);
    } else if (state == RuntimeState::Damping) {
        DispatchDampingCommands();
    } else if (emergency) {
        DispatchFaultCommands({});
    } else {
        DispatchFaultCommands(joint_ok_);
    }
    if (adapter_) adapter_->Commit();
}

void EncosHardwareBackend::DispatchDampingCommands() {
    for (auto& joint : joints_) {
        const float q_curr = joint.last_feedback.q;
        joint.ptr->PVTControl(0.0f, config_.damping_kd, q_curr, 0.0f, 0.0f, joint.pvt_mode);
    }
}

void EncosHardwareBackend::DispatchActiveCommands(const LowCmdTarget& cmd) {
    for (std::size_t i = 0; i < joints_.size(); ++i) {
        auto& joint = joints_[i];
        joint.ptr->PVTControl(cmd.kp[i], cmd.kd[i], cmd.q[i], cmd.dq[i], cmd.tau[i], joint.pvt_mode);
    }
}

void EncosHardwareBackend::DispatchFaultCommands(const std::vector<bool>& joint_feedback_ok) {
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

bool EncosHardwareBackend::EngageBrake(JointEntry& joint) {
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

bool EncosHardwareBackend::ReleaseBrake(JointEntry& joint) {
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

bool EncosHardwareBackend::ReleaseAllEngagedBrakes() {
    for (auto& joint : joints_) {
        if (joint.brake_state == BrakeState::Engaged) {
            if (!ReleaseBrake(joint)) {
                return false;
            }
        }
    }
    return true;
}

void EncosHardwareBackend::EngageAllReleasedBrakes() {
    for (auto& joint : joints_) {
        if (joint.brake_state == BrakeState::Released) {
            try {
                EngageBrake(joint);
            } catch (...) {
            }
        }
    }
}

}  // namespace

std::unique_ptr<IHardwareBackend> MakeEncosBackend(const RuntimeConfig& cfg, const ControlConfig& control) {
    return std::make_unique<EncosHardwareBackend>(cfg, control);
}

}  // namespace vex_encos
