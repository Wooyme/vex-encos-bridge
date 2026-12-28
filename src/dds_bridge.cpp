#include "vex_encos/dds_bridge.hpp"

#include <algorithm>
#include <cmath>
#include <dds/dds.hpp>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <utility>

#include "vex_encos/crc32.hpp"

namespace vex_encos {
namespace {

int16_t ClampFloatToInt16(float value) noexcept {
    if (!std::isfinite(value)) {
        return 0;
    }
    const long rounded = std::lround(static_cast<double>(value));
    const long clamped =
        std::clamp<long>(rounded, std::numeric_limits<int16_t>::min(),
                         std::numeric_limits<int16_t>::max());
    return static_cast<int16_t>(clamped);
}

}  // namespace

std::string BuildCycloneDdsConfigXml(const std::string& interface_name) {
    if (interface_name.empty()) {
        return "";
    }
    return "<CycloneDDS><Domain Id=\"any\"><General><Interfaces>"
           "<NetworkInterface name=\"" +
           interface_name +
           "\" priority=\"default\" multicast=\"default\" />"
           "</Interfaces></General></Domain></CycloneDDS>";
}

void EncodeLowStateMessage(const LowStateSnapshot& snapshot,
                           unitree_hg::msg::dds_::LowState_& out_msg) noexcept {
    // CRITICAL: zero-initialize all bytes including struct alignment padding before
    // populating fields and computing Crc32Core.
    ZeroInitMessage(out_msg);

    out_msg.version()[0] = 1;
    out_msg.version()[1] = 0;
    out_msg.mode_pr(0);
    out_msg.mode_machine(static_cast<uint8_t>(snapshot.state));
    out_msg.tick(snapshot.tick_ms);

    out_msg.imu_state().quaternion(snapshot.imu.quaternion);
    out_msg.imu_state().gyroscope(snapshot.imu.gyroscope);
    out_msg.imu_state().accelerometer(snapshot.imu.accelerometer);
    out_msg.imu_state().rpy(snapshot.imu.rpy);
    out_msg.imu_state().temperature(0);

    const std::size_t count = std::min(snapshot.joints.size(), out_msg.motor_state().size());
    for (std::size_t i = 0; i < count; ++i) {
        const auto& src = snapshot.joints[i];
        auto& dst = out_msg.motor_state()[i];
        dst.mode(src.valid ? 1 : 0);
        dst.q(src.q);
        dst.dq(src.dq);
        dst.ddq(src.ddq);
        dst.tau_est(src.tau_est);
        dst.temperature()[0] = ClampFloatToInt16(src.motor_temp);
        dst.temperature()[1] = ClampFloatToInt16(src.mos_temp);
        dst.vol(0.0f);
        dst.motorstate(src.motor_error);
    }

    out_msg.crc(ComputeUnitreeCrc(out_msg));
}

bool DecodeAndVerifyLowCmdMessage(const unitree_hg::msg::dds_::LowCmd_& raw_msg,
                                  std::size_t num_joints,
                                  LowCmdTarget& out_cmd,
                                  bool* crc_failed) {
    if (crc_failed) {
        *crc_failed = false;
    }
    if (num_joints == 0 || num_joints > kMaxHgMotors) {
        return false;
    }

    // Reconstruct a guaranteed zero-padded copy from deserialized CDR fields so
    // Crc32Core never hashes uninitialized padding bytes from CycloneDDS buffers.
    unitree_hg::msg::dds_::LowCmd_ normalized;
    ZeroInitMessage(normalized);
    normalized.mode_pr(raw_msg.mode_pr());
    normalized.mode_machine(raw_msg.mode_machine());
    for (std::size_t i = 0; i < normalized.motor_cmd().size(); ++i) {
        const auto& src = raw_msg.motor_cmd()[i];
        auto& dst = normalized.motor_cmd()[i];
        dst.mode(src.mode());
        dst.q(src.q());
        dst.dq(src.dq());
        dst.tau(src.tau());
        dst.kp(src.kp());
        dst.kd(src.kd());
        dst.reserve(src.reserve());
    }
    normalized.reserve(raw_msg.reserve());
    normalized.crc(raw_msg.crc());

    if (!VerifyUnitreeCrc(normalized)) {
        if (crc_failed) {
            *crc_failed = true;
        }
        return false;
    }

    LowCmdTarget parsed;
    parsed.cmd_seq = normalized.reserve()[0];
    parsed.cmd_op = static_cast<CmdOp>(normalized.reserve()[1]);
    parsed.q.resize(num_joints);
    parsed.dq.resize(num_joints);
    parsed.tau.resize(num_joints);
    parsed.kp.resize(num_joints);
    parsed.kd.resize(num_joints);

    for (std::size_t i = 0; i < num_joints; ++i) {
        const auto& mc = normalized.motor_cmd()[i];
        if (!std::isfinite(mc.q()) || !std::isfinite(mc.dq()) || !std::isfinite(mc.tau()) ||
            !std::isfinite(mc.kp()) || !std::isfinite(mc.kd()) || mc.kp() < 0.0f ||
            mc.kd() < 0.0f) {
            return false;
        }
        parsed.q[i] = mc.q();
        parsed.dq[i] = mc.dq();
        parsed.tau[i] = mc.tau();
        parsed.kp[i] = mc.kp();
        parsed.kd[i] = mc.kd();
    }

    out_cmd = std::move(parsed);
    return true;
}

class LowCmdListener final
    : public dds::sub::NoOpDataReaderListener<unitree_hg::msg::dds_::LowCmd_> {
public:
    LowCmdListener(std::size_t num_joints,
                   std::atomic<uint64_t>& rx_count,
                   std::atomic<uint64_t>& crc_err_count,
                   std::atomic<uint64_t>& invalid_count)
        : num_joints_(num_joints),
          rx_count_(rx_count),
          crc_err_count_(crc_err_count),
          invalid_count_(invalid_count) {}

    void SetCallback(CycloneDdsBridge::LowCmdCallback cb) {
        std::lock_guard<std::mutex> lock(cb_mutex_);
        callback_ = std::move(cb);
    }

    void on_data_available(dds::sub::DataReader<unitree_hg::msg::dds_::LowCmd_>& reader) override {
        dds::sub::LoanedSamples<unitree_hg::msg::dds_::LowCmd_> samples = reader.take();
        if (samples.length() <= 0) {
            return;
        }

        CycloneDdsBridge::LowCmdCallback cb;
        {
            std::lock_guard<std::mutex> lock(cb_mutex_);
            cb = callback_;
        }

        for (const auto& sample : samples) {
            if (!sample.info().valid()) {
                continue;
            }
            bool crc_failed = false;
            LowCmdTarget target;
            if (!DecodeAndVerifyLowCmdMessage(sample.data(), num_joints_, target, &crc_failed)) {
                if (crc_failed) {
                    crc_err_count_.fetch_add(1, std::memory_order_relaxed);
                } else {
                    invalid_count_.fetch_add(1, std::memory_order_relaxed);
                }
                continue;
            }
            rx_count_.fetch_add(1, std::memory_order_relaxed);
            if (cb) {
                cb(target);
            }
        }
    }

private:
    std::size_t num_joints_;
    std::atomic<uint64_t>& rx_count_;
    std::atomic<uint64_t>& crc_err_count_;
    std::atomic<uint64_t>& invalid_count_;
    std::mutex cb_mutex_;
    CycloneDdsBridge::LowCmdCallback callback_;
};

struct CycloneDdsBridge::Impl {
    dds::domain::DomainParticipant participant;
    dds::topic::Topic<unitree_hg::msg::dds_::LowState_> state_topic;
    dds::topic::Topic<unitree_hg::msg::dds_::LowCmd_> cmd_topic;
    dds::pub::Publisher publisher;
    dds::pub::DataWriter<unitree_hg::msg::dds_::LowState_> state_writer;
    dds::sub::Subscriber subscriber;
    dds::sub::DataReader<unitree_hg::msg::dds_::LowCmd_> cmd_reader;
    LowCmdListener cmd_listener;

    Impl(const DdsBridgeConfig& cfg,
         std::atomic<uint64_t>& rx_count,
         std::atomic<uint64_t>& crc_err_count,
         std::atomic<uint64_t>& invalid_count)
        : participant(cfg.domain_id,
                      dds::domain::DomainParticipant::default_participant_qos(),
                      nullptr,
                      dds::core::status::StatusMask::none(),
                      BuildCycloneDdsConfigXml(cfg.interface_name)),
          state_topic(participant, kTopicLowState),
          cmd_topic(participant, kTopicLowCmd),
          publisher(participant),
          state_writer(publisher, state_topic),
          subscriber(participant),
          cmd_reader(subscriber, cmd_topic),
          cmd_listener(cfg.num_joints, rx_count, crc_err_count, invalid_count) {
        cmd_reader.listener(&cmd_listener, dds::core::status::StatusMask::data_available());
    }

    ~Impl() {
        try {
            cmd_reader.listener(nullptr, dds::core::status::StatusMask::none());
            cmd_listener.SetCallback(nullptr);
        } catch (...) {
        }
    }
};

CycloneDdsBridge::CycloneDdsBridge(DdsBridgeConfig config) : config_(std::move(config)) {
    if (config_.num_joints == 0 || config_.num_joints > kMaxHgMotors) {
        throw std::invalid_argument("DdsBridgeConfig::num_joints must be in [1, 35]");
    }
    impl_ = std::make_unique<Impl>(config_, received_cmd_count_, crc_error_count_,
                                   invalid_cmd_count_);
}

CycloneDdsBridge::~CycloneDdsBridge() = default;

void CycloneDdsBridge::SetLowCmdCallback(LowCmdCallback callback) {
    impl_->cmd_listener.SetCallback(std::move(callback));
}

void CycloneDdsBridge::PublishLowState(const LowStateSnapshot& snapshot) {
    unitree_hg::msg::dds_::LowState_ msg;
    EncodeLowStateMessage(snapshot, msg);
    impl_->state_writer.write(msg);
    published_state_count_.fetch_add(1, std::memory_order_relaxed);
}

}  // namespace vex_encos
