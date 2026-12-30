#include "hardware_backend.hpp"
#include "sim_channel.hpp"
#include "vex_encos/imu_math.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <system_error>

namespace vex_encos {
namespace {

// Linux little-endian ABI shared with g1_mujoco_sim/encos_bridge.py.
// Each packet is one SOCK_SEQPACKET record. An epoch changes on reset.
constexpr size_t N = 29;
constexpr int64_t timeout_ns = 50'000'000;
struct Hello {
    char magic[4];
    uint32_t epoch;
    char model[16];
    uint32_t count;
    char names[N][48];
};
struct Header {
    char magic[4];
    uint32_t epoch;
    uint64_t seq;
    int64_t timestamp_ns;
};
struct State {
    Header header;
    float values[3 * N + 10]; // q, dq, tau_est, WXYZ, gyro, accel
    uint32_t reserved;
};
struct Command {
    Header header;
    uint32_t mode, brake;
    float q[N], dq[N], kp[N], kd[N], tau[N];
    uint32_t reserved;
};
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__);
static_assert(sizeof(Hello) == 1420 && sizeof(State) == 416 && sizeof(Command) == 616);

class MujocoBackend final : public IHardwareBackend {
public:
    MujocoBackend(const RuntimeConfig& cfg, const ControlConfig& control) : cfg_(cfg) {
        std::memcpy(hello_.magic, "VXH1", 4);
        std::strcpy(hello_.model, "h180");
        hello_.count = N;
        for (size_t i = 0; i < N; ++i) {
            const auto& name = control.joint_meta.at(i).name;
            if (name.size() >= sizeof(hello_.names[i])) throw std::invalid_argument("Joint name too long");
            std::strcpy(hello_.names[i], name.c_str());
        }
    }

    void Init() override { channel_ = OpenSimChannel(cfg_.sim_socket); }

    void Activate(LowStateSnapshot& feedback) override {
        feedback.joints.resize(N);
        const auto deadline = MonotonicNowNs() + 5'000'000'000LL;
        while (MonotonicNowNs() < deadline) {
            if (!channel_->WaitReadable(20)) continue;
            bool reset = false;
            auto fault = Read(feedback, reset);
            if (!fault.empty()) throw std::runtime_error(fault);
            if (seq_) return;
        }
        throw std::runtime_error("Timed out waiting for MuJoCo handshake and feedback");
    }

    std::string Read(LowStateSnapshot& feedback, bool& reset) override {
        if (!channel_) return {};
        std::string error;
        try {
            error = Receive(feedback, reset);
        } catch (const std::system_error& ex) {
            error = ex.what();
        }
        if (!error.empty()) {
            feedback.imu.valid = false;
            for (auto& joint : feedback.joints) joint.valid = false;
            channel_.reset();
        }
        return error;
    }

    bool ReleaseAllEngagedBrakes() override { return true; }

    void Write(RuntimeState state, const LowCmdTarget& cmd, bool) override {
        if (!channel_ || !seq_) return;
        Command out{};
        out.header = {{'V','X','C','1'}, hello_.epoch, ++sent_, MonotonicNowNs()};
        out.mode = static_cast<uint32_t>(state);
        out.brake = state == RuntimeState::Fault;
        if (state == RuntimeState::Active) {
            std::copy_n(cmd.q.begin(), N, out.q);
            std::copy_n(cmd.dq.begin(), N, out.dq);
            std::copy_n(cmd.kp.begin(), N, out.kp);
            std::copy_n(cmd.kd.begin(), N, out.kd);
            std::copy_n(cmd.tau.begin(), N, out.tau);
        } else {
            std::fill_n(out.kd, N, cfg_.damping_kd);
        }
        channel_->Send(&out, sizeof(out)); // drop on backpressure
    }

    void Shutdown(RuntimeState, bool) override { channel_.reset(); } // close triggers local damping

private:
    std::string Receive(LowStateSnapshot& feedback, bool& reset) {
        State latest{};
        for (int i = 0; i < 256; ++i) {
            char buf[sizeof(Hello)];
            auto n = channel_->Receive(buf, sizeof(buf));
            if (n < 0) break;
            if (n == 0) return "MuJoCo disconnected";
            if (n == sizeof(Hello)) {
                Hello packet;
                std::memcpy(&packet, buf, sizeof(packet));
                if (packet.epoch <= hello_.epoch) return "Invalid MuJoCo epoch";
                reset = hello_.epoch != 0;
                hello_.epoch = packet.epoch;
                if (std::memcmp(&packet, &hello_, sizeof(packet)) != 0) {
                    return "MuJoCo version, model or joint order mismatch";
                }
                if (!channel_->Send(&hello_, sizeof(hello_))) {
                    return "MuJoCo handshake failed";
                }
                // Never carry pre-reset measurements into a new epoch.
                feedback.imu = {};
                std::fill(feedback.joints.begin(), feedback.joints.end(), JointFeedback{});
                seq_ = 0;
                latest = {};
                continue;
            }
            if (n != sizeof(State)) return "Invalid MuJoCo state size";
            std::memcpy(&latest, buf, sizeof(latest));
            const auto& h = latest.header;
            if (!hello_.epoch || std::memcmp(h.magic, "VXS1", 4) || h.epoch != hello_.epoch ||
                h.seq <= seq_ || h.timestamp_ns <= 0 || h.timestamp_ns > MonotonicNowNs()) {
                return "Invalid MuJoCo state header";
            }
            seq_ = h.seq;
            if (!std::all_of(std::begin(latest.values), std::end(latest.values),
                             [](float v) { return std::isfinite(v); })) {
                return "Non-finite MuJoCo feedback";
            }
        }
        if (hello_.epoch && !seq_) reset = true;
        if (latest.header.seq) {
            last_ns_ = latest.header.timestamp_ns;
            auto* v = latest.values;
            for (size_t i = 0; i < N; ++i) {
                auto& joint = feedback.joints[i];
                joint.q = v[i];
                joint.dq = v[N + i];
                joint.tau_est = v[2 * N + i];
                joint.valid = true;
            }
            auto& imu = feedback.imu;
            std::copy_n(v + 3 * N, 4, imu.quaternion.begin());
            float norm = 0;
            for (float x : imu.quaternion) norm += x * x;
            if (!std::isfinite(norm) || norm < 1e-12f) return "Invalid MuJoCo quaternion";
            for (auto& x : imu.quaternion) x /= std::sqrt(norm);
            imu.rpy = QuaternionWxyzToRpy(imu.quaternion);
            std::copy_n(v + 3 * N + 4, 3, imu.gyroscope.begin());
            std::copy_n(v + 3 * N + 7, 3, imu.accelerometer.begin());
            imu.valid = true;
        }
        if (last_ns_ && MonotonicNowNs() - last_ns_ > timeout_ns) return "MuJoCo feedback timeout";
        return {};
    }

    const RuntimeConfig& cfg_;
    Hello hello_{};
    std::unique_ptr<SimChannel> channel_;
    int64_t last_ns_{0};
    uint64_t seq_{0}, sent_{0};
};

}  // namespace

std::unique_ptr<IHardwareBackend> MakeMujocoBackend(const RuntimeConfig& cfg, const ControlConfig& control) {
    return std::make_unique<MujocoBackend>(cfg, control);
}

}  // namespace vex_encos
