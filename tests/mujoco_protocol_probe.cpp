// Offline integration probe. The static library's Unix transport is replaced
// by an in-memory record queue. All codecs and runtime logic are production.
#include "../src/sim_channel.hpp"
#include "vex_encos/encos_runtime.hpp"
#include "vex_encos/crc32.hpp"
#include "vex_encos/dds_bridge.hpp"

#include <algorithm>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace vex_encos {
namespace {
using Packet = std::vector<char>;
std::deque<Packet> incoming;
std::ofstream output;

void Check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

class MemoryChannel : public SimChannel {
public:
    bool WaitReadable(int) override { return !incoming.empty(); }
    int Receive(void* data, size_t capacity) override {
        if (incoming.empty()) return -1;
        auto packet = std::move(incoming.front());
        incoming.pop_front();
        std::copy_n(packet.begin(), std::min(capacity, packet.size()), static_cast<char*>(data));
        return static_cast<int>(packet.size());
    }
    bool Send(const void* data, size_t length) override {
        output.write(static_cast<const char*>(data), length);
        return output.good();
    }
};

void Queue(Packet hello, Packet state, uint32_t epoch, int64_t age = 0) {
    auto timestamp = MonotonicNowNs() - age;
    std::memcpy(hello.data()+4, &epoch, 4);
    std::memcpy(state.data()+4, &epoch, 4);
    std::memcpy(state.data()+16, &timestamp, 8);
    incoming.push_back(std::move(hello));
    incoming.push_back(std::move(state));
}

void Exercise(const Packet& hello, const Packet& state) {
    RuntimeConfig cfg;
    cfg.UseH180Profile();
    cfg.control_json_path = VEX_H180_CONTROL_JSON;
    cfg.mujoco = true;
    cfg.sim_socket = "offline";
    EncosRuntime runtime(cfg);
    runtime.Init();
    Check(!runtime.GetAdapter() && runtime.NumJoints() == 29, "backend selection");
    Queue(hello, state, 1);
    runtime.Activate();
    auto snap = runtime.GetLatestState();
    Check(snap.imu.valid && snap.imu.gyroscope[1] == 2 && snap.imu.accelerometer[2] == 9,
          "IMU conversion");
    for (int i = 0; i < 29; ++i) {
        const auto& j = snap.joints[i];
        Check(j.valid && j.q == i && j.dq == -i && j.tau_est == i+1, "joint mapping");
    }
    unitree_hg::msg::dds_::LowState_ msg;
    EncodeLowStateMessage(snap, msg);
    Check(msg.crc() == ComputeUnitreeCrc(msg) && msg.mode_machine() == 1, "LowState CRC");
    unitree_hg::msg::dds_::LowCmd_ raw;
    ZeroInitMessage(raw);
    for (int i = 0; i < 29; ++i) {
        auto& m = raw.motor_cmd()[i];
        m.q(i+1); m.dq(-i); m.kp(2); m.kd(1); m.tau(3);
    }
    auto now = MonotonicNowNs();
    auto tick = [&](unsigned seq, CmdOp op, RuntimeState expected) {
        raw.reserve()[0] = seq;
        raw.reserve()[1] = static_cast<uint32_t>(op);
        raw.crc(ComputeUnitreeCrc(raw));
        LowCmdTarget cmd;
        Check(DecodeAndVerifyLowCmdMessage(raw, 29, cmd), "LowCmd CRC");
        now += 2'000'000;
        Check(runtime.SubmitCommand(cmd, now), "submit");
        runtime.StepOnce(now);
        Check(runtime.GetState() == expected, "unexpected FSM state");
    };
    tick(1, CmdOp::PvtActive, RuntimeState::Active);
    now += 98'000'000;
    tick(1, CmdOp::PvtActive, RuntimeState::Active);
    now += 51'000'000;
    tick(1, CmdOp::PvtActive, RuntimeState::Damping);
    tick(2, CmdOp::PvtActive, RuntimeState::Active);
    tick(3, CmdOp::Estop, RuntimeState::Damping);
    tick(4, CmdOp::PvtActive, RuntimeState::Active);
    Queue(hello, state, 2);
    tick(4, CmdOp::PvtActive, RuntimeState::Damping);
    tick(4, CmdOp::PvtActive, RuntimeState::Damping);
    tick(5, CmdOp::PvtActive, RuntimeState::Active);
    Queue(hello, state, 3, 60'000'000);
    tick(6, CmdOp::PvtActive, RuntimeState::Fault);
    tick(7, CmdOp::PvtActive, RuntimeState::Fault);
    Check(!runtime.GetLatestState().joints.front().valid, "stale feedback");
}
}  // namespace

std::unique_ptr<SimChannel> OpenSimChannel(const std::string&) {
    return std::make_unique<MemoryChannel>();
}
}  // namespace vex_encos

int main(int argc, char** argv) {
    using namespace vex_encos;
    if (argc != 3) return 2;
    try {
        std::ifstream input(argv[1], std::ios::binary);
        Packet hello(1420), state(416);
        input.read(hello.data(), hello.size());
        input.read(state.data(), state.size());
        Check(input.good(), "invalid input");
        output.open(argv[2], std::ios::binary);
        Exercise(hello, state);
    } catch (const std::exception& ex) {
        std::cerr << ex.what() << std::endl;
        return 1;
    }
}
