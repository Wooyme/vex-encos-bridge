#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <dds/dds.hpp>
#include <mutex>
#include <thread>

#include "unitree/idl/hg/LowCmd_.hpp"
#include "unitree/idl/hg/LowState_.hpp"
#include "vex_encos/crc32.hpp"
#include "vex_encos/dds_bridge.hpp"
#include "vex_encos/encos_runtime.hpp"

namespace vex_encos {
namespace {

constexpr uint32_t kTestDomainId = 77;

unitree_hg::msg::dds_::LowCmd_ BuildLowCmd(uint32_t seq, CmdOp op, float q, float kp, float kd) {
    unitree_hg::msg::dds_::LowCmd_ msg;
    ZeroInitMessage(msg);
    msg.mode_pr(0);
    msg.mode_machine(1);
    msg.reserve()[0] = seq;
    msg.reserve()[1] = static_cast<uint32_t>(op);
    for (std::size_t i = 0; i < 25; ++i) {
        msg.motor_cmd()[i].mode(1);
        msg.motor_cmd()[i].q(q);
        msg.motor_cmd()[i].dq(0.0f);
        msg.motor_cmd()[i].tau(0.0f);
        msg.motor_cmd()[i].kp(kp);
        msg.motor_cmd()[i].kd(kd);
    }
    msg.crc(ComputeUnitreeCrc(msg));
    return msg;
}

template <typename Pred>
bool WaitUntil(Pred pred, std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return pred();
}

TEST(DdsLoopbackTest, EndToEndCycloneDdsLoopbackWithFakeEncosRuntime) {
    // 1. Start EncosRuntime with Hunter130 25-DOF control.json + Fake adapter.
    RuntimeConfig rt_cfg;
    rt_cfg.control_json_path = VEX_HUNTER130_CONTROL_JSON;
    rt_cfg.adapter_type = "Fake";
    rt_cfg.ethercat_interface = "fake_dds_loopback_0";
    rt_cfg.damping_kd = 0.5f;
    rt_cfg.cmd_timeout_ms = 150;
    rt_cfg.rate_hz = 500.0;
    rt_cfg.imu_mode = ImuMode::FakeIdentity;
    rt_cfg.no_mlock = true;
    rt_cfg.rt_thread_priority = 0;

    EncosRuntime runtime(rt_cfg);
    runtime.Init();
    runtime.Activate();

    DdsBridgeConfig dds_cfg;
    dds_cfg.domain_id = kTestDomainId;
    dds_cfg.interface_name = "lo";
    dds_cfg.num_joints = runtime.NumJoints();
    CycloneDdsBridge bridge(dds_cfg);

    bridge.SetLowCmdCallback([&runtime](const LowCmdTarget& cmd) {
        runtime.SubmitCommand(cmd);
    });
    runtime.SetStateCallback([&bridge](const LowStateSnapshot& snap) {
        bridge.PublishLowState(snap);
    });

    runtime.Start();

    // 2. Create an independent raw open-source CycloneDDS test peer on `lo`, domain 77.
    dds::domain::DomainParticipant peer(
        kTestDomainId,
        dds::domain::DomainParticipant::default_participant_qos(),
        nullptr,
        dds::core::status::StatusMask::none(),
        BuildCycloneDdsConfigXml("lo"));
    dds::topic::Topic<unitree_hg::msg::dds_::LowState_> state_topic(peer, kTopicLowState);
    dds::topic::Topic<unitree_hg::msg::dds_::LowCmd_> cmd_topic(peer, kTopicLowCmd);
    dds::sub::Subscriber sub(peer);
    dds::sub::DataReader<unitree_hg::msg::dds_::LowState_> state_reader(sub, state_topic);
    dds::pub::Publisher pub(peer);
    dds::pub::DataWriter<unitree_hg::msg::dds_::LowCmd_> cmd_writer(pub, cmd_topic);

    std::mutex peer_mutex;
    unitree_hg::msg::dds_::LowState_ last_state;
    ZeroInitMessage(last_state);
    std::atomic<uint64_t> valid_state_rx{0};
    std::atomic<uint64_t> bad_state_crc_rx{0};

    auto drain_states = [&]() {
        auto samples = state_reader.take();
        for (const auto& sample : samples) {
            if (!sample.info().valid()) {
                continue;
            }
            const auto& raw = sample.data();
            // Zero-padded copy for deterministic CRC check.
            unitree_hg::msg::dds_::LowState_ clean;
            ZeroInitMessage(clean);
            clean.version(raw.version());
            clean.mode_pr(raw.mode_pr());
            clean.mode_machine(raw.mode_machine());
            clean.tick(raw.tick());
            clean.imu_state(raw.imu_state());
            for (std::size_t i = 0; i < clean.motor_state().size(); ++i) {
                const auto& s = raw.motor_state()[i];
                auto& d = clean.motor_state()[i];
                d.mode(s.mode());
                d.q(s.q());
                d.dq(s.dq());
                d.ddq(s.ddq());
                d.tau_est(s.tau_est());
                d.temperature(s.temperature());
                d.vol(s.vol());
                d.sensor(s.sensor());
                d.motorstate(s.motorstate());
                d.reserve(s.reserve());
            }
            clean.wireless_remote(raw.wireless_remote());
            clean.reserve(raw.reserve());
            clean.crc(raw.crc());

            if (VerifyUnitreeCrc(clean)) {
                std::lock_guard<std::mutex> lock(peer_mutex);
                last_state = clean;
                valid_state_rx.fetch_add(1, std::memory_order_release);
            } else {
                bad_state_crc_rx.fetch_add(1, std::memory_order_release);
            }
        }
    };

    // Wait for DDS discovery and initial Damping LowState_ packets.
    ASSERT_TRUE(WaitUntil(
        [&]() {
            drain_states();
            return valid_state_rx.load(std::memory_order_acquire) >= 5 &&
                   cmd_writer.publication_matched_status().current_count() >= 1;
        },
        std::chrono::milliseconds(3000)));
    EXPECT_EQ(bad_state_crc_rx.load(), 0u);
    {
        std::lock_guard<std::mutex> lock(peer_mutex);
        EXPECT_EQ(last_state.mode_machine(), static_cast<uint8_t>(RuntimeState::Damping));
        EXPECT_NEAR(last_state.imu_state().quaternion()[0], 1.0f, 1e-5f);
        EXPECT_EQ(last_state.motor_state()[0].mode(), 1u);
    }

    // 3. Publish a corrupted-CRC LowCmd_ -> bridge must reject it and stay in Damping.
    auto bad_cmd = BuildLowCmd(1u, CmdOp::PvtActive, 0.1f, 20.0f, 1.0f);
    bad_cmd.crc(bad_cmd.crc() ^ 0xDEADu);
    cmd_writer.write(bad_cmd);
    ASSERT_TRUE(WaitUntil([&]() { return bridge.GetCrcErrorCount() >= 1; },
                          std::chrono::milliseconds(500)));
    EXPECT_EQ(runtime.GetState(), RuntimeState::Damping);

    // 4. Publish valid advancing cmd_seq=1,2,3 with op=PVT_ACTIVE -> enters Active & tracks q.
    for (uint32_t seq = 1; seq <= 3; ++seq) {
        cmd_writer.write(BuildLowCmd(seq, CmdOp::PvtActive, 0.12f, 25.0f, 1.5f));
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(WaitUntil(
        [&]() {
            drain_states();
            std::lock_guard<std::mutex> lock(peer_mutex);
            return last_state.mode_machine() == static_cast<uint8_t>(RuntimeState::Active) &&
                   std::abs(last_state.motor_state()[0].q() - 0.12f) < 0.02f;
        },
        std::chrono::milliseconds(1000)));

    // 5. Publish explicit DAMPING op (cmd_op = 2) -> drops to Damping.
    cmd_writer.write(BuildLowCmd(4u, CmdOp::Damping, 0.0f, 0.0f, 0.5f));
    ASSERT_TRUE(WaitUntil(
        [&]() {
            drain_states();
            std::lock_guard<std::mutex> lock(peer_mutex);
            return last_state.mode_machine() == static_cast<uint8_t>(RuntimeState::Damping);
        },
        std::chrono::milliseconds(1000)));

    // 6. Re-activate with cmd_seq=5, then keep republishing stale cmd_seq=5 for >220ms
    //    -> 150ms stale-seq watchdog must drop runtime back to Damping!
    const auto stale_active = BuildLowCmd(5u, CmdOp::PvtActive, 0.08f, 20.0f, 1.5f);
    cmd_writer.write(stale_active);
    ASSERT_TRUE(WaitUntil(
        [&]() {
            drain_states();
            std::lock_guard<std::mutex> lock(peer_mutex);
            return last_state.mode_machine() == static_cast<uint8_t>(RuntimeState::Active);
        },
        std::chrono::milliseconds(1000)));

    for (int i = 0; i < 12; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        cmd_writer.write(stale_active);
    }
    ASSERT_TRUE(WaitUntil(
        [&]() {
            drain_states();
            std::lock_guard<std::mutex> lock(peer_mutex);
            return last_state.mode_machine() == static_cast<uint8_t>(RuntimeState::Damping);
        },
        std::chrono::milliseconds(1000)));

    // 7. Re-activate with cmd_seq=6 then trigger ESTOP (cmd_op = 3) -> drops to Damping.
    cmd_writer.write(BuildLowCmd(6u, CmdOp::PvtActive, 0.05f, 20.0f, 1.5f));
    ASSERT_TRUE(WaitUntil(
        [&]() {
            drain_states();
            std::lock_guard<std::mutex> lock(peer_mutex);
            return last_state.mode_machine() == static_cast<uint8_t>(RuntimeState::Active);
        },
        std::chrono::milliseconds(1000)));

    cmd_writer.write(BuildLowCmd(7u, CmdOp::Estop, 0.0f, 0.0f, 0.5f));
    ASSERT_TRUE(WaitUntil(
        [&]() {
            drain_states();
            std::lock_guard<std::mutex> lock(peer_mutex);
            return last_state.mode_machine() == static_cast<uint8_t>(RuntimeState::Damping);
        },
        std::chrono::milliseconds(1000)));

    EXPECT_EQ(bad_state_crc_rx.load(), 0u);
    EXPECT_GE(bridge.GetPublishedStateCount(), 50u);
    EXPECT_GE(bridge.GetReceivedCmdCount(), 10u);

    bridge.SetLowCmdCallback(nullptr);
    runtime.SetStateCallback(nullptr);
    runtime.Shutdown();
}

}  // namespace
}  // namespace vex_encos
