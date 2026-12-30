#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "adapter/fake_adapter_control.h"
#include "bus/bus.h"
#include "vex_encos/encos_runtime.hpp"

namespace vex_encos {
namespace {

constexpr int64_t kMs = 1'000'000LL;

RuntimeConfig MakeFakeRuntimeConfig(const std::string& iface_name) {
    RuntimeConfig cfg;
    cfg.control_json_path = VEX_HUNTER130_CONTROL_JSON;
    cfg.adapter_type = "Fake";
    cfg.ethercat_interface = iface_name;
    cfg.status_max_life_cycle = 10;
    cfg.rate_hz = 500.0;
    cfg.damping_kd = 0.5f;
    cfg.cmd_timeout_ms = 150;
    cfg.imu_mode = ImuMode::FakeIdentity;
    cfg.imu_pitch_offset_deg = 0.0;
    cfg.no_mlock = true;
    cfg.rt_thread_priority = 0;
    cfg.fake_disable_position_error = true;
    return cfg;
}

LowCmdTarget MakeUniformCmd(std::size_t n, uint32_t seq, CmdOp op, float q, float kp, float kd) {
    LowCmdTarget cmd;
    cmd.cmd_seq = seq;
    cmd.cmd_op = op;
    cmd.q.assign(n, q);
    cmd.dq.assign(n, 0.0f);
    cmd.tau.assign(n, 0.0f);
    cmd.kp.assign(n, kp);
    cmd.kd.assign(n, kd);
    return cmd;
}

TEST(EncosRuntimeTest, MujocoRequiresExplicitBackendProfileAndSocket) {
    RuntimeConfig cfg;
    cfg.control_json_path = VEX_H180_CONTROL_JSON;
    cfg.sim_socket = "unused";
    EXPECT_THROW(EncosRuntime(cfg).Init(), std::invalid_argument);
    cfg.mujoco = true;
    EXPECT_THROW(EncosRuntime(cfg).Init(), std::invalid_argument);
    cfg.UseH180Profile();
    cfg.sim_socket.clear();
    EXPECT_THROW(EncosRuntime(cfg).Init(), std::invalid_argument);
}

TEST(EncosRuntimeTest, H180RegistersImuOnBusZeroAlongsideLegMotors) {
    auto cfg = MakeFakeRuntimeConfig("fake_h180_imu");
    cfg.control_json_path = VEX_H180_CONTROL_JSON;
    cfg.UseH180Profile();
    cfg.imu_mode = ImuMode::Hardware;  // exercise GetBus/GetImu on the Fake adapter
    EncosRuntime runtime(cfg);
    runtime.Init();
    ASSERT_NE(runtime.GetAdapter()->GetFakeAdapterControl(), nullptr);
    EXPECT_TRUE(runtime.GetAdapter()->GetBus(0, 0)->HasExternalDevice());
    EXPECT_FALSE(runtime.GetAdapter()->GetBus(0, 7)->HasExternalDevice());
    runtime.Shutdown();
}

TEST(EncosRuntimeTest, H180FakeAdapterRoutesPolicyCommands) {
    auto cfg = MakeFakeRuntimeConfig("fake_h180");
    cfg.control_json_path = VEX_H180_CONTROL_JSON;
    cfg.UseH180Profile();
    std::map<int, float> positions;
    EncosRuntime runtime(cfg);
    runtime.Init();
    ASSERT_EQ(runtime.NumJoints(), 29u);
    ASSERT_EQ(runtime.GetAdapterType(), "Fake");
    ASSERT_EQ(runtime.GetAdapterName(), "fake_h180");
    auto* fake = runtime.GetAdapter()->GetFakeAdapterControl();
    ASSERT_NE(fake, nullptr);
    runtime.Activate();
    ASSERT_EQ(runtime.GetState(), RuntimeState::Damping);
    fake->SetDecodedCommandObserver([&](const encos::FakeCommandRecord& rec) {
        if (const auto* pvt = std::get_if<encos::FakePVTControlPayload>(&rec.payload)) {
            positions[rec.motor_idx] = pvt->position;
        }
    });
    auto cmd = MakeUniformCmd(29, 1, CmdOp::PvtActive, 0.0f, 10.0f, 1.0f);
    cmd.q[0] = 0.05f;
    cmd.q[12] = 0.10f;
    const auto now = MonotonicNowNs();
    ASSERT_TRUE(runtime.SubmitCommand(cmd, now));
    runtime.StepOnce(now + 2 * kMs);
    fake->ClearDecodedCommandObserver();
    EXPECT_EQ(runtime.GetState(), RuntimeState::Active);
    EXPECT_EQ(runtime.GetLatestState().joints.size(), 29u);
    ASSERT_EQ(positions.size(), 29u);
    EXPECT_NEAR(positions.at(1), 0.05f, 0.001f);
    EXPECT_NEAR(positions.at(13), -0.10f, 0.001f);  // reversed waist yaw
    runtime.Shutdown();
}

TEST(EncosRuntimeTest, FakeAdapterPVTModesAndSafetyFsmTransitions) {
    EncosRuntime runtime(MakeFakeRuntimeConfig("fake_fsm_0"));
    runtime.Init();

    // Verify env guards were applied before adapter init.
    const char* disable_gui = std::getenv("ENCOS_DISABLE_PRIORITY_GUI");
    ASSERT_NE(disable_gui, nullptr);
    EXPECT_STREQ(disable_gui, "1");
    const char* mem_lock = std::getenv("ENCOS_MEMORY_LOCK");
    ASSERT_NE(mem_lock, nullptr);
    EXPECT_STREQ(mem_lock, "none");

    ASSERT_EQ(runtime.NumJoints(), 25u);
    runtime.Activate();
    EXPECT_EQ(runtime.GetState(), RuntimeState::Damping);

    // Attach FakeAdapterControl command observer to inspect exact motor-level commands.
    auto* fake_ctrl = runtime.GetAdapter()->GetFakeAdapterControl();
    ASSERT_NE(fake_ctrl, nullptr);

    std::mutex obs_mutex;
    std::map<std::pair<int, int>, encos::FakePVTControlPayload> last_pvt_by_motor;
    fake_ctrl->SetDecodedCommandObserver([&](const encos::FakeCommandRecord& rec) {
        if (rec.kind == encos::FakeCommandKind::PVTControl) {
            if (const auto* pvt = std::get_if<encos::FakePVTControlPayload>(&rec.payload)) {
                std::lock_guard<std::mutex> lock(obs_mutex);
                last_pvt_by_motor[{rec.bus_idx, rec.motor_idx}] = *pvt;
            }
        }
    });

    const int64_t t0 = MonotonicNowNs();

    // 1. Initial Damping tick: all 25 motors receive PVTControl with kp == 0, kd > 0.
    runtime.StepOnce(t0);
    EXPECT_EQ(runtime.GetState(), RuntimeState::Damping);
    {
        std::lock_guard<std::mutex> lock(obs_mutex);
        ASSERT_EQ(last_pvt_by_motor.size(), 25u);
        for (const auto& [key, pvt] : last_pvt_by_motor) {
            (void)key;
            EXPECT_FLOAT_EQ(pvt.kp, 0.0f);
            EXPECT_GT(pvt.kd, 0.0f);
        }
        last_pvt_by_motor.clear();
    }

    // 2. Submit fresh advancing cmd_seq=1, op=PVT_ACTIVE -> transition Damping -> Active.
    //    Verify 19 RJoint motors receive MotorPVT (kp > 0) and all 6 DoubleCoupleJoint motors
    //    ((0,5), (0,6), (1,11), (1,12), (2,14), (2,15)) receive HostKpMotorKd (motor kp == 0)!
    const auto active_cmd1 = MakeUniformCmd(25, 1u, CmdOp::PvtActive, 0.05f, 20.0f, 1.5f);
    ASSERT_TRUE(runtime.SubmitCommand(active_cmd1, t0 + 2 * kMs));
    runtime.StepOnce(t0 + 4 * kMs);
    EXPECT_EQ(runtime.GetState(), RuntimeState::Active);

    const std::set<std::pair<int, int>> coupled_motors = {
        {0, 5}, {0, 6}, {1, 11}, {1, 12}, {2, 14}, {2, 15},
    };
    {
        std::lock_guard<std::mutex> lock(obs_mutex);
        ASSERT_EQ(last_pvt_by_motor.size(), 25u);
        std::size_t rjoint_motor_count = 0;
        std::size_t coupled_motor_count = 0;
        for (const auto& [key, pvt] : last_pvt_by_motor) {
            if (coupled_motors.count(key) > 0) {
                // HostKpMotorKd sets motor kp=0 and computes host Kp feedforward torque!
                EXPECT_FLOAT_EQ(pvt.kp, 0.0f)
                    << "Coupled motor (" << key.first << "," << key.second << ") must use HostKpMotorKd";
                EXPECT_GT(pvt.kd, 0.0f);
                ++coupled_motor_count;
            } else {
                // MotorPVT passes host kp directly to motor (kp_max=500 matches Fake's default
                // EC_A4310_P2 decoder; kd_max differs 50 vs 5 on auto-created Fake motors so
                // raw kd=1.5 decodes as ~0.15 in FakeAdapter's EC_A4310_P2 scale).
                EXPECT_NEAR(pvt.kp, 20.0f, 0.5f)
                    << "RJoint motor (" << key.first << "," << key.second << ") must use MotorPVT";
                EXPECT_GT(pvt.kd, 0.0f);
                ++rjoint_motor_count;
            }
        }
        EXPECT_EQ(rjoint_motor_count, 19u);
        EXPECT_EQ(coupled_motor_count, 6u);
    }

    // 3. Hold last command across 20 ms SWITCHING gap (up to 150 ms).
    runtime.StepOnce(t0 + 24 * kMs);
    EXPECT_EQ(runtime.GetState(), RuntimeState::Active);
    runtime.StepOnce(t0 + 100 * kMs);
    EXPECT_EQ(runtime.GetState(), RuntimeState::Active);

    // 4. Stale cmd_seq watchdog test: repeatedly submit the SAME cmd_seq=1 (simulating a
    //    hung client whose 500 Hz LowCommandWriter keeps republishing the last packet).
    //    last_seq_change_ns must NOT refresh -> after >150ms, runtime MUST drop to Damping!
    for (int ms = 110; ms <= 150; ms += 10) {
        ASSERT_TRUE(runtime.SubmitCommand(active_cmd1, t0 + ms * kMs));
    }
    runtime.StepOnce(t0 + 150 * kMs);
    EXPECT_EQ(runtime.GetState(), RuntimeState::Active);  // 148ms since seq=1 arrived -> still <= 150ms

    ASSERT_TRUE(runtime.SubmitCommand(active_cmd1, t0 + 156 * kMs));
    runtime.StepOnce(t0 + 160 * kMs);  // 158ms > 150ms -> watchdog MUST trigger Damping!
    EXPECT_EQ(runtime.GetState(), RuntimeState::Damping);

    // Re-submitting stale seq=1 MUST NOT re-activate.
    ASSERT_TRUE(runtime.SubmitCommand(active_cmd1, t0 + 162 * kMs));
    runtime.StepOnce(t0 + 164 * kMs);
    EXPECT_EQ(runtime.GetState(), RuntimeState::Damping);

    // 5. Fresh advancing cmd_seq=2 with PVT_ACTIVE re-enters Active.
    const auto active_cmd2 = MakeUniformCmd(25, 2u, CmdOp::PvtActive, 0.02f, 15.0f, 1.2f);
    ASSERT_TRUE(runtime.SubmitCommand(active_cmd2, t0 + 170 * kMs));
    runtime.StepOnce(t0 + 172 * kMs);
    EXPECT_EQ(runtime.GetState(), RuntimeState::Active);

    // 6. Explicit DAMPING op (cmd_op == 2) drops immediately to Damping.
    const auto damp_cmd = MakeUniformCmd(25, 3u, CmdOp::Damping, 0.0f, 0.0f, 0.5f);
    ASSERT_TRUE(runtime.SubmitCommand(damp_cmd, t0 + 174 * kMs));
    runtime.StepOnce(t0 + 176 * kMs);
    EXPECT_EQ(runtime.GetState(), RuntimeState::Damping);

    // 7. Advancing cmd_seq=4 with PVT_ACTIVE re-enters Active; explicit ESTOP (cmd_op == 3)
    //    drops immediately to Damping.
    const auto active_cmd4 = MakeUniformCmd(25, 4u, CmdOp::PvtActive, 0.01f, 15.0f, 1.2f);
    ASSERT_TRUE(runtime.SubmitCommand(active_cmd4, t0 + 180 * kMs));
    runtime.StepOnce(t0 + 182 * kMs);
    EXPECT_EQ(runtime.GetState(), RuntimeState::Active);

    const auto estop_cmd = MakeUniformCmd(25, 5u, CmdOp::Estop, 0.0f, 0.0f, 0.5f);
    ASSERT_TRUE(runtime.SubmitCommand(estop_cmd, t0 + 184 * kMs));
    runtime.StepOnce(t0 + 186 * kMs);
    EXPECT_EQ(runtime.GetState(), RuntimeState::Damping);

    // 8. Simulate client restart starting back at cmd_seq=1 after silence > cmd_timeout_ms.
    const auto restarted_cmd = MakeUniformCmd(25, 1u, CmdOp::PvtActive, 0.0f, 10.0f, 1.0f);
    ASSERT_TRUE(runtime.SubmitCommand(restarted_cmd, t0 + 400 * kMs));
    runtime.StepOnce(t0 + 402 * kMs);
    EXPECT_EQ(runtime.GetState(), RuntimeState::Active);

    // 9. Reject NaN and negative kp commands without crashing or corrupting state.
    auto bad_nan = MakeUniformCmd(25, 2u, CmdOp::PvtActive, 0.0f, 10.0f, 1.0f);
    bad_nan.q[3] = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(runtime.SubmitCommand(bad_nan, t0 + 404 * kMs));

    auto bad_kp = MakeUniformCmd(25, 2u, CmdOp::PvtActive, 0.0f, -1.0f, 1.0f);
    EXPECT_FALSE(runtime.SubmitCommand(bad_kp, t0 + 406 * kMs));
    EXPECT_EQ(runtime.GetRejectedCommandCount(), 2u);

    fake_ctrl->ClearDecodedCommandObserver();
    runtime.Shutdown();
}

TEST(EncosRuntimeTest, Runs500HzRtThreadAndCleanlyShutsDown) {
    EncosRuntime runtime(MakeFakeRuntimeConfig("fake_rt_thread_0"));
    runtime.Init();
    runtime.Activate();

    std::atomic<uint64_t> cb_count{0};
    runtime.SetStateCallback([&](const LowStateSnapshot& snap) {
        EXPECT_EQ(snap.joints.size(), 25u);
        EXPECT_TRUE(snap.imu.valid);
        cb_count.fetch_add(1, std::memory_order_relaxed);
    });

    runtime.Start();
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    runtime.StopLoop();

    // At 500 Hz, 80 ms should execute ~40 cycles (allow generous jitter margin for CI/load).
    EXPECT_GE(runtime.GetCycleCount(), 15u);
    EXPECT_EQ(cb_count.load(), runtime.GetCycleCount());
    EXPECT_EQ(runtime.GetState(), RuntimeState::Damping);

    runtime.Shutdown();
}

TEST(EncosRuntimeTest, TransitionsToFaultWhenMotorFeedbackExpires) {
    RuntimeConfig cfg = MakeFakeRuntimeConfig("fake_fault_0");
    cfg.status_max_life_cycle = 3;
    EncosRuntime runtime(cfg);
    runtime.Init();
    runtime.Activate();

    auto* fake_ctrl = runtime.GetAdapter()->GetFakeAdapterControl();
    ASSERT_NE(fake_ctrl, nullptr);
    // Switch Fake adapter to Manual reply mode so motors stop replying -> feedback expires.
    fake_ctrl->SetReplyMode(encos::FakeReplyMode::Manual);

    int64_t t = MonotonicNowNs();
    for (int i = 0; i < 6; ++i) {
        runtime.StepOnce(t + i * 2 * kMs);
    }

    EXPECT_EQ(runtime.GetState(), RuntimeState::Fault);
    EXPECT_FALSE(runtime.GetFaultReason().empty());

    runtime.Shutdown();
}

}  // namespace
}  // namespace vex_encos
