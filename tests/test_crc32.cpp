#include <gtest/gtest.h>

#include <cstring>
#include <new>

#include "vex_encos/crc32.hpp"
#include "vex_encos/dds_bridge.hpp"

namespace vex_encos {
namespace {

TEST(Crc32Test, ZeroInitMessageEliminatesPaddingByteDrift) {
    // LowCmd_ has 2 bytes of alignment padding at byte offsets [2, 3] between
    // uint8_t mode_machine_ (offset 1) and MotorCmd_ motor_cmd_[0] (offset 4).
    // Verify mutating padding bytes changes Crc32Core, and ZeroInitMessage clears
    // all padding bytes deterministically regardless of prior buffer contents.
    alignas(unitree_hg::msg::dds_::LowCmd_) unsigned char buf_a[sizeof(unitree_hg::msg::dds_::LowCmd_)];
    alignas(unitree_hg::msg::dds_::LowCmd_) unsigned char buf_b[sizeof(unitree_hg::msg::dds_::LowCmd_)];
    std::memset(buf_a, 0xAA, sizeof(buf_a));
    std::memset(buf_b, 0x55, sizeof(buf_b));

    auto* cmd_a = new (buf_a) unitree_hg::msg::dds_::LowCmd_;
    auto* cmd_b = new (buf_b) unitree_hg::msg::dds_::LowCmd_;

    // Explicitly poison padding bytes [2, 3] differently so optimization cannot erase them.
    buf_a[2] = 0xAA;
    buf_a[3] = 0xAA;
    buf_b[2] = 0x55;
    buf_b[3] = 0x55;
    EXPECT_NE(ComputeUnitreeCrc(*cmd_a), ComputeUnitreeCrc(*cmd_b));

    // With ZeroInitMessage, padding bytes are guaranteed zero -> CRCs match identically.
    ZeroInitMessage(*cmd_a);
    ZeroInitMessage(*cmd_b);
    EXPECT_EQ(buf_a[2], 0x00);
    EXPECT_EQ(buf_b[2], 0x00);

    cmd_a->mode_pr(0);
    cmd_a->mode_machine(2);
    cmd_a->reserve()[0] = 42u;
    cmd_a->reserve()[1] = static_cast<uint32_t>(CmdOp::PvtActive);
    cmd_a->motor_cmd()[0].mode(1);
    cmd_a->motor_cmd()[0].q(0.25f);
    cmd_a->motor_cmd()[0].kp(50.0f);
    cmd_a->motor_cmd()[0].kd(3.0f);
    cmd_a->crc(ComputeUnitreeCrc(*cmd_a));

    cmd_b->mode_pr(0);
    cmd_b->mode_machine(2);
    cmd_b->reserve()[0] = 42u;
    cmd_b->reserve()[1] = static_cast<uint32_t>(CmdOp::PvtActive);
    cmd_b->motor_cmd()[0].mode(1);
    cmd_b->motor_cmd()[0].q(0.25f);
    cmd_b->motor_cmd()[0].kp(50.0f);
    cmd_b->motor_cmd()[0].kd(3.0f);
    cmd_b->crc(ComputeUnitreeCrc(*cmd_b));

    EXPECT_EQ(cmd_a->crc(), cmd_b->crc());
    EXPECT_TRUE(VerifyUnitreeCrc(*cmd_a));
    EXPECT_TRUE(VerifyUnitreeCrc(*cmd_b));

    // Flipping a bit in reserve[0] invalidates CRC.
    cmd_b->reserve()[0] = 43u;
    EXPECT_FALSE(VerifyUnitreeCrc(*cmd_b));

    cmd_a->~LowCmd_();
    cmd_b->~LowCmd_();
}

TEST(Crc32Test, DecodeAndVerifyHandlesPoisonedCdrBufferPaddingAndRejectsBadCrc) {
    unitree_hg::msg::dds_::LowCmd_ sender;
    ZeroInitMessage(sender);
    sender.mode_pr(0);
    sender.mode_machine(1);
    sender.reserve()[0] = 7u;
    sender.reserve()[1] = static_cast<uint32_t>(CmdOp::PvtActive);
    for (std::size_t i = 0; i < 25; ++i) {
        sender.motor_cmd()[i].mode(1);
        sender.motor_cmd()[i].q(0.01f * static_cast<float>(i));
        sender.motor_cmd()[i].dq(0.0f);
        sender.motor_cmd()[i].tau(0.0f);
        sender.motor_cmd()[i].kp(30.0f);
        sender.motor_cmd()[i].kd(1.5f);
    }
    sender.crc(ComputeUnitreeCrc(sender));

    // Simulate CycloneDDS deserializing CDR fields into a dirty heap buffer whose
    // alignment padding bytes are 0xCC.
    alignas(unitree_hg::msg::dds_::LowCmd_) unsigned char dirty[sizeof(unitree_hg::msg::dds_::LowCmd_)];
    std::memset(dirty, 0xCC, sizeof(dirty));
    auto* received = new (dirty) unitree_hg::msg::dds_::LowCmd_();
    received->mode_pr(sender.mode_pr());
    received->mode_machine(sender.mode_machine());
    for (std::size_t i = 0; i < received->motor_cmd().size(); ++i) {
        received->motor_cmd()[i].mode(sender.motor_cmd()[i].mode());
        received->motor_cmd()[i].q(sender.motor_cmd()[i].q());
        received->motor_cmd()[i].dq(sender.motor_cmd()[i].dq());
        received->motor_cmd()[i].tau(sender.motor_cmd()[i].tau());
        received->motor_cmd()[i].kp(sender.motor_cmd()[i].kp());
        received->motor_cmd()[i].kd(sender.motor_cmd()[i].kd());
        received->motor_cmd()[i].reserve(sender.motor_cmd()[i].reserve());
    }
    received->reserve(sender.reserve());
    received->crc(sender.crc());

    LowCmdTarget parsed;
    bool crc_failed = false;
    ASSERT_TRUE(DecodeAndVerifyLowCmdMessage(*received, 25, parsed, &crc_failed));
    EXPECT_FALSE(crc_failed);
    EXPECT_EQ(parsed.cmd_seq, 7u);
    EXPECT_EQ(parsed.cmd_op, CmdOp::PvtActive);
    EXPECT_NEAR(parsed.q[5], 0.05f, 1e-6f);
    EXPECT_FLOAT_EQ(parsed.kp[5], 30.0f);
    EXPECT_FLOAT_EQ(parsed.kd[5], 1.5f);

    // Corrupt CRC -> must fail with crc_failed == true.
    received->crc(received->crc() ^ 0x1u);
    EXPECT_FALSE(DecodeAndVerifyLowCmdMessage(*received, 25, parsed, &crc_failed));
    EXPECT_TRUE(crc_failed);

    received->~LowCmd_();
}

TEST(Crc32Test, EncodeLowStatePopulatesAllFieldsWithValidCrc) {
    LowStateSnapshot snap;
    snap.tick_ms = 1234u;
    snap.state = RuntimeState::Active;
    snap.imu.quaternion = {1.0f, 0.0f, 0.0f, 0.0f};
    snap.imu.gyroscope = {0.1f, -0.2f, 0.3f};
    snap.imu.accelerometer = {0.0f, 0.0f, 9.81f};
    snap.imu.rpy = {0.01f, 0.02f, 0.03f};
    snap.imu.valid = true;
    snap.joints.resize(25);
    for (std::size_t i = 0; i < 25; ++i) {
        snap.joints[i].q = 0.1f * static_cast<float>(i);
        snap.joints[i].dq = -0.05f * static_cast<float>(i);
        snap.joints[i].tau_est = 1.5f;
        snap.joints[i].motor_temp = 42.4f;
        snap.joints[i].mos_temp = 38.6f;
        snap.joints[i].motor_error = static_cast<uint32_t>(i == 3 ? 7u : 0u);
        snap.joints[i].valid = true;
    }

    // Poison stack memory first to verify EncodeLowStateMessage zero-pads.
    alignas(unitree_hg::msg::dds_::LowState_) unsigned char raw[sizeof(unitree_hg::msg::dds_::LowState_)];
    std::memset(raw, 0xFF, sizeof(raw));
    auto* msg = new (raw) unitree_hg::msg::dds_::LowState_();

    EncodeLowStateMessage(snap, *msg);
    EXPECT_TRUE(VerifyUnitreeCrc(*msg));
    EXPECT_EQ(msg->tick(), 1234u);
    EXPECT_EQ(msg->mode_machine(), static_cast<uint8_t>(RuntimeState::Active));
    EXPECT_FLOAT_EQ(msg->imu_state().quaternion()[0], 1.0f);
    EXPECT_FLOAT_EQ(msg->imu_state().gyroscope()[1], -0.2f);
    EXPECT_FLOAT_EQ(msg->imu_state().accelerometer()[2], 9.81f);
    EXPECT_FLOAT_EQ(msg->motor_state()[3].q(), 0.3f);
    EXPECT_EQ(msg->motor_state()[3].temperature()[0], 42);
    EXPECT_EQ(msg->motor_state()[3].temperature()[1], 39);
    EXPECT_EQ(msg->motor_state()[3].motorstate(), 7u);

    msg->~LowState_();
}

}  // namespace
}  // namespace vex_encos
