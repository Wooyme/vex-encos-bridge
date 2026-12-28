#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "vex_encos/imu_math.hpp"

namespace vex_encos {
namespace {

TEST(ImuMathTest, NormalizesQuaternionAndConvertsDegPerSecToRadPerSec) {
    encos::ImuStatus raw;
    // Unnormalized WXYZ quaternion (scale factor 2.0)
    raw.quaternion = encos::ImuQuaternion{2.0f, 0.0f, 0.0f, 0.0f};
    // Angular velocity in deg/s
    raw.angular_velocity = encos::ImuAngularVelocity{180.0f, -90.0f, 45.0f};
    raw.acceleration = encos::ImuAcceleration{0.1f, -0.2f, 9.81f};

    ImuSample out;
    ASSERT_TRUE(ConvertImuStatus(raw, 0.0, out));
    EXPECT_TRUE(out.valid);

    const double norm = std::sqrt(
        out.quaternion[0] * out.quaternion[0] + out.quaternion[1] * out.quaternion[1] +
        out.quaternion[2] * out.quaternion[2] + out.quaternion[3] * out.quaternion[3]);
    EXPECT_NEAR(norm, 1.0, 1e-6);
    EXPECT_NEAR(out.quaternion[0], 1.0f, 1e-6f);
    EXPECT_NEAR(out.quaternion[1], 0.0f, 1e-6f);
    EXPECT_NEAR(out.quaternion[2], 0.0f, 1e-6f);
    EXPECT_NEAR(out.quaternion[3], 0.0f, 1e-6f);

    EXPECT_NEAR(out.gyroscope[0], static_cast<float>(M_PI), 1e-5f);
    EXPECT_NEAR(out.gyroscope[1], static_cast<float>(-M_PI / 2.0), 1e-5f);
    EXPECT_NEAR(out.gyroscope[2], static_cast<float>(M_PI / 4.0), 1e-5f);

    EXPECT_NEAR(out.accelerometer[0], 0.1f, 1e-6f);
    EXPECT_NEAR(out.accelerometer[1], -0.2f, 1e-6f);
    EXPECT_NEAR(out.accelerometer[2], 9.81f, 1e-6f);
}

TEST(ImuMathTest, AcceptsMissingAccelerationButRejectsMissingQuatOrGyro) {
    encos::ImuStatus raw;
    raw.quaternion = encos::ImuQuaternion{1.0004f, 0.0f, 0.0f, 0.0f};
    raw.angular_velocity = encos::ImuAngularVelocity{0.0f, 0.0f, 0.0f};
    // acceleration intentionally unset (partial-field gating)

    ImuSample out;
    ASSERT_TRUE(ConvertImuStatus(raw, 0.0, out));
    EXPECT_NEAR(out.quaternion[0], 1.0f, 1e-6f);
    EXPECT_FLOAT_EQ(out.accelerometer[0], 0.0f);
    EXPECT_FLOAT_EQ(out.accelerometer[1], 0.0f);
    EXPECT_FLOAT_EQ(out.accelerometer[2], 0.0f);

    encos::ImuStatus missing_gyro = raw;
    missing_gyro.angular_velocity.reset();
    EXPECT_FALSE(ConvertImuStatus(missing_gyro, 0.0, out));

    encos::ImuStatus missing_quat = raw;
    missing_quat.quaternion.reset();
    EXPECT_FALSE(ConvertImuStatus(missing_quat, 0.0, out));
}

TEST(ImuMathTest, RejectsNearZeroNormAndNonFiniteValues) {
    ImuSample out;

    encos::ImuStatus zero_q;
    zero_q.quaternion = encos::ImuQuaternion{0.0f, 0.0f, 0.0f, 0.0f};
    zero_q.angular_velocity = encos::ImuAngularVelocity{0.0f, 0.0f, 0.0f};
    EXPECT_FALSE(ConvertImuStatus(zero_q, 0.0, out));

    encos::ImuStatus tiny_q;
    tiny_q.quaternion = encos::ImuQuaternion{1e-13f, 0.0f, 0.0f, 0.0f};
    tiny_q.angular_velocity = encos::ImuAngularVelocity{0.0f, 0.0f, 0.0f};
    EXPECT_FALSE(ConvertImuStatus(tiny_q, 0.0, out));

    encos::ImuStatus nan_gyro;
    nan_gyro.quaternion = encos::ImuQuaternion{1.0f, 0.0f, 0.0f, 0.0f};
    nan_gyro.angular_velocity =
        encos::ImuAngularVelocity{std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f};
    EXPECT_FALSE(ConvertImuStatus(nan_gyro, 0.0, out));
}

TEST(ImuMathTest, AppliesLocalPlusYPitchOffsetMatchingHunter130ImuReader) {
    encos::ImuStatus raw;
    raw.quaternion = encos::ImuQuaternion{1.0f, 0.0f, 0.0f, 0.0f};
    // 90 deg/s around +X in raw sensor frame
    raw.angular_velocity = encos::ImuAngularVelocity{90.0f, 0.0f, 0.0f};
    raw.acceleration = encos::ImuAcceleration{0.0f, 0.0f, 9.81f};

    ImuSample out;
    // +90 deg local +Y pitch offset: q_corr = R_y(+90deg).
    // w_out = R_y(-90deg) * [pi/2, 0, 0]^T = [0, 0, +pi/2]^T.
    // a_out = R_y(-90deg) * [0, 0, 9.81]^T = [-9.81, 0, 0]^T.
    ASSERT_TRUE(ConvertImuStatus(raw, 90.0, out));
    EXPECT_NEAR(out.quaternion[0], static_cast<float>(std::cos(M_PI / 4.0)), 1e-5f);
    EXPECT_NEAR(out.quaternion[1], 0.0f, 1e-5f);
    EXPECT_NEAR(out.quaternion[2], static_cast<float>(std::sin(M_PI / 4.0)), 1e-5f);
    EXPECT_NEAR(out.quaternion[3], 0.0f, 1e-5f);

    EXPECT_NEAR(out.rpy[0], 0.0f, 1e-5f);
    EXPECT_NEAR(out.rpy[1], static_cast<float>(M_PI / 2.0), 1e-5f);
    EXPECT_NEAR(out.rpy[2], 0.0f, 1e-5f);

    EXPECT_NEAR(out.gyroscope[0], 0.0f, 1e-5f);
    EXPECT_NEAR(out.gyroscope[1], 0.0f, 1e-5f);
    EXPECT_NEAR(out.gyroscope[2], static_cast<float>(M_PI / 2.0), 1e-5f);

    EXPECT_NEAR(out.accelerometer[0], -9.81f, 1e-4f);
    EXPECT_NEAR(out.accelerometer[1], 0.0f, 1e-4f);
    EXPECT_NEAR(out.accelerometer[2], 0.0f, 1e-4f);
}

TEST(ImuMathTest, MakeFakeIdentityImuProducesUnitQuaternion) {
    const ImuSample s = MakeFakeIdentityImu(0.0);
    EXPECT_TRUE(s.valid);
    EXPECT_FLOAT_EQ(s.quaternion[0], 1.0f);
    EXPECT_FLOAT_EQ(s.quaternion[1], 0.0f);
    EXPECT_FLOAT_EQ(s.quaternion[2], 0.0f);
    EXPECT_FLOAT_EQ(s.quaternion[3], 0.0f);
    EXPECT_FLOAT_EQ(s.gyroscope[0], 0.0f);
    EXPECT_FLOAT_EQ(s.gyroscope[1], 0.0f);
    EXPECT_FLOAT_EQ(s.gyroscope[2], 0.0f);
    EXPECT_FLOAT_EQ(s.accelerometer[2], 9.81f);
}

}  // namespace
}  // namespace vex_encos
