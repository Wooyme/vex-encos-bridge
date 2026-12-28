#pragma once

#include <array>

#include "device/imu/imu.h"
#include "vex_encos/types.hpp"

namespace vex_encos {

inline constexpr double kDegToRad = 3.141592653589793238462643383279502884 / 180.0;
inline constexpr double kMinQuaternionNorm = 1.0e-12;

/// Computes ZYX Euler angles [roll, pitch, yaw] in radians from a unit WXYZ quaternion.
std::array<float, 3> QuaternionWxyzToRpy(const std::array<float, 4>& q_wxyz) noexcept;

/// Converts raw encos::ImuStatus (WXYZ quaternion + angular velocity in deg/s + optional accel)
/// into a validated, unit-normalized SI ImuSample (WXYZ quat, rad/s gyro, m/s^2 accel, rad RPY),
/// applying an optional local +Y mounting pitch offset in degrees.
///
/// Only requires `raw.quaternion` and `raw.angular_velocity` to be present (does NOT drop frames
/// when `raw.acceleration` is absent).
bool ConvertImuStatus(const encos::ImuStatus& raw, double pitch_offset_deg, ImuSample& out) noexcept;

/// Synthesizes a valid upright identity IMU sample (with optional local +Y pitch offset)
/// for offline Fake-adapter testing.
ImuSample MakeFakeIdentityImu(double pitch_offset_deg = 0.0) noexcept;

}  // namespace vex_encos
