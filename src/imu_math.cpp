#include "vex_encos/imu_math.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace vex_encos {

std::array<float, 3> QuaternionWxyzToRpy(const std::array<float, 4>& q_wxyz) noexcept {
    const double w = static_cast<double>(q_wxyz[0]);
    const double x = static_cast<double>(q_wxyz[1]);
    const double y = static_cast<double>(q_wxyz[2]);
    const double z = static_cast<double>(q_wxyz[3]);

    // ZYX intrinsic Euler angles (roll about X, pitch about Y, yaw about Z).
    const double sinr_cosp = 2.0 * (w * x + y * z);
    const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    const double roll = std::atan2(sinr_cosp, cosr_cosp);

    const double sinp = std::clamp(2.0 * (w * y - z * x), -1.0, 1.0);
    const double pitch = std::asin(sinp);

    const double siny_cosp = 2.0 * (w * z + x * y);
    const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    const double yaw = std::atan2(siny_cosp, cosy_cosp);

    return {
        static_cast<float>(roll),
        static_cast<float>(pitch),
        static_cast<float>(yaw),
    };
}

bool ConvertImuStatus(const encos::ImuStatus& raw, double pitch_offset_deg, ImuSample& out) noexcept {
    // Gate ONLY on quaternion && angular_velocity (do not drop frames missing acceleration).
    if (!raw.quaternion || !raw.angular_velocity || !std::isfinite(pitch_offset_deg)) {
        return false;
    }

    const double qw = static_cast<double>(raw.quaternion->qw);
    const double qx = static_cast<double>(raw.quaternion->qx);
    const double qy = static_cast<double>(raw.quaternion->qy);
    const double qz = static_cast<double>(raw.quaternion->qz);
    if (!std::isfinite(qw) || !std::isfinite(qx) || !std::isfinite(qy) || !std::isfinite(qz)) {
        return false;
    }

    Eigen::Quaterniond q_raw(qw, qx, qy, qz);
    const double norm = q_raw.norm();
    if (!std::isfinite(norm) || norm <= kMinQuaternionNorm) {
        return false;
    }
    q_raw.normalize();

    const double gx_dps = static_cast<double>(raw.angular_velocity->x);
    const double gy_dps = static_cast<double>(raw.angular_velocity->y);
    const double gz_dps = static_cast<double>(raw.angular_velocity->z);
    if (!std::isfinite(gx_dps) || !std::isfinite(gy_dps) || !std::isfinite(gz_dps)) {
        return false;
    }

    // encos_driver YIS130 reports angular velocity in deg/s -> convert to SI rad/s.
    const Eigen::Vector3d w_raw(gx_dps * kDegToRad, gy_dps * kDegToRad, gz_dps * kDegToRad);

    // Optional mounting pitch offset around local +Y (matches hunter130_deploy ImuReader.h).
    const Eigen::Quaterniond q_corr(
        Eigen::AngleAxisd(pitch_offset_deg * kDegToRad, Eigen::Vector3d::UnitY()));
    const Eigen::Quaterniond q_out = (q_raw * q_corr).normalized();
    const Eigen::Vector3d w_out = q_corr.conjugate() * w_raw;

    Eigen::Vector3d a_out = Eigen::Vector3d::Zero();
    if (raw.acceleration) {
        const double ax = static_cast<double>(raw.acceleration->x);
        const double ay = static_cast<double>(raw.acceleration->y);
        const double az = static_cast<double>(raw.acceleration->z);
        if (std::isfinite(ax) && std::isfinite(ay) && std::isfinite(az)) {
            a_out = q_corr.conjugate() * Eigen::Vector3d(ax, ay, az);
        }
    }

    if (!q_out.coeffs().allFinite() || !w_out.allFinite() || !a_out.allFinite()) {
        return false;
    }

    ImuSample candidate;
    candidate.quaternion = {
        static_cast<float>(q_out.w()),
        static_cast<float>(q_out.x()),
        static_cast<float>(q_out.y()),
        static_cast<float>(q_out.z()),
    };
    candidate.gyroscope = {
        static_cast<float>(w_out.x()),
        static_cast<float>(w_out.y()),
        static_cast<float>(w_out.z()),
    };
    candidate.accelerometer = {
        static_cast<float>(a_out.x()),
        static_cast<float>(a_out.y()),
        static_cast<float>(a_out.z()),
    };
    // Compute RPY in double precision before casting to float to avoid
    // float32 asin() amplification near ±90 deg pitch.
    const double qw_o = q_out.w();
    const double qx_o = q_out.x();
    const double qy_o = q_out.y();
    const double qz_o = q_out.z();
    const double roll = std::atan2(2.0 * (qw_o * qx_o + qy_o * qz_o),
                                   1.0 - 2.0 * (qx_o * qx_o + qy_o * qy_o));
    const double pitch = std::asin(std::clamp(2.0 * (qw_o * qy_o - qz_o * qx_o), -1.0, 1.0));
    const double yaw = std::atan2(2.0 * (qw_o * qz_o + qx_o * qy_o),
                                  1.0 - 2.0 * (qy_o * qy_o + qz_o * qz_o));
    candidate.rpy = {
        static_cast<float>(roll),
        static_cast<float>(pitch),
        static_cast<float>(yaw),
    };
    candidate.valid = true;

    for (float v : candidate.quaternion) {
        if (!std::isfinite(v)) return false;
    }
    for (float v : candidate.gyroscope) {
        if (!std::isfinite(v)) return false;
    }
    for (float v : candidate.accelerometer) {
        if (!std::isfinite(v)) return false;
    }
    for (float v : candidate.rpy) {
        if (!std::isfinite(v)) return false;
    }

    out = candidate;
    return true;
}

ImuSample MakeFakeIdentityImu(double pitch_offset_deg) noexcept {
    encos::ImuStatus raw;
    raw.quaternion = encos::ImuQuaternion{1.0f, 0.0f, 0.0f, 0.0f};
    raw.angular_velocity = encos::ImuAngularVelocity{0.0f, 0.0f, 0.0f};
    raw.acceleration = encos::ImuAcceleration{0.0f, 0.0f, 9.81f};

    ImuSample sample;
    if (!ConvertImuStatus(raw, std::isfinite(pitch_offset_deg) ? pitch_offset_deg : 0.0, sample)) {
        sample.quaternion = {1.0f, 0.0f, 0.0f, 0.0f};
        sample.gyroscope = {0.0f, 0.0f, 0.0f};
        sample.accelerometer = {0.0f, 0.0f, 9.81f};
        sample.rpy = {0.0f, 0.0f, 0.0f};
        sample.valid = true;
    }
    return sample;
}

}  // namespace vex_encos
