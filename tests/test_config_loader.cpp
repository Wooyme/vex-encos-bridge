#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <unordered_set>

#include "vex_encos/config_loader.hpp"

namespace vex_encos {
namespace {

TEST(ConfigLoaderTest, LoadsHunter130ControlJsonAndSubstitutesPlaceholders) {
    const ControlConfig cfg = LoadControlConfig(VEX_HUNTER130_CONTROL_JSON, "Fake", "fake_eth0");

    ASSERT_EQ(cfg.adapters.size(), 1u);
    EXPECT_EQ(cfg.primary_adapter_type, "Fake");
    EXPECT_EQ(cfg.primary_adapter_name, "fake_eth0");
    EXPECT_EQ(cfg.adapters[0].at("type").get<std::string>(), "Fake");
    EXPECT_EQ(cfg.adapters[0].at("name").get<std::string>(), "fake_eth0");

    ASSERT_EQ(cfg.joints.size(), 25u);
    ASSERT_EQ(cfg.joint_meta.size(), 25u);

    // Exact order checks (first, coupled pairs, last).
    EXPECT_EQ(cfg.joint_meta[0].name, "left_hip_pitch_joint");
    EXPECT_EQ(cfg.joint_meta[4].name, "left_ankle_pitch_joint");
    EXPECT_EQ(cfg.joint_meta[5].name, "left_ankle_roll_joint");
    EXPECT_EQ(cfg.joint_meta[10].name, "right_ankle_pitch_joint");
    EXPECT_EQ(cfg.joint_meta[11].name, "right_ankle_roll_joint");
    EXPECT_EQ(cfg.joint_meta[13].name, "waist_roll_joint");
    EXPECT_EQ(cfg.joint_meta[14].name, "waist_pitch_joint");
    EXPECT_EQ(cfg.joint_meta[24].name, "right_wrist_roll_joint");

    // Verify 19 RJoint -> MotorPVT (0) and 6 DoubleCoupleJoint -> HostKpMotorKd (2).
    std::size_t motor_pvt_count = 0;
    std::size_t host_kp_motor_kd_count = 0;
    const std::unordered_set<std::string> expected_coupled = {
        "left_ankle_pitch_joint",  "left_ankle_roll_joint", "right_ankle_pitch_joint",
        "right_ankle_roll_joint",  "waist_roll_joint",      "waist_pitch_joint",
    };

    for (std::size_t i = 0; i < cfg.joints.size(); ++i) {
        const auto& meta = cfg.joint_meta[i];
        const auto& joint_json = cfg.joints[i];
        if (expected_coupled.count(meta.name) > 0) {
            EXPECT_EQ(meta.type, "DoubleCoupleJoint");
            EXPECT_EQ(meta.pvt_mode, encos::PVTControlMode::HostKpMotorKd);
            ++host_kp_motor_kd_count;

            // Verify nested placeholders inside motorParams1 & motorParams2 were replaced.
            EXPECT_EQ(joint_json.at("config").at("motorParams1").at("adapterId").get<std::string>(),
                      "fake_eth0");
            EXPECT_EQ(
                joint_json.at("config").at("motorParams1").at("adapterType").get<std::string>(),
                "Fake");
            EXPECT_EQ(joint_json.at("config").at("motorParams2").at("adapterId").get<std::string>(),
                      "fake_eth0");
            EXPECT_EQ(
                joint_json.at("config").at("motorParams2").at("adapterType").get<std::string>(),
                "Fake");
        } else {
            EXPECT_EQ(meta.type, "RJoint");
            EXPECT_EQ(meta.pvt_mode, encos::PVTControlMode::MotorPVT);
            ++motor_pvt_count;

            EXPECT_EQ(joint_json.at("config").at("motorParams").at("adapterId").get<std::string>(),
                      "fake_eth0");
            EXPECT_EQ(
                joint_json.at("config").at("motorParams").at("adapterType").get<std::string>(),
                "Fake");
        }
    }

    EXPECT_EQ(motor_pvt_count, 19u);
    EXPECT_EQ(host_kp_motor_kd_count, 6u);
}

TEST(ConfigLoaderTest, H180PreservesWiringAndValidatesPolicyOrder) {
    auto cfg = LoadControlConfig(VEX_H180_CONTROL_JSON, "Ethercat", "unused");
    ASSERT_EQ(cfg.adapters.size(), 1u);
    EXPECT_EQ(cfg.primary_adapter_type, "Ethernet");
    EXPECT_EQ(cfg.primary_adapter_name, "enP2p1s0");
    ASSERT_EQ(cfg.joints.size(), 29u);
    EXPECT_EQ(cfg.joint_meta.front().name, "waist_yaw_joint");

    ApplyH180JointOrder(cfg);
    EXPECT_EQ(cfg.joint_meta[0].name, "left_hip_pitch_joint");
    EXPECT_EQ(cfg.joint_meta[6].name, "right_hip_pitch_joint");
    EXPECT_EQ(cfg.joint_meta[12].name, "waist_yaw_joint");
    EXPECT_EQ(cfg.joint_meta[15].name, "left_shoulder_pitch_joint");
    EXPECT_EQ(cfg.joint_meta[22].name, "right_shoulder_pitch_joint");
    const int buses[] = {0,0,0,0,0,0, 1,1,1,1,1,1, 1,2,2, 3,3,3,3,3,3,3, 4,4,4,4,4,4,4};
    for (std::size_t i = 0; i < cfg.joints.size(); ++i) {
        const auto& joint = cfg.joints[i];
        EXPECT_EQ(joint.at("name"), cfg.joint_meta[i].name);
        const auto& params = joint.at("config");
        auto check_motor = [&](const nlohmann::json& motor, std::size_t id) {
            EXPECT_EQ(motor.at("adapterId"), 0);
            EXPECT_EQ(motor.at("busId"), buses[i]);
            EXPECT_EQ(motor.at("motorId"), id);
            EXPECT_EQ(motor.at("canfd"), true);
        };
        if (i == 4 || i == 5 || i == 10 || i == 11 || i == 13 || i == 14) {
            EXPECT_EQ(cfg.joint_meta[i].type, "DoubleCoupleJoint");
            const auto first_id = i < 6 ? 5 : i < 12 ? 11 : 14;
            check_motor(params.at("motorParams1"), first_id);
            check_motor(params.at("motorParams2"), first_id + 1);
        } else {
            EXPECT_EQ(cfg.joint_meta[i].type, "RJoint");
            check_motor(params.at("motorParams"), i + 1);
        }
    }
    cfg.joint_meta[0].name = "head_flex_pitch_joint";
    EXPECT_THROW(ApplyH180JointOrder(cfg), std::runtime_error);
    cfg.joints.pop_back();
    EXPECT_THROW(ApplyH180JointOrder(cfg), std::runtime_error);
}

TEST(ConfigLoaderTest, RejectsInvalidInputs) {
    EXPECT_THROW(LoadControlConfig("/nonexistent/control.json", "Fake", "fake0"),
                 std::runtime_error);

    nlohmann::json bad_marker = {
        {"adapters", {{{"type", "plugin-replace-me-1"}, {"name", "enx-replace-me-0"}}}},
        {"joints", {{{"name", "j0"}, {"type", "RJoint"}}}},
    };
    EXPECT_THROW(ParseControlConfig(bad_marker, "Fake", "fake0"), std::runtime_error);

    nlohmann::json dup_joint = {
        {"adapters", {{{"type", "plugin-replace-me-0"}, {"name", "enx-replace-me-0"}}}},
        {"joints",
         {
             {{"name", "j0"}, {"type", "RJoint"}},
             {{"name", "j0"}, {"type", "RJoint"}},
         }},
    };
    EXPECT_THROW(ParseControlConfig(dup_joint, "Fake", "fake0"), std::runtime_error);

    nlohmann::json too_many = {
        {"adapters", {{{"type", "plugin-replace-me-0"}, {"name", "enx-replace-me-0"}}}},
        {"joints", nlohmann::json::array()},
    };
    for (int i = 0; i < 36; ++i) {
        too_many["joints"].push_back({{"name", "j" + std::to_string(i)}, {"type", "RJoint"}});
    }
    EXPECT_THROW(ParseControlConfig(too_many, "Fake", "fake0"), std::runtime_error);
}

}  // namespace
}  // namespace vex_encos
