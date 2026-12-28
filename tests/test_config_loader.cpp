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
