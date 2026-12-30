#include "vex_encos/config_loader.hpp"

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>

#include "vex_encos/types.hpp"

namespace vex_encos {
namespace {

constexpr std::string_view kPluginMarkerPrefix = "plugin-replace-me-";
constexpr std::string_view kInterfaceMarkerPrefix = "enx-replace-me-";

bool StartsWith(const std::string& value, std::string_view prefix) noexcept {
    return value.size() >= prefix.size() && value.compare(0, prefix.size(), prefix) == 0;
}

std::optional<uint32_t> ParseNumberedMarkerSuffix(const std::string& value,
                                                  std::string_view prefix) noexcept {
    if (!StartsWith(value, prefix)) {
        return std::nullopt;
    }
    const std::string_view suffix = std::string_view{value}.substr(prefix.size());
    if (suffix.empty()) {
        return std::nullopt;
    }
    uint32_t id = 0;
    const auto res = std::from_chars(suffix.data(), suffix.data() + suffix.size(), id);
    if (res.ec != std::errc{} || res.ptr != suffix.data() + suffix.size()) {
        return std::nullopt;
    }
    return id;
}

void SubstituteMarkersRecursive(nlohmann::json& node,
                                const std::string& adapter_type,
                                const std::string& ethercat_interface) {
    if (node.is_string()) {
        const auto& text = node.get_ref<const std::string&>();
        if (const auto id = ParseNumberedMarkerSuffix(text, kPluginMarkerPrefix)) {
            if (*id != 0) {
                throw std::runtime_error("Unsupported non-zero adapter type placeholder '" + text +
                                         "' (only id 0 is supported)");
            }
            node = adapter_type;
            return;
        }
        if (const auto id = ParseNumberedMarkerSuffix(text, kInterfaceMarkerPrefix)) {
            if (*id != 0) {
                throw std::runtime_error("Unsupported non-zero interface placeholder '" + text +
                                         "' (only id 0 is supported)");
            }
            node = ethercat_interface;
            return;
        }
        return;
    }

    if (node.is_array()) {
        for (auto& element : node) {
            SubstituteMarkersRecursive(element, adapter_type, ethercat_interface);
        }
        return;
    }

    if (node.is_object()) {
        for (auto& [key, val] : node.items()) {
            (void)key;
            SubstituteMarkersRecursive(val, adapter_type, ethercat_interface);
        }
    }
}

}  // namespace

void ApplyH180JointOrder(ControlConfig& config) {
    static constexpr const char* names[] = {
        "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
        "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
        "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
        "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
        "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
        "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
        "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
        "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
        "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint",
    };
    auto& meta = config.joint_meta;
    if (meta.size() != std::size(names) || config.joints.size() != std::size(names)) {
        throw std::runtime_error("H180 requires exactly 29 active joints");
    }
    for (std::size_t i = 0; i < meta.size(); ++i) {
        const auto it = std::find_if(meta.begin() + i, meta.end(),
                                     [i](const JointMeta& j) { return j.name == names[i]; });
        if (it == meta.end()) {
            throw std::runtime_error(std::string("Missing H180 joint: ") + names[i]);
        }
        if (it != meta.begin() + i) {
            std::swap(config.joints[i], config.joints[it - meta.begin()]);
            std::swap(meta[i], *it);
        }
    }
}

encos::PVTControlMode AutoMapPVTControlMode(const std::string& joint_type) noexcept {
    if (joint_type == "DoubleCoupleJoint") {
        return encos::PVTControlMode::HostKpMotorKd;
    }
    return encos::PVTControlMode::MotorPVT;
}

ControlConfig ParseControlConfig(nlohmann::json root,
                                 const std::string& adapter_type,
                                 const std::string& ethercat_interface) {
    if (adapter_type.empty()) {
        throw std::invalid_argument("adapter_type must not be empty");
    }
    if (ethercat_interface.empty()) {
        throw std::invalid_argument("ethercat_interface must not be empty");
    }
    if (!root.is_object()) {
        throw std::runtime_error("control.json root must be a JSON object");
    }

    SubstituteMarkersRecursive(root, adapter_type, ethercat_interface);

    if (!root.contains("adapters") || !root.at("adapters").is_array() || root.at("adapters").empty()) {
        throw std::runtime_error("control.json must contain a non-empty 'adapters' array");
    }
    if (!root.contains("joints") || !root.at("joints").is_array() || root.at("joints").empty()) {
        throw std::runtime_error("control.json must contain a non-empty 'joints' array");
    }

    ControlConfig config;
    root.at("adapters").get_to(config.adapters);
    root.at("joints").get_to(config.joints);

    if (config.joints.size() > kMaxHgMotors) {
        throw std::runtime_error("control.json defines " + std::to_string(config.joints.size()) +
                                 " joints, exceeding unitree_hg limit of " +
                                 std::to_string(kMaxHgMotors));
    }

    for (std::size_t idx = 0; idx < config.adapters.size(); ++idx) {
        auto& adapter = config.adapters[idx];
        if (!adapter.is_object() || !adapter.contains("type") || !adapter.at("type").is_string() ||
            !adapter.contains("name") || !adapter.at("name").is_string()) {
            throw std::runtime_error("control.json adapters[" + std::to_string(idx) +
                                     "] must have string 'type' and 'name' fields");
        }
        // Literal Ethernet settings have no placeholders. Never open a hardware
        // adapter for a Fake request. H180 motor adapter IDs still refer to index 0.
        if (adapter_type == "Fake" && adapter.at("type") != "Fake") {
            if (config.adapters.size() != 1) {
                throw std::runtime_error("Fake override requires a single adapter");
            }
            adapter = {{"type", "Fake"}, {"name", ethercat_interface}};
        }
    }
    config.primary_adapter_type = config.adapters.front().at("type").get<std::string>();
    config.primary_adapter_name = config.adapters.front().at("name").get<std::string>();

    std::unordered_set<std::string> seen_names;
    seen_names.reserve(config.joints.size());
    config.joint_meta.reserve(config.joints.size());

    for (std::size_t idx = 0; idx < config.joints.size(); ++idx) {
        const auto& joint = config.joints[idx];
        if (!joint.is_object() || !joint.contains("name") || !joint.at("name").is_string() ||
            !joint.contains("type") || !joint.at("type").is_string()) {
            throw std::runtime_error("control.json joints[" + std::to_string(idx) +
                                     "] must have string 'name' and 'type' fields");
        }

        JointMeta meta;
        meta.name = joint.at("name").get<std::string>();
        meta.type = joint.at("type").get<std::string>();
        meta.pvt_mode = AutoMapPVTControlMode(meta.type);
        if (joint.contains("config") && joint.at("config").is_object() &&
            joint.at("config").contains("reverse") && joint.at("config").at("reverse").is_boolean()) {
            meta.reverse = joint.at("config").at("reverse").get<bool>();
        }

        if (!seen_names.insert(meta.name).second) {
            throw std::runtime_error("control.json contains duplicate joint name '" + meta.name + "'");
        }
        config.joint_meta.push_back(std::move(meta));
    }

    return config;
}

ControlConfig LoadControlConfig(const std::string& control_json_path,
                                const std::string& adapter_type,
                                const std::string& ethercat_interface) {
    if (control_json_path.empty()) {
        throw std::invalid_argument("control_json_path must not be empty");
    }
    std::ifstream input(control_json_path);
    if (!input.is_open()) {
        throw std::runtime_error("Failed to open control.json at '" + control_json_path + "'");
    }

    try {
        nlohmann::json root;
        input >> root;
        return ParseControlConfig(std::move(root), adapter_type, ethercat_interface);
    } catch (const nlohmann::json::exception& ex) {
        throw std::runtime_error("Failed to parse '" + control_json_path + "': " + ex.what());
    }
}

}  // namespace vex_encos
