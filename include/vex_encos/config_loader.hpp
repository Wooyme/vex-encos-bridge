#pragma once

#include <string>
#include <vector>

#include "BaseJoint.h"
#include "external/json.hpp"

namespace vex_encos {

/// Metadata extracted for a single joint from Encos control.json.
struct JointMeta {
    std::string name;
    std::string type;
    encos::PVTControlMode pvt_mode{encos::PVTControlMode::MotorPVT};
    bool reverse{false};
};

/// Loaded and substituted Encos control.json configuration.
struct ControlConfig {
    std::vector<nlohmann::json> adapters;
    std::vector<nlohmann::json> joints;
    std::vector<JointMeta> joint_meta;
    std::string primary_adapter_type;
    std::string primary_adapter_name;
};

/// Match FsmPrior h180_head_flex@v1 and Vex/policy's identity joint-to-motor map.
/// Reject missing or unexpected joints before opening the adapter.
void ApplyH180JointOrder(ControlConfig& config);

/// Automatically maps an Encos joint type string to the required PVTControlMode:
/// - "DoubleCoupleJoint" -> PVTControlMode::HostKpMotorKd (2)
/// - "RJoint"            -> PVTControlMode::MotorPVT (0)
/// - other               -> PVTControlMode::MotorPVT (0)
encos::PVTControlMode AutoMapPVTControlMode(const std::string& joint_type) noexcept;

/// Parses a JSON object representing control.json and recursively substitutes
/// "plugin-replace-me-0" -> adapter_type and "enx-replace-me-0" -> ethercat_interface.
ControlConfig ParseControlConfig(nlohmann::json root,
                                 const std::string& adapter_type,
                                 const std::string& ethercat_interface);

/// Loads Encos control.json from disk and substitutes adapter/interface placeholders.
ControlConfig LoadControlConfig(const std::string& control_json_path,
                                const std::string& adapter_type,
                                const std::string& ethercat_interface);

}  // namespace vex_encos
