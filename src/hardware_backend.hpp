#pragma once

#include "vex_encos/encos_runtime.hpp"

namespace vex_encos {

// Read returns the first device fault, or an empty string. A reset starts a
// new simulation epoch and requires a fresh command before entering Active.
class IHardwareBackend {
public:
    virtual ~IHardwareBackend() = default;
    virtual void Init() = 0;
    virtual void Activate(LowStateSnapshot& feedback) = 0;
    virtual std::string Read(LowStateSnapshot& feedback, bool& reset) = 0;
    virtual bool ReleaseAllEngagedBrakes() = 0;
    virtual void Write(RuntimeState state, const LowCmdTarget& cmd, bool emergency = false) = 0;
    virtual void Shutdown(RuntimeState previous, bool activated) = 0;
    virtual encos::BaseAdapter* Adapter() const { return nullptr; }
};

std::unique_ptr<IHardwareBackend> MakeEncosBackend(const RuntimeConfig&, const ControlConfig&);
std::unique_ptr<IHardwareBackend> MakeMujocoBackend(const RuntimeConfig&, const ControlConfig&);

}  // namespace vex_encos
