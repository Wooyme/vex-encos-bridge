#pragma once

#include <cstddef>
#include <memory>
#include <string>

namespace vex_encos {

// Non-blocking packet transport. Receive returns the original record length,
// zero on EOF or -1 when no packet is available. Errors throw system_error.
struct SimChannel {
    virtual ~SimChannel() = default;
    virtual bool WaitReadable(int timeout_ms) = 0;
    virtual int Receive(void* data, size_t capacity) = 0;
    virtual bool Send(const void* data, size_t length) = 0;
};

std::unique_ptr<SimChannel> OpenSimChannel(const std::string& path);

}  // namespace vex_encos
