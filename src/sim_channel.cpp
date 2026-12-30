#include "sim_channel.hpp"

#include <cerrno>
#include <cstring>
#include <poll.h>
#include <stdexcept>
#include <system_error>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace vex_encos {
namespace {

class UnixChannel final : public SimChannel {
public:
    ~UnixChannel() override {
        if (fd_ >= 0) ::close(fd_);
    }

    void Connect(const std::string& path) {
        sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        if (path.size() >= sizeof(addr.sun_path)) {
            throw std::invalid_argument("sim socket path too long");
        }
        std::strcpy(addr.sun_path, path.c_str());
        fd_ = ::socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
        if (fd_ < 0 || ::connect(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
            throw std::system_error(errno, std::generic_category(), path);
        }
    }

    bool WaitReadable(int timeout_ms) override {
        pollfd pfd{fd_, POLLIN, 0};
        return ::poll(&pfd, 1, timeout_ms) > 0;
    }

    int Receive(void* data, size_t capacity) override {
        const auto n = ::recv(fd_, data, capacity, MSG_TRUNC);
        if (n < 0 && errno != EAGAIN && errno != EINTR) {
            throw std::system_error(errno, std::generic_category(), "MuJoCo receive");
        }
        return static_cast<int>(n);
    }

    bool Send(const void* data, size_t length) override {
        const auto n = ::send(fd_, data, length, MSG_NOSIGNAL);
        if (n < 0 && errno != EAGAIN && errno != EINTR) {
            throw std::system_error(errno, std::generic_category(), "MuJoCo send");
        }
        return n >= 0;
    }

private:
    int fd_{-1};
};

}  // namespace

std::unique_ptr<SimChannel> OpenSimChannel(const std::string& path) {
    auto channel = std::make_unique<UnixChannel>();
    channel->Connect(path);
    return channel;
}

}  // namespace vex_encos
