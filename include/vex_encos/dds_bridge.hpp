#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "unitree/idl/hg/LowCmd_.hpp"
#include "unitree/idl/hg/LowState_.hpp"
#include "vex_encos/types.hpp"

namespace vex_encos {

inline constexpr const char* kTopicLowState = "rt/lowstate";
inline constexpr const char* kTopicLowCmd = "rt/lowcmd";

/// Builds the standard Eclipse CycloneDDS XML configuration string binding a
/// specific network interface (empty string returns empty -> CycloneDDS default).
std::string BuildCycloneDdsConfigXml(const std::string& interface_name);

/// Populates a zero-padded unitree_hg::msg::dds_::LowState_ message from a
/// LowStateSnapshot and computes its Unitree Crc32Core checksum.
void EncodeLowStateMessage(const LowStateSnapshot& snapshot,
                           unitree_hg::msg::dds_::LowState_& out_msg) noexcept;

/// Copies all CDR fields of `raw_msg` into a zero-padded LowCmd_, verifies its
/// Unitree Crc32Core checksum, extracts cmd_seq = reserve[0], cmd_op = reserve[1],
/// and extracts motor targets for `num_joints`.
/// Returns false on CRC mismatch or non-finite motor target values.
bool DecodeAndVerifyLowCmdMessage(const unitree_hg::msg::dds_::LowCmd_& raw_msg,
                                  std::size_t num_joints,
                                  LowCmdTarget& out_cmd,
                                  bool* crc_failed = nullptr);

/// Configuration for CycloneDdsBridge.
struct DdsBridgeConfig {
    uint32_t domain_id{0};
    std::string interface_name{"lo"};
    std::size_t num_joints{25};
};

/// Pure open-source Eclipse CycloneDDS C++ bridge publishing `rt/lowstate` and
/// subscribing to `rt/lowcmd` using ONLY the 5 open-source BSD-3-Clause
/// `unitree_hg` IDL headers (ZERO dependency on closed-source libunitree_sdk2.a).
class CycloneDdsBridge {
public:
    using LowCmdCallback = std::function<void(const LowCmdTarget&)>;

    explicit CycloneDdsBridge(DdsBridgeConfig config);
    ~CycloneDdsBridge();

    CycloneDdsBridge(const CycloneDdsBridge&) = delete;
    CycloneDdsBridge& operator=(const CycloneDdsBridge&) = delete;

    /// Sets or clears the callback invoked on valid, CRC-verified rt/lowcmd samples.
    void SetLowCmdCallback(LowCmdCallback callback);

    /// Encodes (with memset(0) + Crc32Core) and publishes a LowState_ sample to rt/lowstate.
    void PublishLowState(const LowStateSnapshot& snapshot);

    /// Diagnostics counters.
    uint64_t GetPublishedStateCount() const noexcept {
        return published_state_count_.load(std::memory_order_acquire);
    }
    uint64_t GetReceivedCmdCount() const noexcept {
        return received_cmd_count_.load(std::memory_order_acquire);
    }
    uint64_t GetCrcErrorCount() const noexcept {
        return crc_error_count_.load(std::memory_order_acquire);
    }
    uint64_t GetInvalidCmdCount() const noexcept {
        return invalid_cmd_count_.load(std::memory_order_acquire);
    }

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;

    DdsBridgeConfig config_;
    std::atomic<uint64_t> published_state_count_{0};
    std::atomic<uint64_t> received_cmd_count_{0};
    std::atomic<uint64_t> crc_error_count_{0};
    std::atomic<uint64_t> invalid_cmd_count_{0};
};

}  // namespace vex_encos
