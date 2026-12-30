#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace vex_encos {

/// Exact Unitree SDK2 CRC32 implementation (polynomial 0x04c11db7, init 0xFFFFFFFF).
inline uint32_t Crc32Core(const void* ptr, uint32_t len) noexcept {
    const auto* bytes = static_cast<const unsigned char*>(ptr);
    uint32_t crc32 = 0xFFFFFFFFu;
    constexpr uint32_t kPolynomial = 0x04c11db7u;
    for (uint32_t i = 0; i < len; ++i) {
        uint32_t xbit = 1u << 31;
        // IDL fields include floats and bytes. Read their representation without
        // aliasing them as uint32_t objects in optimized builds.
        uint32_t data;
        std::memcpy(&data, bytes + i * sizeof(data), sizeof(data));
        for (uint32_t bits = 0; bits < 32; ++bits) {
            if (crc32 & 0x80000000u) {
                crc32 <<= 1;
                crc32 ^= kPolynomial;
            } else {
                crc32 <<= 1;
            }
            if (data & xbit) {
                crc32 ^= kPolynomial;
            }
            xbit >>= 1;
        }
    }
    return crc32;
}

/// Zero-initializes all bytes (including alignment padding bytes!) of a trivially copyable
/// Unitree IDL message before filling fields and computing Crc32Core.
template <typename MsgT>
inline void ZeroInitMessage(MsgT& msg) noexcept {
    static_assert(std::is_trivially_copyable_v<MsgT>,
                  "ZeroInitMessage requires a trivially copyable IDL message type");
    std::memset(static_cast<void*>(&msg), 0, sizeof(MsgT));
}

/// Computes Unitree Crc32Core over all uint32_t words of `msg` preceding the trailing `crc_` field.
template <typename MsgT>
inline uint32_t ComputeUnitreeCrc(const MsgT& msg) noexcept {
    static_assert(std::is_trivially_copyable_v<MsgT>,
                  "ComputeUnitreeCrc requires a trivially copyable IDL message type");
    static_assert(sizeof(MsgT) >= sizeof(uint32_t) && (sizeof(MsgT) % sizeof(uint32_t) == 0),
                  "IDL message size must be a multiple of 4 bytes");
    return Crc32Core(&msg, static_cast<uint32_t>(sizeof(MsgT) / sizeof(uint32_t) - 1));
}

/// Verifies `msg.crc()` against `ComputeUnitreeCrc(msg)`.
template <typename MsgT>
inline bool VerifyUnitreeCrc(const MsgT& msg) noexcept {
    return msg.crc() == ComputeUnitreeCrc(msg);
}

}  // namespace vex_encos
