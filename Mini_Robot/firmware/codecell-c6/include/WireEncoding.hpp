#pragma once
// Portable little-endian byte access and the representable velocity limit (#297), shared by
// the v1 BLE codec (protocol/) and the stored configuration record (provisioning/). Neither
// module depends on the other: both depend only on this header. Portable C++20, no Arduino,
// ESP-IDF, BLE or storage types. The desktop keeps its own, independent codec (audit
// finding 14); this header is never included by desktop targets.
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

namespace codecell::encoding {

// Largest magnitude a velocity limit may have: Robot Info stores its maxima, and commands
// carry their values, as int16 in 1 mm/s or 1 mrad/s, so an advertised or stored maximum above
// this could not be commanded. Shared by the Robot Info encoder and the record range checks.
inline constexpr std::uint16_t kMaxRepresentableVelocity =
    static_cast<std::uint16_t>(std::numeric_limits<std::int16_t>::max());

// ---- Little-endian byte access --------------------------------------------------------
// Callers pass offsets already validated against the exact frame or record length.
inline constexpr unsigned kBitsPerByte = 8;
inline constexpr std::uint8_t kByteMask = 0xFFU;

[[nodiscard]] constexpr std::uint16_t readU16(std::span<const std::uint8_t> bytes, std::size_t at) noexcept
{
    return static_cast<std::uint16_t>(bytes[at] | (static_cast<std::uint16_t>(bytes[at + 1]) << kBitsPerByte));
}

[[nodiscard]] constexpr std::uint32_t readU32(std::span<const std::uint8_t> bytes, std::size_t at) noexcept
{
    return readU16(bytes, at) | (std::uint32_t{readU16(bytes, at + 2)} << (2 * kBitsPerByte));
}

// Two's complement decoding without implementation-defined narrowing.
[[nodiscard]] constexpr std::int16_t readI16(std::span<const std::uint8_t> bytes, std::size_t at) noexcept
{
    constexpr std::int32_t kModulus = 0x10000;
    constexpr std::uint16_t kSignBit = 0x8000;
    const std::uint16_t raw = readU16(bytes, at);
    return static_cast<std::int16_t>(raw >= kSignBit ? static_cast<std::int32_t>(raw) - kModulus
                                                     : static_cast<std::int32_t>(raw));
}

constexpr void writeU16(std::span<std::uint8_t> out, std::size_t at, std::uint16_t value) noexcept
{
    out[at] = static_cast<std::uint8_t>(value & kByteMask);
    out[at + 1] = static_cast<std::uint8_t>(value >> kBitsPerByte);
}

constexpr void writeU32(std::span<std::uint8_t> out, std::size_t at, std::uint32_t value) noexcept
{
    writeU16(out, at, static_cast<std::uint16_t>(value));
    writeU16(out, at + 2, static_cast<std::uint16_t>(value >> (2 * kBitsPerByte)));
}

constexpr void writeI16(std::span<std::uint8_t> out, std::size_t at, std::int16_t value) noexcept
{
    writeU16(out, at, static_cast<std::uint16_t>(value));  // Modular conversion: well defined.
}
} // namespace codecell::encoding
