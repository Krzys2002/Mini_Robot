#pragma once

#include "camera/CameraTypes.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace micro_robot::test {

using Rgb = std::array<std::uint8_t, 3>;

inline std::size_t channelsOf(PixelFormat format)
{
    return format == PixelFormat::Gray8 ? 1 : format == PixelFormat::Rgb8 ? 3 : 4;
}

// Mutable synthetic image with explicit stride padding (filled with a marker
// value that must never be read as a pixel).
struct SyntheticImage {
    std::uint32_t width{};
    std::uint32_t height{};
    PixelFormat format{PixelFormat::Rgb8};
    std::size_t stride{};
    std::vector<std::byte> bytes;

    SyntheticImage(std::uint32_t w, std::uint32_t h, PixelFormat f, Rgb fill, std::size_t padding = 3)
        : width(w), height(h), format(f), stride(w * channelsOf(f) + padding),
          bytes(stride * h, std::byte{0xA5})
    {
        paint(0, 0, w, h, fill);
    }

    void set(std::uint32_t column, std::uint32_t row, Rgb colour)
    {
        auto* pixel = bytes.data() + row * stride + column * channelsOf(format);
        if (format == PixelFormat::Gray8) {
            pixel[0] = std::byte{colour[0]};
            return;
        }
        for (std::size_t c = 0; c < 3; ++c) pixel[c] = std::byte{colour[c]};
        if (format == PixelFormat::Rgba8) pixel[3] = std::byte{0x10}; // Alpha must be ignored.
    }
    // Half-open rectangle [column, column + w) x [row, row + h).
    void paint(std::uint32_t column, std::uint32_t row, std::uint32_t w, std::uint32_t h, Rgb colour)
    {
        for (std::uint32_t y = row; y < row + h && y < height; ++y)
            for (std::uint32_t x = column; x < column + w && x < width; ++x) set(x, y, colour);
    }

    [[nodiscard]] Frame frame(std::uint64_t sequence = 1) const
    {
        Frame frame;
        frame.sequence = sequence;
        frame.capturedAt = Timestamp{std::chrono::milliseconds{static_cast<long long>(sequence) * 200}};
        frame.width = width;
        frame.height = height;
        frame.strideBytes = stride;
        frame.pixelFormat = format;
        frame.pixels = std::make_shared<const std::vector<std::byte>>(bytes);
        return frame;
    }
};

} // namespace micro_robot::test
