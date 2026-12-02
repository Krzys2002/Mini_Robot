#pragma once

#include "camera/CameraTypes.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace micro_robot {

// Camera-side obstacle segmentation contract (#94). Every type here is in raw
// image pixels and stays inside the camera obstacle pipeline: only metric cell
// evidence (vision/ObstacleObservation.hpp) leaves it.

inline constexpr std::uint8_t kMaskClear = 0;
inline constexpr std::uint8_t kMaskSet = 255;

// Tightly packed 1 byte per pixel (kMaskClear or kMaskSet), rows top to bottom,
// same pixel grid as the raw Frame it was made from. Empty means "no mask".
struct PixelMask {
    std::uint32_t width{};
    std::uint32_t height{};
    std::vector<std::uint8_t> values; // size() == width * height

    [[nodiscard]] bool empty() const noexcept { return values.empty(); }
    [[nodiscard]] bool matches(std::uint32_t frameWidth, std::uint32_t frameHeight) const noexcept
    {
        return width == frameWidth && height == frameHeight
            && values.size() == static_cast<std::size_t>(width) * height;
    }
    [[nodiscard]] bool set(std::uint32_t column, std::uint32_t row) const noexcept
    {
        return values[static_cast<std::size_t>(row) * width + column] != kMaskClear;
    }
};

// Per-frame segmentation statistics for diagnostics; not a quality score.
struct ObstacleSegmentationStats {
    // Global luminance gain applied to the background, estimated over workspace pixels.
    double luminanceGain{1.0};
    std::size_t workspacePixels{};   // Pixels the gain and foreground were evaluated on.
    std::size_t candidatePixels{};   // Above threshold before speckle rejection.
    std::size_t foregroundPixels{};  // Kept after speckle rejection.
    std::size_t keptComponents{};
    std::size_t rejectedComponents{}; // Connected components below the minimum blob size.
    bool chromaUsed{};                // False for Gray8: shadows are not separable from obstacles.
};

// Foreground of one frame against the captured empty-table background.
struct ObstacleMask {
    PixelMask foreground;
    std::uint64_t frameSequence{};
    Timestamp capturedAt{};
    Duration processingTime{};
    ObstacleSegmentationStats stats;
};

enum class ObstacleDetectionStatus : std::uint8_t {
    Valid,
    NoBackground,      // No empty-table reference has been captured.
    InvalidFrame,      // isValidFrame() failed.
    IncompatibleFrame, // Size or pixel format differs from the background.
    DetectorError,     // E.g. a workspace mask for another image size.
};

struct ObstacleDetectionOutcome {
    ObstacleDetectionStatus status{ObstacleDetectionStatus::NoBackground};
    std::optional<ObstacleMask> mask; // Present exactly when status is Valid.
    std::string error;
};

struct BackgroundCaptureOutcome {
    bool applied{};
    std::string error;
};

// Classical foreground detector. Worker-only: one thread drives an instance at a
// time. Calls are prompt and never throw for invalid input; they report it.
class IObstacleDetector {
public:
    virtual ~IObstacleDetector() = default;
    // Restricts detection and gain estimation to mapped tabletop pixels (kMaskSet)
    // so table borders and off-table motion never become foreground. An empty
    // mask means the whole frame. Kept until replaced.
    virtual void setWorkspaceMask(PixelMask workspaceMask) = 0;
    // Explicit empty-table reference (operator action). Replaces any previous one.
    [[nodiscard]] virtual BackgroundCaptureOutcome captureBackground(const Frame& frame) = 0;
    virtual void resetBackground() = 0;
    [[nodiscard]] virtual bool hasBackground() const = 0;
    [[nodiscard]] virtual ObstacleDetectionOutcome detect(const Frame& frame) = 0;
};

} // namespace micro_robot
