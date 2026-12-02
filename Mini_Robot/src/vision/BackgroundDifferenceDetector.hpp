#pragma once

#include "vision/ObstacleDetection.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace micro_robot {

// PROVISIONAL bring-up thresholds for a matte table under stable diffuse light;
// measure per arena before physical use (#96). Differences are in 8-bit units.
inline constexpr double kDefaultLumaThreshold = 40.0;
inline constexpr double kDefaultChromaThreshold = 16.0;
inline constexpr std::uint32_t kDefaultMinBlobPixels = 4;
// The gain only compensates global exposure drift; larger changes need a recapture.
inline constexpr double kMinLuminanceGain = 0.7;
inline constexpr double kMaxLuminanceGain = 1.4;
// Darker background pixels give unstable brightness ratios and are not sampled.
inline constexpr double kMinGainReferenceLuma = 16.0;

struct BackgroundDifferenceSettings {
    // |Y - gain * Y_bg| above this marks foreground. For colour frames it is the
    // shadow-tolerant bound; chroma catches coloured obstacles below it.
    double lumaThreshold{kDefaultLumaThreshold};
    // max(|Cb - Cb_bg|, |Cr - Cr_bg|) above this marks foreground (Rgb8/Rgba8 only).
    double chromaThreshold{kDefaultChromaThreshold};
    // 8-connected foreground components smaller than this are speckle. Thin
    // connected walls or cables of any width survive; no erosion is applied.
    std::uint32_t minBlobPixels{kDefaultMinBlobPixels};
};

// Empty string when every threshold is finite and positive.
[[nodiscard]] std::string validateBackgroundDifferenceSettings(const BackgroundDifferenceSettings& settings);

// Explicit empty-table background difference (#94 94a). Qt- and OpenCV-free.
//
// - The reference is captured only by captureBackground(); it never adapts on
//   its own, so an obstacle that stays still is never absorbed into it.
// - Gray8, Rgb8 and Rgba8 (alpha ignored) with any row stride. A frame whose size
//   or format differs from the reference is IncompatibleFrame.
// - One global luminance gain, the median brightness ratio over workspace-mask
//   pixels, compensates exposure drift. Being a median, foreground covering less
//   than half the workspace cannot move it; it is clamped to
//   [kMinLuminanceGain, kMaxLuminanceGain].
// - Colour frames compare BT.601 YCbCr: chroma differences detect coloured
//   obstacles, and the higher luma threshold tolerates soft cast shadows.
// - Speckle is removed by 8-connected component size only, so thin connected
//   structures are preserved (a morphological opening would erase them).
class BackgroundDifferenceDetector final : public IObstacleDetector {
public:
    // Throws std::invalid_argument for settings validateBackgroundDifferenceSettings rejects.
    explicit BackgroundDifferenceDetector(BackgroundDifferenceSettings settings = {});

    void setWorkspaceMask(PixelMask workspaceMask) override;
    [[nodiscard]] BackgroundCaptureOutcome captureBackground(const Frame& frame) override;
    void resetBackground() override;
    [[nodiscard]] bool hasBackground() const override { return background_.has_value(); }
    [[nodiscard]] ObstacleDetectionOutcome detect(const Frame& frame) override;

    [[nodiscard]] const BackgroundDifferenceSettings& settings() const noexcept { return settings_; }

private:
    struct Planes {
        std::uint32_t width{};
        std::uint32_t height{};
        PixelFormat format{PixelFormat::Gray8};
        std::vector<std::uint8_t> luma;
        std::vector<std::uint8_t> blueChroma; // Empty for Gray8.
        std::vector<std::uint8_t> redChroma;  // Empty for Gray8.
    };

    [[nodiscard]] static Planes planesOf(const Frame& frame);
    [[nodiscard]] bool inWorkspace(std::size_t pixel) const noexcept;
    [[nodiscard]] double estimateGain(const Planes& current, ObstacleSegmentationStats& stats) const;

    BackgroundDifferenceSettings settings_;
    PixelMask workspace_;
    std::optional<Planes> background_;
};

// Removes 8-connected components of set pixels smaller than minPixels in place.
// Returns {kept, rejected} component counts. Exposed for tests.
struct ComponentFilterResult {
    std::size_t kept{};
    std::size_t rejected{};
};
ComponentFilterResult removeSmallComponents(PixelMask& mask, std::uint32_t minPixels);

} // namespace micro_robot
