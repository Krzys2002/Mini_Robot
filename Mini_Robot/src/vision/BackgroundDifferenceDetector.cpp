#include "vision/BackgroundDifferenceDetector.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>

namespace micro_robot {
namespace {

// BT.601 full-range luma/chroma weights; chroma is offset to the 8-bit midpoint.
constexpr double kRedLuma = 0.299, kGreenLuma = 0.587, kBlueLuma = 0.114;
constexpr double kBlueChromaRed = -0.168736, kBlueChromaGreen = -0.331264, kBlueChromaBlue = 0.5;
constexpr double kRedChromaRed = 0.5, kRedChromaGreen = -0.418688, kRedChromaBlue = -0.081312;
constexpr double kChromaOffset = 128.0;
constexpr double kMaxChannel = 255.0;
// Brightness-ratio histogram for the median gain: [0, kGainHistogramRange) in
// steps of 1 / kGainHistogramBinsPerUnit. Ratios beyond it land in the last bin.
constexpr double kGainHistogramRange = 4.0;
constexpr std::size_t kGainHistogramBinsPerUnit = 512;
constexpr std::size_t kGainHistogramBins =
    static_cast<std::size_t>(kGainHistogramRange) * kGainHistogramBinsPerUnit;

[[nodiscard]] std::size_t channelsOf(PixelFormat format) noexcept
{
    switch (format) {
    case PixelFormat::Gray8: return 1;
    case PixelFormat::Rgb8: return 3;
    case PixelFormat::Rgba8: return 4;
    }
    return 0;
}

[[nodiscard]] std::uint8_t toByte(double value) noexcept
{
    return static_cast<std::uint8_t>(std::lround(std::clamp(value, 0.0, kMaxChannel)));
}

[[nodiscard]] bool positiveFinite(double value) noexcept { return std::isfinite(value) && value > 0; }

} // namespace

std::string validateBackgroundDifferenceSettings(const BackgroundDifferenceSettings& settings)
{
    if (!positiveFinite(settings.lumaThreshold)) return "Luma threshold must be finite and positive.";
    if (!positiveFinite(settings.chromaThreshold)) return "Chroma threshold must be finite and positive.";
    if (settings.minBlobPixels == 0) return "Minimum blob size must be at least one pixel.";
    return {};
}

BackgroundDifferenceDetector::BackgroundDifferenceDetector(BackgroundDifferenceSettings settings)
    : settings_(settings)
{
    if (const auto error = validateBackgroundDifferenceSettings(settings_); !error.empty())
        throw std::invalid_argument(error);
}

void BackgroundDifferenceDetector::setWorkspaceMask(PixelMask workspaceMask)
{
    workspace_ = std::move(workspaceMask);
}

BackgroundDifferenceDetector::Planes BackgroundDifferenceDetector::planesOf(const Frame& frame)
{
    Planes planes;
    planes.width = frame.width;
    planes.height = frame.height;
    planes.format = frame.pixelFormat;
    const std::size_t pixels = static_cast<std::size_t>(frame.width) * frame.height;
    const std::size_t channels = channelsOf(frame.pixelFormat);
    const bool colour = channels >= 3;
    planes.luma.resize(pixels);
    if (colour) {
        planes.blueChroma.resize(pixels);
        planes.redChroma.resize(pixels);
    }
    const auto* data = reinterpret_cast<const std::uint8_t*>(frame.pixels->data());
    for (std::uint32_t row = 0; row < frame.height; ++row) {
        const auto* line = data + static_cast<std::size_t>(row) * frame.strideBytes;
        for (std::uint32_t column = 0; column < frame.width; ++column) {
            const std::size_t index = static_cast<std::size_t>(row) * frame.width + column;
            const auto* pixel = line + static_cast<std::size_t>(column) * channels;
            if (!colour) {
                planes.luma[index] = pixel[0];
                continue;
            }
            const double red = pixel[0], green = pixel[1], blue = pixel[2];
            planes.luma[index] = toByte(kRedLuma * red + kGreenLuma * green + kBlueLuma * blue);
            planes.blueChroma[index] =
                toByte(kChromaOffset + kBlueChromaRed * red + kBlueChromaGreen * green + kBlueChromaBlue * blue);
            planes.redChroma[index] =
                toByte(kChromaOffset + kRedChromaRed * red + kRedChromaGreen * green + kRedChromaBlue * blue);
        }
    }
    return planes;
}

BackgroundCaptureOutcome BackgroundDifferenceDetector::captureBackground(const Frame& frame)
{
    if (!isValidFrame(frame)) return {false, "Background frame is invalid."};
    background_ = planesOf(frame);
    return {true, {}};
}

void BackgroundDifferenceDetector::resetBackground() { background_.reset(); }

bool BackgroundDifferenceDetector::inWorkspace(std::size_t pixel) const noexcept
{
    return workspace_.empty() || workspace_.values[pixel] != kMaskClear;
}

double BackgroundDifferenceDetector::estimateGain(const Planes& current, ObstacleSegmentationStats& stats) const
{
    std::array<std::size_t, kGainHistogramBins> histogram{};
    std::size_t samples = 0;
    const auto& reference = background_->luma;
    for (std::size_t pixel = 0; pixel < reference.size(); ++pixel) {
        if (!inWorkspace(pixel)) continue;
        ++stats.workspacePixels;
        if (reference[pixel] < kMinGainReferenceLuma) continue;
        const double ratio = static_cast<double>(current.luma[pixel]) / reference[pixel];
        const auto bin = std::min(kGainHistogramBins - 1,
                                  static_cast<std::size_t>(ratio * kGainHistogramBinsPerUnit));
        ++histogram[bin];
        ++samples;
    }
    if (samples == 0) return 1.0;
    const std::size_t middle = (samples + 1) / 2;
    std::size_t cumulative = 0;
    for (std::size_t bin = 0; bin < histogram.size(); ++bin) {
        cumulative += histogram[bin];
        if (cumulative >= middle) {
            // Bin centre; the clamp keeps it within the exposure-drift band.
            const double gain = (static_cast<double>(bin) + 0.5) / kGainHistogramBinsPerUnit;
            return std::clamp(gain, kMinLuminanceGain, kMaxLuminanceGain);
        }
    }
    return 1.0;
}

ObstacleDetectionOutcome BackgroundDifferenceDetector::detect(const Frame& frame)
{
    const auto started = MonotonicClock::now();
    ObstacleDetectionOutcome outcome;
    if (!background_) {
        outcome.status = ObstacleDetectionStatus::NoBackground;
        outcome.error = "Capture an empty-table background first.";
        return outcome;
    }
    if (!isValidFrame(frame)) {
        outcome.status = ObstacleDetectionStatus::InvalidFrame;
        outcome.error = "Frame is invalid.";
        return outcome;
    }
    if (frame.width != background_->width || frame.height != background_->height
        || frame.pixelFormat != background_->format) {
        outcome.status = ObstacleDetectionStatus::IncompatibleFrame;
        outcome.error = "Frame size or pixel format differs from the captured background.";
        return outcome;
    }
    if (!workspace_.empty() && !workspace_.matches(frame.width, frame.height)) {
        outcome.status = ObstacleDetectionStatus::DetectorError;
        outcome.error = "Workspace mask size differs from the frame.";
        return outcome;
    }

    const auto current = planesOf(frame);
    ObstacleMask mask;
    mask.frameSequence = frame.sequence;
    mask.capturedAt = frame.capturedAt;
    auto& stats = mask.stats;
    stats.chromaUsed = !current.blueChroma.empty();
    stats.luminanceGain = estimateGain(current, stats);

    mask.foreground.width = frame.width;
    mask.foreground.height = frame.height;
    mask.foreground.values.assign(current.luma.size(), kMaskClear);
    const auto& reference = *background_;
    for (std::size_t pixel = 0; pixel < current.luma.size(); ++pixel) {
        if (!inWorkspace(pixel)) continue;
        const double lumaDifference =
            std::abs(static_cast<double>(current.luma[pixel]) - stats.luminanceGain * reference.luma[pixel]);
        bool foreground = lumaDifference > settings_.lumaThreshold;
        if (!foreground && stats.chromaUsed) {
            const int blue = std::abs(int{current.blueChroma[pixel]} - int{reference.blueChroma[pixel]});
            const int red = std::abs(int{current.redChroma[pixel]} - int{reference.redChroma[pixel]});
            foreground = std::max(blue, red) > settings_.chromaThreshold;
        }
        if (foreground) {
            mask.foreground.values[pixel] = kMaskSet;
            ++stats.candidatePixels;
        }
    }
    const auto components = removeSmallComponents(mask.foreground, settings_.minBlobPixels);
    stats.keptComponents = components.kept;
    stats.rejectedComponents = components.rejected;
    stats.foregroundPixels = static_cast<std::size_t>(
        std::count(mask.foreground.values.begin(), mask.foreground.values.end(), kMaskSet));
    mask.processingTime = MonotonicClock::now() - started;
    outcome.status = ObstacleDetectionStatus::Valid;
    outcome.mask = std::move(mask);
    return outcome;
}

ComponentFilterResult removeSmallComponents(PixelMask& mask, std::uint32_t minPixels)
{
    ComponentFilterResult result;
    if (!mask.matches(mask.width, mask.height)) return result;
    std::vector<std::uint8_t> visited(mask.values.size(), 0);
    std::vector<std::size_t> stack;
    std::vector<std::size_t> component;
    const auto width = static_cast<std::ptrdiff_t>(mask.width);
    const auto height = static_cast<std::ptrdiff_t>(mask.height);
    for (std::size_t seed = 0; seed < mask.values.size(); ++seed) {
        if (mask.values[seed] == kMaskClear || visited[seed]) continue;
        component.clear();
        stack.assign(1, seed);
        visited[seed] = 1;
        while (!stack.empty()) {
            const auto pixel = stack.back();
            stack.pop_back();
            component.push_back(pixel);
            const auto row = static_cast<std::ptrdiff_t>(pixel / mask.width);
            const auto column = static_cast<std::ptrdiff_t>(pixel % mask.width);
            for (std::ptrdiff_t dy = -1; dy <= 1; ++dy) {
                for (std::ptrdiff_t dx = -1; dx <= 1; ++dx) {
                    const auto y = row + dy, x = column + dx;
                    if ((dx == 0 && dy == 0) || x < 0 || y < 0 || x >= width || y >= height) continue;
                    const auto neighbour = static_cast<std::size_t>(y * width + x);
                    if (mask.values[neighbour] == kMaskClear || visited[neighbour]) continue;
                    visited[neighbour] = 1;
                    stack.push_back(neighbour);
                }
            }
        }
        if (component.size() < minPixels) {
            for (const auto pixel : component) mask.values[pixel] = kMaskClear;
            ++result.rejected;
        } else {
            ++result.kept;
        }
    }
    return result;
}

} // namespace micro_robot
