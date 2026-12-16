#include "vision/BackgroundDifferenceDetector.hpp"

#include "ObstacleFrameFixtures.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <stdexcept>

namespace micro_robot {
namespace {

using test::Rgb;
using test::SyntheticImage;

constexpr Rgb kTable{140, 140, 140};
constexpr Rgb kDark{40, 40, 40};
// Nearly the table's luma (about 141) but clearly different chroma.
constexpr Rgb kSameLumaColour{180, 120, 150};
// A soft cast shadow: darker, colourless, below the luma threshold.
constexpr Rgb kShadow{110, 110, 110};
constexpr std::uint32_t kWidth = 40, kHeight = 30;

std::size_t countSet(const PixelMask& mask)
{
    return static_cast<std::size_t>(std::count(mask.values.begin(), mask.values.end(), kMaskSet));
}

ObstacleMask detectValid(BackgroundDifferenceDetector& detector, const Frame& frame)
{
    auto outcome = detector.detect(frame);
    EXPECT_EQ(outcome.status, ObstacleDetectionStatus::Valid) << outcome.error;
    return outcome.mask.value_or(ObstacleMask{});
}

TEST(BackgroundDifferenceDetectorTest, RequiresAnExplicitBackground)
{
    BackgroundDifferenceDetector detector;
    const SyntheticImage table{kWidth, kHeight, PixelFormat::Rgb8, kTable};
    EXPECT_FALSE(detector.hasBackground());
    const auto outcome = detector.detect(table.frame());
    EXPECT_EQ(outcome.status, ObstacleDetectionStatus::NoBackground);
    EXPECT_FALSE(outcome.mask);

    ASSERT_TRUE(detector.captureBackground(table.frame()).applied);
    EXPECT_TRUE(detector.hasBackground());
    detector.resetBackground();
    EXPECT_FALSE(detector.hasBackground());
    EXPECT_EQ(detector.detect(table.frame()).status, ObstacleDetectionStatus::NoBackground);
}

TEST(BackgroundDifferenceDetectorTest, RejectsInvalidAndIncompatibleFrames)
{
    BackgroundDifferenceDetector detector;
    const SyntheticImage table{kWidth, kHeight, PixelFormat::Rgb8, kTable};
    Frame invalid = table.frame();
    invalid.pixels.reset();
    EXPECT_FALSE(detector.captureBackground(invalid).applied);
    ASSERT_TRUE(detector.captureBackground(table.frame()).applied);

    EXPECT_EQ(detector.detect(invalid).status, ObstacleDetectionStatus::InvalidFrame);
    const SyntheticImage otherSize{kWidth + 2, kHeight, PixelFormat::Rgb8, kTable};
    EXPECT_EQ(detector.detect(otherSize.frame()).status, ObstacleDetectionStatus::IncompatibleFrame);
    const SyntheticImage otherFormat{kWidth, kHeight, PixelFormat::Rgba8, kTable};
    EXPECT_EQ(detector.detect(otherFormat.frame()).status, ObstacleDetectionStatus::IncompatibleFrame);

    detector.setWorkspaceMask(PixelMask{kWidth, kHeight + 1,
                                        std::vector<std::uint8_t>(kWidth * (kHeight + 1), kMaskSet)});
    EXPECT_EQ(detector.detect(table.frame()).status, ObstacleDetectionStatus::DetectorError);
}

TEST(BackgroundDifferenceDetectorTest, DetectsObstaclesInEverySupportedFormatHonouringStride)
{
    for (const auto format : {PixelFormat::Gray8, PixelFormat::Rgb8, PixelFormat::Rgba8}) {
        SCOPED_TRACE(static_cast<int>(format));
        BackgroundDifferenceDetector detector;
        // Large stride padding filled with a marker byte must never be read as pixels.
        SyntheticImage scene{kWidth, kHeight, format, kTable, 17};
        ASSERT_TRUE(detector.captureBackground(scene.frame()).applied);
        EXPECT_EQ(countSet(detectValid(detector, scene.frame()).foreground), 0U);

        scene.paint(5, 6, 8, 4, kDark);
        const auto mask = detectValid(detector, scene.frame(7));
        EXPECT_EQ(mask.frameSequence, 7U);
        EXPECT_EQ(mask.foreground.width, kWidth);
        EXPECT_EQ(mask.foreground.height, kHeight);
        EXPECT_EQ(countSet(mask.foreground), 32U);
        EXPECT_TRUE(mask.foreground.set(5, 6));
        EXPECT_TRUE(mask.foreground.set(12, 9));
        EXPECT_FALSE(mask.foreground.set(13, 9));
        EXPECT_EQ(mask.stats.keptComponents, 1U);
        EXPECT_EQ(mask.stats.chromaUsed, format != PixelFormat::Gray8);
    }
}

TEST(BackgroundDifferenceDetectorTest, ChromaFindsEqualLumaObstaclesButToleratesSoftShadows)
{
    BackgroundDifferenceDetector detector;
    SyntheticImage scene{kWidth, kHeight, PixelFormat::Rgb8, kTable};
    ASSERT_TRUE(detector.captureBackground(scene.frame()).applied);
    scene.paint(2, 2, 6, 6, kSameLumaColour);
    scene.paint(20, 10, 10, 10, kShadow);
    const auto mask = detectValid(detector, scene.frame());
    EXPECT_EQ(countSet(mask.foreground), 36U);
    EXPECT_TRUE(mask.foreground.set(4, 4));
    EXPECT_FALSE(mask.foreground.set(25, 15));
}

TEST(BackgroundDifferenceDetectorTest, CompensatesGlobalExposureDriftWithAWorkspaceMedianGain)
{
    BackgroundDifferenceDetector detector;
    SyntheticImage scene{kWidth, kHeight, PixelFormat::Gray8, {100, 100, 100}};
    ASSERT_TRUE(detector.captureBackground(scene.frame()).applied);
    // 20 % brighter overall, with a dark obstacle on 10 % of the image.
    scene.paint(0, 0, kWidth, kHeight, {120, 120, 120});
    scene.paint(0, 0, 12, 10, {10, 10, 10});
    const auto mask = detectValid(detector, scene.frame());
    EXPECT_NEAR(mask.stats.luminanceGain, 1.2, 0.01);
    EXPECT_EQ(countSet(mask.foreground), 120U);

    // A drift beyond the supported band is clamped and therefore detected.
    scene.paint(0, 0, kWidth, kHeight, {200, 200, 200});
    const auto clamped = detectValid(detector, scene.frame());
    EXPECT_DOUBLE_EQ(clamped.stats.luminanceGain, kMaxLuminanceGain);
    EXPECT_EQ(countSet(clamped.foreground), static_cast<std::size_t>(kWidth) * kHeight);
}

TEST(BackgroundDifferenceDetectorTest, WorkspaceMaskLimitsBothGainAndForeground)
{
    BackgroundDifferenceDetector detector;
    SyntheticImage scene{kWidth, kHeight, PixelFormat::Gray8, {100, 100, 100}};
    ASSERT_TRUE(detector.captureBackground(scene.frame()).applied);
    PixelMask workspace{kWidth, kHeight, std::vector<std::uint8_t>(kWidth * kHeight, kMaskClear)};
    for (std::uint32_t y = 0; y < kHeight; ++y)
        for (std::uint32_t x = 0; x < kWidth / 2; ++x) workspace.values[y * kWidth + x] = kMaskSet;
    detector.setWorkspaceMask(workspace);

    // Off-table motion: the right half turns bright. It must neither skew the
    // gain nor appear as foreground; a small obstacle on the table still does.
    scene.paint(kWidth / 2, 0, kWidth / 2, kHeight, {250, 250, 250});
    scene.paint(3, 3, 3, 3, {10, 10, 10});
    const auto mask = detectValid(detector, scene.frame());
    EXPECT_NEAR(mask.stats.luminanceGain, 1.0, 0.01);
    EXPECT_EQ(mask.stats.workspacePixels, static_cast<std::size_t>(kWidth / 2) * kHeight);
    EXPECT_EQ(countSet(mask.foreground), 9U);
}

TEST(BackgroundDifferenceDetectorTest, RejectsIsolatedSpeckleButKeepsThinConnectedStructures)
{
    BackgroundDifferenceDetector detector{BackgroundDifferenceSettings{.minBlobPixels = 4}};
    SyntheticImage scene{kWidth, kHeight, PixelFormat::Rgb8, kTable};
    ASSERT_TRUE(detector.captureBackground(scene.frame()).applied);
    scene.set(1, 1, kDark);                    // 1 px speckle
    scene.paint(37, 1, 1, 3, kDark);           // 3 px speckle
    scene.paint(4, 20, 30, 2, kDark);          // 2 px wide cable
    for (std::uint32_t i = 0; i < 6; ++i)      // 1 px diagonal wire, 8-connected
        scene.set(20 + i, 3 + i, kDark);
    const auto mask = detectValid(detector, scene.frame());
    EXPECT_EQ(mask.stats.candidatePixels, 1U + 3U + 60U + 6U);
    EXPECT_EQ(mask.stats.rejectedComponents, 2U);
    EXPECT_EQ(mask.stats.keptComponents, 2U);
    EXPECT_EQ(countSet(mask.foreground), 66U);
    EXPECT_FALSE(mask.foreground.set(1, 1));
    EXPECT_FALSE(mask.foreground.set(37, 2));
    EXPECT_TRUE(mask.foreground.set(4, 21));
    EXPECT_TRUE(mask.foreground.set(25, 8));
}

TEST(BackgroundDifferenceDetectorTest, RemoveSmallComponentsCountsKeptAndRejected)
{
    PixelMask mask{5, 1, {kMaskSet, kMaskClear, kMaskSet, kMaskSet, kMaskClear}};
    const auto result = removeSmallComponents(mask, 2);
    EXPECT_EQ(result.kept, 1U);
    EXPECT_EQ(result.rejected, 1U);
    EXPECT_EQ(mask.values, (std::vector<std::uint8_t>{kMaskClear, kMaskClear, kMaskSet, kMaskSet, kMaskClear}));
}

TEST(BackgroundDifferenceDetectorTest, ValidatesSettings)
{
    EXPECT_TRUE(validateBackgroundDifferenceSettings({}).empty());
    EXPECT_FALSE(validateBackgroundDifferenceSettings({.lumaThreshold = 0}).empty());
    EXPECT_FALSE(validateBackgroundDifferenceSettings({.chromaThreshold = -1}).empty());
    EXPECT_FALSE(validateBackgroundDifferenceSettings({.minBlobPixels = 0}).empty());
    EXPECT_THROW(BackgroundDifferenceDetector{BackgroundDifferenceSettings{.lumaThreshold = 0}},
                 std::invalid_argument);
}

} // namespace
} // namespace micro_robot
