#include "vision/BackgroundDifferenceDetector.hpp"
#include "vision/CameraCellEvidence.hpp"

#include "../calibration/HomographyFixtures.hpp"
#include "ObstacleFrameFixtures.hpp"
#include "ObstacleGeometryFixtures.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

namespace micro_robot {
namespace {

using test::SyntheticImage;

// 40 x 20 raw pixels over a 4 x 2 grid of 10 mm cells: every cell sees a
// 10 x 10 pixel block (cell = (row / 10) * 4 + column / 10).
constexpr std::uint32_t kWidth = 40, kHeight = 20, kBlock = 10, kColumns = 4;

OccupancyGridLayout blockLayout()
{
    return test::gridLayout(WorkspaceBounds{Meters{0.04}, Meters{0.02}}, 0.01);
}

CellLabelMap blockLabels(const OccupancyGridLayout& layout)
{
    std::vector<std::uint32_t> labels(kWidth * kHeight);
    for (std::uint32_t row = 0; row < kHeight; ++row)
        for (std::uint32_t column = 0; column < kWidth; ++column)
            labels[row * kWidth + column] = (row / kBlock) * kColumns + column / kBlock;
    auto build = CellLabelMap::fromLabels({"fixture", kWidth, kHeight, "r", "frame", layout.key()}, std::move(labels));
    EXPECT_TRUE(build);
    return std::move(*build.map);
}

PixelMask maskOf(std::initializer_list<std::pair<std::uint32_t, std::uint32_t>> pixels)
{
    PixelMask mask{kWidth, kHeight, std::vector<std::uint8_t>(kWidth * kHeight, kMaskClear)};
    for (const auto& [column, row] : pixels) mask.values[row * kWidth + column] = kMaskSet;
    return mask;
}

TEST(CameraCellEvidenceTest, TwoPixelObstacleWithPartialCellOverlapRegistersAsHit)
{
    const auto layout = blockLayout();
    const auto labels = blockLabels(layout);
    BackgroundDifferenceDetector detector;
    detector.setWorkspaceMask(labels.workspaceMask());
    SyntheticImage scene{kWidth, kHeight, PixelFormat::Rgb8, {140, 140, 140}};
    ASSERT_TRUE(detector.captureBackground(scene.frame()).applied);

    // A 2 px wide cable crossing the top and bottom cells of grid column 1 covers
    // only 20 % of each; a 1 px thread covers 10 % of cell 2; a lone speckle sits in cell 3.
    scene.paint(13, 0, 2, kHeight, {30, 30, 30});
    scene.paint(29, 0, 1, kBlock, {30, 30, 30});
    scene.set(35, 5, {30, 30, 30});
    const auto outcome = detector.detect(scene.frame());
    ASSERT_EQ(outcome.status, ObstacleDetectionStatus::Valid);
    EXPECT_EQ(outcome.mask->stats.rejectedComponents, 1U);

    const auto evidence = buildCellEvidence(labels, outcome.mask->foreground, {}, CellEvidenceSettings{});
    ASSERT_TRUE(evidence);
    EXPECT_EQ(evidence->cells[1], CellEvidenceKind::Hit);
    EXPECT_EQ(evidence->cells[5], CellEvidenceKind::Hit);
    EXPECT_EQ(evidence->cells[2], CellEvidenceKind::Ambiguous);
    EXPECT_EQ(evidence->cells[3], CellEvidenceKind::Free);
    EXPECT_EQ(evidence->cells[0], CellEvidenceKind::Free);
    EXPECT_EQ(evidence->counts, (CellEvidenceCounts{.free = 5, .hit = 2, .ambiguous = 1}));
    EXPECT_EQ(evidence->counts.observable(), 8U);
}

TEST(CameraCellEvidenceTest, SuppressionMasksObservableCellsButNotUnobservableOnes)
{
    const auto layout = blockLayout();
    // Cell 7 sees only 4 pixels (below the default support of 6).
    std::vector<std::uint32_t> pixels(kWidth * kHeight);
    for (std::uint32_t row = 0; row < kHeight; ++row)
        for (std::uint32_t column = 0; column < kWidth; ++column) {
            auto cell = (row / kBlock) * kColumns + column / kBlock;
            if (cell == 7 && !(row < 12 && column < 32)) cell = kUnlabeledPixel;
            pixels[row * kWidth + column] = cell;
        }
    const auto labels = *CellLabelMap::fromLabels({"fixture", kWidth, kHeight, "r", "frame", layout.key()},
                                                  std::move(pixels)).map;
    ASSERT_EQ(labels.pixelsPerCell()[7], 4U);

    // Synthetic foreground: a solid block in cell 1 (a robot) and in cell 6.
    PixelMask foreground{kWidth, kHeight, std::vector<std::uint8_t>(kWidth * kHeight, kMaskClear)};
    for (std::uint32_t row = 0; row < kBlock; ++row)
        for (std::uint32_t column = 10; column < 20; ++column) foreground.values[row * kWidth + column] = kMaskSet;
    for (std::uint32_t row = 10; row < 20; ++row)
        for (std::uint32_t column = 20; column < 30; ++column) foreground.values[row * kWidth + column] = kMaskSet;

    std::vector<std::uint8_t> suppressed(layout.cellCount(), 0);
    suppressed[1] = 1;
    suppressed[7] = 1;
    const auto evidence = buildCellEvidence(labels, foreground, suppressed, CellEvidenceSettings{});
    ASSERT_TRUE(evidence);
    EXPECT_EQ(evidence->cells[1], CellEvidenceKind::Masked);
    EXPECT_EQ(evidence->cells[6], CellEvidenceKind::Hit);
    EXPECT_EQ(evidence->cells[7], CellEvidenceKind::Unobservable);
    EXPECT_EQ(evidence->counts, (CellEvidenceCounts{.unobservable = 1, .free = 5, .hit = 1, .masked = 1}));

    const auto unmasked = buildCellEvidence(labels, foreground, {}, CellEvidenceSettings{});
    EXPECT_EQ(unmasked->cells[1], CellEvidenceKind::Hit);
}

TEST(CameraCellEvidenceTest, RejectsMismatchedInputs)
{
    const auto layout = blockLayout();
    const auto labels = blockLabels(layout);
    const PixelMask wrongSize{kWidth - 1, kHeight, std::vector<std::uint8_t>((kWidth - 1) * kHeight, kMaskClear)};
    EXPECT_FALSE(buildCellEvidence(labels, wrongSize, {}, CellEvidenceSettings{}));
    EXPECT_FALSE(buildCellEvidence(labels, maskOf({}), std::vector<std::uint8_t>(3, 0), CellEvidenceSettings{}));
}

TEST(CameraCellEvidenceTest, ThresholdsSelectHitAmbiguousAndFree)
{
    const auto layout = blockLayout();
    const auto labels = blockLabels(layout);
    // Cell 0: 1 px (1 %). Cell 1: 6 px (6 %). Cell 2: 1 px with min hit pixels 1 and hit fraction 0.01.
    const auto foreground = maskOf({{0, 0}, {10, 0}, {11, 0}, {12, 0}, {13, 0}, {14, 0}, {15, 0}, {20, 0}});
    const auto defaults = buildCellEvidence(labels, foreground, {}, CellEvidenceSettings{});
    EXPECT_EQ(defaults->cells[0], CellEvidenceKind::Free);
    EXPECT_EQ(defaults->cells[1], CellEvidenceKind::Ambiguous);
    const auto sensitive = buildCellEvidence(
        labels, foreground, {}, CellEvidenceSettings{.minHitPixels = 1, .hitFraction = 0.01, .freeFraction = 0.0});
    EXPECT_EQ(sensitive->cells[0], CellEvidenceKind::Hit);
    EXPECT_EQ(sensitive->cells[2], CellEvidenceKind::Hit);
    EXPECT_EQ(sensitive->cells[3], CellEvidenceKind::Free);
}

TEST(CameraCellEvidenceTest, ValidatesSettings)
{
    EXPECT_TRUE(validateCellEvidenceSettings({}).empty());
    EXPECT_FALSE(validateCellEvidenceSettings({.minPixelsPerCell = 0}).empty());
    EXPECT_FALSE(validateCellEvidenceSettings({.minHitPixels = 0}).empty());
    EXPECT_FALSE(validateCellEvidenceSettings({.hitFraction = 0.1, .freeFraction = 0.1}).empty());
    EXPECT_FALSE(validateCellEvidenceSettings({.hitFraction = 1.5}).empty());
    EXPECT_FALSE(validateCellEvidenceSettings({.freeFraction = -0.1}).empty());
}

TEST(CameraCellEvidenceTest, FootprintSuppressionCoversMeasuredRobotsOnly)
{
    const auto layout = test::gridLayout(WorkspaceBounds{Meters{0.5}, Meters{0.5}}, 0.01);
    MetricObservationBatch batch;
    batch.status = MetricObservationStatus::Valid;
    batch.measurements.push_back(MetricPoseMeasurement{.robotId = RobotId{1},
                                                       .pose = Pose2D{Meters{0.25}, Meters{0.25}, Radians{0}},
                                                       .capturedAt = {},
                                                       .frameSequence = 1,
                                                       .minimumEdgePixels = 20,
                                                       .decisionMargin = {}});

    const auto suppressed = robotFootprintSuppression(layout, batch, Meters{0.03});
    const auto at = [&](double x, double y) {
        return suppressed[layout.cellAt(WorldPoint2D{Meters{x}, Meters{y}})->value()];
    };
    EXPECT_EQ(at(0.25, 0.25), 1);
    EXPECT_EQ(at(0.275, 0.25), 1);
    EXPECT_EQ(at(0.25, 0.215), 1);
    EXPECT_EQ(at(0.30, 0.25), 0);
    EXPECT_EQ(at(0.05, 0.05), 0);
    // Every marked cell can touch the disc; every cell the disc touches is marked.
    for (std::uint32_t id = 0; id < layout.cellCount(); ++id) {
        const auto centre = *layout.centre(CellId{id});
        const double distance = std::hypot(centre.x.value - 0.25, centre.y.value - 0.25);
        if (distance <= 0.03) {
            EXPECT_EQ(suppressed[id], 1);
        }
        if (suppressed[id]) {
            EXPECT_LE(distance, 0.03 + layout.circumradius().value);
        }
    }

    batch.status = MetricObservationStatus::PlacementDrift;
    const auto none = robotFootprintSuppression(layout, batch, Meters{0.03});
    EXPECT_EQ(std::count(none.begin(), none.end(), 1), 0);
}

TEST(CameraCellEvidenceTest, CalibrationRevisionIdentifiesTheProfile)
{
    auto profile = test::homographyInput().profile;
    profile.homography = test::knownHomography();
    const auto revision = calibrationRevisionOf(profile);
    EXPECT_EQ(revision.rfind("fnv1a64:", 0), 0U);
    EXPECT_EQ(revision, calibrationRevisionOf(profile));
    profile.frameId = "another-frame";
    EXPECT_NE(revision, calibrationRevisionOf(profile));
}

} // namespace
} // namespace micro_robot
