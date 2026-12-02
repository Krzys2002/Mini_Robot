#include "vision/CellLabelMap.hpp"

#include "../calibration/ElevatedFixtures.hpp"
#include "../calibration/HomographyFixtures.hpp"
#include "../calibration/ObliqueWorkspaceFixtures.hpp"
#include "ObstacleGeometryFixtures.hpp"

#include "calibration/TabletopProjection.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace micro_robot {
namespace {

constexpr double kCoarseCellMeters = 0.05;

WorkspaceCalibrationProfile overheadProfile()
{
    auto profile = test::homographyInput().profile;
    profile.homography = test::knownHomography();
    return profile;
}

WorkspaceCalibrationProfile obliqueProfile()
{
    auto profile = test::obliqueWorkspaceInput().profile;
    profile.homography = test::obliqueHomography();
    return profile;
}

CellLabelMap buildMap(const WorkspaceCalibrationProfile& profile, const OccupancyGridLayout& layout,
                      const ICalibrationUndistorter& undistorter)
{
    auto build = CellLabelMap::build(profile, "revision-1", layout, profile.intrinsics.sourceId,
                                     profile.intrinsics.width, profile.intrinsics.height, undistorter);
    EXPECT_TRUE(build) << build.message;
    return std::move(*build.map);
}

std::uint32_t cellOf(const OccupancyGridLayout& layout, double x, double y)
{
    return layout.cellAt(WorldPoint2D{Meters{x}, Meters{y}})->value();
}

TEST(CellLabelMapTest, OverheadMapAlignsRawPixelsWithTheirSamplePoints)
{
    const auto profile = overheadProfile();
    const auto layout = test::gridLayout(profile.bounds, kCoarseCellMeters);
    const test::PinholePointUndistorter lens;
    const auto map = buildMap(profile, layout, lens);

    EXPECT_EQ(map.key().sourceId, profile.intrinsics.sourceId);
    EXPECT_EQ(map.key().calibrationRevision, "revision-1");
    EXPECT_EQ(map.key().frameId, profile.frameId);
    EXPECT_EQ(map.key().layout, layout.key());
    // x = 0.00125 u - 0.125 and y = 0.7 - 0.001 v: the closed table spans
    // columns 100..900 and rows 100..700 (edge pixels may round either way).
    EXPECT_NEAR(static_cast<double>(map.labeledPixels()), 801.0 * 601.0, 801.0 + 601.0);
    EXPECT_EQ(map.labeledPixels() + map.rejections().outsideWorkspace, 1000U * 800U);
    EXPECT_EQ(map.rejections().offTable, 0U);
    EXPECT_EQ(map.label(101, 699), cellOf(layout, 0.00125, 0.001));
    EXPECT_EQ(map.label(99, 400), kUnlabeledPixel);
    // Pixel (column, row) is sampled at (column, row), never at a +0.5 centre:
    // column 139 is x = 0.04875 (cell column 0) and 141 is x = 0.05125 (column 1).
    EXPECT_EQ(map.label(139, 680), cellOf(layout, 0.04875, 0.02));
    EXPECT_EQ(map.label(141, 680), cellOf(layout, 0.05125, 0.02));
    EXPECT_NE(map.label(139, 680), map.label(141, 680));
    // A full interior cell is about 40 x 50 raw pixels.
    EXPECT_NEAR(static_cast<double>(map.pixelsPerCell()[cellOf(layout, 0.025, 0.025)]), 2000.0, 100.0);
    EXPECT_TRUE(map.workspaceMask().matches(1000, 800));
    EXPECT_TRUE(map.workspaceMask().set(101, 699));
    EXPECT_FALSE(map.workspaceMask().set(99, 400));
}

TEST(CellLabelMapTest, ObliqueHomographyOnlyMapLeavesTheSkyAndThinFarCellsUnlabeled)
{
    const auto profile = obliqueProfile();
    const auto layout = test::gridLayout(profile.bounds, kCoarseCellMeters);
    const test::PinholePointUndistorter lens;
    const auto map = buildMap(profile, layout, lens);

    // Rows 0..300 look at or above the horizon (w <= 0), never the table.
    EXPECT_GE(map.rejections().offTable, 301U * 1000U);
    for (const std::uint32_t row : {0U, 150U, 299U, 300U}) EXPECT_EQ(map.label(500, row), kUnlabeledPixel);
    // Table points land in their own cells, near and far.
    for (const auto& [x, y] : std::array<std::array<double, 2>, 3>{{{0.425, 0.125}, {1.225, 1.325}, {0.725, 0.875}}}) {
        const auto pixel = test::obliqueImage({Meters{x}, Meters{y}});
        EXPECT_EQ(map.label(static_cast<std::uint32_t>(std::lround(pixel.u)),
                            static_cast<std::uint32_t>(std::lround(pixel.v))),
                  cellOf(layout, x, y));
    }
    // Perspective: a near cell has far more pixel support than a far one.
    const auto near = map.pixelsPerCell()[cellOf(layout, 0.725, 0.025)];
    const auto far = map.pixelsPerCell()[cellOf(layout, 0.725, 2.375)];
    EXPECT_GT(near, 20 * far);
}

// The elevated fixture's camera, but looking straight down from 0.9 m: v4
// extrinsics with a matching analytic z = 0 homography and surveyed references.
WorkspaceCalibrationProfile overheadElevatedProfile()
{
    constexpr double height = 0.9, focal = 1100, cu = 960, cv = 540, surface = 0.008;
    auto p = test::elevatedProfile(surface);
    p.homography = WorkspaceHomography{{height, 0, -cu * height, 0, -height, cv * height, 0, 0, focal}};
    auto& e = *p.localization;
    e.tabletopBinding = tabletopProfileBinding(p);
    e.worldToCamera = {1, 0, 0, 0, -1, 0, 0, 0, -1};
    e.translationMeters = {0, 0, height};
    e.survey.references.clear();
    for (bool check : {false, true})
        for (double x : (check ? std::array{-.3, .3} : std::array{-.45, .45}))
            for (double y : (check ? std::array{-.15, .15} : std::array{-.22, .22})) {
                const double z = height - surface;
                e.survey.references.push_back({{cu + focal * x / z, cv - focal * y / z}, {Meters{x}, Meters{y}}, check});
            }
    return p;
}

void expectElevatedAgreesWithHomography(const WorkspaceCalibrationProfile& elevated)
{
    ASSERT_TRUE(validateWorkspaceCalibrationProfile(elevated).empty()) << validateWorkspaceCalibrationProfile(elevated);
    auto homographyOnly = elevated;
    homographyOnly.localization.reset();
    homographyOnly.references.reset();
    ASSERT_EQ(TabletopProjector::create(elevated).projector->model(), TabletopProjectionModel::Elevated);
    ASSERT_EQ(TabletopProjector::create(homographyOnly).projector->model(), TabletopProjectionModel::Homography);

    const auto layout = test::gridLayout(elevated.bounds, kCoarseCellMeters);
    const test::PinholePointUndistorter lens;
    const auto v4 = buildMap(elevated, layout, lens);
    const auto h = buildMap(homographyOnly, layout, lens);
    ASSERT_GT(v4.labeledPixels(), 0U);
    std::size_t differing = 0;
    for (std::size_t pixel = 0; pixel < v4.labels().size(); ++pixel)
        if (v4.labels()[pixel] != h.labels()[pixel]) ++differing;
    // Only pixels within rounding of a cell or table edge may differ.
    EXPECT_LT(differing, v4.labeledPixels() / 1000);

    const auto projector = TabletopProjector::create(elevated);
    const auto centre = layout.centre(CellId{cellOf(layout, 0.12, 0.08)});
    const auto pixel = projector.projector->unproject(*centre);
    ASSERT_TRUE(pixel);
    EXPECT_EQ(v4.label(static_cast<std::uint32_t>(std::lround(pixel->u)), static_cast<std::uint32_t>(std::lround(pixel->v))),
              cellOf(layout, 0.12, 0.08));
}

TEST(CellLabelMapTest, ObliqueElevatedAndHomographyOnlyMappingsAgreeOnTheTabletop)
{
    expectElevatedAgreesWithHomography(test::elevatedProfile());
}

TEST(CellLabelMapTest, OverheadElevatedAndHomographyOnlyMappingsAgreeOnTheTabletop)
{
    const auto profile = overheadElevatedProfile();
    expectElevatedAgreesWithHomography(profile);
    // Straight down: equal cells have (almost) equal pixel support everywhere.
    const auto layout = test::gridLayout(profile.bounds, kCoarseCellMeters);
    const test::PinholePointUndistorter lens;
    const auto map = buildMap(profile, layout, lens);
    const auto centre = map.pixelsPerCell()[cellOf(layout, 0.025, 0.025)];
    const auto corner = map.pixelsPerCell()[cellOf(layout, -0.475, -0.225)];
    EXPECT_NEAR(static_cast<double>(corner), static_cast<double>(centre), 0.05 * centre);
}

TEST(CellLabelMapTest, RejectsFoldBackPixelsAndAdaptersWithoutBatchSupport)
{
    const auto profile = overheadProfile();
    const auto layout = test::gridLayout(profile.bounds, kCoarseCellMeters);
    test::PinholePointUndistorter lens;
    lens.foldBack = [](const ImageCorner& point) { return point.u >= 800; };
    const auto map = buildMap(profile, layout, lens);
    EXPECT_EQ(map.rejections().foldBack, 200U * 800U);
    EXPECT_EQ(map.label(850, 400), kUnlabeledPixel);
    EXPECT_NE(map.label(750, 400), kUnlabeledPixel);

    const test::LegacyUndistorter legacy;
    EXPECT_EQ(CellLabelMap::build(profile, "r", layout, profile.intrinsics.sourceId, profile.intrinsics.width,
                                  profile.intrinsics.height, legacy).error,
              CellLabelMapError::NoBatchUndistortion);
}

TEST(CellLabelMapTest, RejectsIncompatibleInputs)
{
    const auto profile = overheadProfile();
    const auto layout = test::gridLayout(profile.bounds, kCoarseCellMeters);
    const test::PinholePointUndistorter lens;
    const auto& k = profile.intrinsics;
    EXPECT_EQ(CellLabelMap::build(profile, "r", layout, "other-camera", k.width, k.height, lens).error,
              CellLabelMapError::IncompatibleCalibration);
    EXPECT_EQ(CellLabelMap::build(profile, "r", layout, k.sourceId, k.width / 2, k.height / 2, lens).error,
              CellLabelMapError::IncompatibleCalibration);
    const auto otherLayout = test::gridLayout(WorkspaceBounds{Meters{2}, Meters{1}}, kCoarseCellMeters);
    EXPECT_EQ(CellLabelMap::build(profile, "r", otherLayout, k.sourceId, k.width, k.height, lens).error,
              CellLabelMapError::LayoutMismatch);
    auto uncalibrated = profile;
    uncalibrated.homography.reset();
    EXPECT_EQ(CellLabelMap::build(uncalibrated, "r", layout, k.sourceId, k.width, k.height, lens).error,
              CellLabelMapError::ProjectionUnavailable);
}

TEST(CellLabelMapTest, HandBuiltLabelsAreValidatedAgainstTheLayout)
{
    const auto layout = test::gridLayout(WorkspaceBounds{Meters{0.02}, Meters{0.01}}, 0.01);
    const CellLabelMapKey key{"fixture", 2, 2, "r", "frame", layout.key()};
    const auto map = CellLabelMap::fromLabels(key, {0, 1, kUnlabeledPixel, 1});
    ASSERT_TRUE(map);
    EXPECT_EQ(map.map->pixelsPerCell(), (std::vector<std::uint32_t>{1, 2}));
    EXPECT_EQ(map.map->labeledPixels(), 3U);
    EXPECT_EQ(CellLabelMap::fromLabels(key, {0, 1, 2, 1}).error, CellLabelMapError::InvalidLabels);
    EXPECT_EQ(CellLabelMap::fromLabels(key, {0, 1}).error, CellLabelMapError::InvalidLabels);
}

} // namespace
} // namespace micro_robot
