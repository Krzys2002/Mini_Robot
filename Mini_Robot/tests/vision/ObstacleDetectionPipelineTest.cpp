#include "calibration/TabletopProjection.hpp"
#include "vision/BackgroundDifferenceDetector.hpp"
#include "vision/CameraCellEvidence.hpp"
#include "world/ObstacleContours.hpp"

#include "../calibration/HomographyFixtures.hpp"
#include "../calibration/ObliqueWorkspaceFixtures.hpp"
#include "ObstacleFrameFixtures.hpp"
#include "ObstacleGeometryFixtures.hpp"

#include <gtest/gtest.h>

namespace micro_robot {
namespace {

constexpr double kCellMeters = 0.05;

struct Rectangle {
    double x0, y0, x1, y1; // Half-open [x0, x1) x [y0, y1), like cell membership.
    [[nodiscard]] bool contains(const WorldPoint2D& p) const
    {
        return p.x.value >= x0 && p.x.value < x1 && p.y.value >= y0 && p.y.value < y1;
    }
};

// Renders the table the camera sees: grey tabletop, with every raw pixel whose
// tabletop point lies in `obstacle` painted dark (a flat obstacle on the table).
test::SyntheticImage render(const WorkspaceCalibrationProfile& profile, std::optional<Rectangle> obstacle)
{
    const auto projector = *TabletopProjector::create(profile).projector;
    test::SyntheticImage image{profile.intrinsics.width, profile.intrinsics.height, PixelFormat::Rgb8, {150, 150, 150}};
    if (!obstacle) return image;
    for (std::uint32_t row = 0; row < image.height; ++row)
        for (std::uint32_t column = 0; column < image.width; ++column)
            if (const auto world = projector.project({static_cast<double>(column), static_cast<double>(row)});
                world && obstacle->contains(*world))
                image.set(column, row, {40, 40, 40});
    return image;
}

// Runs segmentation, the pixel-to-cell map and cell evidence end to end, then
// derives contours from the hit cells as the temporal filter will from confirmed ones.
void expectDetectedAt(const WorkspaceCalibrationProfile& profile, const Rectangle& obstacle)
{
    const auto layout = test::gridLayout(profile.bounds, kCellMeters);
    const test::PinholePointUndistorter lens;
    const auto labels = CellLabelMap::build(profile, "r", layout, profile.intrinsics.sourceId,
                                            profile.intrinsics.width, profile.intrinsics.height, lens);
    ASSERT_TRUE(labels) << labels.message;

    BackgroundDifferenceDetector detector;
    detector.setWorkspaceMask(labels.map->workspaceMask());
    ASSERT_TRUE(detector.captureBackground(render(profile, std::nullopt).frame(1)).applied);
    const auto outcome = detector.detect(render(profile, obstacle).frame(2));
    ASSERT_EQ(outcome.status, ObstacleDetectionStatus::Valid) << outcome.error;
    const auto evidence = buildCellEvidence(*labels.map, outcome.mask->foreground, {}, CellEvidenceSettings{});
    ASSERT_TRUE(evidence);

    CellLayer<std::uint8_t> hits{layout};
    for (std::uint32_t id = 0; id < layout.cellCount(); ++id) {
        const auto centre = *layout.centre(CellId{id});
        const bool inside = obstacle.contains(centre);
        const auto kind = evidence->cells[id];
        if (inside) {
            EXPECT_EQ(kind, CellEvidenceKind::Hit) << "cell at " << centre.x.value << ", " << centre.y.value;
        } else {
            EXPECT_TRUE(kind == CellEvidenceKind::Free || kind == CellEvidenceKind::Unobservable)
                << "cell at " << centre.x.value << ", " << centre.y.value;
        }
        if (kind == CellEvidenceKind::Hit) hits.at(CellId{id}) = 1;
    }

    const auto contours = deriveCellContours(layout, hits);
    ASSERT_TRUE(contours);
    ASSERT_EQ(contours->contours.size(), 1U);
    const auto& contour = contours->contours.front();
    EXPECT_EQ(contour.shape, ContourShape::Exact);
    EXPECT_EQ(contour.polygon.vertices().size(), 4U);
    EXPECT_NEAR(contour.boxMin.x.value, obstacle.x0, 1e-9);
    EXPECT_NEAR(contour.boxMin.y.value, obstacle.y0, 1e-9);
    EXPECT_NEAR(contour.boxMax.x.value, obstacle.x1, 1e-9);
    EXPECT_NEAR(contour.boxMax.y.value, obstacle.y1, 1e-9);
}

TEST(ObstacleDetectionPipelineTest, OverheadObstacleMapsToItsWorldLocation)
{
    auto profile = test::homographyInput().profile;
    profile.homography = test::knownHomography();
    expectDetectedAt(profile, {0.30, 0.20, 0.40, 0.30});
}

TEST(ObstacleDetectionPipelineTest, ObliqueObstacleMapsToItsWorldLocation)
{
    auto profile = test::obliqueWorkspaceInput().profile;
    profile.homography = test::obliqueHomography();
    expectDetectedAt(profile, {0.50, 0.50, 0.70, 0.70});
}

} // namespace
} // namespace micro_robot
