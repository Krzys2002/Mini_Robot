#include "calibration/TabletopProjection.hpp"

#include "ElevatedFixtures.hpp"
#include "HomographyFixtures.hpp"
#include "ObliqueWorkspaceFixtures.hpp"

#include <gtest/gtest.h>

#include <limits>

namespace micro_robot {
namespace {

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

TEST(TabletopProjectionTest, OverheadHomographyRoundTripsWithoutAHalfPixelShift)
{
    const auto build = TabletopProjector::create(overheadProfile());
    ASSERT_TRUE(build) << build.message;
    EXPECT_EQ(build.projector->model(), TabletopProjectionModel::Homography);
    // Pixel (column 100, row 700) is sampled at (100, 700): the workspace origin.
    const auto origin = build.projector->project({100, 700});
    ASSERT_TRUE(origin);
    EXPECT_NEAR(origin->x.value, 0.0, 1e-12);
    EXPECT_NEAR(origin->y.value, 0.0, 1e-12);
    const auto pixel = build.projector->unproject({Meters{0.5}, Meters{0.3}});
    ASSERT_TRUE(pixel);
    EXPECT_NEAR(pixel->u, 500, 1e-9);
    EXPECT_NEAR(pixel->v, 400, 1e-9);
    EXPECT_FALSE(build.projector->project({std::numeric_limits<double>::quiet_NaN(), 1}));
}

TEST(TabletopProjectionTest, ObliqueHomographyRejectsPixelsPastTheHorizon)
{
    const auto profile = obliqueProfile();
    const auto build = TabletopProjector::create(profile);
    ASSERT_TRUE(build) << build.message;
    // Row 300 is the horizon. H maps a sky pixel to a finite point "behind" the
    // camera, which must never be treated as tabletop.
    const ImageCorner sky{500, 200};
    ASSERT_TRUE(projectWorkspacePoint(*profile.homography, sky));
    EXPECT_FALSE(build.projector->project(sky));
    EXPECT_FALSE(build.projector->project({500, 300}));
    const auto table = build.projector->project(test::obliqueImage({Meters{0.4}, Meters{1.7}}));
    ASSERT_TRUE(table);
    EXPECT_NEAR(table->x.value, 0.4, 1e-9);
    EXPECT_NEAR(table->y.value, 1.7, 1e-9);
    // A world point behind the camera unprojects to the sky side and is rejected.
    EXPECT_FALSE(build.projector->unproject({Meters{0.4}, Meters{-1.5}}));
}

TEST(TabletopProjectionTest, ElevatedProfilesIntersectRaysWithTheTabletop)
{
    const auto profile = test::elevatedProfile();
    const auto build = TabletopProjector::create(profile);
    ASSERT_TRUE(build) << build.message;
    EXPECT_EQ(build.projector->model(), TabletopProjectionModel::Elevated);
    const WorldPoint2D point{Meters{0.2}, Meters{-0.1}};
    const auto pixel = build.projector->unproject(point);
    ASSERT_TRUE(pixel);
    const auto back = build.projector->project(*pixel);
    ASSERT_TRUE(back);
    EXPECT_NEAR(back->x.value, 0.2, 1e-9);
    EXPECT_NEAR(back->y.value, -0.1, 1e-9);
    // The analytic H of this fixture is the same z = 0 projection.
    const auto viaHomography = projectWorkspacePoint(*profile.homography, *pixel);
    ASSERT_TRUE(viaHomography);
    EXPECT_NEAR(viaHomography->x.value, 0.2, 1e-9);
    // A ray above the horizon (beyond the top image edge) never meets the table.
    EXPECT_FALSE(build.projector->project({960, -2000}));
}

TEST(TabletopProjectionTest, RejectsUnusableProfiles)
{
    auto uncalibrated = overheadProfile();
    uncalibrated.homography.reset();
    EXPECT_EQ(TabletopProjector::create(uncalibrated).error, TabletopProjectionError::Uncalibrated);

    auto behindCamera = obliqueProfile();
    behindCamera.bounds = WorkspaceBounds{Meters{1.5}, Meters{2.4}, {Meters{0}, Meters{-1.5}}};
    const auto horizon = TabletopProjector::create(behindCamera);
    EXPECT_FALSE(horizon);
    EXPECT_TRUE(horizon.error == TabletopProjectionError::HorizonInsideWorkspace
                || horizon.error == TabletopProjectionError::InvalidProfile);

    auto badExtrinsics = test::elevatedProfile();
    badExtrinsics.localization->tabletopBinding = "another-table";
    EXPECT_EQ(TabletopProjector::create(badExtrinsics).error, TabletopProjectionError::InvalidProfile);
}

} // namespace
} // namespace micro_robot
