#include "calibration/TabletopProjection.hpp"

#include "calibration/TabletopHomography.hpp"

#include <cmath>
#include <utility>

namespace micro_robot {
namespace {

// Height of the tabletop plane in the world frame.
constexpr double kTabletopHeightMeters = 0.0;

[[nodiscard]] double denominator(const WorkspaceHomography& h, ImageCorner p) noexcept
{
    return h.imageToWorld[6] * p.u + h.imageToWorld[7] * p.v + h.imageToWorld[8];
}

[[nodiscard]] TabletopProjector::Build failure(TabletopProjectionError error, std::string message)
{
    TabletopProjector::Build build;
    build.error = error;
    build.message = std::move(message);
    return build;
}

} // namespace

TabletopProjector::Build TabletopProjector::create(const WorkspaceCalibrationProfile& profile)
{
    if (auto error = validateWorkspaceCalibrationProfile(profile); !error.empty())
        return failure(TabletopProjectionError::InvalidProfile, std::move(error));
    if (!profile.homography)
        return failure(TabletopProjectionError::Uncalibrated, "The workspace has no tabletop homography.");
    if (profile.localization) { // Already validated with the profile.
        Build build;
        build.projector = TabletopProjector{TabletopProjectionModel::Elevated, profile.intrinsics,
                                            profile.homography, profile.localization, false};
        return build;
    }
    // Every workspace corner must map to a pixel on one side of the horizon; that
    // side's denominator sign identifies tabletop pixels.
    std::optional<bool> negative;
    for (const auto& corner : workspaceCorners(profile.bounds)) {
        const auto pixel = unprojectWorkspacePoint(*profile.homography, corner);
        const double w = pixel ? denominator(*profile.homography, *pixel) : 0.0;
        if (!pixel || !std::isfinite(w) || w == 0.0 || (negative && *negative != std::signbit(w)))
            return failure(TabletopProjectionError::HorizonInsideWorkspace,
                           "The homography horizon crosses the workspace.");
        negative = std::signbit(w);
    }
    Build build;
    build.projector = TabletopProjector{TabletopProjectionModel::Homography, profile.intrinsics,
                                        profile.homography, std::nullopt, *negative};
    return build;
}

bool TabletopProjector::tableSide(ImageCorner undistorted) const noexcept
{
    const double w = denominator(*homography_, undistorted);
    return std::isfinite(w) && w != 0.0 && std::signbit(w) == tableSideNegative_;
}

std::optional<WorldPoint2D> TabletopProjector::project(ImageCorner undistorted) const
{
    if (!std::isfinite(undistorted.u) || !std::isfinite(undistorted.v)) return std::nullopt;
    if (model_ == TabletopProjectionModel::Elevated)
        return intersectTagPlane(*elevated_, intrinsics_, undistorted, kTabletopHeightMeters);
    if (!tableSide(undistorted)) return std::nullopt;
    return projectWorkspacePoint(*homography_, undistorted);
}

std::optional<ImageCorner> TabletopProjector::unproject(WorldPoint2D point) const
{
    if (!std::isfinite(point.x.value) || !std::isfinite(point.y.value)) return std::nullopt;
    if (model_ == TabletopProjectionModel::Elevated)
        return projectReference(*elevated_, intrinsics_, point, kTabletopHeightMeters);
    const auto pixel = unprojectWorkspacePoint(*homography_, point);
    if (!pixel || !tableSide(*pixel)) return std::nullopt;
    return pixel;
}

} // namespace micro_robot
