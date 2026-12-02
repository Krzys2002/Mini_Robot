#pragma once

#include "calibration/WorkspaceCalibration.hpp"

#include <optional>
#include <string>
#include <utility>

namespace micro_robot {

// How undistorted native-K pixels reach the tabletop plane (world z = 0).
enum class TabletopProjectionModel {
    Homography, // Tabletop H only (v1-v3 profiles, or v4/v5 without extrinsics).
    Elevated,   // v4/v5 camera extrinsics: ray intersection with z = 0.
};

enum class TabletopProjectionError {
    InvalidProfile,         // validateWorkspaceCalibrationProfile() failed, including extrinsics.
    Uncalibrated,           // No homography.
    HorizonInsideWorkspace, // The four workspace corners do not share one side of the H horizon.
};

// Horizon-safe pixel <-> tabletop mapping shared by the camera obstacle pipeline
// (#94). Input pixels are undistorted native-K pixels, (u, v) = (column, row)
// with no half-pixel shift, matching projectWorkspacePoint().
//
// - Elevated: intersectTagPlane()/projectReference() at height 0, which reject
//   rays that miss the table in front of the camera.
// - Homography: the sign of the homogeneous denominator w at the workspace
//   corners is the table side of the horizon. A pixel with the other sign (sky,
//   walls, ceiling) is rejected even though H would map it to a finite point.
// Immutable after create(); safe to share between threads.
class TabletopProjector final {
public:
    struct Build;

    [[nodiscard]] static Build create(const WorkspaceCalibrationProfile& profile);

    [[nodiscard]] TabletopProjectionModel model() const noexcept { return model_; }
    // Tabletop point in world metres; nullopt past the horizon, behind the camera
    // or for non-finite input. The point may lie outside the workspace bounds.
    [[nodiscard]] std::optional<WorldPoint2D> project(ImageCorner undistorted) const;
    // Undistorted native-K pixel of a tabletop point on the table side of the horizon.
    [[nodiscard]] std::optional<ImageCorner> unproject(WorldPoint2D point) const;

private:
    TabletopProjector(TabletopProjectionModel model, IntrinsicCalibration intrinsics,
                      std::optional<WorkspaceHomography> homography, std::optional<ElevatedLocalization> elevated,
                      bool tableSideNegative)
        : model_(model), intrinsics_(std::move(intrinsics)), homography_(std::move(homography)),
          elevated_(std::move(elevated)), tableSideNegative_(tableSideNegative) {}

    [[nodiscard]] bool tableSide(ImageCorner undistorted) const noexcept;

    TabletopProjectionModel model_;
    IntrinsicCalibration intrinsics_;
    std::optional<WorkspaceHomography> homography_;
    std::optional<ElevatedLocalization> elevated_;
    bool tableSideNegative_{};
};

struct TabletopProjector::Build {
    std::optional<TabletopProjector> projector;
    std::optional<TabletopProjectionError> error;
    std::string message;

    [[nodiscard]] explicit operator bool() const noexcept { return projector.has_value(); }
};

} // namespace micro_robot
