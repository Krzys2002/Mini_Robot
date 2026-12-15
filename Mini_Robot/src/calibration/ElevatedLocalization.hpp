#pragma once
#include "calibration/IntrinsicCalibration.hpp"
#include "common/RobotId.hpp"
#include "world/Workspace.hpp"
#include <array>
#include <string_view>

namespace micro_robot {
struct WorkspaceCalibrationProfile;
inline constexpr std::size_t MaximumExtrinsicReferences = 256;
inline constexpr std::size_t MinimumExtrinsicReferencesPerRole = 4;
inline constexpr std::size_t MaximumRobotMounts = 64;
inline constexpr std::size_t MaximumGeometryNoteBytes = 512;
inline constexpr double RotationTolerance = 1e-8;
inline constexpr double RayTolerance = 1e-10;
inline constexpr double MinimumHeadingLengthMeters = 1e-12;
inline constexpr double DefaultExtrinsicPixelLimit = 2.0;
inline constexpr double DefaultExtrinsicAxisLimitMeters = 0.005;
inline constexpr double MinimumPoseSeparationPixels = 0.25;
inline constexpr double MaximumSurveyEntryMeters = 100;
inline constexpr double MaximumSurveyPixelLimit = 100;
// Pixels are already undistorted native-K pixels. Legacy references share the
// measured surface z; v5 can explicitly override it for each measured reference.
struct ExtrinsicReference {
    ImageCorner image;
    WorldPoint2D world;
    bool check{}; // Held out of estimation; operator must survey independently.
    std::optional<double> heightMeters{}; // Explicit per-reference surface height; absent preserves v4 common-plane semantics.
};
[[nodiscard]] bool sameExtrinsicLocation(const ExtrinsicReference&, const ExtrinsicReference&, double surfaceHeightMeters);
// Measurements from the rear-left bottom corner, +X forward and +Y right.
struct RobotCornerGeometry {
    double lengthMeters{}, widthMeters{};
    std::optional<double> centerXMeters, centerYMeters;
    std::optional<double> tagXMeters, tagYMeters;
    double tagHeadingRadians{}; // Counterclockwise from robot forward, viewed from above.
    bool operator==(const RobotCornerGeometry&) const = default;
};
struct RobotMount {
    RobotId robotId{0};
    double tagHeightMeters{};
    double bodyForwardMeters{}, bodyLeftMeters{}; // Tag centre -> axle/body in tag-heading axes.
    double bodyHeadingOffsetRadians{};
    std::string revision, measurementMethod;
    std::optional<RobotCornerGeometry> cornerGeometry{}; // Absent for legacy measured mounts.
};
struct ExtrinsicSurvey {
    double surfaceHeightMeters{}, boardThicknessMeters{}, backingThicknessMeters{};
    std::string measurementMethod;
    std::vector<ExtrinsicReference> references;
    double maximumReprojectionPixels{DefaultExtrinsicPixelLimit};
    double maximumCheckAxisMeters{DefaultExtrinsicAxisLimitMeters};
};
struct ElevatedLocalization {
    std::string revision;
    std::string tabletopBinding; // Exact canonical legacy H/K/frame/sidecar binding; never relabel evidence.
    ExtrinsicSurvey survey;
    // X_camera = R_world_to_camera * X_world + t, OpenCV camera +X right,
    // +Y down, +Z forward. World +Z is above tabletop, +heading CCW from +X.
    std::array<double,9> worldToCamera{};
    std::array<double,3> translationMeters{};
    // Absent only when every alternate planar solution failed cheirality/above-table checks.
    std::optional<double> alternativeGapPixels;
    std::vector<RobotMount> mounts; // Independent of marker identity mapping.
};
struct ExtrinsicSolveInput {
    ExtrinsicSurvey survey;
    std::vector<RobotMount> mounts;
    std::string revision;
};
struct ExtrinsicSolveOutcome {
    std::optional<ElevatedLocalization> calibration;
    std::string error;
};
struct CameraPositionEstimate {
    std::array<double,3> positionMeters;
    double fitRmsPixels{};
};
struct CameraPositionOutcome {
    std::optional<CameraPositionEstimate> estimate;
    std::string error;
};
class IExtrinsicsSolver {
public:
    virtual ~IExtrinsicsSolver() = default;
    // Worker only. Estimate from measured references, never from the runtime H.
    virtual ExtrinsicSolveOutcome solve(const WorkspaceCalibrationProfile&, const ExtrinsicSolveInput&) = 0;
    virtual CameraPositionOutcome estimateCameraPosition(const WorkspaceCalibrationProfile&, ExtrinsicSurvey) = 0;
};
[[nodiscard]] std::string tabletopProfileBinding(const WorkspaceCalibrationProfile&);
[[nodiscard]] std::string validateExtrinsicSurvey(const ExtrinsicSurvey&, const IntrinsicCalibration&);
[[nodiscard]] std::string validateCameraSurveyFit(const ExtrinsicSurvey&, const IntrinsicCalibration&);
// Resolves blank planar axes to half the measured length/width and updates the
// existing tag-to-body transform, preserving the measured tag height and identity.
[[nodiscard]] bool applyRobotCornerGeometry(RobotMount&, const RobotCornerGeometry&);
[[nodiscard]] std::string validateRobotMounts(const std::vector<RobotMount>&);
[[nodiscard]] std::string validateElevatedLocalization(const ElevatedLocalization&, const WorkspaceCalibrationProfile&);
[[nodiscard]] std::optional<std::array<double,3>> cameraWorldPosition(const ElevatedLocalization&);
[[nodiscard]] std::optional<WorldPoint2D> intersectTagPlane(const ElevatedLocalization&, const IntrinsicCalibration&, ImageCorner, double heightMeters);
[[nodiscard]] std::optional<ImageCorner> projectReference(const ElevatedLocalization&, const IntrinsicCalibration&, WorldPoint2D, double heightMeters);
[[nodiscard]] std::string serializeElevatedLocalization(const ElevatedLocalization&);
// Strict bounded parser; caller validates against its enclosing workspace before use.
[[nodiscard]] std::optional<ElevatedLocalization> parseElevatedLocalization(std::string_view);
} // namespace micro_robot
