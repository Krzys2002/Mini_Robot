#pragma once

#include "camera/CameraTypes.hpp"
#include "common/RobotId.hpp"
#include "infrastructure/logging/LogRecord.hpp"

#include <chrono>
#include <cstdint>
#include <numbers>
#include <optional>
#include <string>

namespace micro_robot {

// Typed application settings. Member initializers are the built-in defaults used
// when the configuration file is absent or an entry is invalid. The composition
// root loads one ApplicationConfig at startup and injects the relevant values into
// modules; modules never read configuration files or keep their own copies of keys.

struct LoggingConfig {
    LogLevel minimumLevel{LogLevel::Info};
    bool fileEnabled{true};
    // UTF-8 path of the log file; empty selects the per-user default location.
    std::string filePath;
    // UTF-8 directory for control-run JSONL exports; empty selects the per-user default.
    std::string controlRunDirectory;
};

struct RobotConfig {
    // Robot registered and driven by the current single-robot demo.
    RobotId id{1};
};

struct SimulationConfig {
    // Period of the timer advancing the simulated camera and transport.
    std::chrono::milliseconds updateInterval{100};
    // Frame period of the fake camera source.
    std::chrono::milliseconds cameraFrameInterval{33};
    // Minimum spacing between simulated robot telemetry samples; zero reports on
    // every simulation update.
    std::chrono::milliseconds telemetryInterval{0};
};

struct CameraConfig {
    // Applied by the live camera backend to every device it opens.
    CameraCaptureSettings capture;
};

struct ManualControlConfig {
    // Optional operator ceilings, not physical actuator/supply acceptance (#154). Unset
    // follows the connected robot's advertised Robot Info limits; a set value is still
    // lowered to them (resolveVelocityLimits, #336). Without either, the built-in
    // fallback (control/VelocityLimits.hpp) applies.
    std::optional<double> maximumLinearMetersPerSecond;
    std::optional<double> maximumAngularRadiansPerSecond;
    std::chrono::milliseconds refreshInterval{100};
    std::chrono::milliseconds commandValidity{250};
};

struct TrackingConfig {
    double positionAlpha{1.0};
    double headingAlpha{1.0};
    // Initial software thresholds; tune for camera cadence and experiment conditions.
    std::chrono::milliseconds staleAfter{250};
    std::chrono::milliseconds lostAfter{1000};
};

struct VisualControlConfig {
    // Software bring-up parameters only; physical tuning/acceptance is separate.
    double positionGainPerSecond{1.0};
    double bearingGainPerSecond{3.0};
    double finalHeadingGainPerSecond{2.0};
    double positionToleranceMeters{0.01};
    double positionExitToleranceMeters{0.02};
    double headingToleranceRadians{0.03};
    double turnInPlaceRadians{std::numbers::pi / 3.0};
    bool alignFinalHeading{true};
    // Seconds from a command to wheel motion on the bench robot: the pose is
    // extrapolated over it and settling waits extend past it. About 0.25 s on
    // robot 9 (2026-12-16 control-run traces). 0 disables.
    double actuationLagSeconds{0.25};
};

// PROVISIONAL robot disc for configuration-space planning (#91): the radius
// circumscribes the Variant1 case bounding box (about 50 x 51 mm) around its
// centre. It is not a measured footprint or rotation centre (#238).
inline constexpr double kDefaultRobotRadiusMeters = 0.036;
inline constexpr double kDefaultRobotSafetyMarginMeters = 0.010;
// PROVISIONAL robot masking and keep-out geometry (#320): chassis/marker height
// from the case, localization uncertainty floor (#224 measures it), and a speed
// bound above the manual limit for motion growth; measure on the robot (#238).
inline constexpr double kDefaultRobotHeightMeters = 0.050;
inline constexpr double kDefaultRobotLocalizationUncertaintyMeters = 0.005;
inline constexpr double kDefaultRobotFootprintMaxSpeedMetersPerSecond = 0.15;
inline constexpr double kDefaultRobotKeepOutMaxGrowthMeters = 0.050;

struct RobotFootprintConfig {
    // Disc around the pose reference point that contains the whole chassis.
    double radiusMeters{kDefaultRobotRadiusMeters};
    // Extra clearance required between that disc and obstacles or table edges.
    double safetyMarginMeters{kDefaultRobotSafetyMarginMeters};
    // Highest chassis or marker point above the tabletop (robot silhouettes).
    double heightMeters{kDefaultRobotHeightMeters};
    // Added to every robot mask and keep-out.
    double localizationUncertaintyMeters{kDefaultRobotLocalizationUncertaintyMeters};
    // Grows masks and keep-outs over pose age; the desktop raises it to the manual limit.
    double maxSpeedMetersPerSecond{kDefaultRobotFootprintMaxSpeedMetersPerSecond};
    // Cap on that growth for a stale keep-out; a lost robot keeps the full cap.
    double keepOutMaxGrowthMeters{kDefaultRobotKeepOutMaxGrowthMeters};
};

// Camera obstacle detection (#94). Every threshold is a PROVISIONAL bring-up
// value for a matte table under stable diffuse light; measure them per arena on
// recorded fixtures (#96) before physical use. Detection is off by default, so
// planning keeps using manual obstacles only.
inline constexpr std::chrono::milliseconds kDefaultObstacleDetectionPeriod{200};
inline constexpr double kDefaultObstacleLumaThreshold = 40.0;
inline constexpr double kDefaultObstacleChromaThreshold = 16.0;
inline constexpr std::uint32_t kDefaultObstacleMinBlobPixels = 4;
inline constexpr std::uint32_t kDefaultObstacleMinPixelsPerCell = 6;
inline constexpr std::uint32_t kDefaultObstacleMinHitPixels = 2;
inline constexpr double kDefaultObstacleHitFraction = 0.20;
inline constexpr double kDefaultObstacleFreeFraction = 0.05;
// PROVISIONAL robot masking (#320): table-plane margin beyond the localization
// uncertainty, fallback limits for a missed tag, and the lost-robot mask hold.
inline constexpr double kDefaultObstacleRobotMaskMarginMeters = 0.010;
inline constexpr std::chrono::milliseconds kDefaultObstacleMaxMaskPoseSkew{250};
inline constexpr double kDefaultObstacleMaxMaskMotionGrowthMeters = 0.050;
inline constexpr std::chrono::milliseconds kDefaultObstacleLostRobotHold{3000};

struct ObstacleDetectionConfig {
    bool enabled{false};
    // Minimum spacing between processed camera frames.
    std::chrono::milliseconds period{kDefaultObstacleDetectionPeriod};
    // Segmentation against the empty-table background (8-bit difference units).
    double lumaThreshold{kDefaultObstacleLumaThreshold};
    double chromaThreshold{kDefaultObstacleChromaThreshold};
    std::uint32_t minBlobPixels{kDefaultObstacleMinBlobPixels};
    // Pixel-to-cell evidence; the desktop also requires free < hit fraction.
    std::uint32_t minPixelsPerCell{kDefaultObstacleMinPixelsPerCell};
    std::uint32_t minHitPixels{kDefaultObstacleMinHitPixels};
    double hitFraction{kDefaultObstacleHitFraction};
    double freeFraction{kDefaultObstacleFreeFraction};
    // Robot masks (#320): extra dilation, the largest skew between a missed tag's
    // frame and its fallback pose, the cap on fallback motion growth, and how
    // long a lost robot may still be masked.
    double robotMaskMarginMeters{kDefaultObstacleRobotMaskMarginMeters};
    std::chrono::milliseconds maxMaskPoseSkew{kDefaultObstacleMaxMaskPoseSkew};
    double maxMaskMotionGrowthMeters{kDefaultObstacleMaxMaskMotionGrowthMeters};
    std::chrono::milliseconds lostRobotHold{kDefaultObstacleLostRobotHold};
};

struct ApplicationConfig {
    LoggingConfig logging;
    RobotConfig robot;
    RobotFootprintConfig robotFootprint;
    ObstacleDetectionConfig obstacleDetection;
    ManualControlConfig manual;
    TrackingConfig tracking;
    VisualControlConfig visualControl;
    CameraConfig camera;
    SimulationConfig simulation;
};

} // namespace micro_robot
