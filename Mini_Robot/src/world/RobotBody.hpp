#pragma once

#include "common/Units.hpp"

#include <cmath>
#include <string>

namespace micro_robot {

// PROVISIONAL bring-up values for the body of every robot as other robots and the
// obstacle detector see it (#320). Measure them on the physical robot (#224 for
// the localization uncertainty, #238 for the footprint and height) before use.
// The radius matches the [robot_footprint] planning disc default.
inline constexpr double kDefaultRobotBodyRadiusMeters = 0.036;
inline constexpr double kDefaultRobotBodyHeightMeters = 0.050;
inline constexpr double kDefaultLocalizationUncertaintyMeters = 0.005;
// Upper speed bound used to grow masks and keep-outs over pose age; it must be at
// least the fastest speed any controller may command.
inline constexpr double kDefaultRobotMaxSpeedMetersPerSecond = 0.15;
// Limits that reject typos (a value in millimetres) rather than physical bounds.
inline constexpr double kMaxRobotBodyDistanceMeters = 0.5;
inline constexpr double kMaxRobotSpeedMetersPerSecond = 5.0;

// What any robot occupies around its pose reference point, plus how wrong and how
// out of date that pose may be. The pose reference is the axle/body centre for
// v4 measurements with a mount and the tag centre otherwise, so `radius` must
// contain the whole chassis turning about that point.
struct RobotBodyModel {
    Meters radius{kDefaultRobotBodyRadiusMeters};
    // Highest chassis or marker point above the tabletop; 0 = flat (ground disc).
    Meters height{kDefaultRobotBodyHeightMeters};
    Meters localizationUncertainty{kDefaultLocalizationUncertaintyMeters};
    double maxSpeedMetersPerSecond{kDefaultRobotMaxSpeedMetersPerSecond};
};

// Empty when every distance is finite and within its limit (radius positive, the
// others non-negative) and the speed is finite, positive and within its limit.
[[nodiscard]] inline std::string validateRobotBodyModel(const RobotBodyModel& body)
{
    const auto distance = [](double value, bool positive) {
        return std::isfinite(value) && (positive ? value > 0.0 : value >= 0.0) && value <= kMaxRobotBodyDistanceMeters;
    };
    if (!distance(body.radius.value, true)) return "Robot radius must be positive and at most 0.5 m.";
    if (!distance(body.height.value, false)) return "Robot height must be non-negative and at most 0.5 m.";
    if (!distance(body.localizationUncertainty.value, false))
        return "Localization uncertainty must be non-negative and at most 0.5 m.";
    if (!std::isfinite(body.maxSpeedMetersPerSecond) || body.maxSpeedMetersPerSecond <= 0.0
        || body.maxSpeedMetersPerSecond > kMaxRobotSpeedMetersPerSecond)
        return "Robot maximum speed must be positive and at most 5 m/s.";
    return {};
}

// Distance a robot may have moved over `ageSeconds` at its maximum speed, capped
// at `cap`. Non-positive ages give 0.
[[nodiscard]] inline Meters motionAllowance(const RobotBodyModel& body, double ageSeconds, Meters cap) noexcept
{
    if (!(ageSeconds > 0.0)) return Meters{0.0};
    const double moved = body.maxSpeedMetersPerSecond * ageSeconds;
    return Meters{moved < cap.value ? moved : cap.value};
}

} // namespace micro_robot
