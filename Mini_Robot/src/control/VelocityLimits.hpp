#pragma once

#include "transport/TransportTypes.hpp"

#include <optional>

namespace micro_robot {

// Symmetric body velocity ceilings in SI units.
struct VelocityLimits {
    double maximumLinearMetersPerSecond{};
    double maximumAngularRadiansPerSecond{};
};

// Software bring-up ceilings used when neither the configuration nor the robot supplies
// a limit (for example in simulation). They are not physical actuator acceptance (#154).
inline constexpr double kFallbackMaximumLinearMetersPerSecond = 0.1;
inline constexpr double kFallbackMaximumAngularRadiansPerSecond = 1.0;
inline constexpr VelocityLimits kFallbackVelocityLimits{
    kFallbackMaximumLinearMetersPerSecond, kFallbackMaximumAngularRadiansPerSecond};

enum class VelocityLimitSource { Configured, Advertised, Fallback };

struct ResolvedVelocityLimit {
    double value{};
    VelocityLimitSource source{VelocityLimitSource::Fallback};
    bool configuredAboveAdvertised{}; // The operator value was lowered to the robot's limit.
};
struct ResolvedVelocityLimits {
    ResolvedVelocityLimit linear;
    ResolvedVelocityLimit angular;
    [[nodiscard]] VelocityLimits limits() const noexcept { return {linear.value, angular.value}; }
};

// Effective ceiling per axis (#336). The robot rejects anything above its advertised
// limit, so it always bounds the result:
// - configured and advertised: the smaller of the two;
// - only advertised: the advertised limit;
// - only configured: the configured limit;
// - neither: kFallbackVelocityLimits.
// Throws std::invalid_argument for a non-finite or non-positive configured or advertised value.
[[nodiscard]] ResolvedVelocityLimits resolveVelocityLimits(std::optional<double> configuredLinearMetersPerSecond,
    std::optional<double> configuredAngularRadiansPerSecond, const std::optional<RobotMotionLimits>& advertised);

[[nodiscard]] const char* velocityLimitSourceName(VelocityLimitSource source) noexcept;

} // namespace micro_robot
