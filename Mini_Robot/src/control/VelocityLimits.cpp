#include "control/VelocityLimits.hpp"

#include <cmath>
#include <stdexcept>

namespace micro_robot {
namespace {
bool positive(double value) noexcept { return std::isfinite(value) && value > 0; }

ResolvedVelocityLimit resolve(std::optional<double> configured, std::optional<double> advertised, double fallback)
{
    if ((configured && !positive(*configured)) || (advertised && !positive(*advertised)))
        throw std::invalid_argument("Velocity limits must be finite and positive");
    if (configured && advertised) {
        if (*configured <= *advertised) return {*configured, VelocityLimitSource::Configured, false};
        return {*advertised, VelocityLimitSource::Advertised, true};
    }
    if (advertised) return {*advertised, VelocityLimitSource::Advertised, false};
    if (configured) return {*configured, VelocityLimitSource::Configured, false};
    return {fallback, VelocityLimitSource::Fallback, false};
}
} // namespace

ResolvedVelocityLimits resolveVelocityLimits(std::optional<double> configuredLinear,
    std::optional<double> configuredAngular, const std::optional<RobotMotionLimits>& advertised)
{
    const auto advertisedLinear = advertised ? std::optional{advertised->maximumLinearMetersPerSecond} : std::nullopt;
    const auto advertisedAngular = advertised ? std::optional{advertised->maximumAngularRadiansPerSecond} : std::nullopt;
    return {resolve(configuredLinear, advertisedLinear, kFallbackMaximumLinearMetersPerSecond),
        resolve(configuredAngular, advertisedAngular, kFallbackMaximumAngularRadiansPerSecond)};
}

const char* velocityLimitSourceName(VelocityLimitSource source) noexcept
{
    switch (source) {
    case VelocityLimitSource::Configured: return "configured";
    case VelocityLimitSource::Advertised: return "robot-advertised";
    case VelocityLimitSource::Fallback: return "built-in fallback";
    }
    return "unknown";
}

} // namespace micro_robot
