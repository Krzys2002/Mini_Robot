#include "control/VelocityLimits.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

namespace {
using namespace micro_robot;
using namespace std::chrono_literals;

// The CodeCell C6 bench robot of #309: 100 mm/s, 5000 mrad/s, 200 ms.
constexpr RobotMotionLimits kBenchRobot{0.1, 5.0, 200ms};

TEST(VelocityLimitsTest, UnsetConfigurationFollowsTheRobotAdvertisedLimits)
{
    const auto resolved = resolveVelocityLimits(std::nullopt, std::nullopt, kBenchRobot);
    EXPECT_DOUBLE_EQ(resolved.linear.value, 0.1);
    EXPECT_DOUBLE_EQ(resolved.angular.value, 5.0);
    EXPECT_EQ(resolved.angular.source, VelocityLimitSource::Advertised);
    EXPECT_FALSE(resolved.angular.configuredAboveAdvertised);
}

TEST(VelocityLimitsTest, ConfiguredValueAboveTheRobotIsLoweredAndBelowIsKept)
{
    const auto above = resolveVelocityLimits(0.5, 9.0, kBenchRobot);
    EXPECT_DOUBLE_EQ(above.linear.value, 0.1);
    EXPECT_DOUBLE_EQ(above.angular.value, 5.0);
    EXPECT_EQ(above.angular.source, VelocityLimitSource::Advertised);
    EXPECT_TRUE(above.linear.configuredAboveAdvertised);
    EXPECT_TRUE(above.angular.configuredAboveAdvertised);

    const auto below = resolveVelocityLimits(0.05, 1.0, kBenchRobot);
    EXPECT_DOUBLE_EQ(below.linear.value, 0.05);
    EXPECT_DOUBLE_EQ(below.angular.value, 1.0);
    EXPECT_EQ(below.angular.source, VelocityLimitSource::Configured);
    EXPECT_FALSE(below.angular.configuredAboveAdvertised);

    const auto equal = resolveVelocityLimits(0.1, 5.0, kBenchRobot);
    EXPECT_EQ(equal.angular.source, VelocityLimitSource::Configured);
    EXPECT_FALSE(equal.angular.configuredAboveAdvertised);
}

TEST(VelocityLimitsTest, AxesResolveIndependently)
{
    const auto resolved = resolveVelocityLimits(0.05, std::nullopt, kBenchRobot);
    EXPECT_EQ(resolved.linear.source, VelocityLimitSource::Configured);
    EXPECT_EQ(resolved.angular.source, VelocityLimitSource::Advertised);
    EXPECT_DOUBLE_EQ(resolved.limits().maximumLinearMetersPerSecond, 0.05);
    EXPECT_DOUBLE_EQ(resolved.limits().maximumAngularRadiansPerSecond, 5.0);
}

TEST(VelocityLimitsTest, WithoutARobotConfiguredOrFallbackLimitsApply)
{
    const auto configured = resolveVelocityLimits(0.2, 3.0, std::nullopt);
    EXPECT_DOUBLE_EQ(configured.linear.value, 0.2);
    EXPECT_DOUBLE_EQ(configured.angular.value, 3.0);
    EXPECT_EQ(configured.angular.source, VelocityLimitSource::Configured);

    const auto fallback = resolveVelocityLimits(std::nullopt, std::nullopt, std::nullopt);
    EXPECT_DOUBLE_EQ(fallback.linear.value, kFallbackMaximumLinearMetersPerSecond);
    EXPECT_DOUBLE_EQ(fallback.angular.value, kFallbackMaximumAngularRadiansPerSecond);
    EXPECT_EQ(fallback.linear.source, VelocityLimitSource::Fallback);
    EXPECT_EQ(fallback.angular.source, VelocityLimitSource::Fallback);
}

TEST(VelocityLimitsTest, RejectsNonFiniteOrNonPositiveLimits)
{
    constexpr auto nan = std::numeric_limits<double>::quiet_NaN();
    constexpr auto inf = std::numeric_limits<double>::infinity();
    for (const double bad : {0.0, -1.0, nan, inf}) {
        EXPECT_THROW((void)resolveVelocityLimits(bad, std::nullopt, std::nullopt), std::invalid_argument) << bad;
        EXPECT_THROW((void)resolveVelocityLimits(std::nullopt, bad, std::nullopt), std::invalid_argument) << bad;
        EXPECT_THROW((void)resolveVelocityLimits(std::nullopt, std::nullopt, RobotMotionLimits{bad, 1.0, 200ms}),
                     std::invalid_argument) << bad;
        EXPECT_THROW((void)resolveVelocityLimits(std::nullopt, std::nullopt, RobotMotionLimits{0.1, bad, 200ms}),
                     std::invalid_argument) << bad;
    }
}

TEST(VelocityLimitsTest, NamesEverySource)
{
    EXPECT_STREQ(velocityLimitSourceName(VelocityLimitSource::Configured), "configured");
    EXPECT_STREQ(velocityLimitSourceName(VelocityLimitSource::Advertised), "robot-advertised");
    EXPECT_STREQ(velocityLimitSourceName(VelocityLimitSource::Fallback), "built-in fallback");
}
} // namespace
