#include "common/Angle.hpp"
#include "control/DifferentialDrive.hpp"
#include "control/PathTrackingController.hpp"

#include <algorithm>
#include <array>
#include <iomanip>
#include <limits>
#include <charconv>
#include <chrono>
#include <cmath>
#include <iostream>
#include <random>
#include <utility>
#include <string_view>
#include <vector>

namespace {
using namespace micro_robot;
using namespace std::chrono_literals;

constexpr auto period = 20ms;
constexpr auto timeLimit = 120s;
constexpr double laneWidthMeters = 1.5;
constexpr double firstWaypointXMeters = .1;
constexpr double waypointSpacingMeters = .18;
constexpr double startingXMeters = .05;
constexpr double maximumTrackingErrorMeters = .025;
constexpr double radiusMismatchFraction = .05;
constexpr double tickNoiseFraction = .10;
constexpr unsigned firstSeed = 2026;
constexpr GoalPointControllerConfig tuning{
    .positionGainPerSecond = 1., .bearingGainPerSecond = 3., .finalHeadingGainPerSecond = 2.,
    .maximumLinearMetersPerSecond = .25, .maximumAngularRadiansPerSecond = 1.5,
    .positionTolerance = Meters{.005}, .headingTolerance = Radians{.01},
    .turnInPlaceAngle = Radians{1.}, .alignFinalHeading = false, .positionExitTolerance = Meters{.01}};

// Eight waypoints per lane. Coordinates are metres relative to its lower edge.
constexpr double routeHeights[][8] = {
    {.20, .20, .48, .32, .61, .38, .52, .30},
    {.63, .40, .40, .16, .43, .28, .58, .58},
    {.32, .55, .28, .52, .24, .47, .20, .43},
    {.72, .72, .42, .42, .65, .34, .34, .54},
    {.18, .38, .62, .43, .43, .68, .47, .24},
};
constexpr DifferentialDriveGeometry geometry{Meters{.012}, Meters{.055}};

using Route = std::array<WorldPoint2D, std::size(routeHeights[0])>;

// Distance to the original polyline, measured independently of tracker progress.
double trackingError(const Pose2D& pose, const Route& path)
{
    double nearest = std::numeric_limits<double>::infinity();
    for (std::size_t k = 1; k < path.size(); ++k) {
        const auto& start = path[k - 1];
        const double dx = path[k].x.value - start.x.value;
        const double dy = path[k].y.value - start.y.value;
        const double x = pose.x.value - start.x.value;
        const double y = pose.y.value - start.y.value;
        const double fraction = std::clamp((x * dx + y * dy) / (dx * dx + dy * dy), 0., 1.);
        nearest = std::min(nearest, std::hypot(x - fraction * dx, y - fraction * dy));
    }
    return nearest;
}

double wheelGain(std::mt19937& noise, double spread)
{
    const double unit = static_cast<double>(noise()) / std::mt19937::max();
    return 1. + spread * (2. * unit - 1.);
}

bool failed(RobotId id, std::chrono::milliseconds elapsed, std::string_view reason)
{
    std::cerr << "Robot " << id.value() << " at " << elapsed.count() << " ms: " << reason << '\n';
    return false;
}

struct Robot {
    RobotState state;
    std::mt19937 wheelNoise;
    Route path;
    double leftRadiusGain;
    double rightRadiusGain;
    PathTrackingController controller{tuning};
};

bool run(unsigned count)
{
    std::vector<Robot> robots;
    const WorkspaceBounds bounds{Meters{laneWidthMeters}, Meters{static_cast<double>(count)}};
    for (unsigned i = 0; i < count; ++i) {
        const auto& heights = routeHeights[i % std::size(routeHeights)];
        Route path{};
        for (std::size_t k = 0; k < path.size(); ++k) {
            path[k] = {Meters{firstWaypointXMeters + waypointSpacingMeters * k}, Meters{i + heights[k]}};
        }
        std::mt19937 noise{firstSeed + i};
        const double leftRadiusGain = wheelGain(noise, radiusMismatchFraction);
        const double rightRadiusGain = wheelGain(noise, radiusMismatchFraction);
        Robot robot{{RobotId{i + 1}, Timestamp{}, Pose2D{Meters{startingXMeters}, path.front().y, Radians{}},
            Timestamp{}, {}}, noise, path, leftRadiusGain, rightRadiusGain};
        if (!robot.controller.setPath(path, bounds)) return failed(robot.state.id, 0ms, "invalid route");
        robots.push_back(std::move(robot));
    }

    std::cout << std::setprecision(12) << "time_ms,robot_id,x_m,y_m,heading_rad,linear_m_s,angular_rad_s,arrived\n";
    for (auto elapsed = 0ms; elapsed <= timeLimit; elapsed += period) {
        const Timestamp now{elapsed};
        bool allArrived = true;
        for (auto& [state, wheelNoise, path, leftRadiusGain, rightRadiusGain, controller] : robots) {
            state.poseUpdatedAt = now;
            const auto command = controller.calculate({state, {TrackingStatus::Fresh, Duration{}, {}},
                controller.destination(), now});
            if (!command) return failed(state.id, elapsed, "controller produced no command");
            if (controller.stalled()) return failed(state.id, elapsed, "controller stalled");
            auto& pose = *state.pose;
            std::cout << elapsed.count() << ',' << state.id.value() << ',' << pose.x.value << ','
                      << pose.y.value << ',' << pose.heading.value << ',' << command->linearMetersPerSecond
                      << ',' << command->angularRadiansPerSecond << ',' << controller.arrived() << '\n';
            // The approach starts 50 mm outside the route. From its first x coordinate
            // onward the robot must track the sketch, including every bend.
            if (pose.x.value >= path.front().x.value && trackingError(pose, path) > maximumTrackingErrorMeters)
                return failed(state.id, elapsed, "cross-track error exceeds 25 mm");
            if (controller.arrived()) {
                const auto goal = path.back();
                if (std::hypot(pose.x.value - goal.x.value, pose.y.value - goal.y.value) > tuning.positionTolerance.value
                    || command->linearMetersPerSecond != 0. || command->angularRadiansPerSecond != 0.)
                    return failed(state.id, elapsed, "arrival outside endpoint tolerance or nonzero command");
                continue;
            }
            allArrived = false;
            auto wheels = toWheelAngularVelocity(*command, geometry);
            if (!wheels) return failed(state.id, elapsed, "invalid wheel command");
            wheels->leftRadiansPerSecond *= leftRadiusGain * wheelGain(wheelNoise, tickNoiseFraction);
            wheels->rightRadiansPerSecond *= rightRadiusGain * wheelGain(wheelNoise, tickNoiseFraction);
            const auto velocity = toBodyVelocity(*wheels, geometry);
            if (!velocity) return failed(state.id, elapsed, "invalid body velocity");
            const auto rate = unicycleDerivative(pose, *velocity);
            if (!rate) return failed(state.id, elapsed, "invalid pose derivative");
            constexpr double dt = std::chrono::duration<double>(period).count();
            pose.x.value += rate->xMetersPerSecond * dt;
            pose.y.value += rate->yMetersPerSecond * dt;
            pose.heading = normalizeAngle(Radians{pose.heading.value + rate->headingRadiansPerSecond * dt});
        }
        if (allArrived) return true;
    }
    for (const auto& robot : robots)
        if (!robot.controller.arrived()) failed(robot.state.id, timeLimit, "arrival timeout");
    return false;
}
} // namespace

int main(int argc, char** argv)
{
    unsigned count = 1;
    if (argc != 1) {
        if (argc != 3 || std::string_view{argv[1]} != "--robots") {
            std::cerr << "Usage: path_simulation [--robots 1..256]\n";
            return 2;
        }
        const std::string_view value{argv[2]};
        const auto end = value.data() + value.size();
        const auto parsed = std::from_chars(value.data(), end, count);
        if (parsed.ec != std::errc{} || parsed.ptr != end || count == 0 || count > 256) {
            std::cerr << "Robot count must be an integer from 1 to 256.\n";
            return 2;
        }
    }
    return run(count) ? 0 : 1;
}
