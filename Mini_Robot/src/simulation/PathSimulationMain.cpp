#include "common/Angle.hpp"
#include "control/DifferentialDrive.hpp"
#include "control/PathTrackingController.hpp"

#include <array>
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
const GoalPointControllerConfig tuning{1., 3., 2., .25, 1.5, Meters{.005},
    Radians{.01}, Radians{1.}, false, Meters{.01}};

// Eight waypoints per lane. Coordinates are metres relative to its lower edge.
constexpr double routeHeights[][8] = {
    {.20, .20, .48, .32, .61, .38, .52, .30},
    {.63, .40, .40, .16, .43, .28, .58, .58},
    {.32, .55, .28, .52, .24, .47, .20, .43},
    {.72, .72, .42, .42, .65, .34, .34, .54},
    {.18, .38, .62, .43, .43, .68, .47, .24},
};
constexpr DifferentialDriveGeometry geometry{Meters{.012}, Meters{.055}};

struct Robot {
    RobotState state;
    std::mt19937 wheelNoise;
    PathTrackingController controller{tuning};
};

bool run(unsigned count)
{
    std::vector<Robot> robots;
    const WorkspaceBounds bounds{Meters{1.5}, Meters{static_cast<double>(count)}};
    for (unsigned i = 0; i < count; ++i) {
        const auto& heights = routeHeights[i % std::size(routeHeights)];
        std::array<WorldPoint2D, std::size(routeHeights[0])> path{};
        for (std::size_t k = 0; k < path.size(); ++k) {
            path[k] = {Meters{.1 + .18 * k}, Meters{i + heights[k]}};
        }
        Robot robot{{RobotId{i + 1}, Timestamp{}, Pose2D{Meters{.05}, path.front().y, Radians{}},
            Timestamp{}, {}}, std::mt19937{2026u + i}};
        if (!robot.controller.setPath(path, bounds)) return false;
        robots.push_back(std::move(robot));
    }

    std::cout << "time_ms,robot_id,x_m,y_m,heading_rad,linear_m_s,angular_rad_s,arrived\n";
    for (auto elapsed = 0ms; elapsed <= 120s; elapsed += period) {
        const Timestamp now{elapsed};
        bool allArrived = true;
        for (auto& [state, wheelNoise, controller] : robots) {
            state.poseUpdatedAt = now;
            const auto command = controller.calculate({state, {TrackingStatus::Fresh, Duration{}, {}},
                controller.destination(), now});
            if (!command || controller.stalled()) return false;
            auto& pose = *state.pose;
            std::cout << elapsed.count() << ',' << state.id.value() << ',' << pose.x.value << ','
                      << pose.y.value << ',' << pose.heading.value << ',' << command->linearMetersPerSecond
                      << ',' << command->angularRadiansPerSecond << ',' << controller.arrived() << '\n';
            if (controller.arrived()) {
                const auto goal = controller.destination();
                if (std::hypot(pose.x.value - goal.x.value, pose.y.value - goal.y.value) > tuning.positionTolerance.value
                    || command->linearMetersPerSecond != 0. || command->angularRadiansPerSecond != 0.) return false;
                continue;
            }
            allArrived = false;
            auto wheels = toWheelAngularVelocity(*command, geometry);
            if (!wheels) return false;
            std::uniform_real_distribution<double> gain{.90, 1.10};
            wheels->leftRadiansPerSecond *= gain(wheelNoise);
            wheels->rightRadiansPerSecond *= gain(wheelNoise);
            const auto velocity = toBodyVelocity(*wheels, geometry);
            if (!velocity) return false;
            const auto rate = unicycleDerivative(pose, *velocity);
            if (!rate) return false;
            constexpr double dt = std::chrono::duration<double>(period).count();
            pose.x.value += rate->xMetersPerSecond * dt;
            pose.y.value += rate->yMetersPerSecond * dt;
            pose.heading = normalizeAngle(Radians{pose.heading.value + rate->headingRadiansPerSecond * dt});
        }
        if (allArrived) return true;
    }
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
    if (run(count)) return 0;
    std::cerr << "Path simulation failed to reach all destinations at rest.\n";
    return 1;
}
