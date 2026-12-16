// Goal-point control against a body-level model of the robot 9 bench plant, as
// measured from the 2026-12-16 control-run traces (control-runs/*-robot-9-*.jsonl):
// - about 0.2 s from a submitted command to wheel motion (BLE, firmware ramp, motor);
// - the robot moves about 2.4x the commanded forward speed and turns about 1.8x the
//   commanded rate while rolling;
// - in-place turns have static friction: from rest, 1.5-2 rad/s requests moved the
//   robot in 1-2% of samples, while an already turning robot kept turning at 1.5 rad/s
//   (about 0.7 rad/s) and reached 7-10 rad/s at 3-5 rad/s requests.
// The model is a fit to those observations, not a physical identification.
#include "control/GoalPointController.hpp"
#include "control/ControlLoop.hpp"
#include "common/Angle.hpp"
#include "infrastructure/configuration/ApplicationConfig.hpp"
#include "simulation/SimulationTransport.hpp"
#include "tracking/RobotTracker.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <deque>
#include <numbers>
#include <random>
#include <array>
#include <cstdio>
#include <cstdlib>

namespace {
using namespace micro_robot;
using namespace std::chrono_literals;
constexpr double pi = std::numbers::pi;
Pose2D pose(double x, double y, double heading) { return {Meters{x}, Meters{y}, Radians{heading}}; }

struct PlantModel {
    Duration actuationDelay{200ms};
    double rollingLinearGain{2.4};
    double rollingTurnGain{1.8};
    double rollingThreshold{.02};      // |v| request that rolls the robot.
    double turnBreakaway{2.5};         // In-place request that starts a turn from rest.
    double turnSustain{1.3};           // In-place request below which a turn stops.
    double turnSlope{2.7};             // Turn rate per rad/s above the sustain level.
    double minimumMovingTurn{.6};
    double timeConstantSeconds{.06};
    double stopTimeConstantSeconds{.025}; // Friction stops the robot quickly without drive.
    double markerForwardOffset{};      // Unmodelled tag offset from the turning centre,
    double markerLeftOffset{};         // in the body frame.
};

class Robot9Plant {
public:
    Robot9Plant(Pose2D start, PlantModel model) : body_(start), model_(model) {}

    void submit(const RobotCommand& command) { pending_.push_back(command); }

    void step(Timestamp now, double dt)
    {
        while (!pending_.empty() && pending_.front().issuedAt + model_.actuationDelay <= now) {
            active_ = pending_.front();
            pending_.pop_front();
        }
        VelocityCommand request{};
        if (active_ && now < active_->issuedAt + model_.actuationDelay + active_->validFor)
            if (const auto* velocity = std::get_if<VelocityCommand>(&active_->payload)) request = *velocity;
        double linear = 0., angular = 0.;
        if (std::abs(request.linearMetersPerSecond) >= model_.rollingThreshold) {
            linear = model_.rollingLinearGain * request.linearMetersPerSecond;
            angular = model_.rollingTurnGain * request.angularRadiansPerSecond;
        } else if (request.angularRadiansPerSecond != 0.) {
            const double magnitude = std::abs(request.angularRadiansPerSecond);
            if (magnitude >= (moving_ ? model_.turnSustain : model_.turnBreakaway))
                angular = std::copysign(std::max(model_.minimumMovingTurn,
                    model_.turnSlope * (magnitude - model_.turnSustain)), request.angularRadiansPerSecond);
        }
        const auto blend = [&](double target, double current) {
            const double tau = target == 0. ? model_.stopTimeConstantSeconds : model_.timeConstantSeconds;
            return current - std::expm1(-dt / tau) * (target - current);
        };
        linear_ = blend(linear, linear_);
        angular_ = blend(angular, angular_);
        if (linear == 0. && std::abs(linear_) < .002) linear_ = 0.;
        if (angular == 0. && std::abs(angular_) < .05) angular_ = 0.;
        moving_ = linear_ != 0. || angular_ != 0.;
        const double middle = body_.heading.value + angular_ * dt / 2.;
        body_.x.value += linear_ * dt * std::cos(middle);
        body_.y.value += linear_ * dt * std::sin(middle);
        body_.heading = normalizeAngle(Radians{body_.heading.value + angular_ * dt});
        rotation_ += std::abs(angular_) * dt;
    }

    [[nodiscard]] Pose2D marker() const
    {
        const double c = std::cos(body_.heading.value), s = std::sin(body_.heading.value);
        const double forward = model_.markerForwardOffset, left = model_.markerLeftOffset;
        return pose(body_.x.value + c * forward - s * left, body_.y.value + s * forward + c * left, body_.heading.value);
    }
    [[nodiscard]] double totalRotation() const { return rotation_; }

private:
    Pose2D body_;
    PlantModel model_;
    std::deque<RobotCommand> pending_;
    std::optional<RobotCommand> active_;
    double linear_{}, angular_{};
    bool moving_{};
    double rotation_{};
};

// The operator's retuned bench settings from runs 24-27.
GoalPointControllerConfig retunedBench()
{
    return {1.0, 1.1, 2.0, .10, 5.0, Meters{.01}, Radians{.03}, Radians{pi / 3.}, true, Meters{.02},
            BenchMotionTuning{.06, 1.5}, Meters{}, VisualControlConfig{}.actuationLagSeconds};
}

struct Outcome {
    bool arrived{};
    double seconds{};
    double distance{};
    double headingError{};
    double rotation{};
};

Outcome drive(Pose2D start, Pose2D target, GoalPointControllerConfig config, PlantModel model = {},
              Duration limit = 30s)
{
    const RobotId id{9};
    Timestamp now{1s};
    WorldModel world;
    world.setWorkspaceFrame({Meters{2}, Meters{2}}, "robot-9-plant");
    SimulationTransport transport;
    RobotManager robots{transport, world};
    RobotTracker tracker{world, {250ms, 1s}};
    EXPECT_TRUE(robots.addRobot(id, Timestamp{}));
    EXPECT_TRUE(robots.connect(id));
    transport.advanceTo(now);
    Robot9Plant plant{start, model};
    std::mt19937 noise{7};
    std::uniform_real_distribution<double> position(-.001, .001), heading(-.008, .008);
    struct Capture { Timestamp at; Pose2D pose; };
    std::deque<Capture> captures;
    const auto capture = [&] {
        const auto marker = plant.marker();
        captures.push_back({now, pose(marker.x.value + position(noise), marker.y.value + position(noise),
                                      marker.heading.value + heading(noise))});
    };
    capture();
    EXPECT_EQ(tracker.observe(id, captures.front().pose, now, now), TrackerUpdate::Applied);
    captures.clear();
    GoalPointController controller{config};
    ControlLoop loop{id, world, robots, controller,
        {50ms, 250ms, 250ms, config.maximumLinearMetersPerSecond, config.maximumAngularRadiansPerSecond},
        [&] { return now; }};
    EXPECT_TRUE(loop.setTarget(target, VelocityShaping::PolicyManaged));
    EXPECT_TRUE(loop.start());
    const Timestamp begin = now;
    Duration nextCapture = 33ms;
    Outcome outcome;
    for (auto elapsed = 0ms; elapsed < limit; elapsed += 5ms) {
        now = begin + elapsed;
        if (elapsed >= nextCapture) { capture(); nextCapture += 33ms; }
        while (!captures.empty() && captures.front().at + 30ms <= now) {
            EXPECT_EQ(tracker.observe(id, captures.front().pose, captures.front().at, now), TrackerUpdate::Applied);
            captures.pop_front();
        }
        if (loop.poll()) {
            const auto cycle = *loop.lastCycle();
            if (cycle.result != ControlCycleResult::Submitted) {
                ADD_FAILURE() << "control inhibited at " << std::chrono::duration<double>(elapsed).count() << " s";
                break;
            }
            transport.advanceTo(now);
            plant.submit(*transport.lastSentCommand(id));
            if (controller.controlState() == GoalControlState::Arrived) {
                outcome.arrived = true;
                outcome.seconds = std::chrono::duration<double>(elapsed).count();
                loop.stop();
                break;
            }
        }
        plant.step(now, .005);
    }
    const auto marker = plant.marker();
    outcome.distance = std::hypot(marker.x.value - target.x.value, marker.y.value - target.y.value);
    outcome.headingError = std::abs(normalizeAngle(Radians{target.heading.value - marker.heading.value}).value);
    outcome.rotation = plant.totalRotation();
    return outcome;
}

// Target placed at the given distance and bearing from the start pose.
Pose2D targetFrom(Pose2D start, double distance, double bearing, double heading)
{
    const double direction = start.heading.value + bearing;
    return pose(start.x.value + distance * std::cos(direction), start.y.value + distance * std::sin(direction), heading);
}

struct PlantScenario {
    const char* name;
    Pose2D start;
    double distance, bearing, targetHeading;
    double markerOffset{}; // Tracked point ahead of the turning centre.
};
void PrintTo(const PlantScenario& scenario, std::ostream* os) { *os << scenario.name; }

class GoalPointRobotPlantTest : public testing::TestWithParam<PlantScenario> {};

// With the operator's 0.03 rad heading tolerance the robot must reach the goal
// without stalling or spinning. Confirming arrival is not required: the modelled
// plant's smallest in-place turn from rest (a one-period pulse just above
// breakaway, about 0.1-0.15 rad) is coarser than that band.
TEST_P(GoalPointRobotPlantTest, ReachesGoalWithoutStallingOrSpinning)
{
    const auto scenario = GetParam();
    const auto target = targetFrom(scenario.start, scenario.distance, scenario.bearing, scenario.targetHeading);
    PlantModel model;
    model.markerForwardOffset = scenario.markerOffset;
    const auto outcome = drive(scenario.start, target, retunedBench(), model);
    const double needed = std::abs(scenario.bearing) + std::abs(scenario.targetHeading - scenario.start.heading.value);
    EXPECT_LE(outcome.distance, retunedBench().positionTolerance.value) << "final distance " << outcome.distance * 1000. << " mm";
    EXPECT_LE(outcome.headingError, .1) << "heading error " << outcome.headingError << " rad";
    // A goal needs at most the bearing turn and the final heading turn; allow one
    // extra revolution of corrections before calling it spinning.
    EXPECT_LE(outcome.rotation, needed + 2. * pi) << "rotated " << outcome.rotation << " rad";
}

// A heading tolerance the plant's smallest turn can meet: arrival is confirmed.
TEST_P(GoalPointRobotPlantTest, ConfirmsArrivalWithAnAchievableHeadingTolerance)
{
    const auto scenario = GetParam();
    const auto target = targetFrom(scenario.start, scenario.distance, scenario.bearing, scenario.targetHeading);
    auto config = retunedBench();
    config.headingTolerance = Radians{.08};
    PlantModel model;
    model.markerForwardOffset = scenario.markerOffset;
    const auto outcome = drive(scenario.start, target, config, model);
    EXPECT_TRUE(outcome.arrived) << "final distance " << outcome.distance * 1000. << " mm, heading error "
                                 << outcome.headingError << " rad";
    EXPECT_LE(outcome.distance, config.positionTolerance.value);
    EXPECT_LE(outcome.headingError, config.headingTolerance.value);
}

// Arrival holds the tracked point itself within the position tolerance. With the
// tracked point 25 mm from the turning centre and a loose heading tolerance, the
// turning centre can be in place while the tracked point, swung by the remaining
// heading error, is not.
TEST_P(GoalPointRobotPlantTest, ConfirmsArrivalAtTheTrackedPointFarFromTheTurningCentre)
{
    const auto scenario = GetParam();
    const auto target = targetFrom(scenario.start, scenario.distance, scenario.bearing, scenario.targetHeading);
    auto config = retunedBench();
    config.headingTolerance = Radians{.5};
    PlantModel model;
    model.markerForwardOffset = .025;
    const auto outcome = drive(scenario.start, target, config, model);
    EXPECT_TRUE(outcome.arrived) << "final distance " << outcome.distance * 1000. << " mm, heading error "
                                 << outcome.headingError << " rad";
    EXPECT_LE(outcome.distance, config.positionTolerance.value) << "final distance " << outcome.distance * 1000. << " mm";
    EXPECT_LE(outcome.headingError, config.headingTolerance.value);
}

INSTANTIATE_TEST_SUITE_P(Robot9Bench, GoalPointRobotPlantTest, testing::Values(
    // Run 1: aligned start 169 mm away.
    PlantScenario{"run1_aligned_start", pose(.169, .246, .009), .169, .047, 0.},
    // Run 15: target directly behind 475 mm away; stalled turning in place.
    PlantScenario{"run15_target_behind", pose(.3, .3, -.52), .475, 3.11, 0.},
    // Run 14: overshot to 28 mm with the target behind; stalled turning in place.
    PlantScenario{"run14_overshot_behind", pose(.3, .3, -.51), .028, -3.09, 0.},
    // Run 21: 26 mm off with the target behind-left; stalled turning in place.
    PlantScenario{"run21_near_behind_left", pose(.3, .3, -2.49), .026, 2.0, 0.},
    // Run 27: 48 mm off to the side; stalled turning in place.
    PlantScenario{"run27_near_side", pose(.3, .3, -1.65), .048, -1.35, 0.},
    // Target to the left, 250 mm away.
    PlantScenario{"side_start", pose(.3, .3, 0.), .25, 1.4, 0.},
    // The same goals with the tracked point 14 mm ahead of the turning centre,
    // the radius robot 9's tracked point circled during in-place turns.
    PlantScenario{"run1_aligned_start_offset", pose(.169, .246, .009), .169, .047, 0., .014},
    PlantScenario{"run15_target_behind_offset", pose(.3, .3, -.52), .475, 3.11, 0., .014},
    PlantScenario{"run14_overshot_behind_offset", pose(.3, .3, -.51), .028, -3.09, 0., .014},
    PlantScenario{"side_start_offset", pose(.3, .3, 0.), .25, 1.4, 0., .014},
    PlantScenario{"final_turn_half_revolution_offset", pose(.3, .3, 0.), .1, 0., pi, .014}
), [](const auto& info) { return std::string{info.param.name}; });

// Randomized sweep across starts, goals and plant uncertainty, half of the trials
// with the tracked point 14 mm from the turning centre in a random direction (the
// radius robot 9's tracked point circled during in-place turns). Disabled by default: run with
// --gtest_also_run_disabled_tests. PLANT_SWEEP_HEADING_TOLERANCE overrides the
// heading tolerance, PLANT_SWEEP_DETAIL prints every trial and PLANT_SWEEP_TRIAL
// runs a single trial.
TEST(GoalPointRobotPlantSweep, DISABLED_RandomGoalsAcrossPlantUncertainty)
{
    std::mt19937 random{2026};
    std::uniform_real_distribution<double> unit(0., 1.);
    const auto between = [&](double a, double b) { return a + (b - a) * unit(random); };
    struct Summary { int arrived{}, spinning{}, total{}; double seconds{}, worstDistance{}, worstHeading{}; };
    std::array<Summary, 2> summaries; // Tracked point at the turning centre, then offset.
    for (int trial = 0; trial < 200; ++trial) {
        PlantModel model;
        model.actuationDelay = std::chrono::milliseconds{static_cast<int>(between(150., 300.))};
        model.rollingLinearGain = between(1.8, 3.);
        model.rollingTurnGain = between(1.3, 2.4);
        model.turnBreakaway = between(2.0, 3.2);
        model.turnSustain = between(1.0, 1.45);
        const double offsetDirection = between(-pi, pi);
        model.markerForwardOffset = trial % 2 ? .014 * std::cos(offsetDirection) : 0.;
        model.markerLeftOffset = trial % 2 ? .014 * std::sin(offsetDirection) : 0.;
        const auto start = pose(between(.2, .6), between(.2, .6), between(-pi, pi));
        const auto target = targetFrom(start, between(.01, .4), between(-pi, pi), between(-pi, pi));
        if (const char* only = std::getenv("PLANT_SWEEP_TRIAL"); only && std::atoi(only) != trial) continue;
        auto config = retunedBench();
        if (const char* tolerance = std::getenv("PLANT_SWEEP_HEADING_TOLERANCE")) config.headingTolerance = Radians{std::atof(tolerance)};
        const auto outcome = drive(start, target, config, model, 40s);
        auto& summary = summaries[trial % 2];
        ++summary.total;
        if (outcome.arrived) { ++summary.arrived; summary.seconds += outcome.seconds; }
        const double needed = std::abs(normalizeAngle(Radians{std::atan2(target.y.value - start.y.value,
            target.x.value - start.x.value) - start.heading.value}).value) + pi;
        if (outcome.rotation > needed + 2. * pi) ++summary.spinning;
        if (std::getenv("PLANT_SWEEP_DETAIL"))
            std::printf("trial %3d arrived=%d t=%5.1f d=%6.1fmm herr=%.3f rot=%5.1f need=%4.1f delay=%3lld lin=%.2f turn=%.2f brk=%.2f sus=%.2f off=%.3f dist0=%.3f\n",
                trial, outcome.arrived, outcome.seconds, outcome.distance * 1000., outcome.headingError, outcome.rotation, needed,
                static_cast<long long>(std::chrono::duration_cast<std::chrono::milliseconds>(model.actuationDelay).count()),
                model.rollingLinearGain, model.rollingTurnGain, model.turnBreakaway, model.turnSustain, model.markerForwardOffset,
                std::hypot(target.x.value - start.x.value, target.y.value - start.y.value));
        if (outcome.arrived) {
            summary.worstDistance = std::max(summary.worstDistance, outcome.distance);
            summary.worstHeading = std::max(summary.worstHeading, outcome.headingError);
        }
    }
    for (std::size_t i = 0; i < summaries.size(); ++i) {
        const auto& summary = summaries[i];
        std::printf("sweep (%s): arrived %d/%d, mean arrival %.1f s, spinning %d, worst arrived distance %.1f mm, heading %.3f rad\n",
            i == 0 ? "tracked point at turning centre" : "tracked point 14 mm off centre",
            summary.arrived, summary.total, summary.arrived ? summary.seconds / summary.arrived : 0., summary.spinning,
            summary.worstDistance * 1000., summary.worstHeading);
    }
}

} // namespace
