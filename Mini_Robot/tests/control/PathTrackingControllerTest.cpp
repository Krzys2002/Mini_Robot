#include "common/Angle.hpp"
#include "control/ControlLoop.hpp"
#include "control/DifferentialDrive.hpp"
#include "control/PathTrackingController.hpp"
#include "simulation/SimulationTransport.hpp"
#include "tracking/RobotTracker.hpp"

#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace {
using namespace micro_robot;
using namespace std::chrono_literals;

const GoalPointControllerConfig config{1.0, 3.0, 2.0, .25, 1.5, Meters{.005}, Radians{.01},
    Radians{std::numbers::pi / 3.0}, true, Meters{.01}};
const WorkspaceBounds bounds{Meters{2}, Meters{2}};

WorldPoint2D point(double x, double y) { return {Meters{x}, Meters{y}}; }

TEST(PathTrackingControllerTest, BenchApproachUsesForwardMinimumAndHandsOffToCurvaturePreservingPursuit)
{
    auto bench = config;
    bench.bench = {.08, 1.};
    PathTrackingController path{bench};
    ASSERT_TRUE(path.setPath(std::array{point(.25, .25), point(.55, .28)}, bounds));
    ControlInput input{{RobotId{1}, Timestamp{}, Pose2D{Meters{.215}, Meters{.25}, Radians{}}, Timestamp{1s}, {}},
        {TrackingStatus::Fresh, Duration::zero(), {}}, path.destination(), Timestamp{1s}};
    const auto approach = path.calculate(input);
    ASSERT_TRUE(approach);
    EXPECT_TRUE(path.approachingStart());
    EXPECT_DOUBLE_EQ(approach->linearMetersPerSecond, .08);

    input.cycleAt += 50ms;
    input.robot.poseUpdatedAt = input.cycleAt;
    input.robot.pose->x = Meters{.24};
    const auto pursuit = path.calculate(input);
    ASSERT_TRUE(pursuit && path.aimPoint());
    EXPECT_FALSE(path.approachingStart());
    const double dx = path.aimPoint()->x.value - input.robot.pose->x.value;
    const double dy = path.aimPoint()->y.value - input.robot.pose->y.value;
    EXPECT_DOUBLE_EQ(pursuit->linearMetersPerSecond, .08);
    EXPECT_NEAR(pursuit->angularRadiansPerSecond / pursuit->linearMetersPerSecond,
                2. * dy / (dx * dx + dy * dy), 1e-12);
}

TEST(PathTrackingControllerTest, BenchWaypointTurnsUntilItCanSettleForAForwardPulse)
{
    auto bench = config;
    bench.maximumAngularRadiansPerSecond = 5.;
    bench.bench = {.10, 2.5};
    PathTrackingController path{bench};
    ASSERT_TRUE(path.setPath(std::array{point(.25, .25), point(.55, .25)}, bounds));
    ControlInput input{{RobotId{1}, Timestamp{}, Pose2D{Meters{.225}, Meters{.25}, Radians{-.6}}, Timestamp{1s}, {}},
        {TrackingStatus::Fresh, Duration::zero(), {}}, path.destination(), Timestamp{1s}};

    const auto turn = path.calculate(input);
    ASSERT_TRUE(turn);
    EXPECT_DOUBLE_EQ(turn->linearMetersPerSecond, 0.);
    EXPECT_DOUBLE_EQ(turn->angularRadiansPerSecond, 2.5);
    EXPECT_FALSE(path.commandIsPulse());

    input.robot.pose->heading = Radians{0.};
    input.cycleAt = Timestamp{1050ms};
    input.robot.poseUpdatedAt = input.cycleAt;
    const auto stop = path.calculate(input);
    ASSERT_TRUE(stop);
    EXPECT_DOUBLE_EQ(stop->linearMetersPerSecond, 0.);
    EXPECT_DOUBLE_EQ(stop->angularRadiansPerSecond, 0.);

    input.cycleAt = Timestamp{1250ms};
    input.robot.poseUpdatedAt = Timestamp{1200ms};
    const auto hold = path.calculate(input);
    ASSERT_TRUE(hold);
    EXPECT_DOUBLE_EQ(hold->linearMetersPerSecond, 0.);

    input.robot.poseUpdatedAt = Timestamp{1220ms};
    const auto advance = path.calculate(input);
    ASSERT_TRUE(advance);
    EXPECT_DOUBLE_EQ(advance->linearMetersPerSecond, .10);
    EXPECT_TRUE(path.commandIsPulse());
}

TEST(PathTrackingControllerTest, RejectsInvalidGeometryAndDoesNotSkipAShortLoop)
{
    PathTrackingController path{config};
    EXPECT_FALSE(path.setPath(std::array{point(.4, .4), point(.4, .4)}, bounds));
    EXPECT_FALSE(path.setPath(std::array{point(.4, .4), point(-.1, .4)}, bounds));
    const std::array loop{point(.4, .4), point(.415, .4), point(.415, .412), point(.4, .412), point(.4, .4)};
    ASSERT_TRUE(path.setPath(loop, bounds));
    ControlInput input{{RobotId{1}, Timestamp{}, Pose2D{Meters{.4}, Meters{.4}, Radians{0}}, Timestamp{}, {}},
        {TrackingStatus::Fresh, Duration::zero(), {}}, path.destination(), Timestamp{}};
    const auto command = path.calculate(input);
    ASSERT_TRUE(command);
    EXPECT_FALSE(path.arrived());
    EXPECT_GT(command->linearMetersPerSecond, 0.0);
    EXPECT_DOUBLE_EQ(command->angularRadiansPerSecond, 0.0);
    EXPECT_NEAR(path.aimPoint()->x.value, .4135, 1e-12);
}

TEST(PathTrackingControllerTest, RejectsSubToleranceDrawingsAndStopsWhenPoseMakesNoProgress)
{
    PathTrackingController path{config};
    EXPECT_FALSE(path.setPath(std::array{point(.4, .4), point(.403, .4)}, bounds));
    ASSERT_TRUE(path.setPath(std::array{point(.4, .4), point(.7, .4)}, bounds));
    ControlInput input{{RobotId{1}, Timestamp{}, Pose2D{Meters{.4}, Meters{.4}, Radians{}}, Timestamp{1s}, {}},
        {TrackingStatus::Fresh, Duration::zero(), {}}, path.destination(), Timestamp{1s}};
    ASSERT_GT(path.calculate(input).value().linearMetersPerSecond, 0.);
    input.cycleAt += PathTrackingController::NoProgressTimeout;
    input.robot.poseUpdatedAt = input.cycleAt;
    const auto command = path.calculate(input);
    ASSERT_TRUE(command);
    EXPECT_TRUE(path.stalled());
    EXPECT_FALSE(path.arrived());
    EXPECT_DOUBLE_EQ(command->linearMetersPerSecond, 0.);
    EXPECT_DOUBLE_EQ(command->angularRadiansPerSecond, 0.);
}

TEST(PathTrackingControllerTest, CoincidentLookaheadPursuesAnEarlierPointInTheLoop)
{
    PathTrackingController path{config};
    ASSERT_TRUE(path.setPath(std::array{point(0., .5), point(.03, .5), point(0., .5), point(.38, .5)}, bounds));
    ControlInput input{{RobotId{1}, Timestamp{}, Pose2D{Meters{0.}, Meters{.5}, Radians{}}, Timestamp{}, {}},
        {TrackingStatus::Fresh, Duration::zero(), {}}, path.destination(), Timestamp{}};
    const auto command = path.calculate(input);
    ASSERT_TRUE(command);
    ASSERT_TRUE(path.aimPoint());
    EXPECT_FALSE(path.arrived());
    EXPECT_GT(command->linearMetersPerSecond, 0.);
    EXPECT_DOUBLE_EQ(path.aimPoint()->x.value, .03);
}

TEST(PathTrackingControllerTest, BenchEndpointDoesNotPulseOnInToleranceJitter)
{
    auto bench = config;
    bench.bench = {.10, 1.};
    PathTrackingController path{bench};
    ASSERT_TRUE(path.setPath(std::array{point(.4, .4), point(.5, .4)}, bounds));
    ControlInput input{{RobotId{1}, Timestamp{}, Pose2D{Meters{.4}, Meters{.4}, Radians{}}, Timestamp{1s}, {}},
        {TrackingStatus::Fresh, Duration::zero(), {}}, path.destination(), Timestamp{1s}};
    ASSERT_TRUE(path.calculate(input));
    // The local projection window advances no more than one lookahead each cycle.
    const auto sample = [&](std::chrono::milliseconds at, double error) {
        input.cycleAt = Timestamp{at};
        input.robot.poseUpdatedAt = input.cycleAt;
        input.robot.pose->x = Meters{.5 - error};
        return path.calculate(input).value();
    };
    (void)sample(1050ms, .05);
    (void)sample(1100ms, .03);
    EXPECT_DOUBLE_EQ(sample(1150ms, .0039).linearMetersPerSecond, 0.);
    EXPECT_DOUBLE_EQ(sample(1470ms, .0039).linearMetersPerSecond, 0.);
    EXPECT_FALSE(path.arrived());
    EXPECT_DOUBLE_EQ(sample(1520ms, .0042).linearMetersPerSecond, 0.);
    EXPECT_FALSE(path.arrived());
    EXPECT_DOUBLE_EQ(sample(1570ms, .0039).linearMetersPerSecond, 0.);
    EXPECT_DOUBLE_EQ(sample(1620ms, .0039).linearMetersPerSecond, 0.);
    EXPECT_TRUE(path.arrived());
    EXPECT_FALSE(path.commandIsPulse());
}

// The point-goal bench adaptations (reverse approach, pose prediction, kicks, the
// in-place turn ceiling) are off for path following: an endpoint overshot by 3 cm
// is turned back to at the full requested rate, never reversed onto.
TEST(PathTrackingControllerTest, BenchEndpointOvershootTurnsBackWithoutReversing)
{
    auto bench = config;
    bench.positionTolerance = Meters{.01};
    bench.positionExitTolerance = Meters{.02};
    bench.maximumAngularRadiansPerSecond = 5.;
    bench.bench = {.06, 1.5};
    bench.actuationLagSeconds = .25;
    PathTrackingController path{bench};
    ASSERT_TRUE(path.setPath(std::array{point(.4, .4), point(.5, .4)}, bounds));
    ControlInput input{{RobotId{1}, Timestamp{}, Pose2D{Meters{.4}, Meters{.4}, Radians{}}, Timestamp{1s}, {}},
        {TrackingStatus::Fresh, Duration::zero(), {}}, path.destination(), Timestamp{1s}};
    ASSERT_TRUE(path.calculate(input));
    auto at = 1000ms;
    const auto sample = [&](double x) {
        at += 50ms;
        input.cycleAt = Timestamp{at};
        input.robot.poseUpdatedAt = input.cycleAt;
        input.robot.pose->x = Meters{x};
        return path.calculate(input).value();
    };
    for (const double x : {.42, .44, .46, .48, .5, .515}) (void)sample(x);
    for (int i = 0; i < 20; ++i) {
        const auto command = sample(.53);
        EXPECT_DOUBLE_EQ(command.linearMetersPerSecond, 0.) << "sample " << i;
        EXPECT_DOUBLE_EQ(std::abs(command.angularRadiansPerSecond), bench.maximumAngularRadiansPerSecond) << "sample " << i;
    }
    EXPECT_FALSE(path.arrived());
}

TEST(PathTrackingControllerTest, FollowsCurvesInOrderThroughTheControlLoopAndTransport)
{
    const RobotId id{1};
    Timestamp now{1s};
    constexpr auto period = 20ms;
    constexpr double dt = .02;
    WorldModel world;
    world.setWorkspaceFrame(bounds, "drawn-path");
    SimulationTransport transport;
    RobotManager robots{transport, world};
    RobotTracker tracker{world, {100ms, 500ms}};
    ASSERT_TRUE(robots.addRobot(id, Timestamp{}));
    ASSERT_TRUE(robots.connect(id));
    transport.advanceTo(now);

    // The start and finish coincide. A successful turn and full lap must
    // precede the terminal zero command.
    const std::array sketch{point(.25, .25), point(.48, .25), point(.48, .48),
        point(.25, .48), point(.25, .25)};
    PathTrackingController controller{config};
    ASSERT_TRUE(controller.setPath(sketch, bounds));
    Pose2D pose{Meters{.20}, Meters{.25}, Radians{0}};
    ASSERT_EQ(tracker.observe(id, pose, now, now), TrackerUpdate::Applied);
    constexpr double inPlaceMinimum = 1.2;
    ControlLoop loop{id, world, robots, controller,
        {period, 100ms, 80ms, config.maximumLinearMetersPerSecond, config.maximumAngularRadiansPerSecond,
            LinearVelocityMinimum{.01, .20}, inPlaceMinimum}, [&] { return now; }};
    ASSERT_TRUE(loop.setTarget(controller.destination(), VelocityShaping::InPlaceBenchMinimumOnly));
    ASSERT_TRUE(loop.start());
    bool movedAndTurned = false;
    double previousProgress = 0.0;
    double farthestX = pose.x.value;
    double farthestY = pose.y.value;
    for (int step = 0; step < 4000 && !controller.arrived(); ++step) {
        ASSERT_TRUE(loop.poll());
        const auto cycle = *loop.lastCycle();
        ASSERT_EQ(cycle.result, ControlCycleResult::Submitted) << step;
        transport.advanceTo(now);
        const auto sent = transport.lastSentCommand(id);
        ASSERT_TRUE(sent && std::holds_alternative<VelocityCommand>(sent->payload));
        const auto command = std::get<VelocityCommand>(sent->payload);
        ASSERT_TRUE(cycle.requested);
        EXPECT_DOUBLE_EQ(command.linearMetersPerSecond, cycle.requested->linearMetersPerSecond);
        const double requestedTurn = cycle.requested->angularRadiansPerSecond;
        const double expectedTurn = command.linearMetersPerSecond == 0.0 && requestedTurn != 0.0
            ? std::copysign(std::max(std::abs(requestedTurn), inPlaceMinimum), requestedTurn) : requestedTurn;
        EXPECT_DOUBLE_EQ(command.angularRadiansPerSecond, expectedTurn);
        EXPECT_GE(controller.progressMeters(), previousProgress);
        previousProgress = controller.progressMeters();
        movedAndTurned |= command.linearMetersPerSecond > 0.0 && std::abs(command.angularRadiansPerSecond) > .05;
        const auto derivative = unicycleDerivative(pose, command);
        ASSERT_TRUE(derivative);
        pose.x.value += dt * derivative->xMetersPerSecond;
        pose.y.value += dt * derivative->yMetersPerSecond;
        pose.heading = normalizeAngle(Radians{pose.heading.value + dt * derivative->headingRadiansPerSecond});
        farthestX = std::max(farthestX, pose.x.value);
        farthestY = std::max(farthestY, pose.y.value);
        now += period;
        ASSERT_EQ(tracker.observe(id, pose, now, now), TrackerUpdate::Applied);
    }
    EXPECT_TRUE(movedAndTurned);
    EXPECT_GT(farthestX, .43);
    EXPECT_GT(farthestY, .43);
    ASSERT_TRUE(controller.arrived());
    EXPECT_LE(std::hypot(pose.x.value - .25, pose.y.value - .25), config.positionTolerance.value);
    EXPECT_DOUBLE_EQ(loop.lastCycle()->bounded->linearMetersPerSecond, 0.0);
    EXPECT_DOUBLE_EQ(loop.lastCycle()->bounded->angularRadiansPerSecond, 0.0);
    loop.stop();
    transport.advanceTo(now);
    EXPECT_TRUE(std::holds_alternative<StopCommand>(transport.lastSentCommand(id)->payload));
}
} // namespace
