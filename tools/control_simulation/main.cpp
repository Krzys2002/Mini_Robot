#include "common/Angle.hpp"
#include "control/ControlLoop.hpp"
#include "control/GoalPointController.hpp"
#include "control/PathTrackingController.hpp"
#include "infrastructure/configuration/ApplicationConfig.hpp"
#include "simulation/SimulationTransport.hpp"
#include "tracking/RobotTracker.hpp"

#include "drive/BoundedDriveOutput.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <random>
#include <span>
#include <stdexcept>
#include <string_view>

namespace {
using namespace micro_robot;
using namespace std::chrono_literals;
using codecell::drive::MotorDuty;

constexpr auto PhysicsPeriod = 5ms;
constexpr auto DefaultDisturbancePeriod = 1s;
constexpr auto FirmwarePeriod = codecell::timing::kControlPeriod;
constexpr auto StartAt = 75ms;
constexpr auto InterruptAt = 2000ms;
constexpr auto SchedulerResumes = 2500ms;
constexpr auto CameraResumes = 2600ms;
constexpr auto Timeout = 24s;
constexpr auto EndAt = 25s;
constexpr auto FirmwareValidity = 200ms;
constexpr double FootprintRadius = .036;
constexpr codecell::drive::DriveProfile BaselineDrive{.04, .10, .6, .10, 5., true, false};
// At this track width, 7.5 rad/s on the spot requires 0.15 m/s per wheel.
// The matched comparison runs the faster wheel model at the original body caps.
constexpr codecell::drive::DriveProfile MatchedDrive{.04, .15, .6, .10, 5., true, false};
constexpr codecell::drive::DriveProfile HigherTurnCapDrive{.04, .15, .6, .10, 7.5, true, false};
constexpr codecell::drive::DriveProfile HigherForwardDrive{.04, .15, .6, .15, 5., true, false};
const WorkspaceBounds Board{Meters{1.0}, Meters{1.0}};
const ApplicationConfig App{};

enum class Task { Point, Path, CameraGap, SchedulerGap };
struct Tuning {
    double forwardGain{VisualControlConfig{}.positionGainPerSecond};
    double bearingGain{VisualControlConfig{}.bearingGainPerSecond};
    double headingGain{VisualControlConfig{}.finalHeadingGainPerSecond};
    Meters lookahead{PathTrackingController::DefaultLookaheadMeters};
};
constexpr Tuning DefaultTuning{};
struct Setting {
    std::string_view name;
    codecell::drive::DriveProfile drive;
    BenchMotionTuning minimums;
    Tuning tuning{};
};
constexpr BenchMotionTuning BenchMinimums{.06, 2.5};
constexpr Setting ForwardBenchSetting{"bench_forward_0_15", HigherForwardDrive, {.10, 2.5}};
constexpr std::array Settings{
    Setting{"proportional", BaselineDrive, {}},
    Setting{"bench_minimums", BaselineDrive, BenchMinimums},
    Setting{"bench_turn_plus_50_percent", BaselineDrive, {.06, 3.75},
        {DefaultTuning.forwardGain, 1.5 * DefaultTuning.bearingGain, 1.5 * DefaultTuning.headingGain}},
    Setting{"bench_matched_wheel_cap", MatchedDrive, BenchMinimums},
    Setting{"bench_turn_cap_7_5", HigherTurnCapDrive, BenchMinimums},
    ForwardBenchSetting,
};
constexpr std::array Tasks{Task::Point, Task::Path, Task::CameraGap, Task::SchedulerGap};
constexpr std::array<std::string_view,4> TaskNames{"point", "path", "camera_gap", "scheduler_gap"};

std::string_view name(Task task) { return TaskNames[static_cast<std::size_t>(task)]; }

ControlLoopConfig loopConfig(const Setting& setting)
{
    return {50ms, App.manual.commandValidity, App.tracking.staleAfter,
        setting.drive.maxLinearMetresPerSecond, setting.drive.maxAngularRadiansPerSecond, {}, {}};
}

GoalPointControllerConfig goalConfig(const Setting& setting)
{
    const auto& config = App.visualControl;
    const auto& tuning = setting.tuning;
    return {tuning.forwardGain, tuning.bearingGain, tuning.headingGain,
        setting.drive.maxLinearMetresPerSecond, setting.drive.maxAngularRadiansPerSecond, Meters{config.positionToleranceMeters},
        Radians{config.headingToleranceRadians}, Radians{config.turnInPlaceRadians},
        config.alignFinalHeading, Meters{config.positionExitToleranceMeters}, setting.minimums};
}

class MotorProbe final : public codecell::drive::IMotorDriver {
public:
    bool enable() noexcept override { return coast(); }
    bool coast() noexcept override { return write({}); }
    bool write(const MotorDuty& value) noexcept override { duty = value; return true; }
    void sleep() noexcept override { duty = {}; }
    MotorDuty duty{};
};

struct Wheel {
    double gain{};
    double deadband{};
    double timeConstant{};
    double drift{};
    double velocity{};
    double disturbance{};

    void advance(double output, double step, double fullScaleSpeed)
    {
        drift += .15 * (disturbance - drift);
        const double magnitude = std::max(0., std::abs(output) - deadband) / (1. - deadband);
        const double desired = std::copysign(magnitude * fullScaleSpeed * gain * (1. + drift), output);
        velocity += -std::expm1(-step / timeConstant) * (desired - velocity);
    }
};

struct ImagePose {
    Timestamp captured;
    Timestamp delivered;
    Pose2D pose;
};

struct Metrics {
    std::string_view outcome{"timeout"};
    std::string_view phase{"awaiting_start"};
    int arrivalMs{-1};
    int inhibitMs{-1};
    int expiryMs{-1};
    int dutyZeroMs{-1};
    bool activeAtPause{};
    int firstAfterGapMs{-1};
    int lastPreGapMotionMs{-1};
    int lastPreGapRequestMs{-1};
    bool stopSubmitted{};
    std::uint64_t cycles{}, skipped{}, shaped{};
    std::uint64_t pulseCommands{};
    std::uint64_t atForwardMinimum{}, atTurnMinimum{};
    std::uint64_t aboveBaselineLinearCap{}, aboveBaselineAngularCap{};
    double maximumAgeMs{};
    double peakInPlaceTurn{};
    double peakCommandLinear{};
    double peakCommandAngular{};
    double peakActualLinear{};
    double measuredHeadingErrorAtArrival{-1.};
    double trueHeadingErrorAtArrival{-1.};
    double pathSqError{};
    double pathAbsoluteError{};
    double pathTravelMeters{};
    double currentPathError{-1.};
    double pathMaxError{};
    unsigned pathSamples{};
    double minimumEdgeClearance{std::numeric_limits<double>::infinity()};
    double minimumRobotClearance{std::numeric_limits<double>::infinity()};
};

double seconds(Duration duration) { return std::chrono::duration<double>(duration).count(); }
int milliseconds(Duration duration) { return static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(duration).count()); }

void check(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

double distance(const Pose2D& a, const Pose2D& b)
{
    return std::hypot(a.x.value - b.x.value, a.y.value - b.y.value);
}

double distanceToRoute(const Pose2D& pose, const std::array<WorldPoint2D,4>& route)
{
    double nearest = std::numeric_limits<double>::infinity();
    for (std::size_t i = 1; i < route.size(); ++i) {
        const auto& a = route[i - 1];
        const double dx = route[i].x.value - a.x.value, dy = route[i].y.value - a.y.value;
        const double x = pose.x.value - a.x.value, y = pose.y.value - a.y.value;
        const double fraction = std::clamp((x * dx + y * dy) / (dx * dx + dy * dy), 0., 1.);
        nearest = std::min(nearest, std::hypot(x - fraction * dx, y - fraction * dy));
    }
    return nearest;
}

class Agent {
public:
    Agent(Task task, unsigned seed, const Setting& setting, Timestamp& now, WorldModel& world, RobotManager& manager)
        : kind(task), id{9u + static_cast<unsigned>(kind)}, setting_(setting), random(seed * 19u + id.value()),
          cameraRandom(seed * 43u + id.value()), point(goalConfig(setting)),
          path(goalConfig(setting), setting.tuning.lookahead),
          loop(id, world, manager, usesPath() ? static_cast<IController&>(path) : point,
               loopConfig(setting), [&now] { return now; })
    {
        const double lane = .15 + .22 * static_cast<unsigned>(kind);
        pose = {Meters{.12 + uniform(random, -.012, .012)}, Meters{lane + uniform(random, -.01, .01)},
                Radians{-.28 + uniform(random, -.1, .1)}};
        route = {{{Meters{.23}, Meters{lane}}, {Meters{.43}, Meters{lane + .065}},
                  {Meters{.59}, Meters{lane - .05}}, {Meters{.78}, Meters{lane + .02}}}};
        // Pair low and high drag on each geometry without changing wheel draws.
        if (usesPath()) {
            switch ((seed / 2) % 4) {
            case 0:
                geometry = "straight";
                route[1].y = route[2].y = route[3].y = Meters{lane};
                break;
            case 1:
                geometry = "curve";
                route[1].y = Meters{lane + .065};
                route[2].y = Meters{lane + .07};
                break;
            case 2:
                geometry = "s_turn";
                break;
            case 3:
                geometry = "mixed";
                route[1] = {Meters{.41}, Meters{lane}};
                route[2] = {Meters{.54}, Meters{lane + .08}};
                route[3] = {Meters{.78}, Meters{lane + .08}};
                break;
            }
        }
        target = {route.back().x, route.back().y, Radians{1.25}};
        if (usesPath()) {
            check(path.setPath(route, Board), "Invalid fixture path");
            target = path.destination();
        }
        check(loop.setTarget(target, VelocityShaping::PolicyManaged), "Target rejected");
        const auto wheel = [&](bool highDrag) {
            return Wheel{uniform(random, .88, 1.12),
                highDrag ? uniform(random, .18, .28) : uniform(random, .01, .04),
                uniform(random, .06, .11)};
        };
        left = wheel(seed % 2 != 0);
        right = wheel(seed % 2 != 0);
        check(drive.configure(setting_.drive, FirmwarePeriod), "Firmware drive configuration rejected");
    }

    bool usesPath() const { return kind != Task::Point; }
    double pathLengthRatio() const
    {
        return metrics.pathSamples ? metrics.pathTravelMeters / path.lengthMeters() : -1.;
    }

    double headingError(const Pose2D& actual) const
    {
        return std::abs(normalizeAngle(Radians{target.heading.value - actual.heading.value}).value);
    }

    void capture(Timestamp now, Duration elapsed)
    {
        const auto lag = std::chrono::milliseconds{static_cast<int>(uniform(cameraRandom, 35., 65.))};
        const Pose2D measured{Meters{pose.x.value + uniform(cameraRandom, -.0015, .0015)},
            Meters{pose.y.value + uniform(cameraRandom, -.0015, .0015)},
            normalizeAngle(Radians{pose.heading.value + uniform(cameraRandom, -.012, .012)})};
        if (kind != Task::CameraGap || elapsed < InterruptAt || elapsed >= CameraResumes)
            images.push_back({now, now + lag, measured});
    }

    void deliver(RobotTracker& tracker, Timestamp now)
    {
        while (!images.empty() && images.front().delivered <= now) {
            const auto view = images.front();
            check(tracker.observe(id, view.pose, view.captured, now, .95) == TrackerUpdate::Applied,
                  "Simulated observation rejected");
            images.pop_front();
        }
    }

    void poll(Duration elapsed)
    {
        if (elapsed == StartAt) check(loop.start(), "Control loop would not start");
        if (elapsed == Timeout && loop.state() == ControlLoopState::Running) stop();
        if (kind == Task::SchedulerGap && elapsed >= InterruptAt && elapsed < SchedulerResumes) return;
        if (elapsed < nextPoll) return;
        const auto period = loop.config().period;
        nextPoll += period * (1 + (elapsed - nextPoll) / period);
        if (!loop.poll()) return;
        const auto cycle = *loop.lastCycle();
        if (cycle.observationAge) metrics.maximumAgeMs = std::max(metrics.maximumAgeMs,
            seconds(*cycle.observationAge) * 1000.);
        if (cycle.result != ControlCycleResult::Submitted) {
            check(cycle.result == ControlCycleResult::TrackingUnavailable && kind == Task::CameraGap,
                  "Unexpected control loop inhibition");
            metrics.inhibitMs = milliseconds(elapsed);
            metrics.outcome = "tracking_inhibited";
            metrics.stopSubmitted = cycle.stopSubmission == CommandSubmission::Submitted;
            return;
        }
        check(cycle.submission == CommandSubmission::Submitted, "Loop command submission failed");
        ++metrics.cycles;
        const bool pulse = usesPath() ? path.commandIsPulse() : point.commandIsPulse();
        if (pulse) ++metrics.pulseCommands;
        const double linear = cycle.bounded->linearMetersPerSecond;
        const double angular = std::abs(cycle.bounded->angularRadiansPerSecond);
        if (!pulse) {
            if (linear > 0. && linear == setting_.minimums.forwardMinimumMetersPerSecond) ++metrics.atForwardMinimum;
            if (linear == 0. && angular > 0. && angular == setting_.minimums.turnMinimumRadiansPerSecond)
                ++metrics.atTurnMinimum;
        }
        if (linear == 0.) metrics.peakInPlaceTurn = std::max(metrics.peakInPlaceTurn, angular);
        metrics.peakCommandLinear = std::max(metrics.peakCommandLinear, linear);
        metrics.peakCommandAngular = std::max(metrics.peakCommandAngular, angular);
        constexpr double CommandRoundingTolerance = 1e-12;
        if (linear > BaselineDrive.maxLinearMetresPerSecond + CommandRoundingTolerance) ++metrics.aboveBaselineLinearCap;
        if (angular > BaselineDrive.maxAngularRadiansPerSecond + CommandRoundingTolerance) ++metrics.aboveBaselineAngularCap;
        check(linear <= setting_.drive.maxLinearMetresPerSecond + CommandRoundingTolerance
            && angular <= setting_.drive.maxAngularRadiansPerSecond + CommandRoundingTolerance,
            "Command exceeded the selected profile caps");
        metrics.skipped += cycle.skippedPeriods;
        if (cycle.requested->linearMetersPerSecond != cycle.bounded->linearMetersPerSecond
            || cycle.requested->angularRadiansPerSecond != cycle.bounded->angularRadiansPerSecond) ++metrics.shaped;
        if ((kind == Task::CameraGap || kind == Task::SchedulerGap) && elapsed < InterruptAt) {
            metrics.lastPreGapRequestMs = milliseconds(elapsed);
            if (cycle.bounded->linearMetersPerSecond != 0. || cycle.bounded->angularRadiansPerSecond != 0.)
                metrics.lastPreGapMotionMs = milliseconds(elapsed);
        }
        const bool afterCameraGap = kind == Task::CameraGap && elapsed >= CameraResumes;
        const bool afterSchedulerGap = kind == Task::SchedulerGap && elapsed >= SchedulerResumes;
        if ((afterCameraGap || afterSchedulerGap) && metrics.firstAfterGapMs < 0)
            metrics.firstAfterGapMs = milliseconds(elapsed);
        if (usesPath()) {
            metrics.phase = path.approachingStart() ? "approach_start" : "follow_path";
        } else {
            switch (*point.controlState()) {
            case GoalControlState::TurningToPoint: metrics.phase = "turn_to_goal"; break;
            case GoalControlState::Approaching: metrics.phase = "approach_goal"; break;
            case GoalControlState::AligningHeading: metrics.phase = "align_heading"; break;
            case GoalControlState::Arrived: break;
            }
        }
        if (usesPath() && path.stalled()) {
            metrics.outcome = "stalled";
            stop();
            return;
        }
        if (usesPath() ? path.arrived() : point.controlState() == GoalControlState::Arrived) {
            metrics.arrivalMs = milliseconds(elapsed - StartAt);
            metrics.outcome = "arrived";
            metrics.phase = "complete";
            if (!usesPath()) {
                metrics.measuredHeadingErrorAtArrival = headingError(*cycle.measuredPose);
                metrics.trueHeadingErrorAtArrival = headingError(pose);
            }
            stop();
        }
    }

    void beginSchedulerPause(const SimulationTransport& transport)
    {
        if (kind == Task::SchedulerGap)
            metrics.activeAtPause = transport.robotStatus(id)->state == SimulationRobotState::Moving;
    }

    void updateDrive(const RobotManager& manager, const SimulationTransport& transport, Duration elapsed)
    {
        const auto status = *transport.robotStatus(id);
        const auto telemetry = *manager.session(id)->telemetry;
        setpoint = {telemetry.linearMetersPerSecond.value_or(0.), telemetry.angularRadiansPerSecond.value_or(0.)};
        const auto instant = std::chrono::duration_cast<codecell::runtime::Instant>(elapsed);
        if (status.state == SimulationRobotState::Moving) {
            check(drive.command({setpoint.linearMetersPerSecond, setpoint.angularRadiansPerSecond}, instant),
                  "Firmware command failed");
        } else {
            check(drive.rampToStop(instant) != codecell::runtime::StopRampStep::Refused, "Firmware stop failed");
        }
        if (kind == Task::SchedulerGap && elapsed >= InterruptAt && elapsed < SchedulerResumes) {
            if (metrics.activeAtPause && status.commandExpired && metrics.expiryMs < 0)
                metrics.expiryMs = milliseconds(elapsed);
            if (motors.duty != MotorDuty{}) {
                metrics.dutyZeroMs = -1;
            } else if (metrics.dutyZeroMs < 0 && (!metrics.activeAtPause || metrics.expiryMs >= 0)) {
                metrics.dutyZeroMs = milliseconds(elapsed);
            }
        }
        if (kind == Task::CameraGap && metrics.dutyZeroMs < 0
            && metrics.inhibitMs >= 0 && motors.duty == MotorDuty{})
            metrics.dutyZeroMs = milliseconds(elapsed);
    }

    void sample()
    {
        const auto [x, y, h] = pose;
        metrics.minimumEdgeClearance = std::min(metrics.minimumEdgeClearance,
            std::min({x.value, y.value, Board.width().value - x.value, Board.height().value - y.value}) - FootprintRadius);
        metrics.currentPathError = -1.;
        if (usesPath() && !path.approachingStart() && loop.state() == ControlLoopState::Running) {
            const double error = distanceToRoute(pose, route);
            metrics.currentPathError = error;
            metrics.pathAbsoluteError += error;
            metrics.pathSqError += error * error;
            metrics.pathMaxError = std::max(metrics.pathMaxError, error);
            ++metrics.pathSamples;
        }
    }

    void drawDisturbance()
    {
        left.disturbance = uniform(random, -.20, .20);
        right.disturbance = uniform(random, -.20, .20);
    }

    void advance()
    {
        static_assert(codecell::drive::kLeftWheelChannel == codecell::drive::MotorChannel::M2);
        static_assert(codecell::drive::kRightWheelChannel == codecell::drive::MotorChannel::M1);
        const auto& profile = setting_.drive;
        const double scale = codecell::drive::dutyBoundCounts(profile);
        const double step = seconds(PhysicsPeriod);
        const double leftOutput = profile.leftReversed ? -motors.duty.m2 : motors.duty.m2;
        const double rightOutput = profile.rightReversed ? -motors.duty.m1 : motors.duty.m1;
        left.advance(leftOutput / scale, step, profile.maxWheelSpeedMetresPerSecond);
        right.advance(rightOutput / scale, step, profile.maxWheelSpeedMetresPerSecond);
        const double linear = (left.velocity + right.velocity) / 2.;
        metrics.peakActualLinear = std::max(metrics.peakActualLinear, linear);
        if (metrics.currentPathError >= 0.) metrics.pathTravelMeters += std::abs(linear) * step;
        const double turn = (right.velocity - left.velocity) / profile.trackWidthMetres * step;
        const double middle = pose.heading.value + turn / 2.;
        pose.x.value += linear * step * std::cos(middle);
        pose.y.value += linear * step * std::sin(middle);
        pose.heading = normalizeAngle(Radians{pose.heading.value + turn});
    }

    Task kind;
    std::string_view geometry{"s_turn"};
    RobotId id;
    Pose2D pose, target;
    std::array<WorldPoint2D,4> route;
    Wheel left, right;
    MotorProbe motors;
    Metrics metrics;
    VelocityCommand setpoint;
    codecell::drive::BoundedDriveOutput drive{motors};

private:
    void stop()
    {
        loop.stop();
        metrics.stopSubmitted = loop.lastCycle()->stopSubmission == CommandSubmission::Submitted;
    }

    static double uniform(std::mt19937& source, double min, double max)
    {
        return std::lerp(min, max, static_cast<double>(source()) / (static_cast<double>(source.max()) + 1.));
    }

    const Setting& setting_;
    std::mt19937 random, cameraRandom;
    std::deque<ImagePose> images;
    Duration nextPoll{StartAt};
    GoalPointController point;
    PathTrackingController path;
    ControlLoop loop;
};

void run(const Setting& setting, unsigned seed, std::chrono::milliseconds disturbancePeriod,
         std::ostream& results, std::ostream* trace, std::ostream* routes)
{
    Timestamp now{1s};
    WorldModel world;
    SimulationTransport transport({Duration::zero(), 3.7, setting.drive.maxLinearMetresPerSecond,
        setting.drive.maxAngularRadiansPerSecond, FirmwareValidity});
    RobotManager manager(transport, world);
    RobotTracker tracker(world, {App.tracking.staleAfter, App.tracking.lostAfter},
        {App.tracking.positionAlpha, App.tracking.headingAlpha});
    world.setWorkspaceFrame(Board, "synthetic-table");
    std::array<std::unique_ptr<Agent>, Tasks.size()> agents;
    for (std::size_t i = 0; i < Tasks.size(); ++i) {
        agents[i] = std::make_unique<Agent>(Tasks[i], seed, setting, now, world, manager);
        auto& robot = *agents[i];
        check(manager.addRobot(robot.id, now) && manager.connect(robot.id), "Simulated robot failed to connect");
        if (routes) {
            if (robot.usesPath()) {
                for (const auto& point : robot.route)
                    *routes << name(robot.kind) << ',' << seed << ',' << robot.geometry << ',' << point.x.value << ',' << point.y.value << '\n';
            } else {
                *routes << name(robot.kind) << ',' << seed << ",point," << robot.target.x.value << ',' << robot.target.y.value << '\n';
            }
        }
    }
    auto nextCapture = 0ms;
    for (auto elapsed = 0ms; elapsed <= EndAt; elapsed += PhysicsPeriod) {
        now = Timestamp{1s + elapsed};
        const bool redrawDisturbance = elapsed % disturbancePeriod == 0ms;
        for (auto& robot : agents) {
            if (elapsed == InterruptAt) robot->beginSchedulerPause(transport);
            if (redrawDisturbance) robot->drawDisturbance();
            if (elapsed >= nextCapture) robot->capture(now, elapsed);
            robot->deliver(tracker, now);
            robot->poll(elapsed);
        }
        if (elapsed >= nextCapture) nextCapture += 33ms;
        if (elapsed % FirmwarePeriod == 0ms) {
            transport.advanceTo(now);
            for (auto& robot : agents) robot->updateDrive(manager, transport, elapsed);
        }
        for (std::size_t i = 0; i < agents.size(); ++i) {
            auto& robot = *agents[i];
            robot.sample();
            for (std::size_t j = i + 1; j < agents.size(); ++j) {
                auto& other = *agents[j];
                const double margin = distance(robot.pose, other.pose) - 2. * FootprintRadius;
                robot.metrics.minimumRobotClearance = std::min(robot.metrics.minimumRobotClearance, margin);
                other.metrics.minimumRobotClearance = std::min(other.metrics.minimumRobotClearance, margin);
            }
            if (trace && elapsed % 10ms == 0ms)
                *trace << setting.name << ',' << seed << ',' << name(robot.kind) << ',' << elapsed.count() << ','
                    << robot.pose.x.value << ',' << robot.pose.y.value << ',' << robot.pose.heading.value << ','
                    << robot.left.velocity << ',' << robot.right.velocity << ',' << robot.motors.duty.m2 << ','
                    << robot.motors.duty.m1 << ',' << robot.setpoint.linearMetersPerSecond << ','
                    << robot.setpoint.angularRadiansPerSecond << ','
                    << robot.left.drift << ',' << robot.right.drift << ','
                    << disturbancePeriod.count() << ',' << robot.left.disturbance << ','
                    << robot.right.disturbance << ',' << (robot.usesPath() ? robot.geometry : "point")
                    << ',' << robot.metrics.currentPathError * 1000. << '\n';
        }
        if (elapsed < EndAt)
            for (auto& robot : agents) robot->advance();
    }
    for (const auto& robot : agents) {
        const auto& m = robot->metrics;
        if (robot->kind == Task::CameraGap)
            check(m.inhibitMs >= 0 && m.stopSubmitted && m.firstAfterGapMs < 0, "Tracking Gap invariant failed");
        if (robot->kind == Task::SchedulerGap)
            check(m.skipped > 0 && m.firstAfterGapMs >= 0, "Scheduler Gap invariant failed");
        check(robot->motors.duty == MotorDuty{}, "Nonzero firmware output at the end of the run");
        check(m.stopSubmitted, "Run completed without a Stop submission");
        results << setting.name << ',' << seed << ',' << (seed % 2 == 0 ? "low" : "high") << ',' << name(robot->kind)
            << ',' << m.outcome << ',' << m.phase << ',' << m.arrivalMs << ',' << distance(robot->pose, robot->target) * 1000.
            << ',' << robot->headingError(robot->pose) << ',' << m.measuredHeadingErrorAtArrival
            << ',' << m.trueHeadingErrorAtArrival
            << ',' << (m.pathSamples ? std::sqrt(m.pathSqError / m.pathSamples) * 1000. : -1.)
            << ',' << m.minimumEdgeClearance * 1000. << ',' << m.minimumRobotClearance * 1000.
            << ',' << m.cycles << ',' << m.skipped << ',' << m.shaped << ',' << m.maximumAgeMs
            << ',' << m.inhibitMs << ',' << m.expiryMs << ',' << m.dutyZeroMs << ',' << m.firstAfterGapMs
            << ',' << m.lastPreGapMotionMs << ',' << (m.stopSubmitted ? 1 : 0) << ',' << m.pulseCommands
            << ',' << m.peakInPlaceTurn << ',' << m.atForwardMinimum << ',' << m.atTurnMinimum
            << ',' << m.lastPreGapRequestMs << ',' << m.peakCommandLinear << ',' << m.peakCommandAngular
            << ',' << m.peakActualLinear << ',' << m.aboveBaselineLinearCap << ',' << m.aboveBaselineAngularCap
            << ',' << disturbancePeriod.count() << ',' << (robot->usesPath() ? robot->geometry : "point")
            << ',' << (m.pathSamples ? m.pathMaxError * 1000. : -1.)
            << ',' << (m.pathSamples ? m.pathAbsoluteError * 1000. / m.pathSamples : -1.)
            << ',' << robot->pathLengthRatio()
            << ',' << m.activeAtPause << ',' << InterruptAt.count() << ',' << SchedulerResumes.count()
            << ',' << m.lastPreGapRequestMs + milliseconds(FirmwareValidity + FirmwarePeriod)
            << ',' << App.visualControl.positionToleranceMeters * 1000. << '\n';
    }
}

std::ofstream output(const std::filesystem::path& path)
{
    std::ofstream file;
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file.open(path);
    file << std::setprecision(9);
    return file;
}
} // namespace

int main(int argc, char** argv)
try {
    const bool tuning = argc > 1 && std::string_view{argv[1]} == "--tune";
    if (tuning ? argc != 10 : argc != 4 && argc != 5) {
        std::cerr << "Usage: control_simulation OUTPUT_DIRECTORY SEED_COUNT TRACE_SEED [DISTURBANCE_INTERVAL_MS]\n"
                     "   or: control_simulation --tune OUTPUT_DIRECTORY FIRST_SEED SEED_COUNT DISTURBANCE_INTERVAL_MS"
                     " FORWARD_GAIN BEARING_GAIN FINAL_HEADING_GAIN LOOKAHEAD_M\n";
        return 2;
    }
    const auto number = [](const std::string& value) {
        std::size_t parsed{};
        const int result = std::stoi(value, &parsed);
        if (parsed != value.size() || result < 0) throw std::invalid_argument("Invalid seed argument");
        return static_cast<unsigned>(result);
    };
    const auto count = number(argv[tuning ? 4 : 2]);
    const auto firstSeed = tuning ? number(argv[3]) : 0u;
    const auto traceSeed = tuning ? firstSeed : number(argv[3]);
    const auto disturbancePeriod = tuning ? std::chrono::milliseconds{number(argv[5])}
        : argc == 5 ? std::chrono::milliseconds{number(argv[4])} : DefaultDisturbancePeriod;
    check(count > 0 && count <= 10000, "Seed count must be 1–10000");
    check(tuning || traceSeed < count, "Trace seed must lie in the run");
    check(disturbancePeriod >= PhysicsPeriod && disturbancePeriod % PhysicsPeriod == 0ms,
          "Disturbance interval must be a positive multiple of the 5 ms physics tick");
    Setting candidate = ForwardBenchSetting;
    std::span<const Setting> profiles = Settings;
    if (tuning) {
        const auto numeric = [](const std::string& value) {
            std::size_t parsed{};
            const double parsedValue = std::stod(value, &parsed);
            if (parsed != value.size() || !std::isfinite(parsedValue) || parsedValue <= 0.)
                throw std::invalid_argument("Tuning values must be positive finite numbers");
            return parsedValue;
        };
        candidate.tuning = {numeric(argv[6]), numeric(argv[7]), numeric(argv[8]), Meters{numeric(argv[9])}};
        check(candidate.tuning.bearingGain > candidate.tuning.forwardGain, "Bearing gain must exceed forward gain");
        profiles = std::span<const Setting>{&candidate, 1};
    }
    const std::filesystem::path directory(argv[tuning ? 2 : 1]);
    std::filesystem::create_directories(directory);
    auto results = output(directory / "runs.csv");
    std::ofstream trace, routes;
    results << "setting,seed,drag,task,outcome,phase,arrival_ms,final_error_mm,heading_error_rad,"
               "measured_heading_at_arrival_rad,true_heading_at_arrival_rad,path_rms_mm,"
               "edge_clearance_mm,robot_clearance_mm,submitted,skipped,shaped,max_pose_age_ms,"
               "inhibit_ms,expiry_ms,duty_zero_ms,first_post_gap_ms,last_pre_gap_motion_ms,stop_submitted,"
               "pulse_commands,peak_in_place_turn_rad_s,at_forward_minimum,at_turn_minimum,last_pre_gap_request_ms,"
               "peak_command_mps,peak_command_rad_s,peak_actual_mps,commands_above_0_10_mps,commands_above_5_rad_s,"
               "disturbance_interval_ms,route_geometry,path_max_mm,path_mean_mm,path_length_ratio,active_at_scheduler_pause,"
               "scheduler_pause_start_ms,scheduler_resume_ms,scheduler_expiry_deadline_ms,position_tolerance_mm\n";
    if (!tuning) {
        trace = output(directory / "trace.csv");
        routes = output(directory / "routes.csv");
        trace << "setting,seed,task,t_ms,x_m,y_m,yaw_rad,left_mps,right_mps,m2_duty,m1_duty,command_mps,command_rad_s,"
                 "left_drift_fraction,right_drift_fraction,disturbance_interval_ms,left_disturbance_fraction,"
                 "right_disturbance_fraction,route_geometry,cross_track_mm\n";
        routes << "task,seed,route_geometry,x_m,y_m\n";
    }
    for (const auto& setting : profiles)
        for (unsigned index = 0; index < count; ++index) {
            const unsigned seed = tuning ? firstSeed + index
                : index == 0 ? traceSeed : index <= traceSeed ? index - 1 : index;
            // Record the selected trial first, then one representative seed per
            // other geometry with the same drag parity.
            const bool captureTrace = !tuning && (seed == traceSeed
                || (seed < 8 && seed % 2 == traceSeed % 2 && seed / 2 != (traceSeed / 2) % 4));
            run(setting, seed, disturbancePeriod, results, captureTrace ? &trace : nullptr,
                captureTrace && &setting == &profiles.front() ? &routes : nullptr);
        }
    results.close();
    if (!tuning) {
        trace.close();
        routes.close();
    }
    std::cout << "Wrote " << count * profiles.size() * Tasks.size() << " robot outcomes at a "
              << disturbancePeriod.count() << " ms disturbance interval to " << directory << '\n';
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
