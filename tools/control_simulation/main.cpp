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
#include <stdexcept>
#include <string_view>

namespace {
using namespace micro_robot;
using namespace std::chrono_literals;
using codecell::drive::MotorDuty;

constexpr auto PhysicsPeriod = 5ms;
constexpr auto FirmwarePeriod = codecell::timing::kControlPeriod;
constexpr auto StartAt = 75ms;
constexpr auto InterruptAt = 2000ms;
constexpr auto SchedulerResumes = 2500ms;
constexpr auto CameraResumes = 2600ms;
constexpr auto Timeout = 24s;
constexpr auto EndAt = 25s;
constexpr auto FirmwareValidity = 200ms;
constexpr double FootprintRadius = .036;
constexpr codecell::drive::DriveProfile Drive{.04, .1, .6, .1, 5., true, false};
const WorkspaceBounds Board{Meters{1.0}, Meters{1.0}};
const ApplicationConfig App{};

enum class Task { Point, Path, CameraGap, SchedulerGap };
enum class Setting { Proportional, Bench, FasterTurn };
constexpr double ForwardMinimum = .06;
constexpr double TurnMinimum = 2.5;
constexpr std::array Tasks{Task::Point, Task::Path, Task::CameraGap, Task::SchedulerGap};
constexpr std::array<std::string_view,4> TaskNames{"point", "path", "camera_gap", "scheduler_gap"};

std::string_view name(Task task) { return TaskNames[static_cast<std::size_t>(task)]; }
double turnMultiplier(Setting setting) { return setting == Setting::FasterTurn ? 1.5 : 1.; }

ControlLoopConfig loopConfig()
{
    ControlLoopConfig config{50ms, App.manual.commandValidity, App.tracking.staleAfter,
        Drive.maxLinearMetresPerSecond, Drive.maxAngularRadiansPerSecond, {}, {}};
    return config;
}

GoalPointControllerConfig goalConfig(Setting setting)
{
    const auto& config = App.visualControl;
    const double multiplier = turnMultiplier(setting);
    return {config.positionGainPerSecond, config.bearingGainPerSecond * multiplier,
        config.finalHeadingGainPerSecond * multiplier,
        Drive.maxLinearMetresPerSecond, Drive.maxAngularRadiansPerSecond, Meters{config.positionToleranceMeters},
        Radians{config.headingToleranceRadians}, Radians{config.turnInPlaceRadians},
        config.alignFinalHeading, Meters{config.positionExitToleranceMeters},
        setting == Setting::Proportional ? BenchMotionTuning{} : BenchMotionTuning{ForwardMinimum, TurnMinimum * multiplier}};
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

    void advance(double output, double noise, double step)
    {
        drift += .15 * (noise - drift);
        const double magnitude = std::max(0., std::abs(output) - deadband) / (1. - deadband);
        const double desired = std::copysign(magnitude * Drive.maxWheelSpeedMetresPerSecond
            * gain * (1. + drift), output);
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
    int firstAfterGapMs{-1};
    int lastPreGapMotionMs{-1};
    int lastPreGapRequestMs{-1};
    bool stopSubmitted{};
    std::uint64_t cycles{}, skipped{}, shaped{};
    std::uint64_t pulseCommands{};
    std::uint64_t atForwardMinimum{}, atTurnMinimum{};
    double maximumAgeMs{};
    double peakInPlaceTurn{};
    double measuredHeadingErrorAtArrival{-1.};
    double trueHeadingErrorAtArrival{-1.};
    double pathSqError{};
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
    Agent(Task task, unsigned seed, Setting setting, Timestamp& now, WorldModel& world, RobotManager& manager)
        : kind(task), id{9u + static_cast<unsigned>(kind)}, setting_(setting), random(seed * 19u + id.value()),
          cameraRandom(seed * 43u + id.value()), point(goalConfig(setting)), path(goalConfig(setting)),
          loop(id, world, manager, usesPath() ? static_cast<IController&>(path) : point,
               loopConfig(), [&now] { return now; })
    {
        const double lane = .15 + .22 * static_cast<unsigned>(kind);
        pose = {Meters{.12 + uniform(random, -.012, .012)}, Meters{lane + uniform(random, -.01, .01)},
                Radians{-.28 + uniform(random, -.1, .1)}};
        route = {{{Meters{.23}, Meters{lane}}, {Meters{.43}, Meters{lane + .065}},
                  {Meters{.59}, Meters{lane - .05}}, {Meters{.78}, Meters{lane + .02}}}};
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
        check(drive.configure(Drive, FirmwarePeriod), "Firmware drive configuration rejected");
    }

    bool usesPath() const { return kind != Task::Point; }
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
        if (setting_ != Setting::Proportional && !pulse) {
            if (cycle.bounded->linearMetersPerSecond == ForwardMinimum) ++metrics.atForwardMinimum;
            if (cycle.bounded->linearMetersPerSecond == 0.
                && std::abs(cycle.bounded->angularRadiansPerSecond) == TurnMinimum * turnMultiplier(setting_))
                ++metrics.atTurnMinimum;
        }
        if (cycle.bounded->linearMetersPerSecond == 0.)
            metrics.peakInPlaceTurn = std::max(metrics.peakInPlaceTurn, std::abs(cycle.bounded->angularRadiansPerSecond));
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
        if (kind == Task::SchedulerGap && elapsed >= InterruptAt && elapsed < SchedulerResumes
            && status.commandExpired && metrics.expiryMs < 0)
            metrics.expiryMs = milliseconds(elapsed);
        if (metrics.dutyZeroMs < 0 && (metrics.inhibitMs >= 0 || metrics.expiryMs >= 0) && motors.duty == MotorDuty{})
            metrics.dutyZeroMs = milliseconds(elapsed);
    }

    void sample()
    {
        const auto [x, y, h] = pose;
        metrics.minimumEdgeClearance = std::min(metrics.minimumEdgeClearance,
            std::min({x.value, y.value, Board.width().value - x.value, Board.height().value - y.value}) - FootprintRadius);
        if (kind == Task::Path && !path.approachingStart() && loop.state() == ControlLoopState::Running) {
            const double error = distanceToRoute(pose, route);
            metrics.pathSqError += error * error;
            ++metrics.pathSamples;
        }
    }

    void advance()
    {
        static_assert(codecell::drive::kLeftWheelChannel == codecell::drive::MotorChannel::M2);
        static_assert(codecell::drive::kRightWheelChannel == codecell::drive::MotorChannel::M1);
        const double scale = codecell::drive::dutyBoundCounts(Drive);
        const double step = seconds(PhysicsPeriod);
        const double leftOutput = Drive.leftReversed ? -motors.duty.m2 : motors.duty.m2;
        const double rightOutput = Drive.rightReversed ? -motors.duty.m1 : motors.duty.m1;
        left.advance(leftOutput / scale, uniform(random, -.20, .20), step);
        right.advance(rightOutput / scale, uniform(random, -.20, .20), step);
        const double linear = (left.velocity + right.velocity) / 2.;
        const double turn = (right.velocity - left.velocity) / Drive.trackWidthMetres * step;
        const double middle = pose.heading.value + turn / 2.;
        pose.x.value += linear * step * std::cos(middle);
        pose.y.value += linear * step * std::sin(middle);
        pose.heading = normalizeAngle(Radians{pose.heading.value + turn});
    }

    Task kind;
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

    Setting setting_;
    std::mt19937 random, cameraRandom;
    std::deque<ImagePose> images;
    Duration nextPoll{StartAt};
    GoalPointController point;
    PathTrackingController path;
    ControlLoop loop;
};

void run(Setting mode, unsigned seed, std::ostream& results, std::ostream* trace, std::ostream* routes)
{
    constexpr std::array settings{"proportional", "bench_minimums", "bench_turn_plus_50_percent"};
    const auto setting = settings[static_cast<std::size_t>(mode)];
    Timestamp now{1s};
    WorldModel world;
    SimulationTransport transport({Duration::zero(), 3.7, Drive.maxLinearMetresPerSecond,
        Drive.maxAngularRadiansPerSecond, FirmwareValidity});
    RobotManager manager(transport, world);
    RobotTracker tracker(world, {App.tracking.staleAfter, App.tracking.lostAfter},
        {App.tracking.positionAlpha, App.tracking.headingAlpha});
    world.setWorkspaceFrame(Board, "synthetic-table");
    std::array<std::unique_ptr<Agent>, Tasks.size()> agents;
    for (std::size_t i = 0; i < Tasks.size(); ++i) {
        agents[i] = std::make_unique<Agent>(Tasks[i], seed, mode, now, world, manager);
        auto& robot = *agents[i];
        check(manager.addRobot(robot.id, now) && manager.connect(robot.id), "Simulated robot failed to connect");
        if (routes) {
            if (robot.usesPath()) {
                for (const auto& point : robot.route)
                    *routes << name(robot.kind) << ',' << point.x.value << ',' << point.y.value << '\n';
            } else {
                *routes << name(robot.kind) << ',' << robot.target.x.value << ',' << robot.target.y.value << '\n';
            }
        }
    }
    auto nextCapture = 0ms;
    for (auto elapsed = 0ms; elapsed <= EndAt; elapsed += PhysicsPeriod) {
        now = Timestamp{1s + elapsed};
        for (auto& robot : agents) {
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
                *trace << setting << ',' << seed << ',' << name(robot.kind) << ',' << elapsed.count() << ','
                    << robot.pose.x.value << ',' << robot.pose.y.value << ',' << robot.pose.heading.value << ','
                    << robot.left.velocity << ',' << robot.right.velocity << ',' << robot.motors.duty.m2 << ','
                    << robot.motors.duty.m1 << ',' << robot.setpoint.linearMetersPerSecond << ','
                    << robot.setpoint.angularRadiansPerSecond << '\n';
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
        results << setting << ',' << seed << ',' << (seed % 2 == 0 ? "low" : "high") << ',' << name(robot->kind)
            << ',' << m.outcome << ',' << m.phase << ',' << m.arrivalMs << ',' << distance(robot->pose, robot->target) * 1000.
            << ',' << robot->headingError(robot->pose) << ',' << m.measuredHeadingErrorAtArrival
            << ',' << m.trueHeadingErrorAtArrival
            << ',' << (m.pathSamples ? std::sqrt(m.pathSqError / m.pathSamples) * 1000. : -1.)
            << ',' << m.minimumEdgeClearance * 1000. << ',' << m.minimumRobotClearance * 1000.
            << ',' << m.cycles << ',' << m.skipped << ',' << m.shaped << ',' << m.maximumAgeMs
            << ',' << m.inhibitMs << ',' << m.expiryMs << ',' << m.dutyZeroMs << ',' << m.firstAfterGapMs
            << ',' << m.lastPreGapMotionMs << ',' << (m.stopSubmitted ? 1 : 0) << ',' << m.pulseCommands
            << ',' << m.peakInPlaceTurn << ',' << m.atForwardMinimum << ',' << m.atTurnMinimum
            << ',' << m.lastPreGapRequestMs << '\n';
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
    if (argc != 4) {
        std::cerr << "Usage: control_simulation OUTPUT_DIRECTORY SEED_COUNT TRACE_SEED\n";
        return 2;
    }
    const auto number = [](const std::string& value) {
        std::size_t parsed{};
        const int result = std::stoi(value, &parsed);
        if (parsed != value.size() || result < 0) throw std::invalid_argument("Invalid seed argument");
        return static_cast<unsigned>(result);
    };
    const auto count = number(argv[2]);
    const auto traceSeed = number(argv[3]);
    check(count <= 10000 && traceSeed < count, "Seed count must be 1–10000 and trace seed must lie in the run");
    const std::filesystem::path directory(argv[1]);
    std::filesystem::create_directories(directory);
    auto results = output(directory / "runs.csv");
    auto trace = output(directory / "trace.csv");
    auto routes = output(directory / "routes.csv");
    results << "setting,seed,drag,task,outcome,phase,arrival_ms,final_error_mm,heading_error_rad,"
               "measured_heading_at_arrival_rad,true_heading_at_arrival_rad,path_rms_mm,"
               "edge_clearance_mm,robot_clearance_mm,submitted,skipped,shaped,max_pose_age_ms,"
               "inhibit_ms,expiry_ms,duty_zero_ms,first_post_gap_ms,last_pre_gap_motion_ms,stop_submitted,"
               "pulse_commands,peak_in_place_turn_rad_s,at_forward_minimum,at_turn_minimum,last_pre_gap_request_ms\n";
    trace << "setting,seed,task,t_ms,x_m,y_m,yaw_rad,left_mps,right_mps,m2_duty,m1_duty,command_mps,command_rad_s\n";
    routes << "task,x_m,y_m\n";
    for (const auto setting : {Setting::Proportional, Setting::Bench, Setting::FasterTurn})
        for (unsigned seed = 0; seed < count; ++seed)
            run(setting, seed, results, seed == traceSeed ? &trace : nullptr,
                seed == traceSeed && setting == Setting::Proportional ? &routes : nullptr);
    for (auto* file : {&results, &trace, &routes}) file->close();
    std::cout << "Wrote " << count * 3 * Tasks.size() << " robot outcomes to " << directory << '\n';
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
