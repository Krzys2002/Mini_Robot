#include "control/GoalPointController.hpp"

#include "common/Angle.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace micro_robot {
namespace {
using namespace std::chrono_literals;
constexpr auto SettleDuration = 160ms;
constexpr auto ArrivalSettleDuration = 320ms;
constexpr auto ArrivalObservationSpacing = 50ms;
// Time allowed for motion between the last useful observation and the
// response to a zero request. Results depend on the physical plant.
constexpr double BrakingHorizonSeconds = .25;
constexpr double TurnBrakingHorizonSeconds = .16;
constexpr double InitialHeadingPulse = 1.35;
constexpr double MinimumHeadingPulse = .20;
constexpr double HeadingPulseIncrease = .28;
constexpr double DetectableHeadingChange = .017;
constexpr double PrecisionBearingLimit = .42;

bool positive(double value) { return std::isfinite(value) && value > 0.0; }
bool finite(const Pose2D& pose)
{
    return std::isfinite(pose.x.value) && std::isfinite(pose.y.value)
        && std::isfinite(pose.heading.value);
}
// Saturate before multiplying to keep finite gains/errors from overflowing.
double boundedProportional(double gain, double error, double limit)
{
    if (error == 0.0) return 0.0;
    if (std::abs(error) >= limit / gain) return std::copysign(limit, error);
    return std::clamp(gain * error, -limit, limit);
}
}

GoalPointController::GoalPointController(GoalPointControllerConfig config) : config_(config)
{
    if (config_.positionExitTolerance.value == 0.0)
        config_.positionExitTolerance = Meters{2.0 * config_.positionTolerance.value};
    if (!positive(config.positionGainPerSecond) || !positive(config.bearingGainPerSecond)
        || config.bearingGainPerSecond <= config.positionGainPerSecond
        || !positive(config.finalHeadingGainPerSecond)
        || !positive(config.maximumLinearMetersPerSecond) || !positive(config.maximumAngularRadiansPerSecond)
        || !positive(config.positionTolerance.value) || !positive(config.headingTolerance.value)
        || config.headingTolerance.value > std::numbers::pi
        || !positive(config_.positionExitTolerance.value)
        || config_.positionExitTolerance.value <= config.positionTolerance.value
        || !positive(config.turnInPlaceAngle.value) || config.turnInPlaceAngle.value > std::numbers::pi / 2.0)
        throw std::invalid_argument("Goal controller requires positive finite gains/limits/tolerances, exit tolerance above entry tolerance, bearing gain > position gain, and turn angle <= pi/2");
    if (!std::isfinite(config.bench.forwardMinimumMetersPerSecond) || config.bench.forwardMinimumMetersPerSecond < 0.
        || !std::isfinite(config.bench.turnMinimumRadiansPerSecond) || config.bench.turnMinimumRadiansPerSecond < 0.)
        throw std::invalid_argument("Bench motion minimums must be finite and nonnegative");
    config_.bench.forwardMinimumMetersPerSecond =
        std::min(config.bench.forwardMinimumMetersPerSecond, config.maximumLinearMetersPerSecond);
    config_.bench.turnMinimumRadiansPerSecond =
        std::min(config.bench.turnMinimumRadiansPerSecond, config.maximumAngularRadiansPerSecond);
}

std::optional<GoalPointEvaluation> GoalPointController::evaluate(const Pose2D& measured,
                                                               const Pose2D& target) const noexcept
{
    return evaluateWithPreviousState(measured, target, std::nullopt);
}

std::optional<GoalPointEvaluation> GoalPointController::evaluateWithPreviousState(
    const Pose2D& measured, const Pose2D& target,
    std::optional<GoalControlState> previousState, bool useInnerTolerance) const noexcept
{
    if (!finite(measured) || !finite(target)) return {};
    const double heading = normalizeAngle(measured.heading).value;
    const double dx = target.x.value - measured.x.value, dy = target.y.value - measured.y.value;
    const double distance = std::hypot(dx, dy);
    if (!std::isfinite(distance)) return {};
    GoalPointError error{dx, dy, dx * std::cos(heading) + dy * std::sin(heading),
        -dx * std::sin(heading) + dy * std::cos(heading), distance,
        distance > 0.0 ? normalizeAngle(Radians{std::atan2(dy, dx) - heading}).value : 0.0,
        normalizeAngle(Radians{normalizeAngle(target.heading).value - heading}).value};
    if (!std::isfinite(error.forwardMeters) || !std::isfinite(error.leftMeters)) return {};
    const bool holdingGoalRegion = previousState == GoalControlState::AligningHeading
        || previousState == GoalControlState::Arrived;
    const double positionEntry = config_.positionTolerance.value * (useInnerTolerance ? BenchPositionEntryFraction : 1.);
    const double positionLimit = holdingGoalRegion
        ? config_.positionExitTolerance.value : positionEntry;
    if (distance <= positionLimit) {
        const double headingLimit = config_.headingTolerance.value * (useInnerTolerance ? .6 : 1.);
        if (config_.alignFinalHeading && std::abs(error.finalHeadingRadians) > headingLimit)
            return GoalPointEvaluation{GoalControlState::AligningHeading, error,
                {0.0, boundedProportional(config_.finalHeadingGainPerSecond, error.finalHeadingRadians,
                                          config_.maximumAngularRadiansPerSecond)}};
        // Bench alignment keeps the larger exit radius while turning, but
        // an aligned robot still has to be inside its position tolerance.
        if (!useInnerTolerance || distance <= config_.positionTolerance.value)
            return GoalPointEvaluation{GoalControlState::Arrived, error, {}};
    }
    const double angular = boundedProportional(config_.bearingGainPerSecond, error.bearingRadians,
                                               config_.maximumAngularRadiansPerSecond);
    if (std::abs(error.bearingRadians) >= config_.turnInPlaceAngle.value)
        return GoalPointEvaluation{GoalControlState::TurningToPoint, error, {0.0, angular}};
    const double approachScale = std::clamp(1.0 - std::abs(error.bearingRadians)
        / config_.turnInPlaceAngle.value, 0.0, 1.0);
    const double linear = boundedProportional(config_.positionGainPerSecond, distance,
                                              config_.maximumLinearMetersPerSecond) * approachScale;
    return GoalPointEvaluation{GoalControlState::Approaching, error, {linear, angular}};
}

std::optional<VelocityCommand> GoalPointController::calculate(const ControlInput& input)
{
    if (!input.robot.pose || input.tracking.status != TrackingStatus::Fresh) return {};
    const bool bench = config_.bench.forwardMinimumMetersPerSecond > 0. || config_.bench.turnMinimumRadiansPerSecond > 0.;
    const auto result = evaluateWithPreviousState(*input.robot.pose, input.target, state_, bench);
    if (!result) return std::nullopt;
    const bool confirmingPosition = !config_.alignFinalHeading && precisionPhase_ == PrecisionPhase::Arrival;
    if (confirmingPosition && result->error.distanceMeters > config_.positionTolerance.value * BenchPositionEntryFraction
        && result->error.distanceMeters <= config_.positionExitTolerance.value) {
        // Keep still through a brief excursion. A sustained displacement can
        // resume approach, but only in-band observations can confirm arrival.
        arrivalObservedAt_.reset();
        if (!outsideArrivalBandAt_) outsideArrivalBandAt_ = input.robot.poseUpdatedAt;
        if (!outsideArrivalBandAt_ || !input.robot.poseUpdatedAt
            || *input.robot.poseUpdatedAt - *outsideArrivalBandAt_ < ArrivalSettleDuration)
            return VelocityCommand{};
    }
    outsideArrivalBandAt_.reset();
    state_ = result->state;
    return bench ? benchCommand(input, *result) : result->command;
}

void GoalPointController::reset() noexcept
{
    state_.reset();
    clearPrecision();
}

void GoalPointController::clearPrecision() noexcept
{
    precisionPhase_ = PrecisionPhase::None;
    zeroSince_.reset();
    arrivalObservedAt_.reset();
    outsideArrivalBandAt_.reset();
    headingBeforePulse_.reset();
    headingPulseSpeed_ = InitialHeadingPulse;
    pulseSent_ = false;
}

bool GoalPointController::settled(const ControlInput& input, PrecisionPhase phase)
{
    if (precisionPhase_ != phase) {
        precisionPhase_ = phase;
        arrivalObservedAt_.reset();
        headingBeforePulse_.reset();
        headingPulseSpeed_ = InitialHeadingPulse;
    }
    // One control period of motion, then zero until a new image has been
    // captured after the settling interval. An older image cannot end the hold.
    if (pulseSent_ || !zeroSince_) {
        pulseSent_ = false;
        zeroSince_ = input.cycleAt;
        return false;
    }
    const auto settleDuration = phase == PrecisionPhase::Arrival ? ArrivalSettleDuration : SettleDuration;
    return input.robot.poseUpdatedAt && *input.robot.poseUpdatedAt >= *zeroSince_ + settleDuration;
}

VelocityCommand GoalPointController::turnPulse(const ControlInput& input, PrecisionPhase phase,
                                                double error, double proportionalTurn)
{
    if (!settled(input, phase)) return {};
    const double limit = config_.bench.turnMinimumRadiansPerSecond;
    if (headingBeforePulse_) {
        const double change = std::copysign(1., *headingBeforePulse_)
            * normalizeAngle(Radians{*headingBeforePulse_ - error}).value;
        if (change < DetectableHeadingChange)
            headingPulseSpeed_ += HeadingPulseIncrease;
        else
            headingPulseSpeed_ *= std::clamp(std::abs(error) / change, .35, 1.35);
    } else {
        headingPulseSpeed_ = std::max(InitialHeadingPulse, 1.5 * std::abs(proportionalTurn));
    }
    headingPulseSpeed_ = std::clamp(headingPulseSpeed_, std::min(MinimumHeadingPulse, limit), limit);
    headingBeforePulse_ = error;
    pulseSent_ = true;
    return {0., std::copysign(headingPulseSpeed_, error)};
}

VelocityCommand GoalPointController::benchCommand(const ControlInput& input, const GoalPointEvaluation& result)
{
    auto command = result.command;
    const double forwardMinimum = config_.bench.forwardMinimumMetersPerSecond;
    const double turnMinimum = config_.bench.turnMinimumRadiansPerSecond;
    if (result.state == GoalControlState::Arrived) {
        // Keep publishing zero while confirming the pose with two distinct
        // captures taken after the last motion had time to settle.
        state_ = config_.alignFinalHeading ? GoalControlState::AligningHeading : GoalControlState::Approaching;
        if (settled(input, PrecisionPhase::Arrival)) {
            if (arrivalObservedAt_ && *input.robot.poseUpdatedAt - *arrivalObservedAt_ >= ArrivalObservationSpacing)
                state_ = GoalControlState::Arrived;
            else if (!arrivalObservedAt_)
                arrivalObservedAt_ = input.robot.poseUpdatedAt;
        }
        return {};
    }
    if (result.state == GoalControlState::AligningHeading && turnMinimum > 0.
        && (precisionPhase_ == PrecisionPhase::Heading || std::abs(result.error.finalHeadingRadians)
            <= turnMinimum * TurnBrakingHorizonSeconds + config_.headingTolerance.value))
        return turnPulse(input, PrecisionPhase::Heading, result.error.finalHeadingRadians, command.angularRadiansPerSecond);
    const bool nearPosition = result.error.distanceMeters
        <= forwardMinimum * BrakingHorizonSeconds + config_.positionTolerance.value;
    if (nearPosition && forwardMinimum > 0. && turnMinimum > 0.
        && (result.state == GoalControlState::Approaching || result.state == GoalControlState::TurningToPoint)
        && std::abs(result.error.bearingRadians) > PrecisionBearingLimit) {
        if (!config_.bench.continuousBearingCorrection
            && (precisionPhase_ == PrecisionPhase::Bearing || std::abs(result.error.bearingRadians)
                <= PrecisionBearingLimit + turnMinimum * TurnBrakingHorizonSeconds))
            return turnPulse(input, PrecisionPhase::Bearing, result.error.bearingRadians, command.angularRadiansPerSecond);
        clearPrecision();
        return {0., std::copysign(std::max(std::abs(command.angularRadiansPerSecond), turnMinimum),
                                  result.error.bearingRadians)};
    }
    if (command.linearMetersPerSecond > 0. && forwardMinimum > 0.) {
        command.linearMetersPerSecond = std::max(forwardMinimum, command.linearMetersPerSecond);
        if (nearPosition) {
            if (!settled(input, PrecisionPhase::Position)) return {};
            pulseSent_ = true;
            return command;
        }
    }
    clearPrecision();
    if (command.linearMetersPerSecond == 0. && command.angularRadiansPerSecond != 0. && turnMinimum > 0.)
        command.angularRadiansPerSecond = std::copysign(
            std::max(std::abs(command.angularRadiansPerSecond), turnMinimum), command.angularRadiansPerSecond);
    return command;
}

} // namespace micro_robot
