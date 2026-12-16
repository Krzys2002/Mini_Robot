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
// Waits for the outcome of a command extend this far past the actuation lag: the
// motion itself, braking, and one capture.
constexpr auto SettleAfterLag = 150ms;
constexpr auto ArrivalSettleAfterLag = 250ms;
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
// Near the goal 1 mm of capture jitter moves the bearing by about 0.07 rad. Once
// bearing pulses have started they continue until the bearing is this far inside
// the limit, so jitter cannot alternate them with position moves and restart their
// escalation on every capture.
constexpr double PrecisionBearingHysteresis = .1;
// Likewise a precision phase near the goal holds out to this much beyond the
// near-position radius, so jitter at the radius cannot alternate pulses with
// continuous turns and restart both escalations.
constexpr double NearPositionHysteresis = .005;
// Reverse onto a nearby goal past 90 degrees off the nose, with hysteresis so
// measurement noise around a sideways goal cannot alternate the direction.
constexpr double ReverseHysteresis = .3;
// Velocity for pose prediction comes from captures at least this far apart. The
// deadbands keep a stationary robot's capture jitter from being extrapolated.
constexpr auto VelocityWindow = 120ms;
constexpr auto MaximumVelocitySpan = 400ms;
constexpr auto MaximumPredictedAge = 300ms;
constexpr double PredictionLinearDeadband = .015;
constexpr double PredictionTurnDeadband = .6;
constexpr double PredictionLinearLimit = .5;
constexpr double PredictionTurnLimit = 15.;
// Static friction: a request that has not moved the robot within the lag window
// gets a short kick above it, then the window restarts. Each unanswered kick is
// stronger; the level that started motion is remembered for the next stall. A stall
// whose kicks reached the cap teaches nothing (the robot was held, not breaking
// away), and once a level is known one stall raises it by at most one step. A kick
// stays short because motion is only seen one lag after it starts.
constexpr auto StallWindow = 400ms;
constexpr auto StallWindowAfterLag = 150ms;
constexpr auto KickDuration = 100ms;
constexpr double TurnKickStep = .3;
constexpr double DriveKickStep = .01;
constexpr double BreakawayHeadingChange = .05;
constexpr double BreakawayDistance = .004;
// A position pulse that moved the tracked point less than this left the robot in
// place; the next one is a drive kick step stronger.
constexpr double DetectablePositionChange = .002;
// With the turning centre in place, a remaining heading error that swings the
// tracked point by more than this fraction of the position tolerance is turned
// out; a smaller one leaves room to bring the centre further in instead.
constexpr double TrackedSwingFraction = .5;
// Continuous in-place turns stay within this multiple of the sustain minimum: an
// already turning robot speeds up steeply above it, which with the actuation lag
// overshoots. Kicks may exceed it to break away from rest.
constexpr double InPlaceTurnCeilingFactor = 1.5;
// Turning-centre estimate. In an in-place turn the tracked point moves on a
// circle around the point the robot turns about; two captures with a heading
// change give the tracked point's body-frame offset from it, with an error that
// shrinks with the chord 2 sin(dHeading / 2).
constexpr double MinimumCentreChord = .5;
constexpr double MaximumCentreOffset = .03;   // Beyond this a sample is not an in-place turn.
constexpr double CentreWeightDecay = .8;
constexpr double MinimumCentreWeight = .4;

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
    if (config_.reverseApproachRadius.value == 0.0)
        config_.reverseApproachRadius = Meters{2.0 * config_.positionExitTolerance.value};
    if (!std::isfinite(config_.reverseApproachRadius.value) || config_.reverseApproachRadius.value < 0.
        || !std::isfinite(config.actuationLagSeconds) || config.actuationLagSeconds < 0.
        || config.actuationLagSeconds > 1.)
        throw std::invalid_argument("Reverse approach radius must be finite and nonnegative; actuation lag must be in [0, 1] s");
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
    return evaluateWithPreviousState(measured, target, std::nullopt, BenchContext{});
}

std::optional<GoalPointEvaluation> GoalPointController::evaluateWithPreviousState(
    const Pose2D& measured, const Pose2D& target,
    std::optional<GoalControlState> previousState, BenchContext bench) const noexcept
{
    const bool useInnerTolerance = bench.useInnerTolerance;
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
    error.steeringBearingRadians = error.bearingRadians;
    const bool holdingGoalRegion = previousState == GoalControlState::AligningHeading
        || previousState == GoalControlState::Arrived;
    const double positionEntry = config_.positionTolerance.value * (useInnerTolerance ? BenchPositionEntryFraction : 1.);
    const double positionLimit = holdingGoalRegion
        ? config_.positionExitTolerance.value : positionEntry;
    if (distance <= positionLimit) {
        const double headingLimit = config_.headingTolerance.value * (useInnerTolerance && !bench.relaxHeading ? .6 : 1.);
        if (config_.alignFinalHeading && std::abs(error.finalHeadingRadians) > headingLimit)
            return GoalPointEvaluation{GoalControlState::AligningHeading, error,
                {0.0, boundedProportional(config_.finalHeadingGainPerSecond, error.finalHeadingRadians,
                                          config_.maximumAngularRadiansPerSecond)}};
        // Bench alignment keeps the larger exit radius while turning, but
        // an aligned robot still has to be inside its position tolerance.
        if (!useInnerTolerance || distance <= config_.positionTolerance.value) {
            if (bench.trackedDistance <= config_.positionTolerance.value)
                return GoalPointEvaluation{GoalControlState::Arrived, error, {}};
            // The turning centre is in place but the tracked point is not. A large
            // swing from the remaining heading error is turned out without moving
            // the centre; a small one, which pulses may not resolve, is closed by
            // approaching with the centre instead.
            const double swing = 2. * bench.trackedOffset * std::sin(std::abs(error.finalHeadingRadians) / 2.);
            if (swing > TrackedSwingFraction * config_.positionTolerance.value)
                return GoalPointEvaluation{GoalControlState::AligningHeading, error,
                    {0.0, boundedProportional(config_.finalHeadingGainPerSecond, error.finalHeadingRadians,
                                              config_.maximumAngularRadiansPerSecond)}};
        }
    }
    // A goal a few centimetres behind is usually an overshoot: backing onto it
    // avoids a half turn whose rotation centre is not the tracked point.
    // Reversing continues one position tolerance past the radius so readings
    // around it cannot alternate between reversing and turning around.
    const double reverseRadius = config_.reverseApproachRadius.value
        + (bench.wasReversing ? config_.positionTolerance.value : 0.);
    if (bench.reverseNearGoal && distance <= reverseRadius
        && std::abs(error.bearingRadians) > std::numbers::pi / 2.0
            + (bench.wasReversing ? -ReverseHysteresis : ReverseHysteresis)) {
        error.reversing = true;
        error.steeringBearingRadians = normalizeAngle(Radians{error.bearingRadians - std::numbers::pi}).value;
    }
    const double steering = error.steeringBearingRadians;
    const double angular = boundedProportional(config_.bearingGainPerSecond, steering,
                                               config_.maximumAngularRadiansPerSecond);
    if (std::abs(steering) >= config_.turnInPlaceAngle.value)
        return GoalPointEvaluation{GoalControlState::TurningToPoint, error, {0.0, angular}};
    const double approachScale = std::clamp(1.0 - std::abs(steering)
        / config_.turnInPlaceAngle.value, 0.0, 1.0);
    const double linear = (error.reversing ? -1.0 : 1.0) * boundedProportional(config_.positionGainPerSecond,
        distance, config_.maximumLinearMetersPerSecond) * approachScale;
    return GoalPointEvaluation{GoalControlState::Approaching, error, {linear, angular}};
}

std::optional<VelocityCommand> GoalPointController::calculate(const ControlInput& input)
{
    if (!input.robot.pose || input.tracking.status != TrackingStatus::Fresh) return {};
    const bool bench = config_.bench.forwardMinimumMetersPerSecond > 0. || config_.bench.turnMinimumRadiansPerSecond > 0.;
    const bool compensate = bench && config_.compensatePlant;
    auto measured = compensate ? predicted(input) : *input.robot.pose;
    auto target = input.target;
    double trackedDistance = 0., trackedOffset = 0.;
    if (compensate && config_.alignFinalHeading) {
        updateTurningCentre(input);
        // Steer the point the robot turns about onto where it must stand for the
        // tracked point to reach the goal at the goal heading. Turning in place
        // then holds the position instead of swinging the tracked point out of
        // the goal region; at the goal heading both errors are the same.
        if (turningCentreKnown()) {
            trackedDistance = std::hypot(target.x.value - measured.x.value, target.y.value - measured.y.value);
            trackedOffset = std::hypot(centreForward_, centreLeft_);
            measured = turningCentre(measured);
            target = turningCentre(target);
        }
    }
    const auto result = evaluateWithPreviousState(measured, target, state_,
        {bench, compensate, reversing_, compensate && headingBracketed_, trackedDistance, trackedOffset});
    if (!result) return std::nullopt;
    const bool confirmingPosition = !config_.alignFinalHeading && precisionPhase_ == PrecisionPhase::Arrival;
    if (confirmingPosition && result->error.distanceMeters > config_.positionTolerance.value * BenchPositionEntryFraction
        && result->error.distanceMeters <= config_.positionExitTolerance.value) {
        // Keep still through a brief excursion. A sustained displacement can
        // resume approach, but only in-band observations can confirm arrival.
        arrivalObservedAt_.reset();
        if (!outsideArrivalBandAt_) outsideArrivalBandAt_ = input.robot.poseUpdatedAt;
        if (!outsideArrivalBandAt_ || !input.robot.poseUpdatedAt
            || *input.robot.poseUpdatedAt - *outsideArrivalBandAt_ < afterLag(ArrivalSettleDuration, ArrivalSettleAfterLag))
            return compensate ? breakaway(input, {}) : VelocityCommand{};
    }
    outsideArrivalBandAt_.reset();
    state_ = result->state;
    reversing_ = result->error.reversing;
    if (!bench) return result->command;
    const auto command = benchCommand(input, *result);
    return compensate ? breakaway(input, command) : command;
}

void GoalPointController::updateTurningCentre(const ControlInput& input)
{
    if (!input.robot.poseUpdatedAt) return;
    const auto at = *input.robot.poseUpdatedAt;
    if (lastCentreSampleAt_ && at <= *lastCentreSampleAt_) return;
    lastCentreSampleAt_ = at;
    const auto& pose = *input.robot.pose;
    // Only captures after any translation has played out belong to an in-place turn.
    const auto quiet = afterLag(SettleDuration, SettleAfterLag);
    if (lastLinearAt_ && at < *lastLinearAt_ + quiet) { centreAnchor_.reset(); return; }
    if (!centreAnchor_) { centreAnchor_ = Observation{at, pose, pose.heading.value}; return; }
    const auto& anchor = *centreAnchor_;
    const double delta = normalizeAngle(Radians{pose.heading.value - anchor.pose.heading.value}).value;
    const double chord = 2. * std::sin(delta / 2.);
    if (std::abs(chord) < MinimumCentreChord) return;
    const double middle = anchor.pose.heading.value + delta / 2.;
    const double dx = pose.x.value - anchor.pose.x.value, dy = pose.y.value - anchor.pose.y.value;
    const double forward = (-std::sin(middle) * dx + std::cos(middle) * dy) / chord;
    const double left = (-std::cos(middle) * dx - std::sin(middle) * dy) / chord;
    centreAnchor_ = Observation{at, pose, pose.heading.value};
    if (!std::isfinite(forward) || !std::isfinite(left) || std::hypot(forward, left) > MaximumCentreOffset) return;
    const double weight = chord * chord;
    const double previous = centreWeight_ * CentreWeightDecay;
    centreWeight_ = previous + weight;
    centreForward_ = (centreForward_ * previous + forward * weight) / centreWeight_;
    centreLeft_ = (centreLeft_ * previous + left * weight) / centreWeight_;
}

bool GoalPointController::turningCentreKnown() const noexcept { return centreWeight_ >= MinimumCentreWeight; }

Pose2D GoalPointController::turningCentre(const Pose2D& tracked) const noexcept
{
    const double c = std::cos(tracked.heading.value), s = std::sin(tracked.heading.value);
    return {Meters{tracked.x.value - (c * centreForward_ - s * centreLeft_)},
            Meters{tracked.y.value - (s * centreForward_ + c * centreLeft_)}, tracked.heading};
}

Duration GoalPointController::afterLag(Duration base, Duration margin) const noexcept
{
    if (!config_.compensatePlant) return base;
    const auto lag = std::chrono::duration_cast<Duration>(std::chrono::duration<double>(config_.actuationLagSeconds));
    return std::max(base, lag + margin);
}

Pose2D GoalPointController::predicted(const ControlInput& input)
{
    const auto& pose = *input.robot.pose;
    if (!input.robot.poseUpdatedAt) return pose;
    const auto at = *input.robot.poseUpdatedAt;
    if (!history_.empty() && at < history_.back().at) history_.clear();
    if (history_.empty() || at > history_.back().at) {
        const double heading = history_.empty() ? pose.heading.value : history_.back().heading
            + normalizeAngle(Radians{pose.heading.value - history_.back().pose.heading.value}).value;
        history_.push_back({at, pose, heading});
    }
    // Keep the newest capture that is at least one window older than the latest.
    while (history_.size() > 2 && at - history_[1].at >= VelocityWindow) history_.erase(history_.begin());
    // Precision phases wait for the robot to settle; extrapolation only adds noise there.
    if (config_.actuationLagSeconds <= 0. || precisionPhase_ != PrecisionPhase::None || history_.size() < 2)
        return pose;
    const auto& oldest = history_.front();
    const auto& newest = history_.back();
    if (newest.at - oldest.at < VelocityWindow || newest.at - oldest.at > MaximumVelocitySpan) return pose;
    const double span = std::chrono::duration<double>(newest.at - oldest.at).count();
    double vx = (newest.pose.x.value - oldest.pose.x.value) / span;
    double vy = (newest.pose.y.value - oldest.pose.y.value) / span;
    double turn = (newest.heading - oldest.heading) / span;
    const double speed = std::hypot(vx, vy);
    if (!std::isfinite(speed) || !std::isfinite(turn)) return pose;
    if (speed < PredictionLinearDeadband) vx = vy = 0.;
    else if (speed > PredictionLinearLimit) { vx *= PredictionLinearLimit / speed; vy *= PredictionLinearLimit / speed; }
    if (std::abs(turn) < PredictionTurnDeadband) turn = 0.;
    turn = std::clamp(turn, -PredictionTurnLimit, PredictionTurnLimit);
    // The measured motion continues until the last motion request has played out.
    if (!lastMotionAt_) return pose;
    const auto horizon = std::chrono::duration_cast<Duration>(std::chrono::duration<double>(config_.actuationLagSeconds));
    const auto age = std::clamp<Duration>(input.cycleAt - at, Duration::zero(), MaximumPredictedAge);
    const auto remaining = std::clamp<Duration>(*lastMotionAt_ + horizon - at, Duration::zero(), age + horizon);
    const double lookahead = std::chrono::duration<double>(remaining).count();
    return {Meters{pose.x.value + vx * lookahead}, Meters{pose.y.value + vy * lookahead},
            normalizeAngle(Radians{pose.heading.value + turn * lookahead})};
}

VelocityCommand GoalPointController::breakaway(const ControlInput& input, VelocityCommand command)
{
    const int kind = command.linearMetersPerSecond != 0. ? (command.linearMetersPerSecond > 0. ? 2 : -2)
        : command.angularRadiansPerSecond != 0. ? (command.angularRadiansPerSecond > 0. ? 1 : -1) : 0;
    if (kind != 0) lastMotionAt_ = input.cycleAt;
    if (command.linearMetersPerSecond != 0.) lastLinearAt_ = input.cycleAt;
    // Pulses have their own escalation; zero requests and new directions restart the watch.
    if (kind == 0 || pulseSent_ || !input.robot.poseUpdatedAt) { stall_.reset(); return command; }
    const auto& measured = *input.robot.pose;
    const auto observedAt = *input.robot.poseUpdatedAt;
    if (!stall_ || stall_->kind != kind) {
        stall_ = Stall{kind, measured, observedAt};
        return command;
    }
    const bool turning = std::abs(kind) == 1;
    double& learned = turning ? learnedTurnBreakaway_ : learnedDriveBreakaway_;
    const double cap = turning ? config_.maximumAngularRadiansPerSecond : config_.maximumLinearMetersPerSecond;
    const double step = turning ? TurnKickStep : DriveKickStep;
    const double turned = std::abs(normalizeAngle(Radians{measured.heading.value - stall_->reference.heading.value}).value);
    const double moved = std::hypot(measured.x.value - stall_->reference.x.value,
                                    measured.y.value - stall_->reference.y.value);
    if (turned >= BreakawayHeadingChange || moved >= BreakawayDistance) {
        if (stall_->kick > 0. && stall_->kick < cap)
            learned = learned > 0. ? std::min(stall_->kick, learned + step) : stall_->kick;
        stall_ = Stall{kind, measured, observedAt};
        return command;
    }
    double& requested = turning ? command.angularRadiansPerSecond : command.linearMetersPerSecond;
    if (stall_->kickUntil && input.cycleAt < *stall_->kickUntil) {
        requested = std::copysign(std::max(std::abs(requested), stall_->kick), requested);
        return command;
    }
    if (observedAt - stall_->since < afterLag(StallWindow, StallWindowAfterLag)) return command;
    stall_->kick = std::min(cap, stall_->kick > 0. ? stall_->kick + step : std::max(std::abs(requested) + step, learned));
    stall_->kickUntil = input.cycleAt + KickDuration;
    stall_->since = input.cycleAt;
    requested = std::copysign(std::max(std::abs(requested), stall_->kick), requested);
    return command;
}

void GoalPointController::reset() noexcept
{
    state_.reset();
    clearPrecision();
    reversing_ = false;
    pulseBreakaway_ = 0.;
    lastMotionAt_.reset();
    lastLinearAt_.reset();
    centreAnchor_.reset();
    lastCentreSampleAt_.reset();
    centreForward_ = centreLeft_ = centreWeight_ = 0.;
    history_.clear();
    stall_.reset();
}

void GoalPointController::clearPrecision() noexcept
{
    precisionPhase_ = PrecisionPhase::None;
    zeroSince_.reset();
    arrivalObservedAt_.reset();
    outsideArrivalBandAt_.reset();
    headingBeforePulse_.reset();
    headingPulseSpeed_ = InitialHeadingPulse;
    headingBracketed_ = false;
    headingOvershoots_ = 0;
    positionBeforePulse_.reset();
    positionPulseSpeed_ = 0.;
    pulseSent_ = false;
}

bool GoalPointController::settled(const ControlInput& input, PrecisionPhase phase)
{
    if (precisionPhase_ != phase) {
        // Noise can move a nearly aligned robot between heading pulses and arrival
        // confirmation on every capture; keep the pulse escalation across that.
        const bool headingAndArrival = (precisionPhase_ == PrecisionPhase::Heading && phase == PrecisionPhase::Arrival)
            || (precisionPhase_ == PrecisionPhase::Arrival && phase == PrecisionPhase::Heading);
        precisionPhase_ = phase;
        arrivalObservedAt_.reset();
        if (!headingAndArrival) {
            headingBeforePulse_.reset();
            headingPulseSpeed_ = InitialHeadingPulse;
            headingBracketed_ = false;
            headingOvershoots_ = 0;
            positionBeforePulse_.reset();
            positionPulseSpeed_ = 0.;
        }
    }
    // One control period of motion, then zero until a new image has been
    // captured after the settling interval. An older image cannot end the hold.
    if (pulseSent_ || !zeroSince_) {
        pulseSent_ = false;
        zeroSince_ = input.cycleAt;
        return false;
    }
    const auto settleDuration = phase == PrecisionPhase::Arrival ? afterLag(ArrivalSettleDuration, ArrivalSettleAfterLag)
                                                                  : afterLag(SettleDuration, SettleAfterLag);
    return input.robot.poseUpdatedAt && *input.robot.poseUpdatedAt >= *zeroSince_ + settleDuration;
}

VelocityCommand GoalPointController::turnPulse(const ControlInput& input, PrecisionPhase phase,
                                                double error, double proportionalTurn)
{
    if (!settled(input, phase)) return {};
    const double floor = config_.bench.turnMinimumRadiansPerSecond;
    // Pulses may escalate past the sustain minimum up to the cap: from rest the
    // robot can need more than the minimum that keeps a turn going.
    const bool compensate = config_.compensatePlant;
    const double limit = compensate ? config_.maximumAngularRadiansPerSecond : floor;
    if (headingBeforePulse_) {
        const double change = std::copysign(1., *headingBeforePulse_)
            * normalizeAngle(Radians{*headingBeforePulse_ - error}).value;
        if (change < DetectableHeadingChange) {
            headingPulseSpeed_ += HeadingPulseIncrease;
        } else {
            pulseBreakaway_ = pulseBreakaway_ > 0. ? std::min(pulseBreakaway_, headingPulseSpeed_) : headingPulseSpeed_;
            if (phase == PrecisionPhase::Heading && std::signbit(error) != std::signbit(*headingBeforePulse_)) {
                headingOvershoots_ |= std::signbit(error) ? 1 : 2;
                headingBracketed_ = headingOvershoots_ == 3;
            }
            headingPulseSpeed_ *= std::clamp(std::abs(error) / change, .35, 1.35);
        }
    } else {
        headingPulseSpeed_ = std::max(InitialHeadingPulse, 1.5 * std::abs(proportionalTurn));
    }
    // Below the speed that last moved the robot a pulse is likely lost to static friction.
    const double lower = std::min(limit, std::max(std::min(MinimumHeadingPulse, floor),
                                                  compensate ? .9 * pulseBreakaway_ : 0.));
    headingPulseSpeed_ = std::clamp(headingPulseSpeed_, lower, limit);
    headingBeforePulse_ = error;
    pulseSent_ = true;
    return {0., std::copysign(headingPulseSpeed_, error)};
}

VelocityCommand GoalPointController::benchCommand(const ControlInput& input, const GoalPointEvaluation& result)
{
    auto command = result.command;
    const double forwardMinimum = config_.bench.forwardMinimumMetersPerSecond;
    const double turnMinimum = config_.bench.turnMinimumRadiansPerSecond;
    const bool compensate = config_.compensatePlant;
    const auto inPlaceTurn = [&](double requested) {
        return compensate ? std::clamp(std::abs(requested), turnMinimum, InPlaceTurnCeilingFactor * turnMinimum)
                          : std::max(std::abs(requested), turnMinimum);
    };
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
        <= forwardMinimum * BrakingHorizonSeconds + config_.positionTolerance.value
            + (compensate && precisionPhase_ != PrecisionPhase::None ? NearPositionHysteresis : 0.);
    const double steering = result.error.steeringBearingRadians;
    const double bearingLimit = PrecisionBearingLimit
        - (compensate && precisionPhase_ == PrecisionPhase::Bearing ? PrecisionBearingHysteresis : 0.);
    if (nearPosition && forwardMinimum > 0. && turnMinimum > 0.
        && (result.state == GoalControlState::Approaching || result.state == GoalControlState::TurningToPoint)
        && std::abs(steering) > bearingLimit) {
        if (!config_.bench.continuousBearingCorrection
            && (precisionPhase_ == PrecisionPhase::Bearing || std::abs(steering)
                <= PrecisionBearingLimit + turnMinimum * TurnBrakingHorizonSeconds))
            return turnPulse(input, PrecisionPhase::Bearing, steering, command.angularRadiansPerSecond);
        clearPrecision();
        return {0., std::copysign(inPlaceTurn(command.angularRadiansPerSecond), steering)};
    }
    // Far off the steering bearing a request tapered below the minimum turns in
    // place instead: raising it to the minimum would drive a wide arc.
    if (compensate && command.linearMetersPerSecond != 0. && forwardMinimum > 0.
        && std::abs(command.linearMetersPerSecond) < forwardMinimum
        && std::abs(steering) > config_.turnInPlaceAngle.value / 2.)
        command.linearMetersPerSecond = 0.;
    if (command.linearMetersPerSecond != 0. && forwardMinimum > 0.) {
        command.linearMetersPerSecond = std::copysign(
            std::max(forwardMinimum, std::abs(command.linearMetersPerSecond)), command.linearMetersPerSecond);
        if (nearPosition) {
            if (!settled(input, PrecisionPhase::Position)) return {};
            if (compensate) {
                // A pulse that left the robot in place was lost to static friction;
                // the next one is stronger, up to the cap. One that moved it lets
                // the next one step back down, so a raised level does not persist.
                const auto& pose = *input.robot.pose;
                if (positionBeforePulse_) {
                    const bool moved = std::hypot(pose.x.value - positionBeforePulse_->x.value,
                        pose.y.value - positionBeforePulse_->y.value) >= DetectablePositionChange;
                    positionPulseSpeed_ = moved ? std::max(0., positionPulseSpeed_ - DriveKickStep)
                        : std::min(config_.maximumLinearMetersPerSecond,
                                   std::max(positionPulseSpeed_, std::abs(command.linearMetersPerSecond)) + DriveKickStep);
                }
                positionBeforePulse_ = pose;
                command.linearMetersPerSecond = std::copysign(
                    std::max(positionPulseSpeed_, std::abs(command.linearMetersPerSecond)), command.linearMetersPerSecond);
            }
            pulseSent_ = true;
            return command;
        }
    }
    clearPrecision();
    if (command.linearMetersPerSecond == 0. && command.angularRadiansPerSecond != 0. && turnMinimum > 0.)
        command.angularRadiansPerSecond = std::copysign(inPlaceTurn(command.angularRadiansPerSecond),
                                                        command.angularRadiansPerSecond);
    return command;
}

} // namespace micro_robot
