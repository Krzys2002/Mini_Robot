#pragma once

#include "control/IController.hpp"

#include <vector>

namespace micro_robot {

struct BenchMotionTuning {
    // Zero disables that axis. These are cruise/breakaway settings, not
    // minimum magnitudes for individual near-goal corrections.
    double forwardMinimumMetersPerSecond{};
    double turnMinimumRadiansPerSecond{};
    // Path waypoints need a bearing for the next forward move, without
    // precision alignment to a final heading.
    bool continuousBearingCorrection{};
};

struct GoalPointControllerConfig {
    double positionGainPerSecond{};
    double bearingGainPerSecond{};
    double finalHeadingGainPerSecond{};
    // Policy-side caps duplicate ControlLoopConfig caps; application composition
    // should source both pairs from the same configured limits.
    double maximumLinearMetersPerSecond{};
    double maximumAngularRadiansPerSecond{};
    Meters positionTolerance{};
    Radians headingTolerance{};
    Radians turnInPlaceAngle{};
    bool alignFinalHeading{true}; // false selects a position-only goal.
    // Zero selects twice the entry tolerance. A larger exit radius keeps
    // measurement jitter from switching heading alignment back to approach.
    Meters positionExitTolerance{};
    BenchMotionTuning bench{};
    // Bench only (calculate() with bench minimums). Inside this radius a goal
    // behind the robot is approached in reverse rather than by turning around to
    // face a point a few centimetres away; reversing continues out to one position
    // tolerance beyond it. Zero selects twice the exit tolerance.
    Meters reverseApproachRadius{};
    // Bench only. Seconds from a command to the motion it causes. The pose is
    // extrapolated by its measured velocity while sent motion is still to play out,
    // and settling and stall waits are extended past it. Zero disables prediction
    // and keeps the base waits.
    double actuationLagSeconds{};
    // Bench only. Adapts calculate() to the measured plant: lag prediction and
    // waits, reverse approach, breakaway kicks, position-pulse escalation, the
    // turning-centre estimate, the in-place turn ceiling and the forward-minimum
    // taper. Path following turns it off, keeping its forward-only approaches.
    bool compensatePlant{true};
};

enum class GoalControlState { TurningToPoint, Approaching, AligningHeading, Arrived };
struct GoalPointError {
    double worldXmeters{}, worldYmeters{};
    double forwardMeters{}, leftMeters{}, distanceMeters{};
    double bearingRadians{}, finalHeadingRadians{};
    // Bearing the controller steers on: bearingRadians, or the bearing from the
    // rear when a nearby goal behind the robot is approached in reverse.
    double steeringBearingRadians{};
    bool reversing{};
};
struct GoalPointEvaluation {
    GoalControlState state;
    GoalPointError error;
    VelocityCommand command;
};

// Forward-only baseline for evaluate(). Pure evaluation has no clock, GUI, transport or safety
// side effects. Bench calculate() with compensatePlant may reverse onto a goal just behind
// the robot, extrapolates the measured pose over the configured lag, and raises a turn or
// drive request that leaves the robot stationary until it breaks away. calculate() retains goal-phase state for hysteresis and can be
// reset between runs. Exactly opposite bearings choose CCW; otherwise turn along
// the shortest angular error. Arrival uses inclusive configured tolerances.
// ControlLoop remains responsible for freshness/session gates and command routing.
class GoalPointController final : public IController {
public:
    // Throws invalid_argument for invalid configuration. Bearing gain must exceed
    // position gain; turn-in-place threshold is in (0, pi/2]. No physical defaults.
    explicit GoalPointController(GoalPointControllerConfig config);
    // Stateless proportional evaluation. calculate() adds bench sequencing
    // when enabled and owns the state for a run.
    [[nodiscard]] std::optional<GoalPointEvaluation> evaluate(const Pose2D& measured,
                                                             const Pose2D& target) const noexcept;
    [[nodiscard]] std::optional<VelocityCommand> calculate(const ControlInput& input) override;
    [[nodiscard]] bool commandIsPulse() const noexcept override { return pulseSent_; }
    [[nodiscard]] const GoalPointControllerConfig& config() const noexcept { return config_; }
    [[nodiscard]] std::optional<GoalControlState> controlState() const noexcept { return state_; }
    void reset() noexcept;
private:
    enum class PrecisionPhase { None, Position, Bearing, Heading, Arrival };
    struct BenchContext {
        bool useInnerTolerance{};
        bool reverseNearGoal{};
        bool wasReversing{};
        // Heading pulses have overshot the target both ways: the plant's smallest
        // turn is coarser than the inner band, so the configured tolerance applies.
        bool relaxHeading{};
        // Tracked point's distance from the goal and from the turning centre when
        // the centre is steered instead; arrival also requires the tracked point
        // inside the position tolerance.
        double trackedDistance{};
        double trackedOffset{};
    };
    [[nodiscard]] std::optional<GoalPointEvaluation> evaluateWithPreviousState(
        const Pose2D& measured, const Pose2D& target,
        std::optional<GoalControlState> previousState, BenchContext bench) const noexcept;
    [[nodiscard]] Pose2D predicted(const ControlInput& input);
    void updateTurningCentre(const ControlInput& input);
    [[nodiscard]] bool turningCentreKnown() const noexcept;
    [[nodiscard]] Pose2D turningCentre(const Pose2D& tracked) const noexcept;
    [[nodiscard]] Duration afterLag(Duration base, Duration margin) const noexcept;
    [[nodiscard]] VelocityCommand breakaway(const ControlInput& input, VelocityCommand command);
    GoalPointControllerConfig config_;
    std::optional<GoalControlState> state_;
    [[nodiscard]] VelocityCommand benchCommand(const ControlInput& input, const GoalPointEvaluation& result);
    [[nodiscard]] VelocityCommand turnPulse(const ControlInput& input, PrecisionPhase phase,
                                            double error, double proportionalTurn);
    [[nodiscard]] bool settled(const ControlInput& input, PrecisionPhase phase);
    void clearPrecision() noexcept;
    PrecisionPhase precisionPhase_{PrecisionPhase::None};
    std::optional<Timestamp> zeroSince_;
    static constexpr double BenchPositionEntryFraction = .8;
    std::optional<Timestamp> arrivalObservedAt_;
    std::optional<Timestamp> outsideArrivalBandAt_;
    std::optional<double> headingBeforePulse_;
    double headingPulseSpeed_{};
    bool pulseSent_{};
    bool reversing_{};
    bool headingBracketed_{};
    // Directions heading pulses have overshot the target in: 1 from above, 2 from below.
    int headingOvershoots_{};
    // Position pulse escalation while pulses leave the robot in place.
    std::optional<Pose2D> positionBeforePulse_;
    double positionPulseSpeed_{};
    double pulseBreakaway_{}; // Last heading pulse speed that moved the robot.
    struct Observation { Timestamp at; Pose2D pose; double heading; };
    std::vector<Observation> history_; // Recent distinct captures, unwrapped heading.
    // A continuous request that has not moved the robot yet.
    struct Stall {
        int kind{};          // +-1 turn in place, +-2 drive.
        Pose2D reference;
        Timestamp since;     // Start of the current observation window.
        double kick{};       // Magnitude of the last kick; zero before the first.
        std::optional<Timestamp> kickUntil{};
    };
    std::optional<Timestamp> lastMotionAt_; // Last cycle that requested motion.
    std::optional<Timestamp> lastLinearAt_; // Last cycle that requested translation.
    // Tracked point relative to the point the robot turns about, in the body
    // frame, from in-place turns: a weighted average of chord estimates.
    std::optional<Observation> centreAnchor_;
    std::optional<Timestamp> lastCentreSampleAt_;
    double centreForward_{}, centreLeft_{}, centreWeight_{};
    std::optional<Stall> stall_;
    double learnedTurnBreakaway_{};
    double learnedDriveBreakaway_{};
};

} // namespace micro_robot
