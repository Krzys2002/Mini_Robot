#pragma once

#include "control/IController.hpp"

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
};

enum class GoalControlState { TurningToPoint, Approaching, AligningHeading, Arrived };
struct GoalPointError {
    double worldXmeters{}, worldYmeters{};
    double forwardMeters{}, leftMeters{}, distanceMeters{};
    double bearingRadians{}, finalHeadingRadians{};
};
struct GoalPointEvaluation {
    GoalControlState state;
    GoalPointError error;
    VelocityCommand command;
};

// Forward-only baseline. Pure evaluation has no clock, GUI, transport or safety
// side effects. calculate() retains goal-phase state for hysteresis and can be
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
    [[nodiscard]] std::optional<GoalPointEvaluation> evaluateWithPreviousState(
        const Pose2D& measured, const Pose2D& target,
        std::optional<GoalControlState> previousState, bool useInnerTolerance = false) const noexcept;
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
};

} // namespace micro_robot
