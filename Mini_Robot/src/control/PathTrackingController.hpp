#pragma once

#include "control/GoalPointController.hpp"
#include "world/Workspace.hpp"

#include <span>
#include <vector>

namespace micro_robot {

// Forward-only pure pursuit in the active metric frame. A run approaches the
// first waypoint, advances in drawing order, and stops at the last waypoint.
class PathTrackingController final : public IController {
public:
    static constexpr double DefaultLookaheadMeters = 0.06;
    static constexpr double MinimumSegmentMeters = 0.001;
    static constexpr auto NoProgressTimeout = std::chrono::seconds{8};

    explicit PathTrackingController(GoalPointControllerConfig config,
                                    Meters lookahead = Meters{DefaultLookaheadMeters});
    [[nodiscard]] bool setPath(std::span<const WorldPoint2D> points, const WorkspaceBounds& bounds);
    [[nodiscard]] std::optional<VelocityCommand> calculate(const ControlInput& input) override;
    [[nodiscard]] bool commandIsPulse() const noexcept override { return pulseRequested_; }
    [[nodiscard]] bool arrived() const noexcept { return arrived_; }
    [[nodiscard]] bool stalled() const noexcept { return stalled_; }
    [[nodiscard]] bool approachingStart() const noexcept { return approachingStart_; }
    [[nodiscard]] double progressMeters() const noexcept { return progress_; }
    [[nodiscard]] double lengthMeters() const noexcept { return path_.empty() ? 0.0 : path_.back().distance; }
    [[nodiscard]] double lookaheadMeters() const noexcept;
    [[nodiscard]] const std::optional<WorldPoint2D>& aimPoint() const noexcept { return aimPoint_; }
    [[nodiscard]] Pose2D destination() const noexcept;

private:
    struct Knot {
        WorldPoint2D point;
        double distance; // Cumulative arc length in metres.
    };

    [[nodiscard]] std::size_t segmentAt(double distance) const;
    [[nodiscard]] WorldPoint2D pointAt(double distance) const;
    void updateProgress(WorldPoint2D position, double lookahead);
    [[nodiscard]] bool checkProgress(double remaining, Timestamp now);
    static constexpr double ShortPathLookaheadFraction = 0.25;
    static constexpr double MinimumPursuitChordMeters = 1e-6;

    GoalPointController pointController_;
    Meters lookahead_;
    std::vector<Knot> path_;
    double progress_{};
    double bestRemaining_{};
    std::optional<Timestamp> lastProgressAt_;
    bool stalled_{};
    bool approachingStart_{true};
    bool arrived_{};
    bool pulseRequested_{};
    std::optional<WorldPoint2D> aimPoint_;
};

} // namespace micro_robot
