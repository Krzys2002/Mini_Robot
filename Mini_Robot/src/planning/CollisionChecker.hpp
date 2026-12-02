#pragma once

#include "common/Pose2D.hpp"
#include "planning/ClearanceField.hpp"

#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

namespace micro_robot {

// Arc samples are spaced at most this many cells apart, so the half-spacing
// bound stays within a quarter cell.
inline constexpr double kArcSampleSpacingCells = 0.5;
// Arcs needing more samples than this are refused instead of checked partially.
inline constexpr std::size_t kMaxArcSamples = 10'000;
// Keep-out discs per checker; bounds the analytic work per query.
inline constexpr std::size_t kMaxKeepOutDiscs = 64;

// Another robot (or any analytic round obstacle) that the ego robot must avoid.
// The radius covers that robot's own footprint and uncertainty only: the ego
// footprint radius and safety margin are added by the checker, so the margin is
// counted once.
struct KeepOutDisc {
    WorldPoint2D centre;
    Meters radius{};
};

enum class CollisionCheckerError {
    MissingField,
    InvalidFootprint,   // See validateRobotFootprint.
    InvalidKeepOutDisc, // Non-finite centre or radius, or a negative radius.
    TooManyKeepOutDiscs,
};

enum class CollisionStatus {
    Clear,
    Blocked,             // Some point violates the required clearance.
    OutOfBounds,         // A queried point lies outside the workspace bounds.
    InvalidInput,        // Non-finite coordinate, heading, curvature or length.
    SampleLimitExceeded, // An arc needs more than kMaxArcSamples samples.
};

// Outcome of one query. minExcess is the smallest clearance beyond the
// footprint's required() over the checked geometry (negative when Blocked); it is
// set for Clear and Blocked only.
struct CollisionCheck {
    CollisionStatus status{CollisionStatus::InvalidInput};
    std::optional<Meters> minExcess;

    [[nodiscard]] bool clear() const noexcept { return status == CollisionStatus::Clear; }
};

// Shared clearance rule for robot-centre geometry against one ClearanceField and
// a set of keep-out discs. A robot centre p is admissible when
//
//     g(p) >= r + m   and   |p - c_j| >= r + R_j + m for every disc j,
//
// with r the footprint radius, m the safety margin and g the field's conservative
// clearance. Clear therefore guarantees that the true distance from every checked
// point to every blocking point and table edge is at least r + m.
//
// - Points use the cell containing them.
// - Segments use the supercover of [a, b], so every point of the segment is
//   checked with no sampling gap: a segment is Clear exactly when every covered
//   cell is admissible in the inflated grid and the analytic point-to-segment
//   distance to each disc is large enough.
// - Unicycle arcs are sampled at spacing delta <= kArcSampleSpacingCells cells,
//   both endpoints included, and every sample must clear r + m + delta / 2 to
//   both the field and the discs. Since clearance is 1-Lipschitz, the whole arc
//   then keeps r + m.
//
// Immutable and safe to share between threads; keeps the field alive. Qt-free.
class CollisionChecker final {
public:
    struct Build;

    [[nodiscard]] static Build create(std::shared_ptr<const ClearanceField> field, const RobotFootprint& footprint,
                                      std::vector<KeepOutDisc> discs = {});

    [[nodiscard]] const ClearanceField& field() const noexcept { return *field_; }
    [[nodiscard]] const RobotFootprint& footprint() const noexcept { return footprint_; }
    [[nodiscard]] const std::vector<KeepOutDisc>& discs() const noexcept { return discs_; }

    [[nodiscard]] CollisionCheck point(WorldPoint2D point) const;
    [[nodiscard]] CollisionCheck segment(WorldPoint2D a, WorldPoint2D b) const;
    // Arc driven from `start` over signed path length `length` (negative reverses)
    // with constant curvature (1/m, positive turning counter-clockwise when moving
    // forward); zero curvature is a straight line.
    [[nodiscard]] CollisionCheck arc(const Pose2D& start, double curvature, Meters length) const;

    // Arc point after signed path length s; exact for any curvature, including zero.
    [[nodiscard]] static WorldPoint2D arcPoint(const Pose2D& start, double curvature, double s) noexcept;

private:
    CollisionChecker(std::shared_ptr<const ClearanceField> field, const RobotFootprint& footprint,
                     std::vector<KeepOutDisc> discs)
        : field_(std::move(field)), footprint_(footprint), discs_(std::move(discs)) {}

    [[nodiscard]] double discExcess(WorldPoint2D point) const noexcept;

    std::shared_ptr<const ClearanceField> field_;
    RobotFootprint footprint_;
    std::vector<KeepOutDisc> discs_;
};

// Either a checker or the first rule its inputs failed, checked in enum order.
struct CollisionChecker::Build {
    std::optional<CollisionChecker> checker;
    std::optional<CollisionCheckerError> error;

    [[nodiscard]] explicit operator bool() const noexcept { return checker.has_value(); }
};

} // namespace micro_robot
