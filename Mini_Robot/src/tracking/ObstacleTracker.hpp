#pragma once

#include "common/Time.hpp"
#include "vision/ObstacleObservation.hpp"
#include "world/DetectedOccupancy.hpp"
#include "world/OccupancyGrid.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace micro_robot {

// PROVISIONAL bring-up values for the exact hysteresis filter (#95 95a). At the
// default 5 Hz detection period: 3 hits confirm in 600 ms, 2 misses certify an
// unverified cell Free in 400 ms and 10 misses clear an obstacle in 2 s. #96
// measures them on recorded fixtures.
inline constexpr std::uint16_t kDefaultObstacleConfirmAfterHits = 3;
inline constexpr std::uint16_t kDefaultObstacleInitFreeMisses = 2;
inline constexpr std::uint16_t kDefaultObstacleClearAfterMisses = 10;
inline constexpr std::uint16_t kDefaultObstacleTentativeClearMisses = 2;
inline constexpr std::chrono::milliseconds kDefaultObstacleTentativeWindow{600};
// An observation this old (now - capturedAt) or older is rejected as expired.
inline constexpr std::chrono::milliseconds kDefaultMaxObstacleObservationAge{1000};
// Upper bound for every count threshold. Counters saturate at the uint16_t
// maximum, far above it, so saturation can never change a threshold decision.
inline constexpr std::uint16_t kMaxObstacleTrackerCount = 10'000;

struct ObstacleTrackerSettings {
    // Consecutive Hit observations that confirm a non-confirmed cell.
    std::uint16_t confirmAfterHits{kDefaultObstacleConfirmAfterHits};
    // Consecutive Free observations that certify an Unverified/Unobservable cell Free.
    std::uint16_t initFreeMisses{kDefaultObstacleInitFreeMisses};
    // Consecutive Free observations that clear a Confirmed cell back to Free.
    std::uint16_t clearAfterMisses{kDefaultObstacleClearAfterMisses};
    // A non-confirmed cell is tentative while its last hit is at most
    // tentativeWindow old (capture time) and it has had fewer consecutive misses
    // than tentativeClearMisses since.
    std::uint16_t tentativeClearMisses{kDefaultObstacleTentativeClearMisses};
    Duration tentativeWindow{kDefaultObstacleTentativeWindow};
    Duration maxObservationAge{kDefaultMaxObstacleObservationAge};
};

// Empty when every count is in [1, kMaxObstacleTrackerCount] and both durations
// are positive; otherwise the first problem found.
[[nodiscard]] std::string validateObstacleTrackerSettings(const ObstacleTrackerSettings& settings);

// The evidence stream a tracker accepts: one source, input generation,
// calibration, world frame and grid layout. Any change needs a new binding.
struct ObstacleEvidenceBinding {
    std::string sourceId;
    std::uint64_t inputGeneration{};
    std::string calibrationRevision;
    std::string frameId;
    LayoutKey layout;

    [[nodiscard]] bool operator==(const ObstacleEvidenceBinding&) const noexcept = default;
};

[[nodiscard]] ObstacleEvidenceBinding evidenceBindingOf(const ObstacleObservation& observation);

enum class ObstacleIngestStatus : std::uint8_t {
    Applied,
    NotBound,            // No evidence stream is bound.
    MalformedObservation, // Cell count or summary counts disagree with the cells, or an unknown evidence value.
    SourceMismatch,
    GenerationMismatch,
    CalibrationMismatch,
    FrameMismatch,
    LayoutMismatch,
    FutureTimestamp,     // capturedAt is after now.
    ExpiredObservation,  // now - capturedAt >= maxObservationAge.
    OutOfOrder,          // Not strictly newer (capture time and frame sequence) than the last applied one.
};

[[nodiscard]] const char* obstacleIngestStatusName(ObstacleIngestStatus status) noexcept;

// What one ingest did. A rejected observation changes nothing, so every count is zero.
struct ObstacleIngestResult {
    ObstacleIngestStatus status{ObstacleIngestStatus::NotBound};
    std::size_t stateChanges{};     // Cells whose DetectedCellState changed.
    std::size_t tentativeChanges{}; // Cells whose tentative flag changed.
    std::size_t maskChanges{};      // Cells that became masked or stopped being masked.

    [[nodiscard]] bool applied() const noexcept { return status == ObstacleIngestStatus::Applied; }
    // State or tentative changed: what a collision map depends on.
    [[nodiscard]] bool occupancyChanged() const noexcept { return stateChanges != 0 || tentativeChanges != 0; }
};

// Full per-cell filter state, for diagnostics and tests.
struct CellFilterState {
    DetectedCellState state{DetectedCellState::Unverified};
    std::uint16_t consecutiveHits{};   // Run of Hit observations, reset by Free or Unobservable.
    std::uint16_t consecutiveMisses{}; // Run of Free observations, reset by Hit or Unobservable.
    std::optional<Timestamp> lastHitAt{};
    std::optional<Timestamp> maskedSince{};
    bool tentative{};
    // Run of Free observations with nothing else in between (Ambiguous and Masked
    // end it too, unlike consecutiveMisses), and the capture time it began.
    std::uint16_t uninterruptedMisses{};
    std::optional<Timestamp> uninterruptedMissesSince{};

    [[nodiscard]] bool operator==(const CellFilterState&) const noexcept = default;
};

// Exact temporal filter for sensor-neutral obstacle evidence (#95 95a): integer
// hysteresis counters per cell, so the same number of hits confirms from
// Unverified and Free, and the same number of misses clears a cell confirmed
// one observation earlier. Per evidence kind:
//   Hit          extends the hit run, ends the miss run and records lastHitAt;
//                confirmAfterHits consecutive hits confirm a non-confirmed cell.
//   Free         extends the miss run and ends the hit run; initFreeMisses certify
//                an Unverified/Unobservable cell Free and clearAfterMisses clear a
//                Confirmed cell to Free.
//   Ambiguous    no evidence: state and both runs are kept.
//   Masked       no evidence either (the cell is hidden, e.g. by a robot): state,
//                runs and tentative flag are kept, and maskedSince records when
//                the masking began. A masked cell is never certified Free.
// Separately, verifiedFreeSince publishes when the current run of Free-only
// evidence began, once that run reaches initFreeMisses on a Free cell; every
// other evidence kind ends that run. A keep-out release (#320) therefore needs
// fresh Free evidence after a robot stopped hiding the cell.
//   Unobservable ends both runs. A non-confirmed cell becomes Unobservable (a Free
//                cell loses its certification); a Confirmed cell stays Confirmed,
//                since only misses clear an obstacle.
// The tentative flag is re-evaluated on every unmasked cell at each applied
// observation, in the capture clock domain, so replays are deterministic.
//
// ingest validates the whole observation before touching any cell: a rejected
// observation leaves every cell and counter unchanged. Owner-thread only (not
// thread-safe); snapshot() returns a coherent value copy for other threads. The
// tracker never writes the world model, never touches manual obstacles and never
// commands motion.
class ObstacleTracker final {
public:
    // Throws std::invalid_argument when validateObstacleTrackerSettings fails.
    explicit ObstacleTracker(ObstacleTrackerSettings settings = {});

    // Starts a new evidence stream: every cell Unverified with empty runs.
    // Returns false and changes nothing when an identity field is empty or the
    // layout has no cells or more than kMaxGridCells.
    [[nodiscard]] bool bind(ObstacleEvidenceBinding binding);
    // Drops the binding and every cell; later observations are NotBound.
    void unbind() noexcept;

    [[nodiscard]] ObstacleIngestResult ingest(const ObstacleObservation& observation, Timestamp now);

    [[nodiscard]] const ObstacleTrackerSettings& settings() const noexcept { return settings_; }
    [[nodiscard]] const std::optional<ObstacleEvidenceBinding>& binding() const noexcept { return binding_; }
    // nullopt when unbound or the CellId is outside the bound layout.
    [[nodiscard]] std::optional<CellFilterState> filterState(CellId cell) const;
    [[nodiscard]] std::optional<DetectedCell> cell(CellId cell) const;
    // nullopt when unbound.
    [[nodiscard]] std::optional<DetectedOccupancy> snapshot() const;

private:
    void applyEvidence(CellFilterState& cell, CellEvidenceKind evidence, Timestamp capturedAt) const noexcept;
    [[nodiscard]] bool isTentative(const CellFilterState& cell, Timestamp capturedAt) const noexcept;
    [[nodiscard]] DetectedCell published(const CellFilterState& cell) const noexcept;

    ObstacleTrackerSettings settings_;
    std::optional<ObstacleEvidenceBinding> binding_;
    std::vector<CellFilterState> cells_;
    std::uint64_t appliedObservations_{};
    std::optional<Timestamp> lastAppliedAt_;
    std::optional<std::uint64_t> lastFrameSequence_;
};

} // namespace micro_robot
