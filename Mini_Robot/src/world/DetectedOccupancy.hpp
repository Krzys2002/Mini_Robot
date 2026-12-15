#pragma once

#include "common/Time.hpp"
#include "world/OccupancyGrid.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace micro_robot {

// Filtered state of one detected-obstacle cell (#95). Sensor-neutral and
// vision-free, so the world model and planning maps can hold it later (95b).
enum class DetectedCellState : std::uint8_t {
    Unverified,   // Not yet observed often enough to be Free or Confirmed.
    Free,         // Certified free by consecutive misses.
    Confirmed,    // Persistent obstacle: confirmed by consecutive hits.
    Unobservable, // The sensor cannot see the cell (outside the view, too little support).
};

[[nodiscard]] constexpr const char* detectedCellStateName(DetectedCellState state) noexcept
{
    switch (state) {
    case DetectedCellState::Unverified: return "unverified";
    case DetectedCellState::Free: return "free";
    case DetectedCellState::Confirmed: return "confirmed";
    case DetectedCellState::Unobservable: return "unobservable";
    }
    return "unknown detected cell state";
}

// Published view of one cell. tentative is the fast guard flag: a recent hit on a
// cell that is not (yet) Confirmed. It never changes the state, so a single noisy
// hit cannot make a persistent obstacle.
struct DetectedCell {
    DetectedCellState state{DetectedCellState::Unverified};
    bool tentative{};
    // Capture time of the first observation in the current run that hid the cell
    // behind a suppression mask (a robot); nullopt while the cell is not masked.
    std::optional<Timestamp> maskedSince{};
    // Capture time of the first observation of the current uninterrupted run of
    // Free evidence, while the cell is Free and that run has reached the
    // certification count; nullopt otherwise. Any other evidence (Masked
    // included) ends the run, so a Free state kept while a robot hid the cell
    // never counts as verified after it is unmasked (#320 keep-out release).
    std::optional<Timestamp> verifiedFreeSince{};

    [[nodiscard]] bool operator==(const DetectedCell&) const noexcept = default;
};

struct DetectedCellCounts {
    std::size_t unverified{};
    std::size_t free{};
    std::size_t confirmed{};
    std::size_t unobservable{};
    std::size_t tentative{}; // Overlaps the state counts.
    std::size_t masked{};    // Overlaps the state counts.

    [[nodiscard]] bool operator==(const DetectedCellCounts&) const noexcept = default;
};

// Coherent value copy of the detected cells after one applied observation: every
// cell comes from the same evidence frame, so a consumer never sees half an update.
struct DetectedOccupancy {
    LayoutKey layout;
    std::vector<DetectedCell> cells; // size() == layout.cellCount(), indexed by CellId.
    DetectedCellCounts counts;
    std::uint64_t appliedObservations{};          // Since the evidence stream was bound.
    std::optional<Timestamp> lastObservationAt{}; // Capture time of the last applied observation.
    std::optional<std::uint64_t> lastFrameSequence{};

    [[nodiscard]] bool operator==(const DetectedOccupancy&) const noexcept = default;
};

} // namespace micro_robot
