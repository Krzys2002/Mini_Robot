#pragma once

#include "calibration/WorkspaceCalibration.hpp"
#include "vision/MetricObservation.hpp"
#include "world/OccupancyGrid.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace micro_robot {

// Per-cell evidence from one observation (#94 94b). Sensor-neutral: it says what a
// sensor saw in a metric cell, never pixel counts or camera geometry.
enum class CellEvidenceKind : std::uint8_t {
    Unobservable, // Outside the view, past the horizon or too little pixel support.
    Free,         // Observed with (almost) no foreground.
    Hit,          // Observed with enough foreground to count as occupied.
    Ambiguous,    // Observed, between the free and hit thresholds.
    Masked,       // Observable but hidden by a suppression mask (e.g. a robot): no evidence.
};

struct CellEvidenceCounts {
    std::size_t unobservable{};
    std::size_t free{};
    std::size_t hit{};
    std::size_t ambiguous{};
    std::size_t masked{};

    // Cells this sensor can see, masked or not.
    [[nodiscard]] std::size_t observable() const noexcept { return free + hit + ambiguous + masked; }
    [[nodiscard]] bool operator==(const CellEvidenceCounts&) const noexcept = default;
};

// One metric evidence frame for the temporal filter (#95). Identity fields bind it
// to exactly one source, input generation, calibration, world frame and grid
// layout; a consumer rejects it when any of them differs from its own binding.
// Raw pixels and the camera-private label map never appear here.
struct ObstacleObservation {
    std::string sourceId;
    std::uint64_t inputGeneration{}; // Increments on every source, size, calibration or enable change.
    std::string calibrationRevision; // calibrationRevisionOf() of the workspace profile.
    std::string frameId;
    LayoutKey layout;
    std::uint64_t frameSequence{};
    Timestamp capturedAt{};          // Steady-clock time of the camera frame.
    Duration processingTime{};       // Segmentation plus evidence, on the worker.
    CellEvidenceCounts counts;
    std::vector<CellEvidenceKind> cells; // size() == layout.cellCount(), indexed by CellId.
    // The VisionController batch of this exact frame (same sequence and capture
    // time), with its v5 placement report; null when metric conversion was off.
    MetricObservationBatchPtr matchedBatch;
};

using ObstacleObservationPtr = std::shared_ptr<const ObstacleObservation>;

// Stable, compact identity of a workspace profile (64-bit FNV-1a of its
// serialization, as hex). Empty when the profile cannot be serialized.
[[nodiscard]] std::string calibrationRevisionOf(const WorkspaceCalibrationProfile& profile);

} // namespace micro_robot
