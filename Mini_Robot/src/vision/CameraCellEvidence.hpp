#pragma once

#include "vision/CellLabelMap.hpp"
#include "vision/ObstacleObservation.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace micro_robot {

// PROVISIONAL bring-up thresholds (#96 measures them on recorded fixtures).
inline constexpr std::uint32_t kDefaultMinPixelsPerCell = 6;
inline constexpr std::uint32_t kDefaultMinHitPixels = 2;
// Conservative: a thin obstacle covering a fifth of a cell's pixels marks it, in
// line with the "any overlap occupies a cell" raster rule.
inline constexpr double kDefaultHitFraction = 0.20;
inline constexpr double kDefaultFreeFraction = 0.05;

struct CellEvidenceSettings {
    // Cells with fewer labelled pixels are Unobservable.
    std::uint32_t minPixelsPerCell{kDefaultMinPixelsPerCell};
    // Hit needs at least this many foreground pixels and hitFraction of the cell.
    std::uint32_t minHitPixels{kDefaultMinHitPixels};
    double hitFraction{kDefaultHitFraction};
    // Free needs a foreground fraction at or below this; between is Ambiguous.
    double freeFraction{kDefaultFreeFraction};
};

// Empty when minPixelsPerCell, minHitPixels >= 1 and 0 <= freeFraction < hitFraction <= 1.
[[nodiscard]] std::string validateCellEvidenceSettings(const CellEvidenceSettings& settings);

struct CellEvidence {
    std::vector<CellEvidenceKind> cells; // Indexed by CellId.
    CellEvidenceCounts counts;
};

// One O(pixels) pass that turns a camera-private foreground mask into
// sensor-neutral per-cell evidence. suppressedCells is empty or has one entry per
// cell; a non-zero entry makes an observable cell Masked (no evidence either way).
// Unobservable wins over Masked. nullopt when the mask is not for the label map's
// image size or the suppression size differs from the cell count.
[[nodiscard]] std::optional<CellEvidence> buildCellEvidence(const CellLabelMap& labels, const PixelMask& foreground,
                                                            const std::vector<std::uint8_t>& suppressedCells,
                                                            const CellEvidenceSettings& settings);

// APPROXIMATE matched-frame robot suppression for the camera contract: marks the
// cells within `radius` of every robot measured in this exact frame's batch
// (cells whose box can touch the disc). It covers the ground footprint only; a
// tall robot seen obliquely can project beyond it. Height-aware silhouettes,
// missed-tag fallback and keep-outs are #320. An empty or non-Valid batch masks
// nothing.
[[nodiscard]] std::vector<std::uint8_t> robotFootprintSuppression(const OccupancyGridLayout& layout,
                                                                  const MetricObservationBatch& batch,
                                                                  Meters radius);

} // namespace micro_robot
