#pragma once

#include "world/OccupancyGrid.hpp"
#include "world/WorldSnapshot.hpp"

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>

namespace micro_robot {

// Planning class of one cell. Unknown is reserved for detector evidence (#94/#95):
// a manual-only map never contains Unknown cells.
enum class CellClass : std::uint8_t { Free, Occupied, Unknown };

// Why a cell has its class, as bits in a per-cell mask (CellLayer<std::uint8_t>).
// Detector provenance bits are added with camera detection (#94/#95).
enum class CellProvenance : std::uint8_t {
    None = 0,
    Boundary = 1U << 0U, // Partial cell extending past the workspace maximum edge.
    Manual = 1U << 1U,   // Overlaps an operator-authored obstacle polygon.
};

[[nodiscard]] constexpr std::uint8_t provenanceBit(CellProvenance provenance) noexcept
{
    return static_cast<std::uint8_t>(provenance);
}
[[nodiscard]] constexpr bool hasProvenance(std::uint8_t mask, CellProvenance provenance) noexcept
{
    return (mask & provenanceBit(provenance)) != 0;
}
// Boundary or Manual blocks the cell; anything else is Free.
[[nodiscard]] constexpr CellClass classifyManualCell(std::uint8_t mask) noexcept
{
    return (hasProvenance(mask, CellProvenance::Boundary) || hasProvenance(mask, CellProvenance::Manual))
        ? CellClass::Occupied
        : CellClass::Free;
}

enum class OccupancyMapError {
    NoObstacleFrame,       // Snapshot without an installed obstacle frame.
    InvalidLayout,         // See Build::layoutError.
    ObstacleOutsideBounds, // A polygon vertex lies outside the frame bounds.
};

// Immutable manual-only occupancy raster of one obstacle set: the layout, the
// per-cell class and provenance, and the frame/revision it was built from. Every
// obstacle is rasterized conservatively (any overlap occupies a cell) and the
// partial cells past the workspace maximum edges are Boundary. Qt-free, no GUI
// drawing; a built map is a plain value and safe to read concurrently.
class OccupancyMap final {
public:
    struct Build;

    [[nodiscard]] static Build build(const ObstacleFrame& frame, const std::map<ObstacleId, Obstacle>& obstacles,
                                     std::uint64_t obstacleRevision, const GridSpec& spec);
    // NoObstacleFrame when the snapshot has no obstacle frame.
    [[nodiscard]] static Build build(const ObstacleSet& obstacles, const GridSpec& spec);

    [[nodiscard]] const OccupancyGridLayout& layout() const noexcept { return layout_; }
    [[nodiscard]] const std::string& frameId() const noexcept { return frameId_; }
    [[nodiscard]] std::uint64_t obstacleRevision() const noexcept { return obstacleRevision_; }
    [[nodiscard]] const CellLayer<CellClass>& classes() const noexcept { return classes_; }
    [[nodiscard]] const CellLayer<std::uint8_t>& provenance() const noexcept { return provenance_; }

    // Cell class at a world point; nullopt outside the bounds or non-finite.
    [[nodiscard]] std::optional<CellClass> classAt(WorldPoint2D point) const noexcept;

    [[nodiscard]] std::size_t occupiedCells() const noexcept { return occupied_; }
    [[nodiscard]] std::size_t unknownCells() const noexcept { return unknown_; }
    [[nodiscard]] std::size_t boundaryCells() const noexcept { return boundary_; }
    [[nodiscard]] std::size_t manualCells() const noexcept { return manual_; }

private:
    OccupancyMap(OccupancyGridLayout layout, std::string frameId, std::uint64_t obstacleRevision);

    OccupancyGridLayout layout_;
    std::string frameId_;
    std::uint64_t obstacleRevision_{};
    CellLayer<CellClass> classes_;
    CellLayer<std::uint8_t> provenance_;
    std::size_t occupied_{};
    std::size_t unknown_{};
    std::size_t boundary_{};
    std::size_t manual_{};
};

// Either a map or the first failure; layoutError is set with InvalidLayout.
struct OccupancyMap::Build {
    std::optional<OccupancyMap> map;
    std::optional<OccupancyMapError> error;
    std::optional<GridLayoutError> layoutError;

    [[nodiscard]] explicit operator bool() const noexcept { return map.has_value(); }
};

} // namespace micro_robot
