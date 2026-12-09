#pragma once

#include "planning/ClearanceField.hpp"
#include "planning/CollisionChecker.hpp"
#include "world/OccupancyMap.hpp"
#include "world/WorldSnapshot.hpp"

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace micro_robot {

// Everything a planning map's cells depend on. Two snapshots with equal keys give
// identical maps, so a snapshot change that leaves the key alone (robot poses,
// tracking, an identical obstacle change that WorldModel accepts without
// advancing the revision) is metadata only and never needs a rebuild. Footprints
// are not part of the key: the clearance field serves every footprint.
struct PlanningMapKey {
    std::string frameId;
    WorkspaceBounds bounds;
    std::uint64_t obstacleRevision{};
    GridSpec spec;

    [[nodiscard]] bool operator==(const PlanningMapKey&) const noexcept = default;
};

// Key of the map that would be built from `obstacles`; nullopt without a frame.
[[nodiscard]] std::optional<PlanningMapKey> planningMapKey(const ObstacleSet& obstacles, const GridSpec& spec);

// Immutable configuration-space map of one frame for point planning (#91 91b).
//
// It composes the raster views of the frame: manual obstacles and the partial
// boundary cells come from OccupancyMap with their provenance; detected
// obstacles (#94/#95) will add their own provenance and Unknown cells to that
// raster. Every non-Free cell (Occupied, and Unknown once it exists) blocks.
// The one ClearanceField, which gives the inflated grid for any footprint and the
// shared CollisionChecker, measures the manual obstacles from their exact
// polygons, so inflation stays within one cell of the clearance. Only blocking
// cells with no polygon behind them are solid boxes for the field; Boundary
// cells need neither, since the field measures the table edges exactly.
//
// Diagnostics: occupancy() is the original (raw) grid with classes and
// provenance, blocked() the composed blocking cells, solid() the blocking cells
// the field takes as whole boxes, inflated(footprint) the configuration-space
// grid. Qt-free; a built map is never modified and is safe
// to share between threads through shared_ptr<const PlanningMap>.
class PlanningMap final {
public:
    struct Build;

    // Errors are OccupancyMap's: NoObstacleFrame, InvalidLayout (with the
    // GridLayoutError) and ObstacleOutsideBounds.
    [[nodiscard]] static Build build(const ObstacleSet& obstacles, const GridSpec& spec);

    [[nodiscard]] const PlanningMapKey& key() const noexcept { return key_; }
    [[nodiscard]] const OccupancyGridLayout& layout() const noexcept { return occupancy_.layout(); }
    [[nodiscard]] const OccupancyMap& occupancy() const noexcept { return occupancy_; }
    [[nodiscard]] const CellLayer<std::uint8_t>& blocked() const noexcept { return blocked_; }
    // Blocking cells whose provenance is not only Manual and/or Boundary: no
    // polygon or table edge accounts for them, so the field treats each as solid.
    // Empty for a manual-only map.
    [[nodiscard]] const CellLayer<std::uint8_t>& solid() const noexcept { return solid_; }
    [[nodiscard]] const std::shared_ptr<const ClearanceField>& clearance() const noexcept { return clearance_; }

    // Binary configuration-space grid for one footprint (1 = not admissible).
    [[nodiscard]] CellLayer<std::uint8_t> inflated(const RobotFootprint& footprint) const;
    // The shared collision rule for this map; the checker keeps the field alive.
    [[nodiscard]] CollisionChecker::Build checker(const RobotFootprint& footprint,
                                                  std::vector<KeepOutDisc> discs = {}) const;

private:
    PlanningMap(PlanningMapKey key, OccupancyMap occupancy, CellLayer<std::uint8_t> blocked,
                CellLayer<std::uint8_t> solid, std::shared_ptr<const ClearanceField> clearance)
        : key_(std::move(key)), occupancy_(std::move(occupancy)), blocked_(std::move(blocked)),
          solid_(std::move(solid)), clearance_(std::move(clearance)) {}

    PlanningMapKey key_;
    OccupancyMap occupancy_;
    CellLayer<std::uint8_t> blocked_;
    CellLayer<std::uint8_t> solid_;
    std::shared_ptr<const ClearanceField> clearance_;
};

// Either a map or the OccupancyMap failure; layoutError is set with InvalidLayout.
struct PlanningMap::Build {
    std::shared_ptr<const PlanningMap> map;
    std::optional<OccupancyMapError> error;
    std::optional<GridLayoutError> layoutError;

    [[nodiscard]] explicit operator bool() const noexcept { return map != nullptr; }
};

} // namespace micro_robot
