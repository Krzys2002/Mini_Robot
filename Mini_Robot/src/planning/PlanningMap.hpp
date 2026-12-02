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
// From the blocked cells it derives one ClearanceField, which gives the inflated
// grid for any footprint and the shared CollisionChecker.
//
// Diagnostics: occupancy() is the original (raw) grid with classes and
// provenance, blocked() the composed blocking cells, inflated(footprint) the
// configuration-space grid. Qt-free; a built map is never modified and is safe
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
    [[nodiscard]] const std::shared_ptr<const ClearanceField>& clearance() const noexcept { return clearance_; }

    // Binary configuration-space grid for one footprint (1 = not admissible).
    [[nodiscard]] CellLayer<std::uint8_t> inflated(const RobotFootprint& footprint) const;
    // The shared collision rule for this map; the checker keeps the field alive.
    [[nodiscard]] CollisionChecker::Build checker(const RobotFootprint& footprint,
                                                  std::vector<KeepOutDisc> discs = {}) const;

private:
    PlanningMap(PlanningMapKey key, OccupancyMap occupancy, CellLayer<std::uint8_t> blocked,
                std::shared_ptr<const ClearanceField> clearance)
        : key_(std::move(key)), occupancy_(std::move(occupancy)), blocked_(std::move(blocked)),
          clearance_(std::move(clearance)) {}

    PlanningMapKey key_;
    OccupancyMap occupancy_;
    CellLayer<std::uint8_t> blocked_;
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
