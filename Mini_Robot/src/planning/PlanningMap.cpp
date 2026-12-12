#include "planning/PlanningMap.hpp"

#include <utility>
#include <vector>

namespace micro_robot {
namespace {

// Manual cells are measured from their polygons and Boundary cells from the table
// edges; a blocking cell with any other provenance, or none, has no geometry
// behind it and must be a solid box.
[[nodiscard]] bool explainedByGeometry(std::uint8_t mask) noexcept
{
    constexpr auto kGeometry =
        static_cast<std::uint8_t>(provenanceBit(CellProvenance::Manual) | provenanceBit(CellProvenance::Boundary));
    return mask != 0 && (mask & static_cast<std::uint8_t>(~kGeometry)) == 0;
}

} // namespace

std::optional<PlanningMapKey> planningMapKey(const ObstacleSet& obstacles, const GridSpec& spec)
{
    if (!obstacles.frame) return std::nullopt;
    return PlanningMapKey{obstacles.frame->frameId, obstacles.frame->bounds, obstacles.revision, spec};
}

PlanningMap::Build PlanningMap::build(const ObstacleSet& obstacles, const GridSpec& spec)
{
    auto key = planningMapKey(obstacles, spec);
    auto raster = OccupancyMap::build(obstacles, spec);
    if (!raster) return {nullptr, raster.error, raster.layoutError};

    OccupancyMap occupancy = std::move(*raster.map);
    CellLayer<std::uint8_t> blocked{occupancy.layout(), 0};
    CellLayer<std::uint8_t> solid{occupancy.layout(), 0};
    for (std::uint32_t value = 0; value < occupancy.layout().cellCount(); ++value) {
        const CellId cell{value};
        const bool blocking = occupancy.classes().at(cell) != CellClass::Free;
        blocked.at(cell) = blocking ? 1 : 0;
        solid.at(cell) = blocking && !explainedByGeometry(occupancy.provenance().at(cell)) ? 1 : 0;
    }
    std::vector<ObstaclePolygon> polygons;
    polygons.reserve(obstacles.obstacles.size());
    for (const auto& entry : obstacles.obstacles) polygons.push_back(entry.second.polygon);
    auto field = ClearanceField::build(occupancy.layout(), solid, polygons);
    // The solid layer is built from this layout and OccupancyMap already rejected
    // any vertex outside the bounds, so the field always builds.
    auto clearance = std::make_shared<const ClearanceField>(std::move(*field));
    return {std::shared_ptr<const PlanningMap>{new PlanningMap{std::move(*key), std::move(occupancy),
                                                               std::move(blocked), std::move(solid),
                                                               std::move(clearance)}},
            std::nullopt, std::nullopt};
}

CellLayer<std::uint8_t> PlanningMap::inflated(const RobotFootprint& footprint) const
{
    return clearance_->inflate(footprint);
}

CollisionChecker::Build PlanningMap::checker(const RobotFootprint& footprint, std::vector<KeepOutDisc> discs) const
{
    return CollisionChecker::create(clearance_, footprint, std::move(discs));
}

} // namespace micro_robot
