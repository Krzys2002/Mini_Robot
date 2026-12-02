#include "planning/PlanningMap.hpp"

#include <utility>

namespace micro_robot {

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
    for (std::uint32_t value = 0; value < occupancy.layout().cellCount(); ++value) {
        const CellId cell{value};
        blocked.at(cell) = occupancy.classes().at(cell) != CellClass::Free ? 1 : 0;
    }
    auto field = ClearanceField::build(occupancy.layout(), blocked);
    // The blocked layer is built from this layout, so the keys always match.
    auto clearance = std::make_shared<const ClearanceField>(std::move(*field));
    return {std::shared_ptr<const PlanningMap>{new PlanningMap{std::move(*key), std::move(occupancy),
                                                               std::move(blocked), std::move(clearance)}},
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
