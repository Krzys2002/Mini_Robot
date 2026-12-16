#include "world/OccupancyMap.hpp"

#include <utility>
#include <vector>

namespace micro_robot {

OccupancyMap::OccupancyMap(OccupancyGridLayout layout, std::string frameId, std::uint64_t obstacleRevision)
    : layout_(std::move(layout)), frameId_(std::move(frameId)), obstacleRevision_(obstacleRevision),
      classes_(layout_, CellClass::Free), provenance_(layout_, provenanceBit(CellProvenance::None))
{
}

OccupancyMap::Build OccupancyMap::build(const ObstacleFrame& frame, const std::map<ObstacleId, Obstacle>& obstacles,
                                        std::uint64_t obstacleRevision, const GridSpec& spec)
{
    auto layout = OccupancyGridLayout::create(frame.bounds, spec);
    if (!layout) return {std::nullopt, OccupancyMapError::InvalidLayout, layout.error};
    OccupancyMap map{std::move(*layout.layout), frame.frameId, obstacleRevision};

    std::vector<CellId> cells;
    map.layout_.boundaryCells(cells);
    for (const CellId cell : cells) map.provenance_.at(cell) |= provenanceBit(CellProvenance::Boundary);
    for (const auto& [id, obstacle] : obstacles) {
        if (!map.layout_.coverPolygon(obstacle.polygon, cells)) {
            return {std::nullopt, OccupancyMapError::ObstacleOutsideBounds, std::nullopt};
        }
        for (const CellId cell : cells) map.provenance_.at(cell) |= provenanceBit(CellProvenance::Manual);
    }

    for (std::uint32_t value = 0; value < map.layout_.cellCount(); ++value) {
        const CellId cell{value};
        const std::uint8_t mask = map.provenance_.at(cell);
        const CellClass cellClass = classifyManualCell(mask);
        map.classes_.at(cell) = cellClass;
        map.occupied_ += cellClass == CellClass::Occupied;
        map.unknown_ += cellClass == CellClass::Unknown;
        map.boundary_ += hasProvenance(mask, CellProvenance::Boundary);
        map.manual_ += hasProvenance(mask, CellProvenance::Manual);
    }
    return {std::move(map), std::nullopt, std::nullopt};
}

OccupancyMap::Build OccupancyMap::build(const ObstacleSet& obstacles, const GridSpec& spec)
{
    if (!obstacles.frame) return {std::nullopt, OccupancyMapError::NoObstacleFrame, std::nullopt};
    return build(*obstacles.frame, obstacles.obstacles, obstacles.revision, spec);
}

std::optional<CellClass> OccupancyMap::classAt(WorldPoint2D point) const noexcept
{
    const auto cell = layout_.cellAt(point);
    if (!cell) return std::nullopt;
    return classes_.values()[cell->value()];
}

} // namespace micro_robot
