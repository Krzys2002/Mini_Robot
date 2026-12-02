#pragma once

#include "world/Obstacle.hpp"

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>

namespace micro_robot {

// A complete obstacle map bound to one workspace frame: the unit of explicit
// save/load. nextObstacleId is the allocator position, so IDs removed before a
// save are not reissued after a load.
struct ObstacleMap {
    std::string frameId;
    WorkspaceBounds bounds;
    std::uint64_t nextObstacleId{1};
    std::map<ObstacleId, Obstacle> obstacles;
};

// Large enough for kMaxObstacles polygons of kMaxObstacleVertices vertices at
// full double precision; anything larger is rejected before parsing.
inline constexpr std::size_t MaximumObstacleMapBytes = 4U * 1024U * 1024U;
inline constexpr int ObstacleMapFormatVersion = 1;

// Empty when the map is acceptable: a nonempty frame ID, at most kMaxObstacles
// obstacles with nonzero IDs whose keys match their values, every polygon valid
// for the map bounds and already in canonical (validated) form, and
// nextObstacleId greater than every stored ID.
[[nodiscard]] std::string validateObstacleMap(const ObstacleMap& map);

// Strict, locale-independent `micro_robot_obstacles 1` text. Doubles are written
// with max_digits10 so metric coordinates round-trip exactly. Throws
// invalid_argument for an invalid or oversized map.
[[nodiscard]] std::string serializeObstacleMap(const ObstacleMap& map);

struct ObstacleMapParseResult {
    std::optional<ObstacleMap> map;
    std::string error; // Nonempty exactly when map is absent.
};

// All-or-nothing: any malformed, oversized, duplicate, out-of-bounds or invalid
// content rejects the whole file. Clockwise polygons are normalized on load.
[[nodiscard]] ObstacleMapParseResult parseObstacleMap(std::string_view text);

enum class ObstacleMapLoadState { Missing, Loaded, Rejected };

struct ObstacleMapLoadOutcome {
    ObstacleMapLoadState state{ObstacleMapLoadState::Missing};
    std::optional<ObstacleMap> map;
    std::string error;
};

// Persistence boundary for explicit operator save/load. Implementations are
// adapters (for example Qt file storage); callers serialize access.
class IObstacleMapStore {
public:
    virtual ~IObstacleMapStore() = default;
    // Missing when nothing was saved for this frame ID. A stored map for the same
    // frame ID but different bounds, or any unreadable/invalid file, is Rejected.
    [[nodiscard]] virtual ObstacleMapLoadOutcome load(std::string_view frameId,
                                                      const WorkspaceBounds& bounds) = 0;
    // Returns an error message, empty on success. Failure keeps the previous file.
    [[nodiscard]] virtual std::string save(const ObstacleMap& map) = 0;
};

} // namespace micro_robot
