#pragma once

#include "world/ObstacleMapFile.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace micro_robot {

// Operator tool for world-frame obstacle authoring. None leaves clicks to other
// interactions (targets, paths); every other tool consumes clicks.
enum class ObstacleTool { None, Select, Rectangle, Polygon };

enum class ObstacleClickResult {
    Ignored,        // No tool active.
    OutOfBounds,    // Point outside the draft bounds or non-finite; never clamped.
    PointAdded,     // Shape in progress.
    ObstacleAdded,
    ObstacleChanged,
    Selected,
    Deselected,     // Select click on empty space.
    InvalidShape,   // Completed shape failed validation; see geometryError().
    TooManyVertices,
    CapacityExceeded,
};

// Editable obstacle map bound to one frame ID and bounds (the draft key). Pure
// value logic with no Qt, camera or WorldModel dependency, so the same draft can
// be edited from a calibrated camera preview or an offline top-down world view
// and survive the active frame being dropped. Every map mutation goes through
// ObstaclePolygon::validate(); a rejected action leaves the map unchanged.
class ObstacleDraft final {
public:
    // Empty map for this key; nextObstacleId starts at 1.
    ObstacleDraft(std::string frameId, WorkspaceBounds bounds);
    // Throws invalid_argument when validateObstacleMap(map) fails.
    explicit ObstacleDraft(ObstacleMap map);

    [[nodiscard]] const ObstacleMap& map() const noexcept { return map_; }
    [[nodiscard]] bool matches(const std::string& frameId, const WorkspaceBounds& bounds) const
    { return map_.frameId == frameId && map_.bounds == bounds; }
    // Increases on every map change (not on tool or selection changes).
    [[nodiscard]] std::uint64_t mapRevision() const noexcept { return mapRevision_; }

    [[nodiscard]] ObstacleTool tool() const noexcept { return tool_; }
    // Switching tool discards in-progress points. A Rectangle/Polygon started
    // with replaceSelected redraws the selected obstacle (keeping its ID) instead
    // of adding one; without a selection it adds.
    void setTool(ObstacleTool tool, bool replaceSelected = false);
    [[nodiscard]] std::optional<ObstacleId> replacing() const noexcept { return replacing_; }
    [[nodiscard]] const std::vector<WorldPoint2D>& pendingPoints() const noexcept { return pending_; }
    [[nodiscard]] std::optional<ObstacleId> selected() const noexcept { return selected_; }
    [[nodiscard]] std::optional<ObstacleGeometryError> geometryError() const noexcept { return geometryError_; }

    // Rectangle: first click stores a corner, the second completes the
    // axis-aligned rectangle. Polygon: each click adds a vertex. Select: picks
    // the topmost (highest ID) obstacle containing the point, boundary included.
    [[nodiscard]] ObstacleClickResult click(WorldPoint2D point);
    // Completes a polygon from the pending vertices.
    [[nodiscard]] ObstacleClickResult finishPolygon();
    [[nodiscard]] bool undoPoint() noexcept;
    void cancelShape() noexcept;
    [[nodiscard]] bool removeSelected();

    // Topmost obstacle containing the point (closed polygon), if any.
    [[nodiscard]] std::optional<ObstacleId> obstacleAt(WorldPoint2D point) const;

private:
    [[nodiscard]] ObstacleClickResult commit(std::vector<WorldPoint2D> vertices);

    ObstacleMap map_;
    std::uint64_t mapRevision_{};
    ObstacleTool tool_{ObstacleTool::None};
    std::vector<WorldPoint2D> pending_;
    std::optional<ObstacleId> selected_;
    std::optional<ObstacleId> replacing_;
    std::optional<ObstacleGeometryError> geometryError_;
};

// Corner order for an axis-aligned rectangle spanned by two opposite corners,
// counterclockwise from the minimum corner. Validation is left to the caller.
[[nodiscard]] std::vector<WorldPoint2D> rectangleFromCorners(WorldPoint2D a, WorldPoint2D b);

} // namespace micro_robot
