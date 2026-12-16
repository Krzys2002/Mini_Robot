#pragma once

#include "world/ObstacleMapFile.hpp"

#include <QString>

namespace micro_robot {

// One `<sha256(frameId)>.obstacles` file per workspace frame in a directory.
// Saves are atomic (QSaveFile without direct-write fallback): a failed save
// leaves the previous file intact. Loads read at most MaximumObstacleMapBytes + 1
// bytes and reject the whole file on any error. Not thread-safe; serialize access.
class QtObstacleMapStore final : public IObstacleMapStore {
public:
    explicit QtObstacleMapStore(QString directory);

    [[nodiscard]] ObstacleMapLoadOutcome load(std::string_view frameId,
                                              const WorkspaceBounds& bounds) override;
    [[nodiscard]] std::string save(const ObstacleMap& map) override;

private:
    [[nodiscard]] QString path(std::string_view frameId) const;

    QString directory_;
};

} // namespace micro_robot
