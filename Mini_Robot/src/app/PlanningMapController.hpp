#pragma once

#include "planning/PlanningMap.hpp"

#include <QObject>
#include <QString>
#include <QThread>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>

namespace micro_robot {

// Owner-thread service that publishes immutable PlanningMaps (#91 91b).
//
// update() takes a value copy of the WorldModel obstacle set and never touches
// the model itself. Maps are built on this controller's own worker thread, which
// is independent of any planner: one running build and at most one replaceable
// pending build, so bursts of edits coalesce to the newest obstacle set.
//
// - A snapshot with the same PlanningMapKey as the latest request is metadata
//   only: the current map stays published and nothing is rebuilt.
// - A new key makes the current map stale at once (current() is null until the
//   new map arrives), so nothing keeps using geometry that no longer matches the
//   world. Losing the frame drops the map.
// - A build whose key was superseded while it ran is discarded, never published.
// - shutdown() discards the pending build and any in-flight result; the worker
//   finishes the running build, then stops (stopped(), isStopped()).
//
// The worker also derives the inflated grid for the configured footprint, so
// diagnostics read the original and inflated grids without GUI-thread work.
class PlanningMapController final : public QObject {
    Q_OBJECT
public:
    using Builder = std::function<PlanningMap::Build(const ObstacleSet&, const GridSpec&)>;

    // Throws std::invalid_argument for a footprint validateRobotFootprint rejects.
    // The builder runs on the worker thread; tests inject one to hold builds.
    PlanningMapController(GridSpec spec, RobotFootprint footprint, QObject* parent = nullptr,
                          Builder builder = &PlanningMap::build);
    ~PlanningMapController() override;
    PlanningMapController(const PlanningMapController&) = delete;
    PlanningMapController& operator=(const PlanningMapController&) = delete;

    void update(ObstacleSet obstacles);

    // Map for the latest requested key; null while its build is pending, after it
    // failed, without a frame and after shutdown.
    [[nodiscard]] const std::shared_ptr<const PlanningMap>& current() const noexcept { return current_; }
    // current()'s inflated grid for footprint(); null exactly when current() is.
    [[nodiscard]] const std::shared_ptr<const CellLayer<std::uint8_t>>& currentInflated() const noexcept
    {
        return inflated_;
    }
    [[nodiscard]] const std::optional<PlanningMapKey>& requestedKey() const noexcept { return requested_; }
    // A build for the latest key is running or queued.
    [[nodiscard]] bool pending() const noexcept { return awaiting_; }
    [[nodiscard]] bool busy() const noexcept { return running_; }
    // The latest key's build failed (see status()).
    [[nodiscard]] const std::optional<OccupancyMapError>& error() const noexcept { return error_; }
    [[nodiscard]] const GridSpec& spec() const noexcept { return spec_; }
    [[nodiscard]] const RobotFootprint& footprint() const noexcept { return footprint_; }
    // Builds started, results published and results discarded as superseded.
    [[nodiscard]] std::uint64_t startedBuilds() const noexcept { return started_; }
    [[nodiscard]] std::uint64_t publishedBuilds() const noexcept { return published_; }
    [[nodiscard]] std::uint64_t discardedBuilds() const noexcept { return discarded_; }
    [[nodiscard]] QString status() const { return status_; }

    void shutdown();
    [[nodiscard]] bool isStopped() const { return worker_.isFinished(); }

signals:
    void changed();
    void stopped();

private:
    struct Task {
        ObstacleSet obstacles;
        std::uint64_t generation{};
    };
    struct Result {
        PlanningMap::Build build;
        std::shared_ptr<const CellLayer<std::uint8_t>> inflated;
        std::size_t blockedCells{};
        std::size_t inflatedCells{};
        QString failure;
    };

    void launch(Task task);
    void finished(std::uint64_t generation, Result result);
    void describe();

    const GridSpec spec_;
    const RobotFootprint footprint_;
    const Builder builder_;
    QThread worker_;
    QObject* context_{};
    std::optional<PlanningMapKey> requested_;
    std::shared_ptr<const PlanningMap> current_;
    std::shared_ptr<const CellLayer<std::uint8_t>> inflated_;
    std::optional<OccupancyMapError> error_;
    std::optional<Task> queued_;
    std::uint64_t generation_{};
    std::uint64_t started_{};
    std::uint64_t published_{};
    std::uint64_t discarded_{};
    std::size_t blockedCells_{};
    std::size_t inflatedCells_{};
    QString failure_;
    QString status_;
    bool running_{};
    bool awaiting_{};
    bool shuttingDown_{};
};

} // namespace micro_robot
