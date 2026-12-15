#pragma once

#include "world/ObstacleDraft.hpp"
#include "world/OccupancyMap.hpp"
#include "world/WorldModel.hpp"

#include <QObject>
#include <QString>
#include <QThread>

#include <cstdint>
#include <memory>
#include <optional>

namespace micro_robot {

// Owner-thread application service for operator obstacle authoring (#89, 89c).
// It owns the obstacle draft, keyed by workspace frame ID and bounds, so the
// draft survives view recreation, resize, camera stop and frame loss. The draft
// is pushed to WorldModel (loadObstacles) only while the installed frame matches
// its key; it is never applied to another frame and never dropped without an
// explicit Discard or Load. Save/load run on a private worker thread through the
// injected store; edits are refused while one is in progress.
// No widgets here: views translate their clicks into world points first.
class ObstacleEditorController final : public QObject {
    Q_OBJECT
public:
    // WorldModel must outlive this controller. A null store disables save/load.
    ObstacleEditorController(WorldModel& world, std::unique_ptr<IObstacleMapStore> store,
                             QObject* parent = nullptr);
    ~ObstacleEditorController() override;
    ObstacleEditorController(const ObstacleEditorController&) = delete;
    ObstacleEditorController& operator=(const ObstacleEditorController&) = delete;

    // Call after every workspace frame/bounds change. Creates a draft for a newly
    // installed frame when none exists, and pushes a matching draft to the model.
    void syncWithWorld();

    [[nodiscard]] const std::optional<ObstacleDraft>& draft() const noexcept { return draft_; }
    // The draft key equals the frame installed in WorldModel.
    [[nodiscard]] bool draftActive() const;
    // Another frame is installed while an older draft is kept for its own frame.
    [[nodiscard]] bool draftForOtherFrame() const;
    // Edits need a draft that is active or whose frame is simply absent (offline),
    // no save/load in progress, no blocking interaction and no shutdown.
    [[nodiscard]] bool canEdit() const;
    [[nodiscard]] bool dirty() const;
    [[nodiscard]] bool busy() const noexcept { return busy_; }
    [[nodiscard]] bool canSave() const;
    [[nodiscard]] bool canLoad() const;
    [[nodiscard]] bool canDiscard() const;
    // The draft's tool, or None while the draft belongs to another installed frame
    // (its tool and unfinished shape are kept and return with that frame).
    [[nodiscard]] ObstacleTool tool() const;
    [[nodiscard]] QString status() const { return status_; }
    // Increases on every changed() emission; views use it to skip redundant work.
    [[nodiscard]] std::uint64_t changeRevision() const noexcept { return changeRevision_; }
    // Views report a click the active tool could not use (for example a stale preview).
    void reportIgnoredClick(const QString& reason);

    // Path editing or running visual control blocks obstacle tools (and resets
    // the tool to None) so a click is never interpreted by two interactions.
    void setInteractionBlocked(bool blocked);
    [[nodiscard]] bool interactionBlocked() const noexcept { return blocked_; }

    bool setTool(ObstacleTool tool, bool replaceSelected = false);
    ObstacleClickResult click(WorldPoint2D point);
    ObstacleClickResult finishPolygon();
    bool undoPoint();
    void cancelShape();
    bool removeSelected();
    bool save();
    bool load();
    // Drops the draft and starts an empty one for the installed frame, if any.
    bool discardDraft();

    // Debug occupancy layer (#90, 90b): when a spec is set, the draft is
    // rasterized with OccupancyMap after every change, so views can show which
    // cells are occupied and why. Manual-only: no cell is ever Unknown. Rebuilt
    // on the owner thread only when the draft map or spec changes.
    void setOccupancyPreview(std::optional<GridSpec> spec);
    [[nodiscard]] const std::optional<GridSpec>& occupancyPreviewSpec() const noexcept { return occupancySpec_; }
    // Map of the current draft; empty when the layer is off, there is no draft or
    // the spec is rejected (see occupancyPreviewSummary()).
    [[nodiscard]] const std::optional<OccupancyMap>& occupancyPreview() const noexcept { return occupancy_; }
    [[nodiscard]] QString occupancyPreviewSummary() const;

    void shutdown();
    [[nodiscard]] bool isStopped() const;

signals:
    void changed();
    void stopped();

private:
    void publish(QString status);
    void notifyChanged();
    void afterMapChange();
    void pushToWorld();
    void refreshOccupancyPreview();
    [[nodiscard]] QString describe(ObstacleClickResult result) const;

    WorldModel& world_;
    std::shared_ptr<IObstacleMapStore> store_;
    QThread worker_;
    QObject* workerContext_{};
    std::optional<ObstacleDraft> draft_;
    std::uint64_t cleanRevision_{};
    std::uint64_t generation_{};
    std::uint64_t changeRevision_{};
    std::optional<GridSpec> occupancySpec_;
    std::optional<OccupancyMap> occupancy_;
    std::optional<ObstacleMap> occupancySource_;
    std::optional<OccupancyMap::Build> occupancyFailure_;
    QString status_{QStringLiteral("Obstacles: install a calibrated workspace frame to start a map.")};
    bool busy_{};
    bool blocked_{};
    bool shuttingDown_{};
};

[[nodiscard]] QString obstacleToolName(ObstacleTool tool);

} // namespace micro_robot
