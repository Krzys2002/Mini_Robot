#include "app/ObstacleEditorController.hpp"

#include <QMetaObject>

#include <algorithm>
#include <exception>
#include <utility>

namespace micro_robot {
namespace {

[[nodiscard]] bool sameMap(const ObstacleMap& a, const ObstacleMap& b)
{
    if (a.frameId != b.frameId || !(a.bounds == b.bounds) || a.nextObstacleId != b.nextObstacleId
        || a.obstacles.size() != b.obstacles.size())
        return false;
    return std::equal(a.obstacles.begin(), a.obstacles.end(), b.obstacles.begin(),
                      [](const auto& x, const auto& y) { return x.first == y.first && x.second.polygon == y.second.polygon; });
}

[[nodiscard]] QString errorName(ObstacleGeometryError error)
{
    switch (error) {
    case ObstacleGeometryError::TooFewVertices: return QStringLiteral("needs at least 3 vertices");
    case ObstacleGeometryError::TooManyVertices: return QStringLiteral("has too many vertices");
    case ObstacleGeometryError::NonFiniteVertex: return QStringLiteral("has a non-finite vertex");
    case ObstacleGeometryError::OutOfBounds: return QStringLiteral("leaves the workspace");
    case ObstacleGeometryError::DuplicateVertex: return QStringLiteral("repeats a vertex");
    case ObstacleGeometryError::SelfIntersecting: return QStringLiteral("crosses or touches itself");
    case ObstacleGeometryError::Degenerate: return QStringLiteral("is too small (under 1 mm²)");
    }
    return QStringLiteral("is invalid");
}

} // namespace

QString obstacleToolName(ObstacleTool tool)
{
    switch (tool) {
    case ObstacleTool::None: return QStringLiteral("none");
    case ObstacleTool::Select: return QStringLiteral("select");
    case ObstacleTool::Rectangle: return QStringLiteral("rectangle");
    case ObstacleTool::Polygon: return QStringLiteral("polygon");
    }
    return {};
}

ObstacleEditorController::ObstacleEditorController(WorldModel& world, std::unique_ptr<IObstacleMapStore> store,
                                                   QObject* parent)
    : QObject(parent), world_(world), store_(std::move(store))
{
    workerContext_ = new QObject;
    workerContext_->moveToThread(&worker_);
    connect(&worker_, &QThread::finished, workerContext_, &QObject::deleteLater);
    connect(&worker_, &QThread::finished, this, &ObstacleEditorController::stopped);
    worker_.start();
    syncWithWorld();
}

ObstacleEditorController::~ObstacleEditorController()
{
    worker_.quit();
    worker_.wait();
}

void ObstacleEditorController::notifyChanged()
{
    refreshOccupancyPreview();
    ++changeRevision_;
    emit changed();
}

void ObstacleEditorController::setOccupancyPreview(std::optional<GridSpec> spec)
{
    if (spec == occupancySpec_) return;
    occupancySpec_ = spec;
    occupancySource_.reset();
    notifyChanged();
}

void ObstacleEditorController::refreshOccupancyPreview()
{
    if (!occupancySpec_ || !draft_) {
        occupancy_.reset();
        occupancySource_.reset();
        occupancyFailure_.reset();
        return;
    }
    const ObstacleMap& map = draft_->map();
    if (occupancySource_ && sameMap(*occupancySource_, map)) return;
    auto built = OccupancyMap::build(ObstacleFrame{map.frameId, map.bounds}, map.obstacles, draft_->mapRevision(),
                                     *occupancySpec_);
    occupancySource_ = map;
    occupancy_ = std::move(built.map);
    if (occupancy_) {
        occupancyFailure_.reset();
    } else {
        occupancyFailure_ = std::move(built);
    }
}

QString ObstacleEditorController::occupancyPreviewSummary() const
{
    if (!occupancySpec_) return QStringLiteral("Occupancy grid: off");
    const double millimetres = occupancySpec_->cellSize.value * 1000.0;
    if (occupancy_) {
        const auto& layout = occupancy_->layout();
        return QStringLiteral("Occupancy grid (draft, %1 mm, %2 × %3 cells): occupied %4 (manual %5, boundary %6), "
                              "unknown %7 — manual obstacles only")
            .arg(millimetres)
            .arg(layout.columns())
            .arg(layout.rows())
            .arg(occupancy_->occupiedCells())
            .arg(occupancy_->manualCells())
            .arg(occupancy_->boundaryCells())
            .arg(occupancy_->unknownCells());
    }
    if (!draft_) return QStringLiteral("Occupancy grid: no draft");
    if (occupancyFailure_ && occupancyFailure_->layoutError == GridLayoutError::TooManyCells) {
        return QStringLiteral("Occupancy grid unavailable: more than %1 cells at %2 mm")
            .arg(kMaxGridCells)
            .arg(millimetres);
    }
    return QStringLiteral("Occupancy grid unavailable for this draft at %1 mm").arg(millimetres);
}

void ObstacleEditorController::publish(QString status)
{
    status_ = std::move(status);
    notifyChanged();
}

void ObstacleEditorController::reportIgnoredClick(const QString& reason)
{
    if (tool() == ObstacleTool::None) return;
    publish(reason);
}

bool ObstacleEditorController::draftActive() const
{
    const auto frame = world_.obstacles().frame;
    return draft_ && frame && draft_->matches(frame->frameId, frame->bounds);
}

bool ObstacleEditorController::draftForOtherFrame() const
{
    return draft_ && world_.obstacles().frame && !draftActive();
}

bool ObstacleEditorController::canEdit() const
{
    return draft_ && !draftForOtherFrame() && !busy_ && !blocked_ && !shuttingDown_;
}

bool ObstacleEditorController::dirty() const { return draft_ && draft_->mapRevision() != cleanRevision_; }
bool ObstacleEditorController::canSave() const { return store_ && draft_ && !busy_ && !shuttingDown_; }
bool ObstacleEditorController::canLoad() const
{
    return store_ && world_.obstacles().frame && !draftForOtherFrame() && !busy_ && !shuttingDown_;
}
bool ObstacleEditorController::canDiscard() const { return draft_ && !busy_ && !shuttingDown_; }
ObstacleTool ObstacleEditorController::tool() const { return draft_ ? draft_->tool() : ObstacleTool::None; }

void ObstacleEditorController::pushToWorld()
{
    if (!draftActive()) return;
    const auto current = world_.obstacleMap();
    if (current && sameMap(*current, draft_->map())) return;
    // The draft is validated for exactly this key, so a rejection indicates a
    // programming error; keep the draft and report it rather than dropping data.
    if (const auto result = world_.loadObstacles(draft_->map()); !result)
        status_ = QStringLiteral("Obstacle map could not be applied: %1").arg(QString::fromStdString(result.error));
}

void ObstacleEditorController::syncWithWorld()
{
    if (shuttingDown_) return;
    const auto frame = world_.obstacles().frame;
    if (!draft_ && frame) {
        const auto existing = world_.obstacleMap();
        draft_.emplace(existing ? ObstacleDraft{*existing} : ObstacleDraft{frame->frameId, frame->bounds});
        cleanRevision_ = draft_->mapRevision();
        ++generation_;
        status_ = QStringLiteral("Obstacles: new map for frame %1.").arg(QString::fromStdString(frame->frameId));
    }
    if (draftForOtherFrame() && draft_->tool() != ObstacleTool::None) draft_->setTool(ObstacleTool::None);
    if (draftActive()) pushToWorld();
    if (draftForOtherFrame())
        status_ = QStringLiteral("Obstacle draft belongs to frame %1; save or discard it to edit the active frame.")
                      .arg(QString::fromStdString(draft_->map().frameId));
    notifyChanged();
}

void ObstacleEditorController::setInteractionBlocked(bool blocked)
{
    if (blocked_ == blocked) return;
    blocked_ = blocked;
    if (blocked && draft_ && draft_->tool() != ObstacleTool::None) draft_->setTool(ObstacleTool::None);
    notifyChanged();
}

bool ObstacleEditorController::setTool(ObstacleTool tool, bool replaceSelected)
{
    if (!draft_ || (tool != ObstacleTool::None && !canEdit())) return false;
    if (tool != ObstacleTool::None && replaceSelected && !draft_->selected()) return false;
    draft_->setTool(tool, replaceSelected);
    publish(tool == ObstacleTool::None ? QStringLiteral("Obstacle tool off — clicks set targets/paths again.")
            : draft_->replacing() ? QStringLiteral("Redraw obstacle %1 as a %2.")
                                         .arg(draft_->replacing()->value()).arg(obstacleToolName(tool))
                                  : QStringLiteral("Obstacle %1 tool active.").arg(obstacleToolName(tool)));
    return true;
}

QString ObstacleEditorController::describe(ObstacleClickResult result) const
{
    switch (result) {
    case ObstacleClickResult::Ignored: return status_;
    case ObstacleClickResult::OutOfBounds: return QStringLiteral("Point outside the workspace — ignored.");
    case ObstacleClickResult::PointAdded:
        return QStringLiteral("%1 point(s) placed.").arg(draft_->pendingPoints().size());
    case ObstacleClickResult::ObstacleAdded:
        return QStringLiteral("Obstacle %1 added.").arg(draft_->selected()->value());
    case ObstacleClickResult::ObstacleChanged:
        return QStringLiteral("Obstacle %1 redrawn.").arg(draft_->selected()->value());
    case ObstacleClickResult::Selected:
        return QStringLiteral("Obstacle %1 selected.").arg(draft_->selected()->value());
    case ObstacleClickResult::Deselected: return QStringLiteral("No obstacle at that point.");
    case ObstacleClickResult::InvalidShape:
        return QStringLiteral("Shape rejected: it %1.").arg(errorName(*draft_->geometryError()));
    case ObstacleClickResult::TooManyVertices: return QStringLiteral("Polygon vertex limit reached.");
    case ObstacleClickResult::CapacityExceeded: return QStringLiteral("Obstacle limit reached.");
    }
    return {};
}

void ObstacleEditorController::afterMapChange()
{
    pushToWorld();
}

ObstacleClickResult ObstacleEditorController::click(WorldPoint2D point)
{
    if (!canEdit()) return ObstacleClickResult::Ignored;
    const auto revision = draft_->mapRevision();
    const auto result = draft_->click(point);
    if (result == ObstacleClickResult::Ignored) return result;
    if (draft_->mapRevision() != revision) afterMapChange();
    publish(describe(result));
    return result;
}

ObstacleClickResult ObstacleEditorController::finishPolygon()
{
    if (!canEdit()) return ObstacleClickResult::Ignored;
    const auto revision = draft_->mapRevision();
    const auto result = draft_->finishPolygon();
    if (result == ObstacleClickResult::Ignored) return result;
    if (draft_->mapRevision() != revision) afterMapChange();
    publish(describe(result));
    return result;
}

bool ObstacleEditorController::undoPoint()
{
    if (!canEdit() || !draft_->undoPoint()) return false;
    publish(QStringLiteral("%1 point(s) placed.").arg(draft_->pendingPoints().size()));
    return true;
}

void ObstacleEditorController::cancelShape()
{
    if (!draft_) return;
    draft_->cancelShape();
    publish(QStringLiteral("Shape cancelled."));
}

bool ObstacleEditorController::removeSelected()
{
    if (!canEdit()) return false;
    const auto id = draft_->selected();
    if (!draft_->removeSelected()) return false;
    afterMapChange();
    publish(QStringLiteral("Obstacle %1 deleted.").arg(id->value()));
    return true;
}

bool ObstacleEditorController::discardDraft()
{
    if (!canDiscard()) return false;
    draft_.reset();
    ++generation_;
    const auto frame = world_.obstacles().frame;
    if (frame) {
        // Continue the model's allocator so a discarded draft's IDs are never reissued.
        draft_.emplace(ObstacleMap{frame->frameId, frame->bounds, world_.obstacleMap()->nextObstacleId, {}});
        cleanRevision_ = draft_->mapRevision();
        pushToWorld();
    }
    publish(frame ? QStringLiteral("Obstacle draft discarded; new empty map for frame %1.")
                        .arg(QString::fromStdString(frame->frameId))
                  : QStringLiteral("Obstacle draft discarded."));
    return true;
}

bool ObstacleEditorController::save()
{
    if (!canSave()) return false;
    const auto map = draft_->map();
    const auto revision = draft_->mapRevision();
    const auto generation = generation_;
    if (draft_->tool() != ObstacleTool::None) draft_->setTool(ObstacleTool::None);
    busy_ = true;
    publish(QStringLiteral("Saving obstacle map…"));
    QMetaObject::invokeMethod(workerContext_, [this, store = store_, map, revision, generation] {
        std::string error;
        try {
            error = store->save(map);
        } catch (const std::exception& e) {
            error = e.what();
        } catch (...) {
            error = "Unknown obstacle map save failure.";
        }
        QMetaObject::invokeMethod(this, [this, error, revision, generation] {
            busy_ = false;
            if (shuttingDown_) return;
            if (error.empty() && generation == generation_ && draft_ && draft_->mapRevision() == revision)
                cleanRevision_ = revision;
            publish(error.empty() ? QStringLiteral("Obstacle map saved atomically.")
                                  : QStringLiteral("Obstacle map save failed: %1").arg(QString::fromStdString(error)));
        }, Qt::QueuedConnection);
    }, Qt::QueuedConnection);
    return true;
}

bool ObstacleEditorController::load()
{
    if (!canLoad()) return false;
    const auto frame = *world_.obstacles().frame;
    const auto generation = ++generation_;
    if (draft_ && draft_->tool() != ObstacleTool::None) draft_->setTool(ObstacleTool::None);
    busy_ = true;
    publish(QStringLiteral("Loading obstacle map…"));
    QMetaObject::invokeMethod(workerContext_, [this, store = store_, frame, generation] {
        ObstacleMapLoadOutcome outcome;
        try {
            outcome = store->load(frame.frameId, frame.bounds);
        } catch (const std::exception& e) {
            outcome = {ObstacleMapLoadState::Rejected, std::nullopt, e.what()};
        } catch (...) {
            outcome = {ObstacleMapLoadState::Rejected, std::nullopt, "Unknown obstacle map load failure."};
        }
        QMetaObject::invokeMethod(this, [this, frame, generation, outcome = std::move(outcome)]() mutable {
            busy_ = false;
            if (shuttingDown_) return;
            const auto active = world_.obstacles().frame;
            if (generation != generation_ || !active || active->frameId != frame.frameId
                || !(active->bounds == frame.bounds)) {
                publish(QStringLiteral("Obstacle map load ignored: the workspace frame changed."));
                return;
            }
            if (outcome.state == ObstacleMapLoadState::Missing) {
                publish(QStringLiteral("No saved obstacle map for this frame."));
                return;
            }
            if (!outcome.map) {
                publish(QStringLiteral("Obstacle map load failed: %1").arg(QString::fromStdString(outcome.error)));
                return;
            }
            // Never move the allocator backwards for this frame.
            if (draft_ && draft_->matches(frame.frameId, frame.bounds))
                outcome.map->nextObstacleId = std::max(outcome.map->nextObstacleId, draft_->map().nextObstacleId);
            try {
                draft_.emplace(std::move(*outcome.map));
            } catch (const std::exception& e) {
                publish(QStringLiteral("Obstacle map load failed: %1").arg(QString::fromLatin1(e.what())));
                return;
            }
            cleanRevision_ = draft_->mapRevision();
            pushToWorld();
            publish(QStringLiteral("Obstacle map loaded (%1 obstacles).").arg(draft_->map().obstacles.size()));
        }, Qt::QueuedConnection);
    }, Qt::QueuedConnection);
    return true;
}

void ObstacleEditorController::shutdown()
{
    if (shuttingDown_) return;
    shuttingDown_ = true;
    if (draft_) draft_->setTool(ObstacleTool::None);
    worker_.quit();
    notifyChanged();
}

bool ObstacleEditorController::isStopped() const { return worker_.isFinished(); }

} // namespace micro_robot
