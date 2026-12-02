#include "app/PlanningMapController.hpp"

#include <QMetaObject>

#include <algorithm>
#include <exception>
#include <stdexcept>
#include <utility>

namespace micro_robot {
namespace {

constexpr double kMillimetresPerMetre = 1000.0;

[[nodiscard]] QString describeError(OccupancyMapError error)
{
    switch (error) {
    case OccupancyMapError::NoObstacleFrame: return QStringLiteral("no workspace frame");
    case OccupancyMapError::InvalidLayout: return QStringLiteral("the grid spec is rejected for these bounds");
    case OccupancyMapError::ObstacleOutsideBounds: return QStringLiteral("an obstacle lies outside the frame bounds");
    }
    return QStringLiteral("unknown failure");
}

[[nodiscard]] std::size_t countSet(const CellLayer<std::uint8_t>& layer)
{
    return static_cast<std::size_t>(
        std::count_if(layer.values().begin(), layer.values().end(), [](std::uint8_t value) { return value != 0; }));
}

[[nodiscard]] QString millimetres(Meters value)
{
    return QString::number(value.value * kMillimetresPerMetre, 'g', 4);
}

} // namespace

PlanningMapController::PlanningMapController(GridSpec spec, RobotFootprint footprint, QObject* parent,
                                             Builder builder)
    : QObject(parent), spec_(spec), footprint_(footprint), builder_(std::move(builder))
{
    if (validateRobotFootprint(footprint_)) throw std::invalid_argument("invalid robot footprint");
    if (!builder_) throw std::invalid_argument("missing planning map builder");
    context_ = new QObject;
    context_->moveToThread(&worker_);
    connect(&worker_, &QThread::finished, context_, &QObject::deleteLater);
    connect(&worker_, &QThread::finished, this, &PlanningMapController::stopped);
    worker_.setObjectName(QStringLiteral("PlanningMapWorker"));
    worker_.start();
    describe();
}

PlanningMapController::~PlanningMapController()
{
    worker_.quit();
    worker_.wait();
}

void PlanningMapController::update(ObstacleSet obstacles)
{
    if (shuttingDown_) return;
    auto key = planningMapKey(obstacles, spec_);
    if (key == requested_) return; // Metadata only: keep the current map.

    ++generation_;
    requested_ = std::move(key);
    current_.reset();
    inflated_.reset();
    error_.reset();
    failure_.clear();
    queued_.reset();
    awaiting_ = requested_.has_value();
    if (awaiting_) {
        Task task{std::move(obstacles), generation_};
        if (running_) queued_ = std::move(task);
        else launch(std::move(task));
    }
    describe();
    emit changed();
}

void PlanningMapController::launch(Task task)
{
    running_ = true;
    ++started_;
    QMetaObject::invokeMethod(
        context_,
        [this, task = std::move(task)] {
            Result result;
            try {
                result.build = builder_(task.obstacles, spec_);
                if (result.build) {
                    result.inflated = std::make_shared<const CellLayer<std::uint8_t>>(
                        result.build.map->inflated(footprint_));
                    result.blockedCells = countSet(result.build.map->blocked());
                    result.inflatedCells = countSet(*result.inflated);
                }
            } catch (const std::exception& e) {
                result = {};
                result.failure = QString::fromUtf8(e.what());
            } catch (...) {
                result = {};
                result.failure = QStringLiteral("unknown map build failure");
            }
            QMetaObject::invokeMethod(
                this, [this, generation = task.generation, result = std::move(result)]() mutable {
                    finished(generation, std::move(result));
                },
                Qt::QueuedConnection);
        },
        Qt::QueuedConnection);
}

void PlanningMapController::finished(std::uint64_t generation, Result result)
{
    running_ = false;
    if (shuttingDown_) return;
    if (generation == generation_) {
        awaiting_ = false;
        current_ = std::move(result.build.map);
        inflated_ = current_ ? std::move(result.inflated) : nullptr;
        blockedCells_ = result.blockedCells;
        inflatedCells_ = result.inflatedCells;
        error_ = result.build.error;
        failure_ = std::move(result.failure);
        if (current_) ++published_;
    } else {
        ++discarded_;
    }
    if (queued_) {
        auto task = std::move(*queued_);
        queued_.reset();
        launch(std::move(task));
    }
    describe();
    emit changed();
}

void PlanningMapController::describe()
{
    if (shuttingDown_) {
        status_ = QStringLiteral("Planning map: stopped.");
    } else if (!requested_) {
        status_ = QStringLiteral("Planning map: no workspace frame.");
    } else if (awaiting_) {
        status_ = QStringLiteral("Planning map: building obstacle revision %1…").arg(requested_->obstacleRevision);
    } else if (current_) {
        const auto& layout = current_->layout();
        status_ = QStringLiteral("Planning map: %1×%2 cells at %3 mm, %4 blocked, %5 inflated for radius %6 mm + "
                                 "margin %7 mm (obstacle revision %8).")
                      .arg(layout.columns())
                      .arg(layout.rows())
                      .arg(millimetres(layout.cellSize()))
                      .arg(blockedCells_)
                      .arg(inflatedCells_)
                      .arg(millimetres(footprint_.radius))
                      .arg(millimetres(footprint_.safetyMargin))
                      .arg(current_->key().obstacleRevision);
    } else {
        status_ = QStringLiteral("Planning map unavailable: %1.")
                      .arg(error_ ? describeError(*error_) : failure_);
    }
}

void PlanningMapController::shutdown()
{
    if (shuttingDown_) return;
    shuttingDown_ = true;
    ++generation_;
    queued_.reset();
    requested_.reset();
    current_.reset();
    inflated_.reset();
    awaiting_ = false;
    worker_.quit();
    describe();
    emit changed();
}

} // namespace micro_robot
