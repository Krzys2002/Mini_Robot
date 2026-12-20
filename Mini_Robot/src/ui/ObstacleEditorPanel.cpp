#include "ui/ObstacleEditorPanel.hpp"

#include "app/ObstacleEditorController.hpp"
#include "app/PlanningMapController.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QGridLayout>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPolygonF>
#include <QPushButton>
#include <QSignalBlocker>
#include <QVBoxLayout>

#include <utility>

namespace micro_robot {
namespace {

// Debug occupancy cell sizes offered in the panel: the provisional default and
// the coarser size it is to be compared with (#322).
constexpr double kCoarseOccupancyPreviewCellMeters = 0.010;
constexpr double kMillimetresPerMetre = 1000.0;

} // namespace

ObstacleWorldView::ObstacleWorldView(ObstacleEditorController& editor, QWidget* parent)
    : QWidget(parent), editor_(editor)
{
    setObjectName(QStringLiteral("obstacleWorldView"));
    setMinimumSize(320, 200);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    connect(&editor_, &ObstacleEditorController::changed, this, qOverload<>(&QWidget::update));
}

QRectF ObstacleWorldView::workspaceRect() const
{
    const auto& draft = editor_.draft();
    if (!draft) return {};
    const auto& bounds = draft->map().bounds;
    constexpr double horizontalMargin = 24, verticalMargin = 24;
    const QSizeF fitted = QSizeF(bounds.width().value, bounds.height().value)
        .scaled(QSizeF(width() - 2 * horizontalMargin, height() - 2 * verticalMargin), Qt::KeepAspectRatio);
    if (fitted.isEmpty()) return {};
    return {{(width() - fitted.width()) / 2, (height() - fitted.height()) / 2}, fitted};
}

std::optional<QPointF> ObstacleWorldView::worldToView(WorldPoint2D point) const
{
    const auto& draft = editor_.draft();
    const auto rect = workspaceRect();
    if (!draft || rect.isEmpty()) return std::nullopt;
    const auto fraction = workspaceToView(draft->map().bounds, point);
    if (!fraction) return std::nullopt;
    return QPointF{rect.left() + fraction->u * rect.width(), rect.top() + fraction->v * rect.height()};
}

std::optional<WorldPoint2D> ObstacleWorldView::viewToWorld(QPointF point) const
{
    const auto& draft = editor_.draft();
    const auto rect = workspaceRect();
    if (!draft || rect.isEmpty() || !rect.contains(point)) return std::nullopt;
    return viewToWorkspace(draft->map().bounds,
                           {(point.x() - rect.left()) / rect.width(), (point.y() - rect.top()) / rect.height()});
}

void ObstacleWorldView::mousePressEvent(QMouseEvent* event)
{
    if (event->button() != Qt::LeftButton) return;
    if (const auto world = viewToWorld(event->position())) (void)editor_.click(*world);
}

void ObstacleWorldView::paintEvent(QPaintEvent*)
{
    QPainter painter(this);
    painter.fillRect(rect(), QColor{25, 28, 33});
    const auto& draft = editor_.draft();
    const auto area = workspaceRect();
    if (!draft || area.isEmpty()) {
        painter.setPen(Qt::white);
        painter.drawText(rect().adjusted(12, 12, -12, -12), Qt::AlignCenter | Qt::TextWordWrap,
                         QStringLiteral("Activate a calibrated workspace frame to edit obstacles."));
        return;
    }
    painter.setRenderHint(QPainter::Antialiasing);
    painter.fillRect(area, editor_.draftForOtherFrame() ? QColor{40, 40, 40} : QColor{45, 50, 55});
    painter.setPen(Qt::white);
    painter.drawRect(area);
    if (planningLayer_) paintPlanningMap(painter, area);
    else paintOccupancy(painter, area);
    const auto outline = [this](const std::vector<WorldPoint2D>& points) {
        QPolygonF polygon;
        for (const auto& point : points)
            if (const auto mapped = worldToView(point)) polygon << *mapped;
        return polygon;
    };
    for (const auto& [id, obstacle] : draft->map().obstacles) {
        const bool selected = draft->selected() == id;
        painter.setPen(QPen(selected ? QColor{255, 200, 0} : QColor{255, 70, 40}, selected ? 3 : 2));
        painter.setBrush(QColor{255, 70, 40, 90});
        const auto polygon = outline(obstacle.polygon.vertices());
        painter.drawPolygon(polygon);
        if (!polygon.isEmpty())
            painter.drawText(polygon.boundingRect(), Qt::AlignCenter, QString::number(id.value()));
    }
    const auto& pending = draft->pendingPoints();
    if (!pending.empty()) {
        painter.setPen(QPen(QColor{80, 200, 255}, 2));
        painter.setBrush(QColor{80, 200, 255});
        const auto polyline = outline(pending);
        if (polyline.size() > 1) painter.drawPolyline(polyline);
        for (const auto& point : polyline) painter.drawEllipse(point, 4, 4);
    }
    painter.setPen(Qt::white);
    const auto& bounds = draft->map().bounds;
    painter.drawText(QPointF{area.left(), area.bottom() + 16},
                     QStringLiteral("X %1…%2 m").arg(bounds.minimum().x.value).arg(bounds.maximum().x.value));
    painter.drawText(QPointF{area.left(), area.top() - 6},
                     QStringLiteral("Y %1…%2 m (+Y up)").arg(bounds.minimum().y.value).arg(bounds.maximum().y.value));
    if (showsPlanningMap()) {
        // Legend for the published planning-map layer.
        double x = area.center().x();
        const double y = area.bottom() + 6;
        for (const bool blocked : {true, false}) {
            const QString label = blocked ? QStringLiteral("blocked") : QStringLiteral("inflation");
            painter.fillRect(QRectF{x, y, 10, 10}, planningMapColor(blocked));
            painter.drawText(QPointF{x + 14, y + 10}, label);
            x += 22 + painter.fontMetrics().horizontalAdvance(label);
        }
    } else if (!planningLayer_ && editor_.occupancyPreview()) {
        // Provenance legend for the occupancy layer.
        struct Entry {
            QString label;
            std::uint8_t mask;
        };
        const std::uint8_t manual = provenanceBit(CellProvenance::Manual);
        const std::uint8_t boundary = provenanceBit(CellProvenance::Boundary);
        const Entry entries[] = {{QStringLiteral("manual"), manual},
                                 {QStringLiteral("boundary"), boundary},
                                 {QStringLiteral("both"), static_cast<std::uint8_t>(manual | boundary)}};
        double x = area.center().x();
        const double y = area.bottom() + 6;
        for (const Entry& entry : entries) {
            painter.fillRect(QRectF{x, y, 10, 10}, occupancyColor(entry.mask));
            painter.drawText(QPointF{x + 14, y + 10}, entry.label);
            x += 22 + painter.fontMetrics().horizontalAdvance(entry.label);
        }
    }
}

QColor ObstacleWorldView::occupancyColor(std::uint8_t provenanceMask)
{
    const bool manual = hasProvenance(provenanceMask, CellProvenance::Manual);
    const bool boundary = hasProvenance(provenanceMask, CellProvenance::Boundary);
    if (manual && boundary) return {200, 70, 220, 200};
    if (manual) return {255, 150, 40, 170};
    if (boundary) return {160, 160, 160, 170};
    return Qt::transparent;
}

void ObstacleWorldView::paintOccupancy(QPainter& painter, const QRectF& area)
{
    const auto& map = editor_.occupancyPreview();
    if (!map) return;
    const auto& layout = map->layout();
    if (occupancyImage_.isNull() || occupancyImageRevision_ != editor_.changeRevision()) {
        // One pixel per cell; image row 0 is the top (maximum Y) grid row.
        QImage image(static_cast<int>(layout.columns()), static_cast<int>(layout.rows()), QImage::Format_ARGB32);
        image.fill(Qt::transparent);
        const auto& provenance = map->provenance().values();
        for (std::uint32_t row = 0; row < layout.rows(); ++row) {
            for (std::uint32_t column = 0; column < layout.columns(); ++column) {
                const std::uint8_t mask = provenance[static_cast<std::size_t>(row) * layout.columns() + column];
                if (mask != 0) {
                    image.setPixelColor(static_cast<int>(column), static_cast<int>(layout.rows() - 1 - row),
                                        occupancyColor(mask));
                }
            }
        }
        occupancyImage_ = std::move(image);
        occupancyImageRevision_ = editor_.changeRevision();
    }
    // The grid starts at the workspace minimum (bottom-left) and its partial last
    // column/row extend past the maximum edges, so clip to the workspace.
    const auto& bounds = layout.bounds();
    const double size = layout.cellSize().value;
    const double width = layout.columns() * size * area.width() / bounds.width().value;
    const double height = layout.rows() * size * area.height() / bounds.height().value;
    painter.save();
    painter.setClipRect(area);
    painter.setRenderHint(QPainter::SmoothPixmapTransform, false);
    painter.drawImage(QRectF{area.left(), area.bottom() - height, width, height}, occupancyImage_);
    painter.restore();
}

void ObstacleWorldView::setPlanningMaps(const PlanningMapController* maps)
{
    if (maps_ == maps) return;
    if (maps_) disconnect(maps_, nullptr, this, nullptr);
    maps_ = maps;
    planningImage_ = {};
    planningImageSource_.reset();
    if (maps_) connect(maps_, &PlanningMapController::changed, this, qOverload<>(&QWidget::update));
    update();
}

void ObstacleWorldView::setPlanningMapLayer(bool enabled)
{
    if (planningLayer_ == enabled) return;
    planningLayer_ = enabled;
    update();
}

bool ObstacleWorldView::showsPlanningMap() const
{
    if (!planningLayer_ || !maps_ || !maps_->current() || !maps_->currentInflated()) return false;
    const auto& draft = editor_.draft();
    if (!draft || editor_.draftForOtherFrame()) return false;
    // The published map is keyed by the frame installed in WorldModel; draw it
    // only over a draft of that same frame and bounds.
    const auto& key = maps_->current()->key();
    return key.frameId == draft->map().frameId && key.bounds == draft->map().bounds;
}

QColor ObstacleWorldView::planningMapColor(bool blocked)
{
    return blocked ? QColor{220, 40, 40, 190} : QColor{70, 150, 255, 120};
}

void ObstacleWorldView::paintPlanningMap(QPainter& painter, const QRectF& area)
{
    if (!showsPlanningMap()) return;
    const auto& map = *maps_->current();
    const auto& inflated = maps_->currentInflated();
    const auto& layout = map.layout();
    if (planningImage_.isNull() || planningImageSource_ != inflated) {
        // One pixel per cell; image row 0 is the top (maximum Y) grid row.
        QImage image(static_cast<int>(layout.columns()), static_cast<int>(layout.rows()), QImage::Format_ARGB32);
        image.fill(Qt::transparent);
        const auto& blocked = map.blocked().values();
        const auto& admissible = inflated->values();
        for (std::uint32_t row = 0; row < layout.rows(); ++row) {
            for (std::uint32_t column = 0; column < layout.columns(); ++column) {
                const std::size_t index = static_cast<std::size_t>(row) * layout.columns() + column;
                if (blocked[index] != 0 || admissible[index] != 0) {
                    image.setPixelColor(static_cast<int>(column), static_cast<int>(layout.rows() - 1 - row),
                                        planningMapColor(blocked[index] != 0));
                }
            }
        }
        planningImage_ = std::move(image);
        planningImageSource_ = inflated;
    }
    // Same placement as the draft raster: clip the partial last column/row.
    const auto& bounds = layout.bounds();
    const double size = layout.cellSize().value;
    const double width = layout.columns() * size * area.width() / bounds.width().value;
    const double height = layout.rows() * size * area.height() / bounds.height().value;
    painter.save();
    painter.setClipRect(area);
    painter.setRenderHint(QPainter::SmoothPixmapTransform, false);
    painter.drawImage(QRectF{area.left(), area.bottom() - height, width, height}, planningImage_);
    painter.restore();
}

ObstacleEditorPanel::ObstacleEditorPanel(ObstacleEditorController& editor, QWidget* parent)
    : QGroupBox(QStringLiteral("Obstacles — world frame"), parent), editor_(editor)
{
    setObjectName(QStringLiteral("obstacleEditorPanel"));
    auto* layout = new QVBoxLayout(this);
    view_ = new ObstacleWorldView(editor_, this);
    layout->addWidget(view_);
    auto* grid = new QGridLayout;
    const auto button = [this](const char* name, const QString& text) {
        auto* b = new QPushButton(text, this);
        b->setObjectName(QString::fromLatin1(name));
        return b;
    };
    off_ = button("obstacleToolOff", QStringLiteral("Tool off"));
    select_ = button("obstacleSelect", QStringLiteral("Select"));
    rectangle_ = button("obstacleRectangle", QStringLiteral("Rectangle"));
    polygon_ = button("obstaclePolygon", QStringLiteral("Polygon"));
    redraw_ = new QCheckBox(QStringLiteral("Redraw selected"), this);
    redraw_->setObjectName(QStringLiteral("obstacleRedrawSelected"));
    finish_ = button("obstacleFinishPolygon", QStringLiteral("Finish polygon"));
    undo_ = button("obstacleUndoPoint", QStringLiteral("Undo point"));
    cancel_ = button("obstacleCancelShape", QStringLiteral("Cancel shape"));
    remove_ = button("obstacleDelete", QStringLiteral("Delete selected"));
    save_ = button("obstacleSave", QStringLiteral("Save map"));
    load_ = button("obstacleLoad", QStringLiteral("Load map"));
    discard_ = button("obstacleDiscard", QStringLiteral("Discard draft"));
    grid->addWidget(off_, 0, 0);
    grid->addWidget(select_, 0, 1);
    grid->addWidget(rectangle_, 1, 0);
    grid->addWidget(polygon_, 1, 1);
    grid->addWidget(redraw_, 2, 0, 1, 2);
    grid->addWidget(finish_, 3, 0);
    grid->addWidget(undo_, 3, 1);
    grid->addWidget(cancel_, 4, 0);
    grid->addWidget(remove_, 4, 1);
    grid->addWidget(save_, 5, 0);
    grid->addWidget(load_, 5, 1);
    grid->addWidget(discard_, 6, 0, 1, 2);
    occupancyGrid_ = new QComboBox(this);
    occupancyGrid_->setObjectName(QStringLiteral("obstacleOccupancyGrid"));
    occupancyGrid_->setToolTip(QStringLiteral("Debug layer: rasterize the draft into planning cells"));
    occupancyGrid_->addItem(QStringLiteral("Grid off"), 0.0);
    for (const double size : {kDefaultGridCellSizeMeters, kCoarseOccupancyPreviewCellMeters}) {
        occupancyGrid_->addItem(QStringLiteral("Grid %1 mm").arg(size * kMillimetresPerMetre), size);
    }
    grid->addWidget(occupancyGrid_, 7, 0);
    planningMap_ = new QCheckBox(QStringLiteral("Planning map"), this);
    planningMap_->setObjectName(QStringLiteral("obstaclePlanningMapLayer"));
    planningMap_->setToolTip(QStringLiteral(
        "Debug layer: the published planning map's blocked cells and the cells inflated for the robot footprint"));
    planningMap_->setEnabled(false);
    grid->addWidget(planningMap_, 7, 1);
    layout->addLayout(grid);
    status_ = new QLabel(this);
    status_->setObjectName(QStringLiteral("obstacleStatus"));
    status_->setWordWrap(true);
    status_->setTextFormat(Qt::PlainText);
    layout->addWidget(status_);
    occupancySummary_ = new QLabel(this);
    occupancySummary_->setObjectName(QStringLiteral("obstacleOccupancySummary"));
    occupancySummary_->setWordWrap(true);
    occupancySummary_->setTextFormat(Qt::PlainText);
    layout->addWidget(occupancySummary_);
    planningSummary_ = new QLabel(this);
    planningSummary_->setObjectName(QStringLiteral("obstaclePlanningMapSummary"));
    planningSummary_->setWordWrap(true);
    planningSummary_->setTextFormat(Qt::PlainText);
    planningSummary_->setVisible(false);
    layout->addWidget(planningSummary_);

    connect(off_, &QPushButton::clicked, this, [this] { (void)editor_.setTool(ObstacleTool::None); });
    connect(select_, &QPushButton::clicked, this, [this] { (void)editor_.setTool(ObstacleTool::Select); });
    connect(rectangle_, &QPushButton::clicked, this,
            [this] { (void)editor_.setTool(ObstacleTool::Rectangle, redraw_->isChecked()); });
    connect(polygon_, &QPushButton::clicked, this,
            [this] { (void)editor_.setTool(ObstacleTool::Polygon, redraw_->isChecked()); });
    connect(finish_, &QPushButton::clicked, this, [this] { (void)editor_.finishPolygon(); });
    connect(undo_, &QPushButton::clicked, this, [this] { (void)editor_.undoPoint(); });
    connect(cancel_, &QPushButton::clicked, this, [this] { editor_.cancelShape(); });
    connect(remove_, &QPushButton::clicked, this, [this] { (void)editor_.removeSelected(); });
    connect(save_, &QPushButton::clicked, this, [this] { (void)editor_.save(); });
    connect(load_, &QPushButton::clicked, this, [this] { (void)editor_.load(); });
    connect(discard_, &QPushButton::clicked, this, [this] { (void)editor_.discardDraft(); });
    connect(occupancyGrid_, &QComboBox::currentIndexChanged, this, [this](int index) {
        const double size = occupancyGrid_->itemData(index).toDouble();
        editor_.setOccupancyPreview(size > 0 ? std::optional<GridSpec>{GridSpec{Meters{size}, GridConnectivity::Eight}}
                                             : std::nullopt);
    });
    connect(redraw_, &QCheckBox::toggled, this, &ObstacleEditorPanel::refresh);
    connect(planningMap_, &QCheckBox::toggled, this, [this](bool checked) {
        view_->setPlanningMapLayer(checked);
        refresh();
    });
    connect(&editor_, &ObstacleEditorController::changed, this, &ObstacleEditorPanel::refresh);
    refresh();
}

ObstacleWorldView* ObstacleEditorPanel::takeWorldView()
{
    layout()->removeWidget(view_);
    return view_;
}

void ObstacleEditorPanel::bindPlanningMaps(const PlanningMapController& maps)
{
    if (maps_) disconnect(maps_, nullptr, this, nullptr);
    maps_ = &maps;
    view_->setPlanningMaps(maps_);
    planningMap_->setEnabled(true);
    planningSummary_->setVisible(true);
    connect(maps_, &PlanningMapController::changed, this, &ObstacleEditorPanel::refresh);
    refresh();
}

void ObstacleEditorPanel::refresh()
{
    const auto& draft = editor_.draft();
    const bool edit = editor_.canEdit();
    const auto tool = editor_.tool();
    const bool hasSelection = draft && draft->selected();
    const bool pending = draft && !draft->pendingPoints().empty();
    view_->setEnabled(edit);
    off_->setEnabled(tool != ObstacleTool::None);
    select_->setEnabled(edit && tool != ObstacleTool::Select);
    rectangle_->setEnabled(edit && (!redraw_->isChecked() || hasSelection));
    polygon_->setEnabled(edit && (!redraw_->isChecked() || hasSelection));
    redraw_->setEnabled(edit && hasSelection);
    finish_->setEnabled(edit && tool == ObstacleTool::Polygon && draft->pendingPoints().size() >= kMinObstacleVertices);
    undo_->setEnabled(edit && pending);
    cancel_->setEnabled(edit && (pending || (draft && draft->replacing())));
    remove_->setEnabled(edit && hasSelection);
    save_->setEnabled(editor_.canSave());
    load_->setEnabled(editor_.canLoad());
    discard_->setEnabled(editor_.canDiscard());
    QString summary;
    if (draft) {
        summary = QStringLiteral("Frame %1 · %2 obstacle(s)%3 · tool: %4%5\n")
            .arg(QString::fromStdString(draft->map().frameId))
            .arg(draft->map().obstacles.size())
            .arg(editor_.dirty() ? QStringLiteral(" · unsaved changes") : QString{})
            .arg(obstacleToolName(tool))
            .arg(editor_.interactionBlocked() ? QStringLiteral(" · blocked by path editing/visual control") : QString{});
    }
    status_->setText(summary + editor_.status());
    // Mirror the controller so a recreated panel shows the active layer.
    const auto& spec = editor_.occupancyPreviewSpec();
    const int index = spec ? occupancyGrid_->findData(spec->cellSize.value) : 0;
    if (index >= 0 && index != occupancyGrid_->currentIndex()) {
        const QSignalBlocker blocker(occupancyGrid_);
        occupancyGrid_->setCurrentIndex(index);
    }
    occupancySummary_->setText(editor_.occupancyPreviewSummary());
    if (maps_) {
        QString planning = maps_->status();
        if (view_->planningMapLayer() && maps_->current() && !view_->showsPlanningMap())
            planning += QStringLiteral(" Not drawn: the draft belongs to another frame or bounds.");
        planningSummary_->setText(planning);
    }
    view_->update();
}

} // namespace micro_robot
