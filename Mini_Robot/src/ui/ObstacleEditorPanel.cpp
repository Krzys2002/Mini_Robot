#include "ui/ObstacleEditorPanel.hpp"

#include "app/ObstacleEditorController.hpp"

#include <QCheckBox>
#include <QGridLayout>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPolygonF>
#include <QPushButton>
#include <QVBoxLayout>

namespace micro_robot {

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
        painter.drawText(rect(), Qt::AlignCenter, QStringLiteral("Activate a calibrated workspace frame to edit obstacles."));
        return;
    }
    painter.setRenderHint(QPainter::Antialiasing);
    painter.fillRect(area, editor_.draftForOtherFrame() ? QColor{40, 40, 40} : QColor{45, 50, 55});
    painter.setPen(Qt::white);
    painter.drawRect(area);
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
    grid->addWidget(off_, 0, 0); grid->addWidget(select_, 0, 1); grid->addWidget(rectangle_, 0, 2);
    grid->addWidget(polygon_, 0, 3); grid->addWidget(redraw_, 0, 4);
    grid->addWidget(finish_, 1, 0); grid->addWidget(undo_, 1, 1); grid->addWidget(cancel_, 1, 2);
    grid->addWidget(remove_, 1, 3);
    grid->addWidget(save_, 2, 0); grid->addWidget(load_, 2, 1); grid->addWidget(discard_, 2, 2);
    layout->addLayout(grid);
    status_ = new QLabel(this);
    status_->setObjectName(QStringLiteral("obstacleStatus"));
    status_->setWordWrap(true);
    status_->setTextFormat(Qt::PlainText);
    layout->addWidget(status_);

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
    connect(redraw_, &QCheckBox::toggled, this, &ObstacleEditorPanel::refresh);
    connect(&editor_, &ObstacleEditorController::changed, this, &ObstacleEditorPanel::refresh);
    refresh();
}

void ObstacleEditorPanel::refresh()
{
    const auto& draft = editor_.draft();
    const bool edit = editor_.canEdit();
    const auto tool = editor_.tool();
    const bool hasSelection = draft && draft->selected();
    const bool pending = draft && !draft->pendingPoints().empty();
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
    view_->update();
}

} // namespace micro_robot
