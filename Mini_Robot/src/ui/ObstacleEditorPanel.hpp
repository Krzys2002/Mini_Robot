#pragma once

#include "world/ObstacleDraft.hpp"
#include "world/OccupancyGrid.hpp"

#include <QColor>
#include <QGroupBox>
#include <QImage>
#include <QWidget>

#include <cstdint>
#include <memory>
#include <optional>

class QCheckBox;
class QComboBox;
class QLabel;
class QPainter;
class QPushButton;

namespace micro_robot {

class ObstacleEditorController;
class PlanningMapController;

// Top-down metric view of the obstacle draft. It works without a camera: the
// draft's own bounds define the drawing, and clicks are converted with
// viewToWorkspace() inside the aspect-preserving workspace rectangle only;
// letterbox margins are ignored, never clamped. Presentation only.
class ObstacleWorldView final : public QWidget {
    Q_OBJECT
public:
    explicit ObstacleWorldView(ObstacleEditorController& editor, QWidget* parent = nullptr);
    // Workspace rectangle in widget coordinates; empty without a draft.
    [[nodiscard]] QRectF workspaceRect() const;
    [[nodiscard]] std::optional<QPointF> worldToView(WorldPoint2D point) const;
    [[nodiscard]] std::optional<WorldPoint2D> viewToWorld(QPointF point) const;
    // Debug occupancy colours by provenance (presentation only).
    [[nodiscard]] static QColor occupancyColor(std::uint8_t provenanceMask);

    // Published planning-map layer (#91 91b diagnostics). With a controller bound
    // and the layer on, the view draws the published map's blocked cells and the
    // cells its inflated grid adds for the configured footprint, instead of the
    // draft raster. The maps must outlive this view.
    void setPlanningMaps(const PlanningMapController* maps);
    void setPlanningMapLayer(bool enabled);
    [[nodiscard]] bool planningMapLayer() const noexcept { return planningLayer_; }
    // The layer is on and the published map belongs to the draft's frame and
    // bounds, so it is drawn.
    [[nodiscard]] bool showsPlanningMap() const;
    // Planning-map colours: a blocked cell, or one only the inflation adds.
    [[nodiscard]] static QColor planningMapColor(bool blocked);
protected:
    void paintEvent(QPaintEvent*) override;
    void mousePressEvent(QMouseEvent*) override;
private:
    void paintOccupancy(QPainter& painter, const QRectF& area);
    void paintPlanningMap(QPainter& painter, const QRectF& area);
    ObstacleEditorController& editor_;
    QImage occupancyImage_;
    std::uint64_t occupancyImageRevision_{};
    const PlanningMapController* maps_{};
    bool planningLayer_{};
    QImage planningImage_;
    // The inflated grid planningImage_ was drawn from; holding it keeps its
    // address from being reused by a later grid.
    std::shared_ptr<const CellLayer<std::uint8_t>> planningImageSource_;
};

// Operator controls for the obstacle draft. All state lives in the injected
// controller, so destroying and recreating this panel preserves the edit state.
class ObstacleEditorPanel final : public QGroupBox {
    Q_OBJECT
public:
    // The controller must outlive this panel.
    explicit ObstacleEditorPanel(ObstacleEditorController& editor, QWidget* parent = nullptr);
    [[nodiscard]] ObstacleWorldView* worldView() const noexcept { return view_; }
    // The workspace layout adopts this view. The editor keeps its controls.
    [[nodiscard]] ObstacleWorldView* takeWorldView();
    // Enables the "Planning map" layer and its status line for these maps, which
    // must outlive this panel.
    void bindPlanningMaps(const PlanningMapController& maps);
private:
    void refresh();
    ObstacleEditorController& editor_;
    ObstacleWorldView* view_{};
    QLabel* status_{};
    QCheckBox* redraw_{};
    QComboBox* occupancyGrid_{};
    QLabel* occupancySummary_{};
    QCheckBox* planningMap_{};
    QLabel* planningSummary_{};
    const PlanningMapController* maps_{};
    QPushButton* off_{};
    QPushButton* select_{};
    QPushButton* rectangle_{};
    QPushButton* polygon_{};
    QPushButton* finish_{};
    QPushButton* undo_{};
    QPushButton* cancel_{};
    QPushButton* remove_{};
    QPushButton* save_{};
    QPushButton* load_{};
    QPushButton* discard_{};
};

} // namespace micro_robot
