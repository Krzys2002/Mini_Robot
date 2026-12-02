#pragma once

#include "world/ObstacleDraft.hpp"

#include <QColor>
#include <QGroupBox>
#include <QImage>
#include <QWidget>

#include <cstdint>
#include <optional>

class QCheckBox;
class QComboBox;
class QLabel;
class QPainter;
class QPushButton;

namespace micro_robot {

class ObstacleEditorController;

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
protected:
    void paintEvent(QPaintEvent*) override;
    void mousePressEvent(QMouseEvent*) override;
private:
    void paintOccupancy(QPainter& painter, const QRectF& area);
    ObstacleEditorController& editor_;
    QImage occupancyImage_;
    std::uint64_t occupancyImageRevision_{};
};

// Operator controls for the obstacle draft. All state lives in the injected
// controller, so destroying and recreating this panel preserves the edit state.
class ObstacleEditorPanel final : public QGroupBox {
    Q_OBJECT
public:
    // The controller must outlive this panel.
    explicit ObstacleEditorPanel(ObstacleEditorController& editor, QWidget* parent = nullptr);
    [[nodiscard]] ObstacleWorldView* worldView() const noexcept { return view_; }
private:
    void refresh();
    ObstacleEditorController& editor_;
    ObstacleWorldView* view_{};
    QLabel* status_{};
    QCheckBox* redraw_{};
    QComboBox* occupancyGrid_{};
    QLabel* occupancySummary_{};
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
