#pragma once

#include "vision/ObstacleObservation.hpp"

#include <QColor>
#include <QGroupBox>

class QCheckBox;
class QLabel;
class QPushButton;

namespace micro_robot {

class ObstacleDetectionController;

// Operator controls and diagnostics for camera obstacle detection (#94):
// enable switch, explicit empty-table capture, status with background and
// coverage figures, the latest foreground mask and a top-down cell-evidence
// view. Presentation only; all state lives in the controller, which must
// outlive this panel.
class ObstacleDetectionPanel final : public QGroupBox {
    Q_OBJECT
public:
    explicit ObstacleDetectionPanel(ObstacleDetectionController& detection, QWidget* parent = nullptr);
    // The workspace layout adopts the image views. Detection controls stay here.
    [[nodiscard]] QWidget* takePreviews();
    // Debug colour of one evidence kind (transparent for Free).
    [[nodiscard]] static QColor evidenceColor(CellEvidenceKind kind);

private:
    void refresh();
    ObstacleDetectionController& detection_;
    QCheckBox* enabled_{};
    QPushButton* capture_{};
    QPushButton* clear_{};
    QLabel* status_{};
    QWidget* previews_{};
    QLabel* foreground_{};
    QLabel* evidence_{};
};

} // namespace micro_robot
