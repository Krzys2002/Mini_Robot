#pragma once

#include "ui/CalibrationImageView.hpp"
#include "vision/VisionDebugFrame.hpp"
#include "vision/MetricObservation.hpp"

#include <QDialog>
#include <QTimer>
#include <QWidget>
#include <vector>

class QPlainTextEdit;
namespace micro_robot {
class VisionController;
// Raw-image outline for one obstacle overlay item. Closed outlines are stored
// obstacles; an open outline is the shape being drawn.
struct ObstacleOverlayShape {
    std::vector<ImagePoint> outline;
    bool closed{true};
    bool selected{};
};
// GUI-thread presentation only. Paints one immutable, matched raw-frame/overlay
// snapshot; QImage borrows its retained storage only during painting.
class VisionOverlay final : public CameraImageView {
    Q_OBJECT
public:
    explicit VisionOverlay(QWidget* parent = nullptr);
    void present(VisionDebugFramePtr preview);
    void setPathOverlay(std::vector<ImagePoint> rawImagePoints);
    void setPathOverlayVisible(bool visible);
    // Empty by default, so views that never set it draw no obstacles.
    void setObstacleOverlay(std::vector<ObstacleOverlayShape> shapes);
    [[nodiscard]] const std::vector<ObstacleOverlayShape>& obstacleOverlay() const noexcept { return obstacleOverlay_; }
    QCheckBox* createMarkerToggle(QWidget* parent);
    [[nodiscard]] VisionDebugFramePtr preview() const { return preview_; }
    [[nodiscard]] QPointF imageToView(ImagePoint point) const;
protected:
    void paintImageOverlay(QPainter&) override;
private:
    VisionDebugFramePtr preview_;
    std::vector<ImagePoint> pathOverlay_;
    bool pathOverlayVisible_{true};
    std::vector<ObstacleOverlayShape> obstacleOverlay_;
    bool markersVisible_{true};
};
class VisionDebugDialog final : public QDialog {
    Q_OBJECT
public:
    explicit VisionDebugDialog(VisionController& vision, QWidget* parent = nullptr);
protected:
    void showEvent(QShowEvent* event) override;
    void hideEvent(QHideEvent* event) override;
private:
    void present(const QString& sourceId, VisionDebugFramePtr preview);
    void refreshDiagnostics();
    VisionController& vision_; // Must outlive this dialog, like other injected UI services.
    VisionOverlay* overlay_{};
    QPlainTextEdit* diagnostics_{};
    QString sourceId_;
    VisionDebugFramePtr preview_;
    MetricObservationBatchPtr metric_;
    QTimer ageTimer_;
    bool previewExpired_{};
};
} // namespace micro_robot
