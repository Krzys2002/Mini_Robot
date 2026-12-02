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
// GUI-thread presentation only. Paints one immutable, matched raw-frame/overlay
// snapshot; QImage borrows its retained storage only during painting.
class VisionOverlay final : public CameraImageView {
    Q_OBJECT
public:
    explicit VisionOverlay(QWidget* parent = nullptr);
    void present(VisionDebugFramePtr preview);
    void setPathOverlay(std::vector<ImagePoint> rawImagePoints);
    void appendPathStroke(ImagePoint rawImagePoint);
    void setPathOverlayVisible(bool visible);
    QCheckBox* createMarkerToggle(QWidget* parent);
    [[nodiscard]] VisionDebugFramePtr preview() const { return preview_; }
    [[nodiscard]] QPointF imageToView(ImagePoint point) const;
signals:
    void strokeMoved(QPointF position);
    void strokeReleased(QPointF position);
protected:
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void paintImageOverlay(QPainter&) override;
private:
    VisionDebugFramePtr preview_;
    std::vector<ImagePoint> pathOverlay_;
    std::vector<ImagePoint> pathStroke_;
    bool pathOverlayVisible_{true};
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
