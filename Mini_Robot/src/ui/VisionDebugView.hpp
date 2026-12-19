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
// Image-space outline for one obstacle overlay item. Closed outlines are stored
// obstacles; an open outline is the shape being drawn.
struct ObstacleOverlayShape {
    std::vector<ImagePoint> outline;
    bool closed{true};
    bool selected{};
};
// GUI-thread presentation only. Paints one immutable, matched frame/overlay
// snapshot; QImage borrows its retained storage only during painting.
class VisionOverlay final : public CameraImageView {
    Q_OBJECT
public:
    explicit VisionOverlay(QWidget* parent = nullptr);
    static constexpr auto MarkerDropoutGrace = std::chrono::milliseconds{100};
    [[nodiscard]] bool shouldHoldForMarkerDropout(const VisionDebugFramePtr& latest, bool undistorted) const;
    void present(VisionDebugFramePtr preview, bool undistorted = false);
    void setTargetOverlay(std::optional<ImageCorner> point, QString label = QStringLiteral("Target"));
    void setPathOverlay(std::vector<ImagePoint> imagePoints);
    void appendPathStroke(ImagePoint imagePoint);
    void setPathOverlayVisible(bool visible);
    // Empty by default, so views that never set it draw no obstacles.
    void setObstacleOverlay(std::vector<ObstacleOverlayShape> shapes);
    [[nodiscard]] const std::vector<ObstacleOverlayShape>& obstacleOverlay() const noexcept { return obstacleOverlay_; }
    QCheckBox* createMarkerToggle(QWidget* parent);
    [[nodiscard]] VisionDebugFramePtr preview() const { return preview_; }
    [[nodiscard]] bool isUndistorted() const { return undistorted_; }
    [[nodiscard]] bool markersVisible() const { return markersVisible_; }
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
    std::optional<ImageCorner> targetOverlay_;
    QString targetLabel_;
    std::vector<ImagePoint> pathOverlay_;
    std::vector<ImagePoint> pathStroke_;
    bool pathOverlayVisible_{true};
    std::vector<ObstacleOverlayShape> obstacleOverlay_;
    bool markersVisible_{true};
    bool undistorted_{};
};
class VisionDebugDialog final : public QDialog {
    Q_OBJECT
public:
    explicit VisionDebugDialog(VisionController& vision, QWidget* parent = nullptr,
                               QWidget* sidebar = nullptr);
protected:
    void showEvent(QShowEvent* event) override;
    void hideEvent(QHideEvent* event) override;
private:
    static constexpr auto DiagnosticsInterval = std::chrono::milliseconds{200};
    void present(const QString& sourceId, VisionDebugFramePtr preview);
    void showLatestPreview();
    bool expirePreview(Timestamp now);
    void refreshDiagnostics();
    VisionController& vision_; // Must outlive this dialog, like other injected UI services.
    VisionOverlay* overlay_{};
    QPlainTextEdit* diagnostics_{};
    QString sourceId_;
    VisionDebugFramePtr preview_;
    MetricObservationBatchPtr metric_;
    QTimer diagnosticsTimer_;
    QTimer markerDropoutTimer_;
    bool previewExpired_{};
};
} // namespace micro_robot
