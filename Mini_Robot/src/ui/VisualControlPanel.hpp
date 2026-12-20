#pragma once
#include "vision/VisionDebugFrame.hpp"
#include "planning/MetricPath.hpp"
#include "common/RobotId.hpp"
#include <QWidget>
#include <QPointer>
#include <QTimer>
#include <cstdint>
#include <optional>
#include <string>
class QLabel;
class QDialog;
class QPushButton;
class QVBoxLayout;
namespace micro_robot {
class LiveVisualController;
class VisionOverlay;
class ObstacleEditorController;
class CameraFrameModeControl;
enum class VisualImageSpace;
// Presentation only; coordinate validation, control and command ownership live
// in the application/domain services.
class VisualControlPanel final : public QWidget {
    Q_OBJECT
public:
    explicit VisualControlPanel(LiveVisualController& control, QWidget* parent = nullptr,
                                ObstacleEditorController* obstacles = nullptr);
    // The workspace layout adopts this widget. Controller settings stay here.
    [[nodiscard]] QWidget* takePreviewPanel();
    void setObstacleWorkspaceActive(bool active);
    [[nodiscard]] VisionOverlay* previewView() const noexcept { return view_; }
    void presentPreview(const QString& source, VisionDebugFramePtr preview);
    [[nodiscard]] bool beginPathEditing();
    [[nodiscard]] bool undoPathPoint();
    void clearPath();
    [[nodiscard]] bool finishPathEditing();
    void cancelPathEditing();
    [[nodiscard]] bool pathEditing() const noexcept { return pathEditing_; }
    [[nodiscard]] const MetricPath& draftPath() const noexcept { return draftPath_; }
    [[nodiscard]] const MetricPath& finishedPath() const noexcept { return finishedPath_; }
signals:
    void undistortedPreviewRequested(bool enabled);
protected:
    bool eventFilter(QObject* watched, QEvent* event) override;
    void hideEvent(QHideEvent* event) override;
private:
    static constexpr int PreviewGateRefreshIntervalMs = 100;
    static constexpr int EmptyPreviewHeight = 220;
    static constexpr double StrokeSampleSpacingMeters = 0.002;
    static constexpr std::size_t MaximumStrokeSamples = 1024;
    void toggleFullScreen();
    void updateEmbeddedPreviewHeight();
    void showPreview(VisionDebugFramePtr preview);
    [[nodiscard]] VisualImageSpace imageSpace() const;
    [[nodiscard]] std::optional<WorldPoint2D> mapPathPoint(double u, double v) const;
    void sampleStroke(QPointF position);
    void finishStroke();
    [[nodiscard]] bool currentPreviewCanEditPath() const;
    void refreshPathOverlay();
    void refreshObstacleOverlay();
    [[nodiscard]] bool obstacleToolActive() const;
    // Source/size/revision/freshness gate only: obstacles need no robot.
    [[nodiscard]] bool currentPreviewCanMapObstacles() const;
    // Densify straight world edges so lens distortion is visible in the overlay.
    static constexpr int ObstacleOverlayEdgeSamples = 8;
    void refreshTargetOverlay();
    void refreshPathControls();
    void invalidatePathScopeIfChanged();
    LiveVisualController& control_;
    ObstacleEditorController* obstacles_{};
    VisionOverlay* view_{};
    CameraFrameModeControl* undistorted_{};
    bool requestedUndistortion_{};
    bool previewSeparated_{};
    bool obstacleWorkspaceActive_{};
    QVBoxLayout* previewLayout_{};
    QWidget* previewHost_{};
    QWidget* previewPanel_{};
    QWidget* pathTools_{};
    QPointer<QDialog> fullScreen_;
    QPushButton* fullScreenButton_{};
    QLabel* previewInstruction_{};
    QPushButton* pathBeginButton_{};
    QPushButton* pathUndoButton_{};
    QPushButton* pathClearButton_{};
    QPushButton* pathFinishButton_{};
    QPushButton* pathCancelButton_{};
    QPushButton* followPathButton_{};
    QPushButton* startButton_{};
    QTimer previewGateTimer_;
    QTimer markerDropoutTimer_;
    VisionDebugFramePtr latestPreview_;
    QString previewSource_, previewWorkspaceRevision_;
    MetricPath draftPath_, finishedPath_;
    std::vector<WorldPoint2D> stroke_;
    bool pathEditing_{};
    bool controlCanStart_{};
    std::optional<RobotId> pathRobot_;
    std::optional<std::string> pathFrame_;
    QString pathRevision_, pathSource_;
    std::uint32_t pathWidth_{}, pathHeight_{};
    bool obstacleOverlayShown_{};
    // Inputs of the last obstacle projection; unchanged inputs skip reprojection.
    std::optional<std::uint64_t> obstacleOverlayChange_;
    QString obstacleOverlayRevision_;

    bool obstacleOverlayUndistorted_{};
};
} // namespace micro_robot
