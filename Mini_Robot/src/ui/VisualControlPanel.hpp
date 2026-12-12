#pragma once
#include "vision/VisionDebugFrame.hpp"
#include "planning/MetricPath.hpp"
#include "common/RobotId.hpp"
#include <QWidget>
#include <QTimer>
#include <cstdint>
#include <optional>
#include <string>
class QLabel;
class QPushButton;
namespace micro_robot {
class LiveVisualController;
class ObstacleEditorController;
class VisionOverlay;
// Presentation only; coordinate validation, control and command ownership live
// in the application/domain services.
class VisualControlPanel final : public QWidget {
    Q_OBJECT
public:
    // With an obstacle editor, an active obstacle tool owns preview clicks; it is
    // mutually exclusive with path editing and blocks Start. The editor must
    // outlive this panel.
    explicit VisualControlPanel(LiveVisualController& control, QWidget* parent = nullptr,
                                ObstacleEditorController* obstacles = nullptr);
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
private:
    static constexpr int PreviewGateRefreshIntervalMs = 100;
    [[nodiscard]] bool currentPreviewCanEditPath() const;
    void refreshPathOverlay();
    void refreshObstacleOverlay();
    [[nodiscard]] bool obstacleToolActive() const;
    // Source/size/revision/freshness gate only: obstacles need no robot.
    [[nodiscard]] bool currentPreviewCanMapObstacles() const;
    // Densify straight world edges so lens distortion is visible in the overlay.
    static constexpr int ObstacleOverlayEdgeSamples = 8;
    void refreshPathControls();
    void invalidatePathScopeIfChanged();
    LiveVisualController& control_;
    ObstacleEditorController* obstacles_{};
    VisionOverlay* view_{};
    QLabel* previewInstruction_{};
    QPushButton* pathBeginButton_{};
    QPushButton* pathUndoButton_{};
    QPushButton* pathClearButton_{};
    QPushButton* pathFinishButton_{};
    QPushButton* pathCancelButton_{};
    QPushButton* startButton_{};
    QTimer previewGateTimer_;
    QString previewSource_, previewWorkspaceRevision_;
    MetricPath draftPath_, finishedPath_;
    bool pathEditing_{};
    bool obstacleOverlayShown_{};
    // Inputs of the last obstacle projection; unchanged inputs skip reprojection.
    std::optional<std::uint64_t> obstacleOverlayChange_;
    QString obstacleOverlayRevision_;
    bool controlCanStart_{};
    std::optional<RobotId> pathRobot_;
    std::optional<std::string> pathFrame_;
    QString pathRevision_, pathSource_;
    std::uint32_t pathWidth_{}, pathHeight_{};
};
} // namespace micro_robot
