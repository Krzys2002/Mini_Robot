#pragma once

#include <QList>
#include <QMainWindow>
#include <QString>
#include <memory>

class QVBoxLayout;
class QStackedWidget;
class QTabWidget;
class QComboBox;
class QLabel;
class QPushButton;

namespace micro_robot {

class VisionController;
class CalibrationFlow;
class CalibrationController;
class WorkspaceCalibrationController;
class CameraSelectionController;
class DesktopController;
class LiveVisualController;
class ObstacleEditorController;
class ObstacleDetectionController;
class RobotKeepOutController;
class ObstacleEditorPanel;
class PlanningMapController;
class ICalibrationUndistorter;
class VisualControlPanel;
struct CameraChoiceItem;

class MainWindow final : public QMainWindow {
    Q_OBJECT

public:
    explicit MainWindow(DesktopController& controller, QWidget* parent = nullptr);

    void bindVision(VisionController& vision);
    // With an obstacle editor, also adds the obstacle editor panel and routes
    // obstacle-tool clicks on the calibrated preview to it.
    void bindVisualControl(LiveVisualController& control, VisionController& vision,
                           ObstacleEditorController* obstacles = nullptr);
    // Offers the published planning map as a debug layer in the obstacle editor
    // panel, whether that panel is added before or after this call. The maps must
    // outlive the window.
    void bindPlanningMaps(const PlanningMapController& maps);

    // Adds the camera obstacle detection controls and diagnostics (#94).
    void bindObstacleDetection(ObstacleDetectionController& detection);
    void bindRobotKeepOuts(RobotKeepOutController& keepOuts);
    void bindTopView(DesktopController& desktop, WorkspaceCalibrationController& workspace,
                     std::unique_ptr<ICalibrationUndistorter> undistorter);

    // Opens the capture/review dialog for the injected calibration service.
    void bindCalibration(CalibrationController& calibration);
    void bindWorkspaceCalibration(WorkspaceCalibrationController& workspace);

    // Shows the controller's choices and selection and forwards user choices.
    void bindCameraSelection(CameraSelectionController& selection);

signals:
    void cameraSelectionRequested(const QString& id);
    void cameraStartRequested();
    void cameraStopRequested();

protected:
    void closeEvent(QCloseEvent* event) override;

private:
    void showCameraChoices(const QList<CameraChoiceItem>& cameras);
    void showSelectedCamera(const QString& id, const QString& description);

    QPushButton* addWorkspaceAction(const QString& text, const char* name);
    void showWorkspace(const QString& title, QWidget* sidebar, QWidget* view);
    void showHome();
    void showCalibrationPage(const QString& title, QWidget* page);
    void showControlWorkspace(bool obstacles);
    [[nodiscard]] QWidget* viewForObstacleSection() const;

    QVBoxLayout* navigation_{};
    QLabel* workspaceTitle_{};
    QPushButton* back_{};
    QWidget* splitWorkspace_{};
    QStackedWidget* workspacePages_{};
    QStackedWidget* sidebarPages_{};
    QStackedWidget* workspaceViews_{};
    QWidget* homeSidebar_{};
    QWidget* cameraView_{};
    VisualControlPanel* visualControl_{};
    QTabWidget* controlViews_{};
    QTabWidget* obstacleSections_{};
    QWidget* obstacleEditSidebar_{};
    QWidget* detectionSidebar_{};
    QWidget* keepOutSidebar_{};
    QWidget* obstacleMap_{};
    QWidget* detectionPreviews_{};
    ObstacleEditorPanel* obstaclePanel_{};
    ObstacleDetectionController* pendingDetection_{};
    RobotKeepOutController* pendingKeepOuts_{};
    const PlanningMapController* planningMaps_{};
    bool calibrationActive_{};
    CalibrationFlow* calibrationFlow_{};
    QComboBox* cameraSelector_{};
    QLabel* selectedCamera_{};
    QPushButton* startCamera_{};
    QPushButton* stopCamera_{};
    QString selectedCameraId_;
};

} // namespace micro_robot
