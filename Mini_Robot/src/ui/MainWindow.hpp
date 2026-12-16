#pragma once

#include <QList>
#include <QMainWindow>
#include <QString>
#include <memory>

class QVBoxLayout;
class QHBoxLayout;
class QDialog;
class QComboBox;
class QLabel;
class QPushButton;

namespace micro_robot {

class VisionController;
class VisionDebugDialog;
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
class TopViewDialog;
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

    // Non-owning; the Qt parent owns the widgets.
    QVBoxLayout* contentLayout_{};
    CalibrationFlow* calibrationFlow_{};
    VisionDebugDialog* visionDebug_{};
    ObstacleEditorPanel* obstaclePanel_{};
    const PlanningMapController* planningMaps_{};
    TopViewDialog* topView_{};
    QDialog* worldView_{};
    QHBoxLayout* viewActions_{};
    QPushButton* worldViewAction_{};
    QPushButton* visionAction_{};
    QComboBox* cameraSelector_{};
    QLabel* selectedCamera_{};
    QPushButton* startCamera_{};
    QPushButton* stopCamera_{};
    QString selectedCameraId_;
};

} // namespace micro_robot
