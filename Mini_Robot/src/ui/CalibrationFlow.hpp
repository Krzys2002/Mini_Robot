#pragma once

#include "camera/CameraTypes.hpp"

#include <QObject>
#include <QPointer>
#include <functional>
#include <string>

class QDialog;
class QWidget;

namespace micro_robot {

class CalibrationController;
class CalibrationWizard;
class WorkspaceCalibrationController;
class WorkspaceCalibrationDialog;

class CalibrationFlow final : public QObject {
    Q_OBJECT
public:
    CalibrationFlow(CalibrationController& camera, QWidget* parent);
    void bindWorkspace(WorkspaceCalibrationController& workspace);
    void open();
    void setWorkspaceHost(std::function<void(QString, QWidget*)> open, std::function<void()> back);
    void navigateBack();
    void receiveLiveFrame(FramePtr frame);
#ifdef MICRO_ROBOT_DEBUG_CALIBRATION_PREVIEW
    void openPreview();
#endif
    bool close();
    bool confirmCameraChange();

signals:
    void workspaceChanged();

private:
    enum class Stage { Camera, Workspace, Tabletop, Robot, Other };
    [[nodiscard]] bool canStart(Stage stage) const;
    void showStage(Stage stage);
    void showChooser();
    void showHosted(const QString& title, QDialog* page);
    void showTool(QDialog* page);
    void onPageRejected(QDialog* page);

    QWidget* parent_;
    CalibrationController& camera_;
    WorkspaceCalibrationController* workspace_{};
    CalibrationWizard* cameraDialog_;
    WorkspaceCalibrationDialog* workspaceDialog_{};
    QPointer<QDialog> current_;
    QPointer<QDialog> chooser_;
    std::function<void(QString, QWidget*)> openWorkspace_;
    std::function<void()> leaveWorkspace_;
    bool closing_{};
    FramePtr liveFrame_;
#ifdef MICRO_ROBOT_DEBUG_CALIBRATION_PREVIEW
    QPointer<QDialog> preview_;
#endif
    std::string acceptedWorkspaceFrame_;
    std::string acceptedWorkspaceId_;
};

} // namespace micro_robot
