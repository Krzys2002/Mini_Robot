#pragma once
#include "app/WorkspaceCalibrationController.hpp"
#include <QDialog>
#include <functional>
namespace micro_robot {
class CameraImageView;
// SI survey import/review; computation and validation belong to application/domain services.
class ElevatedLocalizationDialog final : public QDialog {
public:
    explicit ElevatedLocalizationDialog(WorkspaceCalibrationController&, QWidget* parent=nullptr, bool guided=false, bool embedded=false);
    void reject() override;
    void showLiveFrame(FramePtr frame);
private:
    std::function<bool()> hasPendingInput_;
    CameraImageView* livePreview_{};
};
}
