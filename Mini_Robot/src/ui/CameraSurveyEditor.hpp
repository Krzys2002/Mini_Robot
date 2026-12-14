#pragma once

#include "calibration/ElevatedLocalization.hpp"

#include <QStringList>
#include <QWidget>
#include <cstdint>
#include <memory>
#include <string>

class QCheckBox;
class QLabel;
class QLineEdit;
class QPushButton;

namespace micro_robot {
class CalibrationForm;
class SurveyPointEditor;
class WorkspaceCalibrationController;

class CameraSurveyEditor final : public QWidget {
public:
    explicit CameraSurveyEditor(WorkspaceCalibrationController& controller, QWidget* parent = nullptr);
    [[nodiscard]] bool hasPendingEdits() const;
    bool applyEdits();
    void discardEdits();

private:
    [[nodiscard]] QStringList snapshot() const;
    [[nodiscard]] ExtrinsicSurvey readSurvey() const;
    void refresh();
    void importTabletopPoints();
    void previewCameraPosition();
    void showError(const QString& error);

    WorkspaceCalibrationController& controller_;
    std::shared_ptr<const ExtrinsicSurvey> shownSurvey_;
    std::string shownBinding_;
    std::string shownResultRevision_;
    std::uint64_t shownReferencesRevision_{};
    QStringList baseline_;
    QWidget* body_{};
    CalibrationForm* form_{};
    SurveyPointEditor* points_{};
    QLineEdit *surface_{}, *board_{}, *backing_{}, *method_{}, *pixelLimit_{}, *axisLimit_{};
    QCheckBox* confirmed_{};
    QLabel *error_{}, *status_{}, *result_{}, *importStatus_{}, *positionPreview_{};
    QPushButton *apply_{}, *import_{}, *reload_{};
    bool applying_{};
    bool contextChanged_{};
};
} // namespace micro_robot
