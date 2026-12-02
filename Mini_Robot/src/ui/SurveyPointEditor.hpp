#pragma once

#include "calibration/ElevatedLocalization.hpp"

#include <QStringList>
#include <QWidget>

class QComboBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QTableWidget;

namespace micro_robot {
class CalibrationForm;

class SurveyPointEditor final : public QWidget {
    Q_OBJECT
public:
    explicit SurveyPointEditor(std::vector<ExtrinsicReference> points, QWidget* parent = nullptr);
    [[nodiscard]] const std::vector<ExtrinsicReference>& points() const { return points_; }
    [[nodiscard]] QStringList snapshot() const;
    [[nodiscard]] bool hasPendingEdit() const;
    // Append unique image/world pairs as a batch. Return zero if the batch won't fit or an entry is open.
    std::size_t appendPoints(const std::vector<ExtrinsicReference>& points, double surfaceHeightMeters);
    void setPoints(std::vector<ExtrinsicReference> points);

signals:
    void edited();

private:
    [[nodiscard]] QStringList entrySnapshot() const;
    void resetEntry(bool focusEntry = true);
    void refreshActions();
    void refreshList();
    void commitPoint();

    std::vector<ExtrinsicReference> points_;
    QStringList entryBaseline_;
    int editingRow_{-1};
    CalibrationForm* form_{};
    QComboBox* role_{};
    QLineEdit *u_{}, *v_{}, *x_{}, *y_{}, *z_{};
    QLabel *error_{}, *counts_{};
    QPushButton *commit_{}, *clear_{}, *edit_{}, *remove_{};
    QTableWidget* list_{};
};

} // namespace micro_robot
