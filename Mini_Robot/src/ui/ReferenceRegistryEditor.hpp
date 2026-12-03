#pragma once

#include "calibration/ReferenceMarkers.hpp"

#include <QWidget>

class QLabel;
class QPushButton;
class QTableWidget;

namespace micro_robot {

class ReferenceRegistryEditor final : public QWidget {
    Q_OBJECT
public:
    explicit ReferenceRegistryEditor(QWidget* parent = nullptr);
    void setMarkers(std::vector<SurveyedReferenceMarker> markers);
    [[nodiscard]] const std::vector<SurveyedReferenceMarker>& markers() const { return markers_; }
    [[nodiscard]] QString snapshot() const;

signals:
    void edited();

private:
    void refreshList();
    void refreshActions();
    void editMarker(int row);
    void importRows();

    std::vector<SurveyedReferenceMarker> markers_;
    QTableWidget* list_{};
    QLabel* count_{};
    QPushButton *add_{}, *edit_{}, *remove_{};
};

} // namespace micro_robot
