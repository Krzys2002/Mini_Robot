#pragma once

#include "calibration/ElevatedLocalization.hpp"

#include <QStringList>
#include <QWidget>

class QComboBox;
class QPushButton;
class QStackedWidget;

namespace micro_robot {

class RobotMountEditor final : public QWidget {
    Q_OBJECT

public:
    explicit RobotMountEditor(const std::vector<RobotMount>& mounts, QWidget* parent = nullptr,
                              QStackedWidget* diagramStack = nullptr);
    [[nodiscard]] QStringList snapshot() const;
    [[nodiscard]] QString readMounts(std::vector<RobotMount>& mounts);

signals:
    void edited();

private:
    void addRobot(const RobotMount* mount = nullptr);
    void updateActions();

    QComboBox* robots_{};
    QStackedWidget* pages_{};
    QStackedWidget* diagramStack_{};
    QPushButton* add_{};
    QPushButton* remove_{};
};

} // namespace micro_robot
