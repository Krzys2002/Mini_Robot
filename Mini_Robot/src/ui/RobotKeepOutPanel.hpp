#pragma once

#include <QGroupBox>

class QComboBox;
class QLabel;
class QPushButton;

namespace micro_robot {

class RobotKeepOutController;

// Operator view of the robot keep-outs (#320): state, pose age, radius and lost
// duration of every disc, plus the explicit release of a lost keep-out after the
// operator has checked the table. Presentation only; the controller must
// outlive the panel.
class RobotKeepOutPanel final : public QGroupBox {
    Q_OBJECT
public:
    explicit RobotKeepOutPanel(RobotKeepOutController& keepOuts, QWidget* parent = nullptr);

private:
    void refresh();
    RobotKeepOutController& keepOuts_;
    QLabel* status_{};
    QComboBox* lost_{};
    QPushButton* release_{};
};

} // namespace micro_robot
