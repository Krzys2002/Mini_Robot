#include "ui/RobotKeepOutPanel.hpp"

#include "app/RobotKeepOutController.hpp"

#include <QComboBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSignalBlocker>
#include <QVBoxLayout>

namespace micro_robot {

RobotKeepOutPanel::RobotKeepOutPanel(RobotKeepOutController& keepOuts, QWidget* parent)
    : QGroupBox(QStringLiteral("Robot keep-outs (diagnostics)"), parent), keepOuts_(keepOuts)
{
    setObjectName(QStringLiteral("robotKeepOutPanel"));
    setToolTip(QStringLiteral("Discs around other robots, with localization uncertainty and possible motion. "
                              "Planning and the motion guard do not use them yet."));
    auto* layout = new QVBoxLayout(this);
    status_ = new QLabel(this);
    status_->setObjectName(QStringLiteral("robotKeepOutStatus"));
    status_->setWordWrap(true);
    status_->setTextFormat(Qt::PlainText);
    layout->addWidget(status_);
    auto* controls = new QHBoxLayout;
    lost_ = new QComboBox(this);
    lost_->setObjectName(QStringLiteral("robotKeepOutLost"));
    lost_->setToolTip(QStringLiteral("Lost robots whose keep-out is retained at their last pose"));
    release_ = new QPushButton(QStringLiteral("Release lost keep-out"), this);
    release_->setObjectName(QStringLiteral("robotKeepOutRelease"));
    release_->setToolTip(QStringLiteral("Only after checking that the robot is no longer there"));
    controls->addWidget(lost_);
    controls->addWidget(release_);
    controls->addStretch();
    layout->addLayout(controls);

    connect(release_, &QPushButton::clicked, this, [this] {
        if (lost_->currentIndex() < 0) return;
        keepOuts_.release(RobotId{lost_->currentData().toUInt()});
    });
    connect(&keepOuts_, &RobotKeepOutController::changed, this, &RobotKeepOutPanel::refresh);
    refresh();
}

void RobotKeepOutPanel::refresh()
{
    status_->setText(keepOuts_.status());
    const auto lost = keepOuts_.lostRobots();
    const QVariant selected = lost_->currentData();
    {
        const QSignalBlocker blocker{lost_};
        lost_->clear();
        for (const auto robot : lost)
            lost_->addItem(QStringLiteral("Robot %1").arg(robot.value()), QVariant::fromValue(robot.value()));
        const int index = lost_->findData(selected);
        if (index >= 0) lost_->setCurrentIndex(index);
    }
    lost_->setEnabled(!lost.empty());
    release_->setEnabled(!lost.empty());
}

} // namespace micro_robot
