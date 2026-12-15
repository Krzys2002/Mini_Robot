#include "ui/ObstacleDetectionPanel.hpp"

#include "app/ObstacleDetectionController.hpp"

#include <QCheckBox>
#include <QHBoxLayout>
#include <QImage>
#include <QLabel>
#include <QPixmap>
#include <QPushButton>
#include <QSignalBlocker>
#include <QVBoxLayout>

namespace micro_robot {
namespace {

// Width of the two debug previews in device-independent pixels.
constexpr int kPreviewWidth = 240;

} // namespace

QColor ObstacleDetectionPanel::evidenceColor(CellEvidenceKind kind)
{
    switch (kind) {
    case CellEvidenceKind::Hit: return {230, 60, 40};
    case CellEvidenceKind::Ambiguous: return {240, 170, 40};
    case CellEvidenceKind::Masked: return {70, 140, 240};
    case CellEvidenceKind::Unobservable: return {90, 90, 90};
    case CellEvidenceKind::Free: break;
    }
    return {35, 60, 40};
}

ObstacleDetectionPanel::ObstacleDetectionPanel(ObstacleDetectionController& detection, QWidget* parent)
    : QGroupBox(QStringLiteral("Obstacle detection — camera (experimental)"), parent), detection_(detection)
{
    setObjectName(QStringLiteral("obstacleDetectionPanel"));
    auto* layout = new QVBoxLayout(this);
    auto* controls = new QHBoxLayout;
    enabled_ = new QCheckBox(QStringLiteral("Detect obstacles"), this);
    enabled_->setObjectName(QStringLiteral("obstacleDetectionEnabled"));
    enabled_->setToolTip(QStringLiteral("Off: planning uses manual obstacles only"));
    capture_ = new QPushButton(QStringLiteral("Capture empty table"), this);
    capture_->setObjectName(QStringLiteral("obstacleDetectionCapture"));
    capture_->setToolTip(QStringLiteral("Remove every obstacle and robot first; the next frame becomes the reference"));
    clear_ = new QPushButton(QStringLiteral("Clear background"), this);
    clear_->setObjectName(QStringLiteral("obstacleDetectionClear"));
    controls->addWidget(enabled_);
    controls->addWidget(capture_);
    controls->addWidget(clear_);
    controls->addStretch();
    layout->addLayout(controls);
    status_ = new QLabel(this);
    status_->setObjectName(QStringLiteral("obstacleDetectionStatus"));
    status_->setWordWrap(true);
    status_->setTextFormat(Qt::PlainText);
    layout->addWidget(status_);
    auto* previews = new QHBoxLayout;
    foreground_ = new QLabel(this);
    foreground_->setObjectName(QStringLiteral("obstacleDetectionForeground"));
    foreground_->setToolTip(QStringLiteral("Foreground mask of the latest frame (camera pixels)"));
    evidence_ = new QLabel(this);
    evidence_->setObjectName(QStringLiteral("obstacleDetectionEvidence"));
    evidence_->setToolTip(QStringLiteral("Cell evidence, +Y up: red hit, orange ambiguous, blue masked robot, "
                                         "grey unobservable, green free"));
    previews->addWidget(foreground_);
    previews->addWidget(evidence_);
    previews->addStretch();
    layout->addLayout(previews);

    connect(enabled_, &QCheckBox::toggled, this, [this](bool on) { detection_.setEnabled(on); });
    connect(capture_, &QPushButton::clicked, this, [this] { detection_.requestBackgroundCapture(); });
    connect(clear_, &QPushButton::clicked, this, [this] { detection_.clearBackground(); });
    connect(&detection_, &ObstacleDetectionController::changed, this, &ObstacleDetectionPanel::refresh);
    refresh();
}

void ObstacleDetectionPanel::refresh()
{
    {
        const QSignalBlocker blocker(enabled_);
        enabled_->setChecked(detection_.enabled());
    }
    const auto background = detection_.diagnostics().background;
    capture_->setEnabled(detection_.enabled() && background != BackgroundState::CapturePending);
    clear_->setEnabled(detection_.enabled() && background != BackgroundState::None);
    status_->setText(detection_.status());

    const auto& mask = detection_.latestForeground();
    if (mask && !mask->empty()) {
        const QImage image(mask->values.data(), static_cast<int>(mask->width), static_cast<int>(mask->height),
                           static_cast<qsizetype>(mask->width), QImage::Format_Grayscale8);
        foreground_->setPixmap(QPixmap::fromImage(image.scaledToWidth(kPreviewWidth, Qt::FastTransformation)));
    } else {
        foreground_->clear();
    }

    const auto& observation = detection_.latest();
    if (observation && !observation->cells.empty()) {
        const auto& key = observation->layout;
        // One pixel per cell; image row 0 is the top (maximum Y) grid row.
        QImage image(static_cast<int>(key.columns), static_cast<int>(key.rows), QImage::Format_RGB32);
        for (std::uint32_t row = 0; row < key.rows; ++row)
            for (std::uint32_t column = 0; column < key.columns; ++column)
                image.setPixelColor(static_cast<int>(column), static_cast<int>(key.rows - 1 - row),
                                    evidenceColor(observation->cells[static_cast<std::size_t>(row) * key.columns + column]));
        evidence_->setPixmap(QPixmap::fromImage(image.scaledToWidth(kPreviewWidth, Qt::FastTransformation)));
    } else {
        evidence_->clear();
    }
}

} // namespace micro_robot
