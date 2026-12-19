#pragma once

#include "calibration/WorkspaceAcquisition.hpp"
#include "camera/CameraTypes.hpp"

#include <QColor>
#include <QCheckBox>
#include <QImage>
#include <QPointer>
#include <QPolygonF>
#include <QTransform>
#include <QWidget>

#include <functional>
#include <optional>
#include <utility>
#include <vector>

class QDialog;
class QPainter;
class QPushButton;
class QShortcut;
class QVBoxLayout;

namespace micro_robot {

inline constexpr std::size_t MaximumWorkspaceOverlayReferences = 2048;
inline constexpr int MaximumWorkspaceOverlayReferenceLabels = 64;

// Frame navigation and pixel-centre mapping shared by the camera views.
// The caller owns calibration, coordinate-space selection and pick validation.
class CameraImageView : public QWidget {
    Q_OBJECT
public:
    explicit CameraImageView(QWidget* parent = nullptr);
    QWidget* createControls(QWidget* parent, bool includeFlip = true,
                            const QString& namePrefix = QStringLiteral("workspaceImage"));
    void setFrame(FramePtr frame);
    void setImage(QImage image);
    void setImageRegion(QRectF nativeEdges);
    void setEmptyMessage(QString message);
    void setImageAppearance(QColor background, bool smooth = false);
    void setPointPickingEnabled(bool enabled);
    [[nodiscard]] bool hasImage() const;
    [[nodiscard]] QRectF imageRect() const;
    [[nodiscard]] QPointF imageToView(ImageCorner point) const;
    [[nodiscard]] std::optional<ImageCorner> imagePointAt(QPointF position) const;

signals:
    void frameAvailabilityChanged(bool available);
    void imagePicked(double u, double v);
    void paintCompleted(micro_robot::Duration duration);

protected:
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void paintEvent(QPaintEvent*) override;
    void resizeEvent(QResizeEvent* event) override;
    virtual void paintImageOverlay(QPainter&) {}

private:
    [[nodiscard]] QSize imageSize() const;
    [[nodiscard]] QRectF imageRegion() const;
    [[nodiscard]] QSizeF scaledImageSize() const;
    [[nodiscard]] QTransform imageTransform() const;
    void imageChanged(QSize oldSize);
    void setZoom(double zoom, QPointF anchor);
    void fitImage();
    void constrainPan();
    void updateCursor();

    static constexpr double MinimumZoom = 1.0;
    static constexpr double MaximumZoom = 16.0;
    static constexpr double ZoomStep = 1.25;
    static constexpr double WheelUnitsPerStep = 120.0;
    static constexpr double TrackpadPixelsPerStep = 120.0;
    static constexpr double PixelPickRoundoffUlps = 32.0;
    FramePtr frame_;
    QImage image_;
    QRectF region_;
    QString emptyMessage_;
    QColor background_{Qt::black};
    double zoom_{MinimumZoom};
    QPointF pan_;
    QPointF lastDragPosition_;
    Qt::MouseButton dragButton_{Qt::NoButton};
    bool panMode_{};
    bool horizontalFlip_{};
    bool verticalFlip_{};
    bool pointPickingEnabled_{};
    bool smooth_{};
};

// Display elements accept logical view coordinates from the shared canvas.
void paintCameraPoint(QPainter&, QPointF, double radius, const QString& label = {},
                      QPointF labelOffset = {6, -6});
void paintCameraPolyline(QPainter&, const QPolygonF&, double pointRadius = 0);

// Synchronizes a presentation toggle with a caller's remap availability and mode.
class CameraFrameModeControl final : public QCheckBox {
public:
    explicit CameraFrameModeControl(QWidget* parent = nullptr);
    void setModeState(bool available, bool undistorted);
};

class WorkspaceImageView final : public CameraImageView {
    Q_OBJECT
public:
    explicit WorkspaceImageView(QWidget* parent = nullptr);

    std::vector<std::pair<ImageCorner, bool>> markers;
    std::vector<ImageCorner> corners;
    std::optional<ImageCorner> origin;
    std::vector<ImageCorner> board;
    std::size_t boardAnchor{};
    std::function<void(ImageCorner)> clicked;

protected:
    void paintImageOverlay(QPainter&) override;

private:
    static constexpr std::size_t BoardColumns = WorkspaceBoardTarget.columns;
    static constexpr std::size_t BoardRows = WorkspaceBoardTarget.rows;
};

// Holds a single canvas and toolbar so entering full screen keeps all edits
// and the current zoom, flip, and point mapping.
class WorkspaceImageEditor final : public QWidget {
public:
    explicit WorkspaceImageEditor(QWidget* parent = nullptr);
    [[nodiscard]] WorkspaceImageView& canvas() const { return *canvas_; }
    void setEmbeddedExpansion(std::function<void(bool)> expand) { expand_ = std::move(expand); }
#ifdef MICRO_ROBOT_DEBUG_CALIBRATION_PREVIEW
    void addSampleReset(std::function<void()> reset);
#endif

protected:
    void hideEvent(QHideEvent* event) override;
    void showEvent(QShowEvent* event) override;

private:
    void toggleFullScreen();
    void setExpanded(bool expanded);

    QVBoxLayout* layout_{};
    QWidget* panel_{};
    QPushButton* fullScreenButton_{};
    WorkspaceImageView* canvas_{};
    QPointer<QDialog> fullScreen_;
    bool hasFrame_{};
    bool expanded_{};
    QShortcut* restoreShortcut_{};
    std::function<void(bool)> expand_;
};

} // namespace micro_robot
