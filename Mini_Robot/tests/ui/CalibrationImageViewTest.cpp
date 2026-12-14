#include "ui/CalibrationImageView.hpp"

#include <QApplication>
#include <QDialog>
#include <QImage>
#include <QMouseEvent>
#include <QPushButton>
#include <QSignalSpy>
#include <QTest>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <gtest/gtest.h>

namespace {
using namespace micro_robot;

constexpr unsigned ImageWidth = 320;
constexpr unsigned ImageHeight = 180;

FramePtr imageFrame()
{
    auto pixels = std::make_shared<std::vector<std::byte>>(ImageWidth * ImageHeight);
    for (unsigned y = 0; y < ImageHeight; ++y) {
        for (unsigned x = 0; x < ImageWidth; ++x) {
            const auto level = 40 + (x >= ImageWidth / 2 ? 50 : 0) + (y >= ImageHeight / 2 ? 100 : 0);
            (*pixels)[y * ImageWidth + x] = static_cast<std::byte>(level);
        }
    }
    return std::make_shared<Frame>(Frame{0, {}, ImageWidth, ImageHeight, ImageWidth, PixelFormat::Gray8, pixels});
}

class CalibrationImageViewTest : public testing::Test {
protected:
    CalibrationImageViewTest() : view_(&owner_), controls_(view_.createControls(&owner_))
    {
        view_.resize(ImageWidth, ImageHeight);
        view_.clicked = [this](ImageCorner point) { clicks_.push_back(point); };
    }

    void pressButton(const char* name)
    {
        auto* button = controls_->findChild<QPushButton*>(name);
        ASSERT_NE(button, nullptr);
        button->click();
    }

    void pointer(QEvent::Type type, QPointF location, Qt::MouseButton button, Qt::MouseButtons held)
    {
        QMouseEvent event(type, location, location, button, held, Qt::NoModifier);
        QApplication::sendEvent(&view_, &event);
    }

    void click(QPointF location)
    {
        pointer(QEvent::MouseButtonPress, location, Qt::LeftButton, Qt::LeftButton);
        pointer(QEvent::MouseButtonRelease, location, Qt::LeftButton, Qt::NoButton);
    }

    void expectPixel(double u, double v)
    {
        ASSERT_FALSE(clicks_.empty());
        EXPECT_NEAR(clicks_.back().u, u, 1e-9);
        EXPECT_NEAR(clicks_.back().v, v, 1e-9);
    }

    int grayAt(QPointF location)
    {
        const QImage image = view_.grab().toImage();
        return image.pixelColor((location * image.devicePixelRatio()).toPoint()).red();
    }

    QWidget owner_;
    WorkspaceImageView view_;
    QWidget* controls_;
    std::vector<ImageCorner> clicks_;
};

TEST_F(CalibrationImageViewTest, FlippedRasterAndPointSelectionUseTheSameNativePixels)
{
    EXPECT_FALSE(controls_->isEnabled());
    view_.setFrame(imageFrame());
    ASSERT_TRUE(controls_->isEnabled());
    const QPointF pick{60.5, 55.5};
    click(pick);
    expectPixel(60, 55);
    EXPECT_EQ(grayAt(pick), 40);

    pressButton("workspaceImageFlipHorizontal");
    click(pick);
    expectPixel(259, 55);
    EXPECT_EQ(grayAt(pick), 90);

    pressButton("workspaceImageFlipVertical");
    click(pick);
    expectPixel(259, 124);
    EXPECT_EQ(grayAt(pick), 190);

    pressButton("workspaceImageFlipHorizontal");
    click(pick);
    expectPixel(60, 124);
    EXPECT_EQ(grayAt(pick), 140);
    EXPECT_EQ(clicks_.size(), 4U);
}

TEST_F(CalibrationImageViewTest, ZoomAndPanPreservePointIdentityAndFitRestoresViewport)
{
    view_.setFrame(imageFrame());
    const QPointF anchor{124.5, 72.5};
    QWheelEvent wheel(anchor, anchor, {}, {0, 120}, Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
    QApplication::sendEvent(&view_, &wheel);
    click(anchor);
    expectPixel(124, 72);
    click(anchor + QPointF{25, 0});
    expectPixel(144, 72);

    pressButton("workspaceImagePan");
    const QPointF delta{20, 10};
    pointer(QEvent::MouseButtonPress, anchor, Qt::LeftButton, Qt::LeftButton);
    pointer(QEvent::MouseMove, anchor + delta, Qt::NoButton, Qt::LeftButton);
    pointer(QEvent::MouseButtonRelease, anchor + delta, Qt::LeftButton, Qt::NoButton);
    ASSERT_EQ(clicks_.size(), 2U);
    pressButton("workspaceImagePan");
    click(anchor + delta);
    expectPixel(124, 72);

    pressButton("workspaceImageFit");
    click(anchor);
    expectPixel(124, 72);
    click(anchor + QPointF{25, 0});
    expectPixel(149, 72);
}

TEST_F(CalibrationImageViewTest, FlipsMirrorZoomedAndPannedPixelsAroundViewportCenter)
{
    view_.setFrame(imageFrame());
    pressButton("workspaceImageZoomIn");
    pressButton("workspaceImagePan");
    const QPointF center{160, 90};
    const QPointF delta{24, 16};
    pointer(QEvent::MouseButtonPress, center, Qt::LeftButton, Qt::LeftButton);
    pointer(QEvent::MouseMove, center + delta, Qt::NoButton, Qt::LeftButton);
    pointer(QEvent::MouseButtonRelease, center + delta, Qt::LeftButton, Qt::NoButton);
    pressButton("workspaceImagePan");

    const QPointF pick{144.5, 68.5};
    click(pick);
    ASSERT_EQ(clicks_.size(), 1U);
    const auto pixel = clicks_.back();
    const auto level = grayAt(pick);
    const QPointF mirroredX{2 * center.x() - pick.x(), pick.y()};
    pressButton("workspaceImageFlipHorizontal");
    click(mirroredX);
    expectPixel(pixel.u, pixel.v);
    EXPECT_EQ(grayAt(mirroredX), level);

    const QPointF mirroredXY{mirroredX.x(), 2 * center.y() - pick.y()};
    pressButton("workspaceImageFlipVertical");
    click(mirroredXY);
    expectPixel(pixel.u, pixel.v);
    EXPECT_EQ(grayAt(mirroredXY), level);
    EXPECT_EQ(clicks_.size(), 3U);
}

TEST_F(CalibrationImageViewTest, LetterboxAndMissingFrameCannotAddPoints)
{
    click({60.5, 55.5});
    view_.resize(400, 200);
    view_.setFrame(imageFrame());
    click({10, 100});
    EXPECT_TRUE(clicks_.empty());
    click({200, 100});
    expectPixel(159.5, 89.5);
    view_.setFrame({});
    click({200, 100});
    EXPECT_EQ(clicks_.size(), 1U);
    EXPECT_FALSE(controls_->isEnabled());
}

TEST_F(CalibrationImageViewTest, LiveReplacementKeepsAContinuousDragAndRejectsInvalidPixels)
{
    view_.setFrame(imageFrame());
    pressButton("workspaceImageZoomIn");
    const QPointF anchor{124.5, 72.5};
    const auto original = view_.imagePointAt(anchor);
    ASSERT_TRUE(original);
    pointer(QEvent::MouseButtonPress, anchor, Qt::MiddleButton, Qt::MiddleButton);

    auto next = std::make_shared<Frame>(*imageFrame());
    next->sequence = 2;
    view_.setFrame(next);
    const QPointF delta{20, 10};
    pointer(QEvent::MouseMove, anchor + delta, Qt::NoButton, Qt::MiddleButton);
    pointer(QEvent::MouseButtonRelease, anchor + delta, Qt::MiddleButton, Qt::NoButton);
    click(anchor + delta);
    expectPixel(original->u, original->v);

    auto malformed = std::make_shared<Frame>(*next);
    malformed->strideBytes = 1;
    view_.setFrame(malformed);
    EXPECT_FALSE(view_.hasImage());
    EXPECT_FALSE(view_.imagePointAt(anchor));
    EXPECT_FALSE(controls_->isEnabled());
    view_.setFrame(next);
    click(anchor);
    expectPixel(124, 72);
}

TEST(CameraImageViewTest, CroppedRasterUsesTheFullImageCoordinateSpace)
{
    CameraImageView view;
    view.resize(ImageWidth, ImageHeight);
    QImage raster(ImageWidth, ImageHeight, QImage::Format_RGB32);
    raster.fill(Qt::blue);
    view.setImage(std::move(raster));
    view.setImageRegion(QRectF(64, 40, 192, 100));
    ASSERT_TRUE(view.hasImage());
    const auto middle = view.imageToView({159.5, 89.5});
    EXPECT_EQ(middle, QPointF(160, 90));
    const auto pixel = view.imagePointAt(middle);
    ASSERT_TRUE(pixel);
    EXPECT_NEAR(pixel->u, 159.5, 1e-9);
    EXPECT_NEAR(pixel->v, 89.5, 1e-9);
    EXPECT_FALSE(view.imagePointAt({160, 2}));
    const QImage rendered = view.grab().toImage();
    EXPECT_EQ(rendered.pixelColor((middle * rendered.devicePixelRatio()).toPoint()), QColor(Qt::blue));
    EXPECT_EQ(rendered.pixelColor((QPointF{160, 2} * rendered.devicePixelRatio()).toPoint()), QColor(Qt::black));

    QSignalSpy picks(&view, &CameraImageView::imagePicked);
    QTest::mouseClick(&view, Qt::LeftButton, {}, middle.toPoint());
    EXPECT_EQ(picks.count(), 0);
    view.setPointPickingEnabled(true);
    QTest::mouseClick(&view, Qt::LeftButton, {}, middle.toPoint());
    EXPECT_EQ(picks.count(), 1);
}

TEST(CameraFrameModeControlTest, StateChangesDoNotRequestAnotherModeSwitch)
{
    CameraFrameModeControl toggle;
    QSignalSpy requests(&toggle, &QCheckBox::toggled);
    EXPECT_FALSE(toggle.isEnabled());
    toggle.setModeState(true, true);
    EXPECT_TRUE(toggle.isEnabled());
    EXPECT_TRUE(toggle.isChecked());
    EXPECT_EQ(requests.count(), 0);
    toggle.click();
    EXPECT_FALSE(toggle.isChecked());
    ASSERT_EQ(requests.count(), 1);
    EXPECT_FALSE(requests.takeFirst().at(0).toBool());
    toggle.setModeState(false, true);
    EXPECT_FALSE(toggle.isEnabled());
    EXPECT_FALSE(toggle.isChecked());
    EXPECT_EQ(requests.count(), 0);
}

TEST(WorkspaceImageEditorTest, FullScreenKeepsViewportAndPointsAndReturnsWithEscape)
{
    QWidget owner;
    auto* layout = new QVBoxLayout(&owner);
    auto* editor = new WorkspaceImageEditor(&owner);
    layout->addWidget(editor);
    owner.resize(500, 360);
    owner.show();
    auto& image = editor->canvas();
    auto* toggle = editor->findChild<QPushButton*>("workspaceImageFullScreen");
    ASSERT_NE(toggle, nullptr);
    EXPECT_FALSE(toggle->isEnabled());
    image.setFrame(imageFrame());
    ASSERT_TRUE(toggle->isEnabled());

    std::vector<ImageCorner> clicks;
    image.clicked = [&clicks](ImageCorner point) { clicks.push_back(point); };
    image.corners.push_back({25, 40});
    auto* flip = editor->findChild<QPushButton*>("workspaceImageFlipHorizontal");
    ASSERT_NE(flip, nullptr);
    flip->click();
    auto* zoom = editor->findChild<QPushButton*>("workspaceImageZoomIn");
    ASSERT_NE(zoom, nullptr);
    zoom->click();

    auto pickAtRelativePosition = [&image] {
        const auto fitted = QSizeF(ImageWidth, ImageHeight).scaled(image.size(), Qt::KeepAspectRatio);
        const auto position = QRectF(image.rect()).center() + QPointF{fitted.width() / 4, 0};
        QMouseEvent press(QEvent::MouseButtonPress, position, position, Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
        QApplication::sendEvent(&image, &press);
    };
    QApplication::processEvents();
    pickAtRelativePosition();

    toggle->click();
    auto* fullScreen = editor->findChild<QDialog*>("workspaceImageFullScreenWindow");
    ASSERT_NE(fullScreen, nullptr);
    ASSERT_TRUE(fullScreen->isFullScreen());
    ASSERT_EQ(image.window(), fullScreen);
    QApplication::processEvents();
    pickAtRelativePosition();
    ASSERT_EQ(clicks.size(), 2U);
    EXPECT_NEAR(clicks.front().u, clicks.back().u, 1e-9);
    EXPECT_NEAR(clicks.front().v, clicks.back().v, 1e-9);
    EXPECT_EQ(image.corners.size(), 1U);
    EXPECT_TRUE(flip->isChecked());

    QTest::keyClick(fullScreen, Qt::Key_Escape);
    EXPECT_EQ(image.window(), &owner);
    EXPECT_EQ(toggle->text(), "Full screen");
    EXPECT_EQ(image.corners.size(), 1U);
    pickAtRelativePosition();
    ASSERT_EQ(clicks.size(), 3U);
    EXPECT_NEAR(clicks.front().u, clicks.back().u, 1e-9);

    toggle->click();
    ASSERT_TRUE(image.window()->isFullScreen());
    image.setFrame({});
    EXPECT_TRUE(toggle->isEnabled()); // Exit stays available after frame invalidation.
    toggle->click();
    EXPECT_EQ(image.window(), &owner);
    EXPECT_FALSE(toggle->isEnabled());
}
} // namespace
