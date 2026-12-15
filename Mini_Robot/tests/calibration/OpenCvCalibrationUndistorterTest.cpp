#include "calibration/OpenCvCalibrationUndistorter.hpp"
#include "IntrinsicFixtures.hpp"
#include <gtest/gtest.h>
#include <array>
#include <cmath>

namespace {
using namespace micro_robot;
using namespace micro_robot::test;
IntrinsicCalibration smallModel()
{
    auto c = validIntrinsicCalibration();
    c.width = 64; c.height = 48;
    c.cameraMatrix = {50, 0, 32, 0, 50, 24, 0, 0, 1};
    return c;
}
Frame image(PixelFormat format)
{
    const std::size_t channels = format == PixelFormat::Gray8 ? 1 : format == PixelFormat::Rgb8 ? 3 : 4;
    Frame f{42, Timestamp{} + std::chrono::seconds{1}, 64, 48, 64 * channels + 7, format, {}};
    auto pixels = std::make_shared<std::vector<std::byte>>(f.strideBytes * f.height, std::byte{0xAA});
    for (std::size_t y = 0; y < f.height; ++y)
        for (std::size_t x = 0; x < f.width; ++x)
            for (std::size_t ch = 0; ch < channels; ++ch)
                (*pixels)[y * f.strideBytes + x * channels + ch] = static_cast<std::byte>(x * 3);
    f.pixels = pixels;
    return f;
}
TEST(OpenCvCalibrationUndistorterTest, ZeroDistortionPreservesPackedFormatsMetadataAndOriginalStorage)
{
    auto model = smallModel();
    model.distortion.assign(5, 0);
    OpenCvCalibrationUndistorter undistorter;
    for (auto format : {PixelFormat::Gray8, PixelFormat::Rgb8, PixelFormat::Rgba8}) {
        const auto frame = image(format);
        const auto before = *frame.pixels;
        const auto outcome = undistorter.undistort(frame, model);
        ASSERT_TRUE(outcome.frame) << outcome.error;
        EXPECT_NE(outcome.frame->pixels, frame.pixels);
        EXPECT_EQ(*frame.pixels, before);
        EXPECT_EQ(outcome.frame->capturedAt, frame.capturedAt);
        EXPECT_EQ(outcome.frame->sequence, frame.sequence);
        EXPECT_EQ(outcome.frame->pixelFormat, frame.pixelFormat);
        const std::size_t row = outcome.frame->strideBytes;
        for (std::size_t y = 0; y < frame.height; ++y)
            EXPECT_TRUE(std::equal(before.begin() + static_cast<std::ptrdiff_t>(y * frame.strideBytes),
                before.begin() + static_cast<std::ptrdiff_t>(y * frame.strideBytes + row),
                outcome.frame->pixels->begin() + static_cast<std::ptrdiff_t>(y * row)));
    }
}
TEST(OpenCvCalibrationUndistorterTest, MatchesAnalyticalBrownConradySampling)
{
    const auto frame = image(PixelFormat::Gray8);
    const auto model = smallModel();
    OpenCvCalibrationUndistorter undistorter;
    const auto result = undistorter.undistort(frame, model);
    ASSERT_TRUE(result.frame) << result.error;
    for (int v = 5; v < 44; v += 6) for (int u = 5; u < 60; u += 6) {
        const double x = (u - 32) / 50.0, y = (v - 24) / 50.0;
        const double r2 = x*x + y*y;
        const auto& d = model.distortion;
        const double radial = 1 + d[0]*r2 + d[1]*r2*r2 + d[4]*r2*r2*r2;
        const double xd = x*radial + 2*d[2]*x*y + d[3]*(r2 + 2*x*x);
        const double sampleU = 50*xd + 32;
        const int value = std::to_integer<int>((*result.frame->pixels)[static_cast<std::size_t>(v)*result.frame->strideBytes + static_cast<std::size_t>(u)]);
        EXPECT_NEAR(value, 3*sampleU, 1.0);
    }
}
TEST(OpenCvCalibrationUndistorterTest, CachedMapsFollowNativeGeometryChanges)
{
    auto frame = image(PixelFormat::Rgb8);
    auto model = smallModel();
    OpenCvCalibrationUndistorter reused;
    const auto original = reused.undistort(frame, model);
    ASSERT_TRUE(original.frame) << original.error;

    model.distortion[0] += 0.6;
    const auto changedDistortion = reused.undistort(frame, model);
    ASSERT_TRUE(changedDistortion.frame) << changedDistortion.error;
    EXPECT_NE(*changedDistortion.frame->pixels, *original.frame->pixels);

    model.cameraMatrix[0] += 12;
    const auto changedMatrix = reused.undistort(frame, model);
    ASSERT_TRUE(changedMatrix.frame) << changedMatrix.error;
    EXPECT_NE(*changedMatrix.frame->pixels, *changedDistortion.frame->pixels);
    OpenCvCalibrationUndistorter fresh;
    const auto expected = fresh.undistort(frame, model);
    ASSERT_TRUE(expected.frame) << expected.error;
    EXPECT_EQ(*changedMatrix.frame->pixels, *expected.frame->pixels);

    // Keep K and distortion identical so only native dimensions invalidate the map.
    --frame.width;
    model.width = frame.width;
    const auto smaller = reused.undistort(frame, model);
    const auto expectedSmaller = fresh.undistort(frame, model);
    ASSERT_TRUE(smaller.frame && expectedSmaller.frame);
    ASSERT_EQ(smaller.frame->strideBytes, frame.width * 3);
    EXPECT_EQ(*smaller.frame->pixels, *expectedSmaller.frame->pixels);
}
TEST(OpenCvCalibrationUndistorterTest, CornerOverlayInvertsAnalyticalBrownConradyProjection)
{
    const auto model = smallModel();
    std::vector<ImageCorner> raw;
    std::vector<ImageCorner> expected;
    for (double v : {8., 24., 40.}) for (double u : {8., 32., 56.}) {
        const double x = (u - 32) / 50., y = (v - 24) / 50.;
        const double r2 = x*x + y*y;
        const auto& d = model.distortion;
        const double radial = 1 + d[0]*r2 + d[1]*r2*r2 + d[4]*r2*r2*r2;
        raw.push_back({50*(x*radial + 2*d[2]*x*y + d[3]*(r2+2*x*x))+32,
                       50*(y*radial + d[2]*(r2+2*y*y) + 2*d[3]*x*y)+24});
        expected.push_back({u, v});
    }
    OpenCvCalibrationUndistorter undistorter;
    const auto result = undistorter.undistortWithCorners(image(PixelFormat::Gray8), model, raw);
    ASSERT_TRUE(result.frame) << result.error;
    ASSERT_EQ(result.corners.size(), expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
        EXPECT_NEAR(result.corners[i].u, expected[i].u, 1e-3);
        EXPECT_NEAR(result.corners[i].v, expected[i].v, 1e-3);
    }
}

TEST(OpenCvCalibrationUndistorterTest, ForwardAndReversePointTransformsRoundTripWithLensDistortion)
{
    auto model = smallModel();
    model.distortion = {-0.24, 0.06, 0.003, -0.002, 0.015};
    for (const ImageCorner raw : std::array<ImageCorner, 4>{
             ImageCorner{5.25, 6.75}, ImageCorner{18.5, 31.125},
             ImageCorner{52.25, 40.5}, ImageCorner{57.75, 8.25}}) {
        const auto ideal = OpenCvCalibrationUndistorter::undistortPoint(raw, model);
        ASSERT_TRUE(ideal);
        const auto restored = OpenCvCalibrationUndistorter::distortPoint(*ideal, model);
        ASSERT_TRUE(restored);
        EXPECT_NEAR(restored->u, raw.u, 1e-3);
        EXPECT_NEAR(restored->v, raw.v, 1e-3);
        EXPECT_GT(std::hypot(ideal->u - raw.u, ideal->v - raw.v), 1e-3);
    }
}

TEST(OpenCvCalibrationUndistorterTest, RejectsInvalidModelsFramesAndResolutionMismatch)
{
    auto frame = image(PixelFormat::Gray8);
    auto model = smallModel();
    OpenCvCalibrationUndistorter undistorter;
    model.width++;
    EXPECT_FALSE(undistorter.undistort(frame, model).frame);
    model = smallModel();
    model.cameraMatrix[0] = 0;
    EXPECT_FALSE(undistorter.undistort(frame, model).frame);
    model = smallModel();
    frame.pixels.reset();
    EXPECT_FALSE(undistorter.undistort(frame, model).frame);
}
} // namespace

namespace {
TEST(OpenCvCalibrationUndistorterTest, BatchPointTransformsMatchSinglePointsAndKeepSlots)
{
    const auto model = validIntrinsicCalibration();
    const OpenCvCalibrationUndistorter undistorter;
    const std::vector<ImageCorner> raw{{0, 0}, {500, 400}, {std::nan(""), 3}, {999, 799}, {120, 650}};
    const auto ideal = undistorter.undistortPoints(raw, model);
    ASSERT_EQ(ideal.size(), raw.size());
    EXPECT_FALSE(ideal[2]); // Non-finite input keeps its slot as nullopt.
    for (const std::size_t i : {0U, 1U, 3U, 4U}) {
        const auto single = OpenCvCalibrationUndistorter::undistortPoint(raw[i], model);
        ASSERT_TRUE(single && ideal[i]);
        EXPECT_NEAR(ideal[i]->u, single->u, 1e-9);
        EXPECT_NEAR(ideal[i]->v, single->v, 1e-9);
    }
    std::vector<ImageCorner> finite;
    for (const std::size_t i : {0U, 1U, 3U, 4U}) finite.push_back(*ideal[i]);
    const auto back = undistorter.distortPoints(finite, model);
    ASSERT_EQ(back.size(), finite.size());
    for (std::size_t i = 0; i < finite.size(); ++i) {
        const auto single = OpenCvCalibrationUndistorter::distortPoint(finite[i], model);
        ASSERT_TRUE(single && back[i]);
        EXPECT_NEAR(back[i]->u, single->u, 1e-9);
        EXPECT_NEAR(back[i]->v, single->v, 1e-9);
    }
    // The moderate model round-trips at the image centre and corner.
    EXPECT_NEAR(back[1]->u, 500, 1e-3);
    EXPECT_NEAR(back[2]->v, 799, 0.5);

    auto invalid = model;
    invalid.distortion.clear();
    const auto none = undistorter.undistortPoints(raw, invalid);
    ASSERT_EQ(none.size(), raw.size());
    for (const auto& point : none) EXPECT_FALSE(point);
}
} // namespace
