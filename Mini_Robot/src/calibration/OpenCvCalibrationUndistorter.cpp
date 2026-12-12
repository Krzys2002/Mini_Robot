#include "calibration/OpenCvCalibrationUndistorter.hpp"
#include <opencv2/core/version.hpp>
#if CV_VERSION_MAJOR >= 5
#include <opencv2/calib.hpp>
#include <opencv2/geometry.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <exception>
#include <vector>

namespace micro_robot {
struct OpenCvCalibrationUndistorter::Remap {
    std::array<double, 9> cameraMatrix;
    std::vector<double> distortion;
    cv::Mat coordinates;
    cv::Mat weights;
};

OpenCvCalibrationUndistorter::OpenCvCalibrationUndistorter() = default;
OpenCvCalibrationUndistorter::~OpenCvCalibrationUndistorter() = default;

std::optional<ImageCorner> OpenCvCalibrationUndistorter::undistortPoint(ImageCorner point,
    const IntrinsicCalibration& c)
{
    if (!validateIntrinsicCalibration(c).empty() || !std::isfinite(point.u) || !std::isfinite(point.v))
        return {};
    try {
        const cv::Mat k(3, 3, CV_64F, const_cast<double*>(c.cameraMatrix.data()));
        const cv::Mat d(1, 5, CV_64F, const_cast<double*>(c.distortion.data()));
        std::vector<cv::Point2d> input{{point.u, point.v}}, output;
        cv::undistortPoints(input, output, k, d, cv::noArray(), k);
        if (output.size() != 1 || !std::isfinite(output.front().x) || !std::isfinite(output.front().y))
            return {};
        return ImageCorner{output.front().x, output.front().y};
    } catch (const std::exception&) {
        return {};
    }
}
std::optional<ImageCorner> OpenCvCalibrationUndistorter::distortPoint(ImageCorner point,
    const IntrinsicCalibration& c)
{
    if (!validateIntrinsicCalibration(c).empty() || !std::isfinite(point.u) || !std::isfinite(point.v))
        return {};
    try {
        const double fx = c.cameraMatrix[0], fy = c.cameraMatrix[4];
        if (!std::isfinite(fx) || !std::isfinite(fy) || fx <= 0 || fy <= 0) return {};
        const cv::Mat k(3, 3, CV_64F, const_cast<double*>(c.cameraMatrix.data()));
        const cv::Mat d(1, 5, CV_64F, const_cast<double*>(c.distortion.data()));
        // K is canonical [fx,0,cx; 0,fy,cy; 0,0,1]. Convert the ideal pixel
        // to a z=1 camera ray, then let OpenCV apply Brown-Conrady and K.
        const std::vector<cv::Point3d> rays{{(point.u - c.cameraMatrix[2]) / fx,
                                             (point.v - c.cameraMatrix[5]) / fy, 1.0}};
        std::vector<cv::Point2d> output;
        cv::projectPoints(rays, cv::Vec3d{0.0, 0.0, 0.0}, cv::Vec3d{0.0, 0.0, 0.0}, k, d, output);
        if (output.size() != 1 || !std::isfinite(output.front().x) || !std::isfinite(output.front().y))
            return {};
        return ImageCorner{output.front().x, output.front().y};
    } catch (const std::exception&) {
        return {};
    }
}
namespace {
// Runs `map` over the finite input points only and scatters its output back;
// non-finite inputs and outputs stay nullopt. An invalid model maps nothing.
template <class Map>
std::vector<std::optional<ImageCorner>> mapFinitePoints(const std::vector<ImageCorner>& points,
    const IntrinsicCalibration& c, Map map)
{
    std::vector<std::optional<ImageCorner>> result(points.size());
    if (!validateIntrinsicCalibration(c).empty()) return result;
    std::vector<cv::Point2d> input;
    std::vector<std::size_t> slots;
    input.reserve(points.size());
    slots.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (!std::isfinite(points[i].u) || !std::isfinite(points[i].v)) continue;
        input.emplace_back(points[i].u, points[i].v);
        slots.push_back(i);
    }
    if (input.empty()) return result;
    try {
        const cv::Mat k(3, 3, CV_64F, const_cast<double*>(c.cameraMatrix.data()));
        const cv::Mat d(1, 5, CV_64F, const_cast<double*>(c.distortion.data()));
        std::vector<cv::Point2d> output;
        map(input, output, k, d);
        if (output.size() != input.size()) return std::vector<std::optional<ImageCorner>>(points.size());
        for (std::size_t i = 0; i < output.size(); ++i)
            if (std::isfinite(output[i].x) && std::isfinite(output[i].y))
                result[slots[i]] = ImageCorner{output[i].x, output[i].y};
    } catch (const std::exception&) {
        return std::vector<std::optional<ImageCorner>>(points.size());
    }
    return result;
}
} // namespace

std::vector<std::optional<ImageCorner>> OpenCvCalibrationUndistorter::undistortPoints(
    const std::vector<ImageCorner>& rawPoints, const IntrinsicCalibration& c) const
{
    return mapFinitePoints(rawPoints, c, [](const std::vector<cv::Point2d>& input, std::vector<cv::Point2d>& output,
                                           const cv::Mat& k, const cv::Mat& d) {
        cv::undistortPoints(input, output, k, d, cv::noArray(), k);
    });
}

std::vector<std::optional<ImageCorner>> OpenCvCalibrationUndistorter::distortPoints(
    const std::vector<ImageCorner>& undistortedPoints, const IntrinsicCalibration& c) const
{
    const double fx = c.cameraMatrix[0], fy = c.cameraMatrix[4], cx = c.cameraMatrix[2], cy = c.cameraMatrix[5];
    return mapFinitePoints(undistortedPoints, c, [fx, fy, cx, cy](const std::vector<cv::Point2d>& input,
                                                 std::vector<cv::Point2d>& output, const cv::Mat& k, const cv::Mat& d) {
        // Same model as distortPoint: ideal pixel -> z=1 ray -> Brown-Conrady and K.
        std::vector<cv::Point3d> rays;
        rays.reserve(input.size());
        for (const auto& point : input) rays.emplace_back((point.x - cx) / fx, (point.y - cy) / fy, 1.0);
        cv::projectPoints(rays, cv::Vec3d{0.0, 0.0, 0.0}, cv::Vec3d{0.0, 0.0, 0.0}, k, d, output);
    });
}

UndistortedPreviewOutcome OpenCvCalibrationUndistorter::undistort(const Frame& frame,
    const IntrinsicCalibration& c)
{
    if (const auto error = validateIntrinsicCalibration(c); !error.empty()) return {{}, error};
    if (!isValidFrame(frame) || frame.width != c.width || frame.height != c.height
        || !supportedCalibrationResolution(frame.width, frame.height))
        return {{}, "Invalid, oversized or incompatible preview frame."};
    try {
        const int channels = frame.pixelFormat == PixelFormat::Gray8 ? 1 : frame.pixelFormat == PixelFormat::Rgb8 ? 3 : 4;
        // InputArray is read-only; output is a separate allocation.
        const cv::Mat source(static_cast<int>(frame.height), static_cast<int>(frame.width), CV_MAKETYPE(CV_8U, channels),
            const_cast<std::byte*>(frame.pixels->data()), frame.strideBytes);
        if (!remap_ || remap_->coordinates.size() != source.size()
            || remap_->cameraMatrix != c.cameraMatrix || remap_->distortion != c.distortion) {
            const cv::Mat k(3, 3, CV_64F, const_cast<double*>(c.cameraMatrix.data()));
            const cv::Mat d(1, 5, CV_64F, const_cast<double*>(c.distortion.data()));
            auto maps = std::make_unique<Remap>(Remap{c.cameraMatrix, c.distortion, {}, {}});
            // Keep the original K and native resolution for geometry and picking.
            cv::initUndistortRectifyMap(k, d, cv::noArray(), k, source.size(), CV_16SC2,
                maps->coordinates, maps->weights);
            remap_ = std::move(maps);
        }
        auto result = std::make_shared<Frame>(frame);
        result->strideBytes = static_cast<std::size_t>(frame.width) * static_cast<std::size_t>(channels);
        auto pixels = std::make_shared<std::vector<std::byte>>(result->strideBytes * frame.height);
        cv::Mat output(source.rows, source.cols, source.type(), pixels->data(), result->strideBytes);
        cv::remap(source, output, remap_->coordinates, remap_->weights, cv::INTER_LINEAR, cv::BORDER_CONSTANT);
        result->pixels = std::move(pixels);
        return {std::move(result), {}};
    } catch (const std::exception& error) { return {{}, std::string{"Undistortion failed: "} + error.what()}; }
}
UndistortedPreviewOutcome OpenCvCalibrationUndistorter::undistortWithCorners(const Frame& frame,
    const IntrinsicCalibration& c, const std::vector<ImageCorner>& corners)
{
    auto result = undistort(frame, c);
    if (!result.frame || !result.error.empty() || corners.empty()) return result;
    try {
        std::vector<cv::Point2d> input, output;
        for (const auto& point : corners) input.emplace_back(point.u, point.v);
        const cv::Mat k(3, 3, CV_64F, const_cast<double*>(c.cameraMatrix.data()));
        const cv::Mat d(1, 5, CV_64F, const_cast<double*>(c.distortion.data()));
        cv::undistortPoints(input, output, k, d, cv::noArray(), k);
        for (const auto& point : output) {
            if (!std::isfinite(point.x) || !std::isfinite(point.y))
                return {{}, "Non-finite undistorted corner."};
            result.corners.push_back({point.x, point.y});
        }
    } catch (const std::exception& error) { return {{}, error.what()}; }
    return result;
}
} // namespace micro_robot
