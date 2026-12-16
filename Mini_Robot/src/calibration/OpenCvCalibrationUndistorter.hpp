#pragma once
#include "calibration/CalibrationProfile.hpp"
#include "camera/FramePixelBufferPool.hpp"
#include <memory>

namespace micro_robot {
class OpenCvCalibrationUndistorter final : public ICalibrationUndistorter {
public:
    OpenCvCalibrationUndistorter();
    ~OpenCvCalibrationUndistorter() override;

    [[nodiscard]] static std::optional<ImageCorner> undistortPoint(ImageCorner point,
        const IntrinsicCalibration& calibration);
    // Maps ideal undistorted native-K pixels back onto the raw distorted image.
    [[nodiscard]] static std::optional<ImageCorner> distortPoint(ImageCorner point,
        const IntrinsicCalibration& calibration);
    [[nodiscard]] UndistortedPreviewOutcome undistort(const Frame& frame,
        const IntrinsicCalibration& calibration) override;
    [[nodiscard]] UndistortedPreviewOutcome undistortWithCorners(const Frame& frame,
        const IntrinsicCalibration& calibration, const std::vector<ImageCorner>& corners) override;
    // Vectorized undistortPoint/distortPoint; an invalid model yields all nullopt.
    [[nodiscard]] std::vector<std::optional<ImageCorner>> undistortPoints(
        const std::vector<ImageCorner>& rawPoints, const IntrinsicCalibration& calibration) const override;
    [[nodiscard]] std::vector<std::optional<ImageCorner>> distortPoints(
        const std::vector<ImageCorner>& undistortedPoints, const IntrinsicCalibration& calibration) const override;
private:
    // Used serially by the worker that owns this adapter. Retain one optical map.
    struct Remap;
    std::unique_ptr<Remap> remap_;
    FramePixelBufferPool pixelBuffers_;
};
} // namespace micro_robot
