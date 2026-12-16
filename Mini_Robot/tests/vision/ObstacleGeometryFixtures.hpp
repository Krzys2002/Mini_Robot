#pragma once

#include "calibration/CalibrationProfile.hpp"
#include "world/OccupancyGrid.hpp"

#include <functional>
#include <optional>
#include <stdexcept>
#include <vector>

namespace micro_robot::test {

// Batch point adapter for a lens without distortion: both directions are the
// identity. `foldBack` lets a test shift the re-distorted point of selected raw
// pixels, imitating a wide-angle model that cannot be inverted there.
class PinholePointUndistorter final : public ICalibrationUndistorter {
public:
    std::function<bool(const ImageCorner&)> foldBack;

    UndistortedPreviewOutcome undistort(const Frame&, const IntrinsicCalibration&) override
    {
        return {{}, "Image remapping is not used by these tests."};
    }
    std::vector<std::optional<ImageCorner>> undistortPoints(const std::vector<ImageCorner>& raw,
                                                            const IntrinsicCalibration&) const override
    {
        return {raw.begin(), raw.end()};
    }
    std::vector<std::optional<ImageCorner>> distortPoints(const std::vector<ImageCorner>& ideal,
                                                          const IntrinsicCalibration&) const override
    {
        std::vector<std::optional<ImageCorner>> out;
        out.reserve(ideal.size());
        for (const auto& point : ideal) {
            auto shifted = point;
            if (foldBack && foldBack(point)) shifted.u += 2.0;
            out.emplace_back(shifted);
        }
        return out;
    }
};

// Adapter predating batch support: inherits the empty default batch results.
class LegacyUndistorter final : public ICalibrationUndistorter {
public:
    UndistortedPreviewOutcome undistort(const Frame&, const IntrinsicCalibration&) override
    {
        return {{}, "unused"};
    }
};

inline OccupancyGridLayout gridLayout(const WorkspaceBounds& bounds, double cellSizeMeters)
{
    auto build = OccupancyGridLayout::create(bounds, GridSpec{Meters{cellSizeMeters}});
    if (!build) throw std::logic_error("fixture layout rejected");
    return *build.layout;
}

} // namespace micro_robot::test
