#include "vision/CellLabelMap.hpp"

#include "calibration/TabletopProjection.hpp"

#include <cmath>
#include <limits>
#include <utility>

namespace micro_robot {
namespace {

[[nodiscard]] CellLabelMap::Build failure(CellLabelMapError error, std::string message)
{
    CellLabelMap::Build build;
    build.error = error;
    build.message = std::move(message);
    return build;
}

} // namespace

CellLabelMap::CellLabelMap(CellLabelMapKey key, std::vector<std::uint32_t> labels, PixelLabelRejections rejections)
    : key_(std::move(key)), labels_(std::move(labels)), pixelsPerCell_(key_.layout.cellCount(), 0),
      rejections_(rejections)
{
    workspace_.width = key_.width;
    workspace_.height = key_.height;
    workspace_.values.assign(labels_.size(), kMaskClear);
    for (std::size_t pixel = 0; pixel < labels_.size(); ++pixel) {
        if (labels_[pixel] == kUnlabeledPixel) continue;
        ++pixelsPerCell_[labels_[pixel]];
        workspace_.values[pixel] = kMaskSet;
        ++labeled_;
    }
}

CellLabelMap::Build CellLabelMap::fromLabels(CellLabelMapKey key, std::vector<std::uint32_t> labels)
{
    if (key.width == 0 || key.height == 0
        || labels.size() != static_cast<std::size_t>(key.width) * key.height)
        return failure(CellLabelMapError::InvalidLabels, "Label count differs from the image size.");
    for (const auto label : labels)
        if (label != kUnlabeledPixel && label >= key.layout.cellCount())
            return failure(CellLabelMapError::InvalidLabels, "A label lies outside the grid layout.");
    Build build;
    build.map = CellLabelMap{std::move(key), std::move(labels), {}};
    return build;
}

CellLabelMap::Build CellLabelMap::build(const WorkspaceCalibrationProfile& profile, std::string calibrationRevision,
                                        const OccupancyGridLayout& layout, std::string_view sourceId,
                                        std::uint32_t width, std::uint32_t height,
                                        const ICalibrationUndistorter& undistorter)
{
    if (auto error = calibrationCompatibilityError(profile.intrinsics, sourceId, width, height); !error.empty())
        return failure(CellLabelMapError::IncompatibleCalibration, std::move(error));
    if (!(layout.bounds() == profile.bounds))
        return failure(CellLabelMapError::LayoutMismatch, "The grid layout belongs to other workspace bounds.");
    const auto projection = TabletopProjector::create(profile);
    if (!projection) return failure(CellLabelMapError::ProjectionUnavailable, projection.message);
    const auto& projector = *projection.projector;

    std::vector<std::uint32_t> labels(static_cast<std::size_t>(width) * height, kUnlabeledPixel);
    PixelLabelRejections rejections;
    std::vector<ImageCorner> raw(width), ideal(width);
    constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
    for (std::uint32_t row = 0; row < height; ++row) {
        for (std::uint32_t column = 0; column < width; ++column)
            raw[column] = ImageCorner{static_cast<double>(column), static_cast<double>(row)};
        const auto undistorted = undistorter.undistortPoints(raw, profile.intrinsics);
        if (undistorted.size() != raw.size())
            return failure(CellLabelMapError::NoBatchUndistortion,
                           "The lens adapter cannot undistort point batches.");
        for (std::uint32_t column = 0; column < width; ++column)
            ideal[column] = undistorted[column].value_or(ImageCorner{kNaN, kNaN});
        const auto redistorted = undistorter.distortPoints(ideal, profile.intrinsics);
        if (redistorted.size() != ideal.size())
            return failure(CellLabelMapError::NoBatchUndistortion,
                           "The lens adapter cannot distort point batches.");
        for (std::uint32_t column = 0; column < width; ++column) {
            if (!undistorted[column]) {
                ++rejections.undistortionFailed;
                continue;
            }
            const auto& back = redistorted[column];
            if (!back || !(std::hypot(back->u - raw[column].u, back->v - raw[column].v)
                           <= kMaxUndistortRoundTripPixels)) {
                ++rejections.foldBack;
                continue;
            }
            const auto world = projector.project(ideal[column]);
            if (!world) {
                ++rejections.offTable;
                continue;
            }
            const auto cell = layout.cellAt(*world);
            if (!cell) {
                ++rejections.outsideWorkspace;
                continue;
            }
            labels[static_cast<std::size_t>(row) * width + column] = cell->value();
        }
    }
    CellLabelMapKey key{std::string{sourceId}, width, height, std::move(calibrationRevision), profile.frameId,
                        layout.key()};
    Build build;
    build.map = CellLabelMap{std::move(key), std::move(labels), rejections};
    return build;
}

} // namespace micro_robot
