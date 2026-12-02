#pragma once

#include "calibration/CalibrationProfile.hpp"
#include "calibration/WorkspaceCalibration.hpp"
#include "vision/ObstacleDetection.hpp"
#include "world/OccupancyGrid.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace micro_robot {

// Marks a raw pixel that does not see a workspace cell.
inline constexpr std::uint32_t kUnlabeledPixel = std::numeric_limits<std::uint32_t>::max();
// A raw pixel whose undistort -> distort round trip moves it further than this is
// outside the lens model's invertible region (wide-angle fold-back) and unlabeled.
inline constexpr double kMaxUndistortRoundTripPixels = 1.0;

// Everything a label map's pixels depend on. A map is only reused for frames and
// layouts with an equal key.
struct CellLabelMapKey {
    std::string sourceId;
    std::uint32_t width{};
    std::uint32_t height{};
    std::string calibrationRevision; // Identity of the workspace profile it was built from.
    std::string frameId;
    LayoutKey layout;

    [[nodiscard]] bool operator==(const CellLabelMapKey&) const noexcept = default;
};

// Why raw pixels were left unlabeled while building from a calibration.
struct PixelLabelRejections {
    std::size_t undistortionFailed{}; // The lens model could not map the pixel.
    std::size_t foldBack{};           // Round trip beyond kMaxUndistortRoundTripPixels.
    std::size_t offTable{};           // Past the horizon or behind the camera.
    std::size_t outsideWorkspace{};   // On the table plane but outside the bounds.
};

enum class CellLabelMapError {
    IncompatibleCalibration, // Profile intrinsics are for another source or resolution.
    LayoutMismatch,          // The grid layout is not for the profile's workspace bounds.
    ProjectionUnavailable,   // TabletopProjector::create() failed (see message).
    NoBatchUndistortion,     // The undistorter has no batch point support.
    InvalidLabels,           // fromLabels(): wrong size or a CellId outside the layout.
};

// Camera-private raw-pixel -> grid-cell map (#94 94b). Raw pixel (column, row) is
// sampled at (u, v) = (column, row) exactly as frames and detections are, then
// undistorted in row batches, checked for fold-back and projected onto the
// tabletop with TabletopProjector. It never leaves the camera obstacle pipeline:
// consumers receive cell evidence, not pixels. Immutable once built; share it
// through shared_ptr<const CellLabelMap>.
class CellLabelMap final {
public:
    struct Build;

    // Worker-only (it maps every pixel once). calibrationRevision identifies the
    // profile in the key; it is not interpreted.
    [[nodiscard]] static Build build(const WorkspaceCalibrationProfile& profile, std::string calibrationRevision,
                                     const OccupancyGridLayout& layout, std::string_view sourceId,
                                     std::uint32_t width, std::uint32_t height,
                                     const ICalibrationUndistorter& undistorter);
    // Hand-built map for fixtures and replays: one CellId value or kUnlabeledPixel
    // per raw pixel, rows top to bottom.
    [[nodiscard]] static Build fromLabels(CellLabelMapKey key, std::vector<std::uint32_t> labels);

    [[nodiscard]] const CellLabelMapKey& key() const noexcept { return key_; }
    [[nodiscard]] std::uint32_t width() const noexcept { return key_.width; }
    [[nodiscard]] std::uint32_t height() const noexcept { return key_.height; }
    [[nodiscard]] std::size_t cellCount() const noexcept { return key_.layout.cellCount(); }
    // Cell seen by a raw pixel, or kUnlabeledPixel.
    [[nodiscard]] std::uint32_t label(std::uint32_t column, std::uint32_t row) const noexcept
    {
        return labels_[static_cast<std::size_t>(row) * key_.width + column];
    }
    [[nodiscard]] const std::vector<std::uint32_t>& labels() const noexcept { return labels_; }
    // Raw pixels labelled with each cell: its geometric support in this camera.
    [[nodiscard]] const std::vector<std::uint32_t>& pixelsPerCell() const noexcept { return pixelsPerCell_; }
    [[nodiscard]] std::size_t labeledPixels() const noexcept { return labeled_; }
    // kMaskSet exactly on labelled pixels; the detector's workspace mask.
    [[nodiscard]] const PixelMask& workspaceMask() const noexcept { return workspace_; }
    [[nodiscard]] const PixelLabelRejections& rejections() const noexcept { return rejections_; }

private:
    CellLabelMap(CellLabelMapKey key, std::vector<std::uint32_t> labels, PixelLabelRejections rejections);

    CellLabelMapKey key_;
    std::vector<std::uint32_t> labels_;
    std::vector<std::uint32_t> pixelsPerCell_;
    PixelMask workspace_;
    PixelLabelRejections rejections_;
    std::size_t labeled_{};
};

struct CellLabelMap::Build {
    std::optional<CellLabelMap> map;
    std::optional<CellLabelMapError> error;
    std::string message;

    [[nodiscard]] explicit operator bool() const noexcept { return map.has_value(); }
};

} // namespace micro_robot
