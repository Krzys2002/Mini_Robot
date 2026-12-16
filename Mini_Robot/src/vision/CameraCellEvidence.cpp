#include "vision/CameraCellEvidence.hpp"

#include "calibration/WorkspaceProfile.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>

namespace micro_robot {
namespace {

constexpr std::uint64_t kFnvOffsetBasis = 14695981039346656037ULL;
constexpr std::uint64_t kFnvPrime = 1099511628211ULL;

} // namespace

std::string calibrationRevisionOf(const WorkspaceCalibrationProfile& profile)
{
    std::string text;
    try {
        text = serializeWorkspaceProfile(profile);
    } catch (const std::exception&) {
        return {};
    }
    std::uint64_t hash = kFnvOffsetBasis;
    for (const unsigned char byte : text) {
        hash ^= byte;
        hash *= kFnvPrime;
    }
    char digits[17]{};
    std::snprintf(digits, sizeof digits, "%016llx", static_cast<unsigned long long>(hash));
    return std::string{"fnv1a64:"} + digits;
}

std::string validateCellEvidenceSettings(const CellEvidenceSettings& settings)
{
    if (settings.minPixelsPerCell == 0) return "Minimum pixels per cell must be at least one.";
    if (settings.minHitPixels == 0) return "Minimum hit pixels must be at least one.";
    if (!std::isfinite(settings.hitFraction) || !std::isfinite(settings.freeFraction))
        return "Evidence fractions must be finite.";
    if (settings.freeFraction < 0 || settings.freeFraction >= settings.hitFraction || settings.hitFraction > 1)
        return "Evidence fractions need 0 <= free fraction < hit fraction <= 1.";
    return {};
}

std::optional<CellEvidence> buildCellEvidence(const CellLabelMap& labels, const PixelMask& foreground,
                                              const std::vector<std::uint8_t>& suppressedCells,
                                              const CellEvidenceSettings& settings)
{
    if (!foreground.matches(labels.width(), labels.height())) return std::nullopt;
    const auto cellCount = labels.cellCount();
    if (!suppressedCells.empty() && suppressedCells.size() != cellCount) return std::nullopt;

    std::vector<std::uint32_t> foregroundPerCell(cellCount, 0);
    const auto& pixelLabels = labels.labels();
    for (std::size_t pixel = 0; pixel < pixelLabels.size(); ++pixel) {
        const auto cell = pixelLabels[pixel];
        if (cell != kUnlabeledPixel && foreground.values[pixel] != kMaskClear) ++foregroundPerCell[cell];
    }

    CellEvidence evidence;
    evidence.cells.resize(cellCount, CellEvidenceKind::Unobservable);
    const auto& support = labels.pixelsPerCell();
    for (std::size_t cell = 0; cell < cellCount; ++cell) {
        auto& kind = evidence.cells[cell];
        if (support[cell] < settings.minPixelsPerCell) {
            kind = CellEvidenceKind::Unobservable;
            ++evidence.counts.unobservable;
            continue;
        }
        if (!suppressedCells.empty() && suppressedCells[cell] != 0) {
            kind = CellEvidenceKind::Masked;
            ++evidence.counts.masked;
            continue;
        }
        const auto hits = foregroundPerCell[cell];
        const double fraction = static_cast<double>(hits) / support[cell];
        if (hits >= settings.minHitPixels && fraction >= settings.hitFraction) {
            kind = CellEvidenceKind::Hit;
            ++evidence.counts.hit;
        } else if (fraction <= settings.freeFraction) {
            kind = CellEvidenceKind::Free;
            ++evidence.counts.free;
        } else {
            kind = CellEvidenceKind::Ambiguous;
            ++evidence.counts.ambiguous;
        }
    }
    return evidence;
}

} // namespace micro_robot
