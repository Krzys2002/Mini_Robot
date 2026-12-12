#include "tracking/ObstacleTracker.hpp"

#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace micro_robot {
namespace {

constexpr std::uint16_t kCounterLimit = std::numeric_limits<std::uint16_t>::max();

[[nodiscard]] std::uint16_t saturatingIncrement(std::uint16_t value) noexcept
{
    return value == kCounterLimit ? value : static_cast<std::uint16_t>(value + 1U);
}

[[nodiscard]] bool validCount(std::uint16_t value) noexcept
{
    return value >= 1 && value <= kMaxObstacleTrackerCount;
}

[[nodiscard]] bool knownEvidence(CellEvidenceKind kind) noexcept
{
    switch (kind) {
    case CellEvidenceKind::Unobservable:
    case CellEvidenceKind::Free:
    case CellEvidenceKind::Hit:
    case CellEvidenceKind::Ambiguous:
    case CellEvidenceKind::Masked: return true;
    }
    return false;
}

// nullopt when a cell holds a value outside CellEvidenceKind.
[[nodiscard]] std::optional<CellEvidenceCounts> countEvidence(const std::vector<CellEvidenceKind>& cells) noexcept
{
    CellEvidenceCounts counts;
    for (const auto kind : cells) {
        switch (kind) {
        case CellEvidenceKind::Unobservable: ++counts.unobservable; break;
        case CellEvidenceKind::Free: ++counts.free; break;
        case CellEvidenceKind::Hit: ++counts.hit; break;
        case CellEvidenceKind::Ambiguous: ++counts.ambiguous; break;
        case CellEvidenceKind::Masked: ++counts.masked; break;
        }
        if (!knownEvidence(kind)) return std::nullopt;
    }
    return counts;
}

} // namespace

std::string validateObstacleTrackerSettings(const ObstacleTrackerSettings& settings)
{
    const auto countError = [](const char* name) {
        return std::string(name) + " must be in [1, " + std::to_string(kMaxObstacleTrackerCount) + "]";
    };
    if (!validCount(settings.confirmAfterHits)) return countError("confirmAfterHits");
    if (!validCount(settings.initFreeMisses)) return countError("initFreeMisses");
    if (!validCount(settings.clearAfterMisses)) return countError("clearAfterMisses");
    if (!validCount(settings.tentativeClearMisses)) return countError("tentativeClearMisses");
    if (settings.tentativeWindow <= Duration::zero()) return "tentativeWindow must be positive";
    if (settings.maxObservationAge <= Duration::zero()) return "maxObservationAge must be positive";
    return {};
}

ObstacleEvidenceBinding evidenceBindingOf(const ObstacleObservation& observation)
{
    return ObstacleEvidenceBinding{observation.sourceId, observation.inputGeneration,
                                   observation.calibrationRevision, observation.frameId, observation.layout};
}

const char* obstacleIngestStatusName(ObstacleIngestStatus status) noexcept
{
    switch (status) {
    case ObstacleIngestStatus::Applied: return "applied";
    case ObstacleIngestStatus::NotBound: return "no evidence stream bound";
    case ObstacleIngestStatus::MalformedObservation: return "malformed observation";
    case ObstacleIngestStatus::SourceMismatch: return "different source";
    case ObstacleIngestStatus::GenerationMismatch: return "different input generation";
    case ObstacleIngestStatus::CalibrationMismatch: return "different calibration";
    case ObstacleIngestStatus::FrameMismatch: return "different world frame";
    case ObstacleIngestStatus::LayoutMismatch: return "different grid layout";
    case ObstacleIngestStatus::FutureTimestamp: return "future observation timestamp";
    case ObstacleIngestStatus::ExpiredObservation: return "expired observation";
    case ObstacleIngestStatus::OutOfOrder: return "out-of-order observation";
    }
    return "unknown obstacle ingest status";
}

ObstacleTracker::ObstacleTracker(ObstacleTrackerSettings settings) : settings_(settings)
{
    if (const auto error = validateObstacleTrackerSettings(settings_); !error.empty())
        throw std::invalid_argument("Invalid obstacle tracker settings: " + error);
}

bool ObstacleTracker::bind(ObstacleEvidenceBinding binding)
{
    const auto cellCount = binding.layout.cellCount();
    if (binding.sourceId.empty() || binding.calibrationRevision.empty() || binding.frameId.empty()
        || cellCount == 0 || cellCount > kMaxGridCells)
        return false;
    std::vector<CellFilterState> cells(cellCount);
    binding_ = std::move(binding);
    cells_ = std::move(cells);
    appliedObservations_ = 0;
    lastAppliedAt_.reset();
    lastFrameSequence_.reset();
    return true;
}

void ObstacleTracker::unbind() noexcept
{
    binding_.reset();
    cells_.clear();
    appliedObservations_ = 0;
    lastAppliedAt_.reset();
    lastFrameSequence_.reset();
}

ObstacleIngestResult ObstacleTracker::ingest(const ObstacleObservation& observation, Timestamp now)
{
    ObstacleIngestResult result;
    const auto reject = [&result](ObstacleIngestStatus status) {
        result.status = status;
        return result;
    };

    // Validate everything first; no cell changes until the observation is accepted.
    if (!binding_) return reject(ObstacleIngestStatus::NotBound);
    if (observation.cells.size() != observation.layout.cellCount())
        return reject(ObstacleIngestStatus::MalformedObservation);
    const auto counts = countEvidence(observation.cells);
    if (!counts || *counts != observation.counts) return reject(ObstacleIngestStatus::MalformedObservation);

    const auto& bound = *binding_;
    if (observation.sourceId != bound.sourceId) return reject(ObstacleIngestStatus::SourceMismatch);
    if (observation.inputGeneration != bound.inputGeneration)
        return reject(ObstacleIngestStatus::GenerationMismatch);
    if (observation.calibrationRevision != bound.calibrationRevision)
        return reject(ObstacleIngestStatus::CalibrationMismatch);
    if (observation.frameId != bound.frameId) return reject(ObstacleIngestStatus::FrameMismatch);
    if (!(observation.layout == bound.layout)) return reject(ObstacleIngestStatus::LayoutMismatch);

    if (observation.capturedAt > now) return reject(ObstacleIngestStatus::FutureTimestamp);
    if (now - observation.capturedAt >= settings_.maxObservationAge)
        return reject(ObstacleIngestStatus::ExpiredObservation);
    if ((lastAppliedAt_ && observation.capturedAt <= *lastAppliedAt_)
        || (lastFrameSequence_ && observation.frameSequence <= *lastFrameSequence_))
        return reject(ObstacleIngestStatus::OutOfOrder);

    // Accepted: the cell vector was sized at bind and the layouts match, so the
    // update below cannot fail part-way.
    const auto capturedAt = observation.capturedAt;
    for (std::size_t index = 0; index < cells_.size(); ++index) {
        auto& cell = cells_[index];
        const auto before = published(cell);
        const auto evidence = observation.cells[index];
        applyEvidence(cell, evidence, capturedAt);
        // A masked cell keeps its whole state, the tentative flag included.
        if (evidence != CellEvidenceKind::Masked) cell.tentative = isTentative(cell, capturedAt);
        if (cell.state != before.state) ++result.stateChanges;
        if (cell.tentative != before.tentative) ++result.tentativeChanges;
        if (cell.maskedSince.has_value() != before.maskedSince.has_value()) ++result.maskChanges;
    }
    ++appliedObservations_;
    lastAppliedAt_ = capturedAt;
    lastFrameSequence_ = observation.frameSequence;
    result.status = ObstacleIngestStatus::Applied;
    return result;
}

DetectedCell ObstacleTracker::published(const CellFilterState& cell) const noexcept
{
    const bool verifiedFree =
        cell.state == DetectedCellState::Free && cell.uninterruptedMisses >= settings_.initFreeMisses;
    return DetectedCell{cell.state, cell.tentative, cell.maskedSince,
                        verifiedFree ? cell.uninterruptedMissesSince : std::nullopt};
}

void ObstacleTracker::applyEvidence(CellFilterState& cell, CellEvidenceKind evidence,
                                    Timestamp capturedAt) const noexcept
{
    if (evidence == CellEvidenceKind::Free) {
        if (cell.uninterruptedMisses == 0) cell.uninterruptedMissesSince = capturedAt;
        cell.uninterruptedMisses = saturatingIncrement(cell.uninterruptedMisses);
    } else {
        cell.uninterruptedMisses = 0;
        cell.uninterruptedMissesSince.reset();
    }
    if (evidence == CellEvidenceKind::Masked) {
        // Hidden cell: no evidence either way, only the start of the masking run.
        if (!cell.maskedSince) cell.maskedSince = capturedAt;
        return;
    }
    cell.maskedSince.reset();

    switch (evidence) {
    case CellEvidenceKind::Hit:
        cell.consecutiveHits = saturatingIncrement(cell.consecutiveHits);
        cell.consecutiveMisses = 0;
        cell.lastHitAt = capturedAt;
        if (cell.state != DetectedCellState::Confirmed && cell.consecutiveHits >= settings_.confirmAfterHits)
            cell.state = DetectedCellState::Confirmed;
        break;
    case CellEvidenceKind::Free:
        cell.consecutiveMisses = saturatingIncrement(cell.consecutiveMisses);
        cell.consecutiveHits = 0;
        if (cell.state == DetectedCellState::Confirmed) {
            if (cell.consecutiveMisses >= settings_.clearAfterMisses) cell.state = DetectedCellState::Free;
        } else if (cell.state != DetectedCellState::Free && cell.consecutiveMisses >= settings_.initFreeMisses) {
            cell.state = DetectedCellState::Free;
        }
        break;
    case CellEvidenceKind::Unobservable:
        // The runs are consecutive observations, so losing sight ends both. Only
        // misses may clear an obstacle; anything else loses its certification.
        cell.consecutiveHits = 0;
        cell.consecutiveMisses = 0;
        if (cell.state != DetectedCellState::Confirmed) cell.state = DetectedCellState::Unobservable;
        break;
    case CellEvidenceKind::Ambiguous:
    case CellEvidenceKind::Masked: break;
    }
}

bool ObstacleTracker::isTentative(const CellFilterState& cell, Timestamp capturedAt) const noexcept
{
    return cell.state != DetectedCellState::Confirmed && cell.lastHitAt
        && capturedAt - *cell.lastHitAt <= settings_.tentativeWindow
        && cell.consecutiveMisses < settings_.tentativeClearMisses;
}

std::optional<CellFilterState> ObstacleTracker::filterState(CellId cell) const
{
    if (!binding_ || cell.value() >= cells_.size()) return std::nullopt;
    return cells_[cell.value()];
}

std::optional<DetectedCell> ObstacleTracker::cell(CellId cell) const
{
    if (!binding_ || cell.value() >= cells_.size()) return std::nullopt;
    return published(cells_[cell.value()]);
}

std::optional<DetectedOccupancy> ObstacleTracker::snapshot() const
{
    if (!binding_) return std::nullopt;
    DetectedOccupancy out{binding_->layout, {}, {}, appliedObservations_, lastAppliedAt_, lastFrameSequence_};
    out.cells.reserve(cells_.size());
    for (const auto& cell : cells_) {
        out.cells.push_back(published(cell));
        switch (cell.state) {
        case DetectedCellState::Unverified: ++out.counts.unverified; break;
        case DetectedCellState::Free: ++out.counts.free; break;
        case DetectedCellState::Confirmed: ++out.counts.confirmed; break;
        case DetectedCellState::Unobservable: ++out.counts.unobservable; break;
        }
        if (cell.tentative) ++out.counts.tentative;
        if (cell.maskedSince) ++out.counts.masked;
    }
    return out;
}

} // namespace micro_robot
