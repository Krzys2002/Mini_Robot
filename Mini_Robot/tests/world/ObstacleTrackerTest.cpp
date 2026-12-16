#include "tracking/ObstacleTracker.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <initializer_list>
#include <map>
#include <optional>
#include <utility>
#include <vector>

namespace micro_robot {
namespace {

using namespace std::chrono_literals;
using Kind = CellEvidenceKind;
using State = DetectedCellState;

constexpr double kCell = 0.01;
// 4 x 2 cells; tests mostly drive cell 0 and leave the others Ambiguous.
constexpr double kWidth = 0.04;
constexpr double kHeight = 0.02;
constexpr auto kPeriod = std::chrono::milliseconds{200}; // 5 Hz detection.
constexpr CellId kCellA{0};
constexpr CellId kCellB{1};

OccupancyGridLayout layoutOf(double width = kWidth, double height = kHeight)
{
    return *OccupancyGridLayout::create(WorkspaceBounds{Meters{width}, Meters{height}}, GridSpec{Meters{kCell}})
                .layout;
}

ObstacleEvidenceBinding bindingFor(const OccupancyGridLayout& layout)
{
    return ObstacleEvidenceBinding{"camera-0", 7, "rev-abc", "table", layout.key()};
}

CellEvidenceCounts countsOf(const std::vector<Kind>& cells)
{
    CellEvidenceCounts counts;
    for (const auto kind : cells) {
        switch (kind) {
        case Kind::Unobservable: ++counts.unobservable; break;
        case Kind::Free: ++counts.free; break;
        case Kind::Hit: ++counts.hit; break;
        case Kind::Ambiguous: ++counts.ambiguous; break;
        case Kind::Masked: ++counts.masked; break;
        }
    }
    return counts;
}

// A deterministic evidence stream: one observation per detection period with
// strictly increasing capture time and frame sequence, ingested at capture time.
class Stream {
public:
    explicit Stream(ObstacleTracker& tracker, OccupancyGridLayout layout = layoutOf())
        : tracker_(tracker), layout_(std::move(layout))
    {
    }

    [[nodiscard]] const OccupancyGridLayout& layout() const noexcept { return layout_; }
    [[nodiscard]] Timestamp nextCapture() const noexcept
    {
        return start_ + kPeriod * static_cast<std::int64_t>(sequence_);
    }

    // Evidence for the listed cells; every other cell is Ambiguous (no evidence),
    // so it stays Unverified and never counts as a change.
    [[nodiscard]] ObstacleObservation make(std::initializer_list<std::pair<CellId, Kind>> evidence) const
    {
        const auto binding = bindingFor(layout_);
        ObstacleObservation observation{.sourceId = binding.sourceId,
                                        .inputGeneration = binding.inputGeneration,
                                        .calibrationRevision = binding.calibrationRevision,
                                        .frameId = binding.frameId,
                                        .layout = layout_.key(),
                                        .frameSequence = sequence_ + 1,
                                        .capturedAt = nextCapture(),
                                        .processingTime = {},
                                        .counts = {},
                                        .cells = {},
                                        .matchedBatch = {}};
        observation.cells.assign(layout_.cellCount(), Kind::Ambiguous);
        for (const auto& [cell, kind] : evidence) observation.cells[cell.value()] = kind;
        observation.counts = countsOf(observation.cells);
        return observation;
    }

    ObstacleIngestResult push(const ObstacleObservation& observation)
    {
        const auto result = tracker_.ingest(observation, observation.capturedAt);
        if (result.applied()) ++sequence_;
        return result;
    }

    ObstacleIngestResult push(std::initializer_list<std::pair<CellId, Kind>> evidence)
    {
        return push(make(evidence));
    }

    // Pushes the same evidence for one cell `count` times; every push must apply.
    void repeat(CellId cell, Kind kind, int count)
    {
        for (int i = 0; i < count; ++i) ASSERT_TRUE(push({{cell, kind}}).applied());
    }

private:
    ObstacleTracker& tracker_;
    OccupancyGridLayout layout_;
    Timestamp start_{Timestamp{} + 1h};
    std::uint64_t sequence_{};
};

State stateOf(const ObstacleTracker& tracker, CellId cell) { return tracker.cell(cell)->state; }
bool tentativeOf(const ObstacleTracker& tracker, CellId cell) { return tracker.cell(cell)->tentative; }

class ObstacleTrackerTest : public ::testing::Test {
protected:
    void SetUp() override { ASSERT_TRUE(tracker.bind(bindingFor(stream.layout()))); }

    // Certifies kCellA Free from Unverified.
    void makeFree() { stream.repeat(kCellA, Kind::Free, kDefaultObstacleInitFreeMisses); }
    // Confirms kCellA from its current non-confirmed state.
    void confirm() { stream.repeat(kCellA, Kind::Hit, kDefaultObstacleConfirmAfterHits); }

    ObstacleTracker tracker;
    Stream stream{tracker};
};

// --- Settings and binding --------------------------------------------------

TEST(ObstacleTrackerSettingsTest, DefaultsAreValidAndMatchTheArchitecture)
{
    const ObstacleTrackerSettings settings;
    EXPECT_TRUE(validateObstacleTrackerSettings(settings).empty());
    EXPECT_EQ(settings.confirmAfterHits, 3);
    EXPECT_EQ(settings.initFreeMisses, 2);
    EXPECT_EQ(settings.clearAfterMisses, 10);
    EXPECT_EQ(settings.tentativeClearMisses, 2);
    EXPECT_EQ(settings.tentativeWindow, std::chrono::milliseconds{600});
}

TEST(ObstacleTrackerSettingsTest, RejectsOutOfRangeValues)
{
    const auto invalid = [](auto mutate) {
        ObstacleTrackerSettings settings;
        mutate(settings);
        return !validateObstacleTrackerSettings(settings).empty();
    };
    EXPECT_TRUE(invalid([](auto& s) { s.confirmAfterHits = 0; }));
    EXPECT_TRUE(invalid([](auto& s) { s.initFreeMisses = 0; }));
    EXPECT_TRUE(invalid([](auto& s) { s.clearAfterMisses = 0; }));
    EXPECT_TRUE(invalid([](auto& s) { s.tentativeClearMisses = 0; }));
    EXPECT_TRUE(invalid([](auto& s) { s.confirmAfterHits = kMaxObstacleTrackerCount + 1; }));
    EXPECT_TRUE(invalid([](auto& s) { s.tentativeWindow = Duration::zero(); }));
    EXPECT_TRUE(invalid([](auto& s) { s.maxObservationAge = -1ms; }));
    EXPECT_FALSE(invalid([](auto& s) { s.clearAfterMisses = kMaxObstacleTrackerCount; }));

    ObstacleTrackerSettings bad;
    bad.confirmAfterHits = 0;
    EXPECT_THROW(ObstacleTracker{bad}, std::invalid_argument);
}

TEST(ObstacleTrackerBindingTest, StartsUnboundAndRejectsEvidence)
{
    ObstacleTracker tracker;
    Stream stream{tracker};
    EXPECT_FALSE(tracker.binding());
    EXPECT_FALSE(tracker.snapshot());
    EXPECT_FALSE(tracker.cell(kCellA));
    const auto result = stream.push({{kCellA, Kind::Hit}});
    EXPECT_EQ(result.status, ObstacleIngestStatus::NotBound);
    EXPECT_FALSE(result.occupancyChanged());
}

TEST(ObstacleTrackerBindingTest, RejectsIncompleteBindingsWithoutChangingState)
{
    ObstacleTracker tracker;
    const auto layout = layoutOf();
    ASSERT_TRUE(tracker.bind(bindingFor(layout)));
    const auto before = tracker.snapshot();

    auto noSource = bindingFor(layout);
    noSource.sourceId.clear();
    auto noCalibration = bindingFor(layout);
    noCalibration.calibrationRevision.clear();
    auto noFrame = bindingFor(layout);
    noFrame.frameId.clear();
    auto noCells = bindingFor(layout);
    noCells.layout.columns = 0;
    for (const auto& binding : {noSource, noCalibration, noFrame, noCells}) {
        EXPECT_FALSE(tracker.bind(binding));
        EXPECT_EQ(tracker.binding(), bindingFor(layout));
        EXPECT_EQ(tracker.snapshot(), before);
    }
}

TEST(ObstacleTrackerBindingTest, BindStartsEveryCellUnverifiedAndRebindResets)
{
    ObstacleTracker tracker;
    Stream stream{tracker};
    ASSERT_TRUE(tracker.bind(bindingFor(stream.layout())));
    const auto initial = tracker.snapshot();
    ASSERT_TRUE(initial);
    EXPECT_EQ(initial->cells.size(), stream.layout().cellCount());
    EXPECT_EQ(initial->counts.unverified, stream.layout().cellCount());
    EXPECT_EQ(initial->appliedObservations, 0U);
    EXPECT_FALSE(initial->lastObservationAt);
    for (const auto& cell : initial->cells) EXPECT_EQ(cell, DetectedCell{});

    stream.repeat(kCellA, Kind::Hit, kDefaultObstacleConfirmAfterHits);
    ASSERT_EQ(stateOf(tracker, kCellA), State::Confirmed);

    ASSERT_TRUE(tracker.bind(bindingFor(stream.layout())));
    EXPECT_EQ(tracker.snapshot(), initial);

    tracker.unbind();
    EXPECT_FALSE(tracker.binding());
    EXPECT_FALSE(tracker.snapshot());
}

TEST(ObstacleTrackerBindingTest, BindingOfAnObservationMatchesItsIdentity)
{
    ObstacleTracker tracker;
    Stream stream{tracker};
    const auto observation = stream.make({});
    ASSERT_TRUE(tracker.bind(evidenceBindingOf(observation)));
    EXPECT_TRUE(stream.push(observation).applied());
}

// --- Exact hysteresis --------------------------------------------------------

TEST_F(ObstacleTrackerTest, ConfirmsAfterExactlyConfirmAfterHitsFromUnverified)
{
    stream.repeat(kCellA, Kind::Hit, kDefaultObstacleConfirmAfterHits - 1);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Unverified);
    const auto result = stream.push({{kCellA, Kind::Hit}});
    EXPECT_EQ(stateOf(tracker, kCellA), State::Confirmed);
    EXPECT_EQ(result.stateChanges, 1U);
    EXPECT_FALSE(tentativeOf(tracker, kCellA)); // Confirmed cells are never tentative.
}

TEST_F(ObstacleTrackerTest, ConfirmsAfterExactlyConfirmAfterHitsFromFree)
{
    makeFree();
    ASSERT_EQ(stateOf(tracker, kCellA), State::Free);
    stream.repeat(kCellA, Kind::Hit, kDefaultObstacleConfirmAfterHits - 1);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Free);
    ASSERT_TRUE(stream.push({{kCellA, Kind::Hit}}).applied());
    EXPECT_EQ(stateOf(tracker, kCellA), State::Confirmed);
}

TEST_F(ObstacleTrackerTest, CertifiesFreeAfterExactlyInitFreeMisses)
{
    stream.repeat(kCellA, Kind::Free, kDefaultObstacleInitFreeMisses - 1);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Unverified);
    const auto result = stream.push({{kCellA, Kind::Free}});
    EXPECT_EQ(stateOf(tracker, kCellA), State::Free);
    EXPECT_EQ(result.stateChanges, 1U);
}

TEST_F(ObstacleTrackerTest, ClearsAJustConfirmedCellAfterExactlyClearAfterMisses)
{
    confirm();
    ASSERT_EQ(stateOf(tracker, kCellA), State::Confirmed);
    // The very first miss after confirmation already counts.
    ASSERT_TRUE(stream.push({{kCellA, Kind::Free}}).applied());
    EXPECT_EQ(tracker.filterState(kCellA)->consecutiveMisses, 1);
    stream.repeat(kCellA, Kind::Free, kDefaultObstacleClearAfterMisses - 2);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Confirmed);
    const auto result = stream.push({{kCellA, Kind::Free}});
    EXPECT_EQ(stateOf(tracker, kCellA), State::Free);
    EXPECT_EQ(result.stateChanges, 1U);
    EXPECT_FALSE(tentativeOf(tracker, kCellA)); // The last hit is far older than the miss limit.
}

TEST_F(ObstacleTrackerTest, AHitRestartsTheClearingRun)
{
    confirm();
    stream.repeat(kCellA, Kind::Free, kDefaultObstacleClearAfterMisses - 1);
    ASSERT_TRUE(stream.push({{kCellA, Kind::Hit}}).applied());
    stream.repeat(kCellA, Kind::Free, kDefaultObstacleClearAfterMisses - 1);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Confirmed);
    ASSERT_TRUE(stream.push({{kCellA, Kind::Free}}).applied());
    EXPECT_EQ(stateOf(tracker, kCellA), State::Free);
}

TEST_F(ObstacleTrackerTest, AMissRestartsTheConfirmingRun)
{
    makeFree();
    stream.repeat(kCellA, Kind::Hit, kDefaultObstacleConfirmAfterHits - 1);
    ASSERT_TRUE(stream.push({{kCellA, Kind::Free}}).applied());
    stream.repeat(kCellA, Kind::Hit, kDefaultObstacleConfirmAfterHits - 1);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Free);
    ASSERT_TRUE(stream.push({{kCellA, Kind::Hit}}).applied());
    EXPECT_EQ(stateOf(tracker, kCellA), State::Confirmed);
}

TEST(ObstacleTrackerCustomTest, ThresholdsFollowTheSettings)
{
    ObstacleTrackerSettings settings;
    settings.confirmAfterHits = 5;
    settings.initFreeMisses = 4;
    settings.clearAfterMisses = 1;
    ObstacleTracker tracker{settings};
    Stream stream{tracker};
    ASSERT_TRUE(tracker.bind(bindingFor(stream.layout())));

    stream.repeat(kCellA, Kind::Free, 3);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Unverified);
    stream.repeat(kCellA, Kind::Free, 1);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Free);
    stream.repeat(kCellA, Kind::Hit, 4);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Free);
    stream.repeat(kCellA, Kind::Hit, 1);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Confirmed);
    stream.repeat(kCellA, Kind::Free, 1); // A single miss clears when clearAfterMisses is 1.
    EXPECT_EQ(stateOf(tracker, kCellA), State::Free);
}

// --- No-evidence kinds -------------------------------------------------------

TEST_F(ObstacleTrackerTest, AmbiguousAndMaskedEvidencePreserveTheHitRun)
{
    ASSERT_TRUE(stream.push({{kCellA, Kind::Hit}}).applied());
    ASSERT_TRUE(stream.push({{kCellA, Kind::Ambiguous}}).applied());
    ASSERT_TRUE(stream.push({{kCellA, Kind::Hit}}).applied());
    ASSERT_TRUE(stream.push({{kCellA, Kind::Masked}}).applied());
    EXPECT_EQ(tracker.filterState(kCellA)->consecutiveHits, 2);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Unverified);
    ASSERT_TRUE(stream.push({{kCellA, Kind::Hit}}).applied());
    EXPECT_EQ(stateOf(tracker, kCellA), State::Confirmed);
}

TEST_F(ObstacleTrackerTest, AmbiguousAndMaskedEvidencePreserveTheMissRun)
{
    confirm();
    stream.repeat(kCellA, Kind::Free, kDefaultObstacleClearAfterMisses / 2);
    stream.repeat(kCellA, Kind::Masked, kDefaultObstacleClearAfterMisses * 2);
    stream.repeat(kCellA, Kind::Ambiguous, kDefaultObstacleClearAfterMisses * 2);
    const auto held = tracker.filterState(kCellA);
    EXPECT_EQ(held->state, State::Confirmed);
    EXPECT_EQ(held->consecutiveMisses, kDefaultObstacleClearAfterMisses / 2);
    stream.repeat(kCellA, Kind::Free, kDefaultObstacleClearAfterMisses - kDefaultObstacleClearAfterMisses / 2 - 1);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Confirmed);
    stream.repeat(kCellA, Kind::Free, 1);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Free);
}

TEST_F(ObstacleTrackerTest, MaskedCellsAreNeverCertifiedFree)
{
    stream.repeat(kCellA, Kind::Masked, kDefaultObstacleInitFreeMisses * 10);
    const auto cell = tracker.filterState(kCellA);
    EXPECT_EQ(cell->state, State::Unverified);
    EXPECT_EQ(cell->consecutiveHits, 0);
    EXPECT_EQ(cell->consecutiveMisses, 0);
    EXPECT_FALSE(cell->lastHitAt);
}

TEST_F(ObstacleTrackerTest, MaskedSinceRecordsTheStartOfTheMaskingRun)
{
    const auto first = stream.nextCapture();
    auto result = stream.push({{kCellA, Kind::Masked}});
    EXPECT_EQ(result.maskChanges, 1U);
    EXPECT_FALSE(result.occupancyChanged());
    EXPECT_EQ(tracker.cell(kCellA)->maskedSince, first);

    result = stream.push({{kCellA, Kind::Masked}});
    EXPECT_EQ(result.maskChanges, 0U);
    EXPECT_EQ(tracker.cell(kCellA)->maskedSince, first);
    EXPECT_EQ(tracker.snapshot()->counts.masked, 1U);

    result = stream.push({{kCellA, Kind::Ambiguous}});
    EXPECT_EQ(result.maskChanges, 1U);
    EXPECT_FALSE(tracker.cell(kCellA)->maskedSince);

    const auto second = stream.nextCapture();
    ASSERT_TRUE(stream.push({{kCellA, Kind::Masked}}).applied());
    EXPECT_EQ(tracker.cell(kCellA)->maskedSince, second);
}

TEST_F(ObstacleTrackerTest, MaskingKeepsAConfirmedObstacle)
{
    confirm();
    stream.repeat(kCellA, Kind::Masked, kDefaultObstacleClearAfterMisses * 3);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Confirmed);
}

// --- Verified Free evidence (#320 keep-out release) -----------------------

TEST_F(ObstacleTrackerTest, VerifiedFreeSinceMarksTheStartOfTheCertifyingRun)
{
    const auto first = stream.nextCapture();
    ASSERT_TRUE(stream.push({{kCellA, Kind::Free}}).applied());
    EXPECT_FALSE(tracker.cell(kCellA)->verifiedFreeSince) << "one miss does not certify";
    stream.repeat(kCellA, Kind::Free, kDefaultObstacleInitFreeMisses - 1);
    ASSERT_EQ(stateOf(tracker, kCellA), State::Free);
    EXPECT_EQ(tracker.cell(kCellA)->verifiedFreeSince, first);
    stream.repeat(kCellA, Kind::Free, 3);
    EXPECT_EQ(tracker.cell(kCellA)->verifiedFreeSince, first) << "the run start does not move";
}

TEST_F(ObstacleTrackerTest, MaskingEndsTheVerifiedFreeRunButKeepsTheFreeState)
{
    makeFree();
    ASSERT_TRUE(tracker.cell(kCellA)->verifiedFreeSince);
    stream.repeat(kCellA, Kind::Masked, 5);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Free) << "masked cells keep their state";
    EXPECT_FALSE(tracker.cell(kCellA)->verifiedFreeSince);

    // The first Free after unmasking continues the 95a miss run, but a new
    // verification needs initFreeMisses Free observations after the mask.
    const auto unmasked = stream.nextCapture();
    ASSERT_TRUE(stream.push({{kCellA, Kind::Free}}).applied());
    EXPECT_FALSE(tracker.cell(kCellA)->verifiedFreeSince);
    stream.repeat(kCellA, Kind::Free, kDefaultObstacleInitFreeMisses - 1);
    EXPECT_EQ(tracker.cell(kCellA)->verifiedFreeSince, unmasked);
}

TEST_F(ObstacleTrackerTest, AnyNonFreeEvidenceEndsTheVerifiedFreeRun)
{
    for (const auto kind : {Kind::Ambiguous, Kind::Hit, Kind::Unobservable, Kind::Masked}) {
        makeFree();
        // Clear a tentative flag left by the previous Hit iteration.
        stream.repeat(kCellA, Kind::Free, kDefaultObstacleTentativeClearMisses);
        ASSERT_TRUE(tracker.cell(kCellA)->verifiedFreeSince) << static_cast<int>(kind);
        ASSERT_TRUE(stream.push({{kCellA, kind}}).applied());
        EXPECT_FALSE(tracker.cell(kCellA)->verifiedFreeSince) << static_cast<int>(kind);
        EXPECT_EQ(tracker.filterState(kCellA)->uninterruptedMisses, 0) << static_cast<int>(kind);
    }
}

TEST_F(ObstacleTrackerTest, OnlyFreeCellsPublishVerifiedFree)
{
    confirm();
    stream.repeat(kCellA, Kind::Free, kDefaultObstacleClearAfterMisses - 1);
    ASSERT_EQ(stateOf(tracker, kCellA), State::Confirmed);
    EXPECT_FALSE(tracker.cell(kCellA)->verifiedFreeSince) << "still Confirmed";
    const auto clearing = tracker.filterState(kCellA)->uninterruptedMissesSince;
    ASSERT_TRUE(stream.push({{kCellA, Kind::Free}}).applied());
    ASSERT_EQ(stateOf(tracker, kCellA), State::Free);
    EXPECT_EQ(tracker.cell(kCellA)->verifiedFreeSince, clearing);
}

TEST_F(ObstacleTrackerTest, UnobservableDecertifiesFreeAndRestartsTheRuns)
{
    makeFree();
    const auto result = stream.push({{kCellA, Kind::Unobservable}});
    EXPECT_EQ(result.stateChanges, 1U);
    const auto cell = tracker.filterState(kCellA);
    EXPECT_EQ(cell->state, State::Unobservable);
    EXPECT_EQ(cell->consecutiveMisses, 0);

    // Seen again, it needs the full initFreeMisses run like an Unverified cell.
    stream.repeat(kCellA, Kind::Free, kDefaultObstacleInitFreeMisses - 1);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Unobservable);
    stream.repeat(kCellA, Kind::Free, 1);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Free);
}

TEST_F(ObstacleTrackerTest, UnobservableBreaksTheHitRunWithoutConfirming)
{
    stream.repeat(kCellA, Kind::Hit, kDefaultObstacleConfirmAfterHits - 1);
    stream.repeat(kCellA, Kind::Unobservable, 1);
    stream.repeat(kCellA, Kind::Hit, kDefaultObstacleConfirmAfterHits - 1);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Unobservable);
    stream.repeat(kCellA, Kind::Hit, 1);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Confirmed);
}

TEST_F(ObstacleTrackerTest, UnobservableNeverClearsAConfirmedObstacle)
{
    confirm();
    stream.repeat(kCellA, Kind::Free, kDefaultObstacleClearAfterMisses - 1);
    stream.repeat(kCellA, Kind::Unobservable, kDefaultObstacleClearAfterMisses * 2);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Confirmed);
    // The clearing run restarted, so a full run of misses is needed again.
    stream.repeat(kCellA, Kind::Free, kDefaultObstacleClearAfterMisses - 1);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Confirmed);
    stream.repeat(kCellA, Kind::Free, 1);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Free);
}

// --- Tentative guard flag ----------------------------------------------------

TEST_F(ObstacleTrackerTest, OneHitIsTentativeWithoutConfirming)
{
    const auto result = stream.push({{kCellA, Kind::Hit}});
    EXPECT_EQ(stateOf(tracker, kCellA), State::Unverified);
    EXPECT_TRUE(tentativeOf(tracker, kCellA));
    EXPECT_EQ(result.stateChanges, 0U);
    EXPECT_EQ(result.tentativeChanges, 1U);
    EXPECT_TRUE(result.occupancyChanged());
}

TEST_F(ObstacleTrackerTest, OneHitOnAFreeCellIsTentativeWithoutConfirming)
{
    makeFree();
    ASSERT_TRUE(stream.push({{kCellA, Kind::Hit}}).applied());
    EXPECT_EQ(stateOf(tracker, kCellA), State::Free);
    EXPECT_TRUE(tentativeOf(tracker, kCellA));
}

TEST_F(ObstacleTrackerTest, TentativeEndsAfterTentativeClearMisses)
{
    makeFree();
    ASSERT_TRUE(stream.push({{kCellA, Kind::Hit}}).applied());
    stream.repeat(kCellA, Kind::Free, kDefaultObstacleTentativeClearMisses - 1);
    EXPECT_TRUE(tentativeOf(tracker, kCellA));
    const auto result = stream.push({{kCellA, Kind::Free}});
    EXPECT_FALSE(tentativeOf(tracker, kCellA));
    EXPECT_EQ(result.tentativeChanges, 1U);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Free);
}

TEST_F(ObstacleTrackerTest, TentativeEndsWhenTheWindowPassesInCaptureTime)
{
    const auto hitAt = stream.nextCapture();
    ASSERT_TRUE(stream.push({{kCellA, Kind::Hit}}).applied());
    // No further evidence on the cell; only capture time advances.
    while (stream.nextCapture() - hitAt <= kDefaultObstacleTentativeWindow) {
        ASSERT_TRUE(stream.push({{kCellA, Kind::Ambiguous}}).applied());
        EXPECT_TRUE(tentativeOf(tracker, kCellA));
    }
    const auto result = stream.push({{kCellA, Kind::Ambiguous}});
    EXPECT_FALSE(tentativeOf(tracker, kCellA));
    EXPECT_EQ(result.tentativeChanges, 1U);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Unverified);
}

TEST_F(ObstacleTrackerTest, MaskingKeepsTheTentativeFlagPastTheWindow)
{
    const auto hitAt = stream.nextCapture();
    ASSERT_TRUE(stream.push({{kCellA, Kind::Hit}}).applied());
    while (stream.nextCapture() - hitAt <= kDefaultObstacleTentativeWindow * 3)
        ASSERT_TRUE(stream.push({{kCellA, Kind::Masked}}).applied());
    EXPECT_TRUE(tentativeOf(tracker, kCellA));
    EXPECT_EQ(stateOf(tracker, kCellA), State::Unverified);

    // Seen again without a hit, the window has passed and the flag ends.
    const auto result = stream.push({{kCellA, Kind::Ambiguous}});
    EXPECT_FALSE(tentativeOf(tracker, kCellA));
    EXPECT_EQ(result.tentativeChanges, 1U);
}

TEST_F(ObstacleTrackerTest, CertifyingFreeAfterAHitDoesNotReviveTentative)
{
    ASSERT_TRUE(stream.push({{kCellA, Kind::Hit}}).applied());
    stream.repeat(kCellA, Kind::Free, kDefaultObstacleInitFreeMisses);
    EXPECT_EQ(stateOf(tracker, kCellA), State::Free);
    EXPECT_FALSE(tentativeOf(tracker, kCellA));
}

// --- Atomic rejection --------------------------------------------------------

struct Rejection {
    const char* name;
    ObstacleIngestStatus status;
    ObstacleObservation observation;
    Timestamp now;
};

TEST_F(ObstacleTrackerTest, RejectedObservationsChangeNothing)
{
    // Some history first, so counters, runs and timestamps are non-trivial.
    makeFree();
    ASSERT_TRUE(stream.push({{kCellA, Kind::Hit}, {kCellB, Kind::Masked}}).applied());
    const auto before = tracker.snapshot();
    const auto beforeA = tracker.filterState(kCellA);
    const auto valid = stream.make({{kCellA, Kind::Hit}, {kCellB, Kind::Hit}});
    const auto at = valid.capturedAt;
    const auto modified = [&valid](auto mutate) {
        auto copy = valid;
        mutate(copy);
        return copy;
    };

    const auto other = layoutOf(kWidth * 2, kHeight);
    const std::vector<Rejection> rejections{
        {"cell count", ObstacleIngestStatus::MalformedObservation,
         modified([](auto& o) { o.cells.pop_back(); }), at},
        {"summary counts", ObstacleIngestStatus::MalformedObservation,
         modified([](auto& o) { ++o.counts.hit; }), at},
        {"unknown evidence", ObstacleIngestStatus::MalformedObservation,
         modified([](auto& o) { o.cells.back() = static_cast<Kind>(99); }), at},
        {"source", ObstacleIngestStatus::SourceMismatch, modified([](auto& o) { o.sourceId = "camera-1"; }), at},
        {"generation", ObstacleIngestStatus::GenerationMismatch,
         modified([](auto& o) { ++o.inputGeneration; }), at},
        {"calibration", ObstacleIngestStatus::CalibrationMismatch,
         modified([](auto& o) { o.calibrationRevision = "rev-new"; }), at},
        {"frame", ObstacleIngestStatus::FrameMismatch, modified([](auto& o) { o.frameId = "other"; }), at},
        {"layout", ObstacleIngestStatus::LayoutMismatch,
         modified([&other](auto& o) {
             o.layout = other.key();
             o.cells.assign(other.cellCount(), Kind::Free);
             o.counts = countsOf(o.cells);
         }),
         at},
        {"future", ObstacleIngestStatus::FutureTimestamp, valid, at - 1ns},
        {"expired", ObstacleIngestStatus::ExpiredObservation, valid, at + kDefaultMaxObstacleObservationAge},
        {"same capture time", ObstacleIngestStatus::OutOfOrder,
         modified([&before](auto& o) { o.capturedAt = *before->lastObservationAt; }), at},
        {"older capture time", ObstacleIngestStatus::OutOfOrder,
         modified([&before](auto& o) { o.capturedAt = *before->lastObservationAt - kPeriod; }), at},
        {"repeated sequence", ObstacleIngestStatus::OutOfOrder,
         modified([&before](auto& o) { o.frameSequence = *before->lastFrameSequence; }), at},
    };

    for (const auto& rejection : rejections) {
        SCOPED_TRACE(rejection.name);
        const auto result = tracker.ingest(rejection.observation, rejection.now);
        EXPECT_EQ(result.status, rejection.status);
        EXPECT_EQ(result.stateChanges, 0U);
        EXPECT_EQ(result.tentativeChanges, 0U);
        EXPECT_EQ(result.maskChanges, 0U);
        EXPECT_EQ(tracker.snapshot(), before);
        EXPECT_EQ(tracker.filterState(kCellA), beforeA);
    }

    // The stream continues unaffected: just inside the age limit still applies.
    EXPECT_TRUE(tracker.ingest(valid, at + kDefaultMaxObstacleObservationAge - 1ns).applied());
    EXPECT_EQ(tracker.snapshot()->appliedObservations, before->appliedObservations + 1);
}

TEST(ObstacleIngestStatusTest, EveryStatusHasAName)
{
    for (auto status = ObstacleIngestStatus::Applied; status <= ObstacleIngestStatus::OutOfOrder;
         status = static_cast<ObstacleIngestStatus>(static_cast<int>(status) + 1))
        EXPECT_STRNE(obstacleIngestStatusName(status), "unknown obstacle ingest status");
}

// --- Deterministic sequences -------------------------------------------------

// Noise on one cell, a persistent obstacle on another, then the obstacle is
// removed: frame-exact transitions, and a replay gives identical snapshots.
std::vector<std::vector<std::pair<CellId, Kind>>> noiseAndObstacleSequence()
{
    constexpr CellId noise{2};
    constexpr CellId obstacle{5};
    std::vector<std::vector<std::pair<CellId, Kind>>> frames;
    const auto frame = [&frames, noise, obstacle](Kind noiseKind, Kind obstacleKind) {
        frames.push_back({{noise, noiseKind}, {obstacle, obstacleKind}});
    };
    // Warm-up: both cells certified Free.
    for (int i = 0; i < kDefaultObstacleInitFreeMisses; ++i) frame(Kind::Free, Kind::Free);
    // Flickering noise never forms a run; the obstacle appears and persists.
    for (int i = 0; i < 6; ++i) frame(i % 2 == 0 ? Kind::Hit : Kind::Free, Kind::Hit);
    // The obstacle is removed; noise stays quiet.
    for (int i = 0; i < kDefaultObstacleClearAfterMisses; ++i) frame(Kind::Free, Kind::Free);
    return frames;
}

std::vector<DetectedOccupancy> replay(const std::vector<std::vector<std::pair<CellId, Kind>>>& frames)
{
    ObstacleTracker tracker;
    Stream stream{tracker};
    EXPECT_TRUE(tracker.bind(bindingFor(stream.layout())));
    std::vector<DetectedOccupancy> snapshots;
    for (const auto& frame : frames) {
        auto observation = stream.make({});
        for (const auto& [cell, kind] : frame) observation.cells[cell.value()] = kind;
        observation.counts = countsOf(observation.cells);
        EXPECT_TRUE(stream.push(observation).applied());
        snapshots.push_back(*tracker.snapshot());
    }
    return snapshots;
}

TEST(ObstacleTrackerSequenceTest, TransientNoiseNeverPersistsAndARemovedObstacleClearsOnSchedule)
{
    constexpr CellId noise{2};
    constexpr CellId obstacle{5};
    const auto frames = noiseAndObstacleSequence();
    const auto snapshots = replay(frames);
    ASSERT_EQ(snapshots.size(), frames.size());

    const auto warmUp = static_cast<std::size_t>(kDefaultObstacleInitFreeMisses);
    const auto confirmedAt = warmUp + kDefaultObstacleConfirmAfterHits - 1;
    const auto removedAt = warmUp + 6;
    const auto clearedAt = removedAt + kDefaultObstacleClearAfterMisses - 1;
    for (std::size_t i = 0; i < snapshots.size(); ++i) {
        SCOPED_TRACE(i);
        const auto& noiseCell = snapshots[i].cells[noise.value()];
        const auto& obstacleCell = snapshots[i].cells[obstacle.value()];
        // The noise cell is never a persistent obstacle, only tentative right after a hit.
        EXPECT_NE(noiseCell.state, State::Confirmed);
        const bool obstacleConfirmed = i >= confirmedAt && i < clearedAt;
        EXPECT_EQ(obstacleCell.state == State::Confirmed, obstacleConfirmed);
        if (i >= clearedAt) {
            EXPECT_EQ(obstacleCell.state, State::Free);
        }
        EXPECT_EQ(snapshots[i].counts.confirmed, obstacleConfirmed ? 1U : 0U);
    }
    EXPECT_TRUE(snapshots[warmUp].cells[noise.value()].tentative);

    // Replaying the same evidence gives identical snapshots, frame by frame.
    EXPECT_EQ(replay(frames), snapshots);
}

TEST(ObstacleTrackerSequenceTest, SnapshotCountsMatchTheCells)
{
    ObstacleTracker tracker;
    Stream stream{tracker};
    ASSERT_TRUE(tracker.bind(bindingFor(stream.layout())));
    for (int i = 0; i < kDefaultObstacleConfirmAfterHits; ++i)
        ASSERT_TRUE(stream.push({{CellId{0}, Kind::Hit}, {CellId{1}, Kind::Free}, {CellId{2}, Kind::Masked},
                                 {CellId{3}, Kind::Unobservable}})
                        .applied());
    const auto snapshot = tracker.snapshot();
    ASSERT_TRUE(snapshot);
    std::map<State, std::size_t> states;
    std::size_t tentative = 0;
    std::size_t masked = 0;
    for (const auto& cell : snapshot->cells) {
        ++states[cell.state];
        tentative += cell.tentative ? 1U : 0U;
        masked += cell.maskedSince ? 1U : 0U;
    }
    EXPECT_EQ(snapshot->counts.confirmed, states[State::Confirmed]);
    EXPECT_EQ(snapshot->counts.free, states[State::Free]);
    EXPECT_EQ(snapshot->counts.unverified, states[State::Unverified]);
    EXPECT_EQ(snapshot->counts.unobservable, states[State::Unobservable]);
    EXPECT_EQ(snapshot->counts.tentative, tentative);
    EXPECT_EQ(snapshot->counts.masked, masked);
    EXPECT_EQ(snapshot->counts.confirmed, 1U);
    EXPECT_EQ(snapshot->counts.free, 1U);
    EXPECT_EQ(snapshot->counts.masked, 1U);
    EXPECT_EQ(snapshot->counts.unobservable, 1U);
    EXPECT_EQ(snapshot->counts.unverified, 5U);
    EXPECT_EQ(snapshot->appliedObservations, static_cast<std::uint64_t>(kDefaultObstacleConfirmAfterHits));
}

} // namespace
} // namespace micro_robot
