#include "planning/CollisionChecker.hpp"

#include "PlanningTestGeometry.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <random>
#include <vector>

namespace micro_robot {
namespace {

using namespace planning_test;

constexpr double kFive = 0.005;
const WorkspaceBounds kTable{Meters{0.3}, Meters{0.2}, {Meters{-0.1}, Meters{-0.05}}};
const RobotFootprint kFootprint{Meters{0.012}, Meters{0.004}};

std::shared_ptr<const ClearanceField> shared(ClearanceField field)
{
    return std::make_shared<const ClearanceField>(std::move(field));
}

CollisionChecker checkerFor(std::shared_ptr<const ClearanceField> field, const RobotFootprint& footprint,
                            std::vector<KeepOutDisc> discs = {})
{
    auto built = CollisionChecker::create(std::move(field), footprint, std::move(discs));
    if (!built) throw std::logic_error("test checker rejected");
    return *built.checker;
}

std::vector<ObstaclePolygon> randomObstacles(std::mt19937& rng, const WorkspaceBounds& bounds, int count)
{
    std::vector<ObstaclePolygon> shapes;
    const WorldPoint2D low = bounds.minimum();
    std::uniform_real_distribution<double> x(low.x.value + 0.03, bounds.maximum().x.value - 0.03);
    std::uniform_real_distribution<double> y(low.y.value + 0.03, bounds.maximum().y.value - 0.03);
    for (int i = 0; i < count; ++i) shapes.push_back(randomStar(rng, pt(x(rng), y(rng)), 0.025, bounds));
    return shapes;
}

TEST(CollisionCheckerTest, CreationRejectsInvalidInputsInOrder)
{
    const auto field = shared(fieldFor(kTable, kFive, {}));
    EXPECT_EQ(CollisionChecker::create(nullptr, kFootprint).error, CollisionCheckerError::MissingField);
    EXPECT_EQ(CollisionChecker::create(field, {Meters{0.0}, Meters{0.0}}).error,
              CollisionCheckerError::InvalidFootprint);
    EXPECT_EQ(CollisionChecker::create(field, kFootprint, {{pt(0.0, std::nan("")), Meters{0.01}}}).error,
              CollisionCheckerError::InvalidKeepOutDisc);
    EXPECT_EQ(CollisionChecker::create(field, kFootprint, {{pt(0.0, 0.0), Meters{-0.01}}}).error,
              CollisionCheckerError::InvalidKeepOutDisc);
    EXPECT_EQ(CollisionChecker::create(field, kFootprint,
                                       std::vector<KeepOutDisc>(kMaxKeepOutDiscs + 1, {pt(0.0, 0.0), Meters{0.01}}))
                  .error,
              CollisionCheckerError::TooManyKeepOutDiscs);
    EXPECT_TRUE(CollisionChecker::create(field, kFootprint, {{pt(0.0, 0.0), Meters{0.0}}}));
}

TEST(CollisionCheckerTest, SegmentsAgreeExactlyWithTheInflatedGrid)
{
    std::mt19937 rng{7};
    for (int trial = 0; trial < 12; ++trial) {
        const auto field = shared(fieldFor(kTable, kFive, randomObstacles(rng, kTable, 3)));
        const CollisionChecker checker = checkerFor(field, kFootprint);
        const CellLayer<std::uint8_t> inflated = field->inflate(kFootprint);
        std::vector<CellId> cells;
        for (int sample = 0; sample < 300; ++sample) {
            const WorldPoint2D a = randomPoint(rng, kTable);
            // Mix long and short segments, including zero length.
            const WorldPoint2D b = sample % 3 == 0 ? a : randomPoint(rng, kTable);
            ASSERT_TRUE(field->layout().coverSegment(a, b, cells));
            bool admissible = true;
            for (const CellId cell : cells) admissible = admissible && inflated.at(cell) == 0;
            const CollisionCheck check = checker.segment(a, b);
            ASSERT_TRUE(check.minExcess);
            ASSERT_EQ(check.clear(), admissible);
            ASSERT_EQ(check.status, admissible ? CollisionStatus::Clear : CollisionStatus::Blocked);
        }
    }
}

TEST(CollisionCheckerTest, AcceptedRobotCentrePathsKeepTheConfiguredClearance)
{
    // Stand-in for "a planned robot-centre path maintains configured clearance"
    // until A* (#92): any polyline whose segments the checker accepts keeps at
    // least radius + margin from every obstacle and table edge at every point.
    std::mt19937 rng{1234};
    std::size_t accepted = 0;
    for (const double cellSize : {kFive, 0.01}) {
        for (int trial = 0; trial < 10; ++trial) {
            const std::vector<ObstaclePolygon> shapes = randomObstacles(rng, kTable, 3);
            const auto field = shared(fieldFor(kTable, cellSize, shapes));
            const CollisionChecker checker = checkerFor(field, kFootprint);
            for (int sample = 0; sample < 400; ++sample) {
                const WorldPoint2D a = randomPoint(rng, kTable);
                const WorldPoint2D b = randomPoint(rng, kTable);
                if (!checker.segment(a, b).clear()) continue;
                ++accepted;
                constexpr int kSteps = 200;
                for (int i = 0; i <= kSteps; ++i) {
                    const double t = static_cast<double>(i) / kSteps;
                    const WorldPoint2D p = pt(a.x.value + t * (b.x.value - a.x.value),
                                              a.y.value + t * (b.y.value - a.y.value));
                    ASSERT_GE(trueClearance(p, shapes, kTable), kFootprint.required().value - 1e-15);
                }
            }
        }
    }
    EXPECT_GT(accepted, 100U);
}

TEST(CollisionCheckerTest, PointsReportBoundsAndInputFailuresExplicitly)
{
    const auto field = shared(fieldFor(kTable, kFive, {}));
    const CollisionChecker checker = checkerFor(field, kFootprint);
    EXPECT_EQ(checker.point(pt(-0.2, 0.0)).status, CollisionStatus::OutOfBounds);
    EXPECT_FALSE(checker.point(pt(-0.2, 0.0)).minExcess);
    EXPECT_EQ(checker.point(pt(std::nan(""), 0.0)).status, CollisionStatus::InvalidInput);
    EXPECT_TRUE(checker.point(pt(0.05, 0.05)).clear());
    // On the table edge the robot disc would leave the table.
    EXPECT_EQ(checker.point(kTable.minimum()).status, CollisionStatus::Blocked);
    EXPECT_LT(checker.point(kTable.minimum()).minExcess->value, 0.0);

    EXPECT_EQ(checker.segment(pt(0.0, 0.0), pt(0.25, 0.0)).status, CollisionStatus::OutOfBounds);
    EXPECT_EQ(checker.segment(pt(0.0, 0.0), pt(0.0, std::numeric_limits<double>::infinity())).status,
              CollisionStatus::InvalidInput);
}

TEST(CollisionCheckerTest, KeepOutDiscsCountTheSafetyMarginOnce)
{
    const auto field = shared(fieldFor(kTable, kFive, {}));
    const KeepOutDisc other{pt(0.05, 0.05), Meters{0.02}};
    const CollisionChecker checker = checkerFor(field, kFootprint, {other});
    // Exactly r + R_j + m between centres is admissible; r + R_j + 2m would be double counting.
    const double contact = kFootprint.radius.value + other.radius.value + kFootprint.safetyMargin.value;
    const CollisionCheck atContact = checker.point(pt(0.05 + contact + 1e-12, 0.05));
    EXPECT_TRUE(atContact.clear());
    EXPECT_NEAR(atContact.minExcess->value, 0.0, 1e-9);
    EXPECT_EQ(checker.point(pt(0.05 + contact - 1e-6, 0.05)).status, CollisionStatus::Blocked);
    EXPECT_NEAR(checker.point(pt(0.05 + contact - 1e-6, 0.05)).minExcess->value, -1e-6, 1e-12);

    // Segments use the exact distance from the disc centre to the closed segment.
    EXPECT_TRUE(checker.segment(pt(0.0, 0.05 + contact + 1e-9), pt(0.1, 0.05 + contact + 1e-9)).clear());
    EXPECT_FALSE(checker.segment(pt(0.0, 0.05 + contact - 1e-6), pt(0.1, 0.05 + contact - 1e-6)).clear());
    // The closest point is a segment endpoint here.
    EXPECT_TRUE(checker.segment(pt(0.05 + contact + 1e-9, 0.05), pt(0.12, 0.05)).clear());
    EXPECT_FALSE(checker.segment(pt(0.05 + contact - 1e-6, 0.05), pt(0.12, 0.05)).clear());
}

TEST(CollisionCheckerTest, ArcPointsAreExactForStraightAndCircularMotion)
{
    const Pose2D start{Meters{0.01}, Meters{-0.02}, Radians{std::numbers::pi / 2}};
    const WorldPoint2D straight = CollisionChecker::arcPoint(start, 0.0, 0.05);
    EXPECT_NEAR(straight.x.value, 0.01, 1e-15);
    EXPECT_NEAR(straight.y.value, 0.03, 1e-15);
    // Quarter circle of radius 0.04 m turning left from heading +Y ends at (-0.03, 0.02).
    const WorldPoint2D quarter = CollisionChecker::arcPoint(start, 25.0, std::numbers::pi / 2 * 0.04);
    EXPECT_NEAR(quarter.x.value, -0.03, 1e-15);
    EXPECT_NEAR(quarter.y.value, 0.02, 1e-15);
    // Reversing along the same circle.
    const WorldPoint2D back = CollisionChecker::arcPoint(start, 25.0, -std::numbers::pi / 2 * 0.04);
    EXPECT_NEAR(back.x.value, -0.03, 1e-15);
    EXPECT_NEAR(back.y.value, -0.06, 1e-15);
    // Tiny curvature converges to the straight line.
    const WorldPoint2D nearlyStraight = CollisionChecker::arcPoint(start, 1e-12, 0.05);
    EXPECT_NEAR(nearlyStraight.x.value, 0.01, 1e-14);
    EXPECT_NEAR(nearlyStraight.y.value, 0.03, 1e-14);
}

TEST(CollisionCheckerTest, ArcsIncludeBothEndpointsAndTheHalfSpacingBound)
{
    const auto field = shared(fieldFor(kTable, kFive, {}));
    const double required = kFootprint.required().value;
    // Straight 0.1 m drive along +X from (-0.05, 0.05), sampled about every 2.5 mm.
    const Pose2D start{Meters{-0.05}, Meters{0.05}, Radians{0.0}};
    const Meters length{0.1};
    const double intervals = std::ceil(length.value / (kArcSampleSpacingCells * kFive));
    const double halfSpacing = 0.5 * length.value / intervals;
    const WorldPoint2D middle = CollisionChecker::arcPoint(start, 0.0, length.value * std::floor(intervals / 2) / intervals);

    // A disc just past the final sample blocks only the end point.
    const WorldPoint2D end = CollisionChecker::arcPoint(start, 0.0, length.value);
    const KeepOutDisc atEnd{pt(end.x.value + required + 0.001, end.y.value), Meters{0.0}};
    EXPECT_EQ(checkerFor(field, kFootprint, {atEnd}).arc(start, 0.0, length).status, CollisionStatus::Blocked);
    // A disc just behind the start blocks it through the start sample.
    const KeepOutDisc atStart{pt(start.x.value - required - 0.001, start.y.value), Meters{0.0}};
    EXPECT_EQ(checkerFor(field, kFootprint, {atStart}).arc(start, 0.0, length).status, CollisionStatus::Blocked);

    // Beside a sample: clear only once the disc is half a spacing farther than required.
    const auto beside = [&](double gap) {
        return KeepOutDisc{pt(middle.x.value, middle.y.value + required + gap), Meters{0.0}};
    };
    EXPECT_TRUE(checkerFor(field, kFootprint, {beside(halfSpacing + 1e-9)}).arc(start, 0.0, length).clear());
    EXPECT_FALSE(checkerFor(field, kFootprint, {beside(halfSpacing - 1e-6)}).arc(start, 0.0, length).clear());
    // The segment rule has no sampling gap: the same disc passes it.
    EXPECT_TRUE(checkerFor(field, kFootprint, {beside(1e-9)}).segment(pt(-0.05, 0.05), end).clear());

    // A zero-length arc is a single point check with no spacing penalty.
    const CollisionChecker plain = checkerFor(field, kFootprint);
    const CollisionCheck zero = plain.arc(start, 3.0, Meters{0.0});
    ASSERT_TRUE(zero.clear());
    EXPECT_DOUBLE_EQ(zero.minExcess->value, plain.point(pt(-0.05, 0.05)).minExcess->value);
}

TEST(CollisionCheckerTest, ArcsReportBoundsInputAndSampleLimitExplicitly)
{
    const auto field = shared(fieldFor(kTable, kFive, {}));
    const CollisionChecker checker = checkerFor(field, kFootprint);
    const Pose2D start{Meters{0.0}, Meters{0.0}, Radians{0.0}};
    EXPECT_EQ(checker.arc(start, 0.0, Meters{0.5}).status, CollisionStatus::OutOfBounds);
    EXPECT_EQ(checker.arc(start, std::nan(""), Meters{0.01}).status, CollisionStatus::InvalidInput);
    EXPECT_EQ(checker.arc({Meters{0.0}, Meters{0.0}, Radians{std::numeric_limits<double>::infinity()}}, 0.0,
                          Meters{0.01})
                  .status,
              CollisionStatus::InvalidInput);
    // Circling in place far longer than the sample cap allows is refused, not truncated.
    const double tooLong = (kMaxArcSamples + 1) * kArcSampleSpacingCells * kFive;
    EXPECT_EQ(checker.arc(start, 50.0, Meters{tooLong}).status, CollisionStatus::SampleLimitExceeded);
    EXPECT_EQ(checker.arc(start, 50.0, Meters{1e300}).status, CollisionStatus::SampleLimitExceeded);
}

TEST(CollisionCheckerTest, AcceptedArcsKeepTheConfiguredClearanceEverywhere)
{
    std::mt19937 rng{88};
    std::size_t accepted = 0;
    std::uniform_real_distribution<double> heading(-std::numbers::pi, std::numbers::pi);
    std::uniform_real_distribution<double> curvature(-40.0, 40.0);
    std::uniform_real_distribution<double> length(-0.15, 0.15);
    for (int trial = 0; trial < 10; ++trial) {
        const std::vector<ObstaclePolygon> shapes = randomObstacles(rng, kTable, 3);
        const auto field = shared(fieldFor(kTable, kFive, shapes));
        const KeepOutDisc other{randomPoint(rng, kTable), Meters{0.015}};
        const CollisionChecker checker = checkerFor(field, kFootprint, {other});
        for (int sample = 0; sample < 300; ++sample) {
            const WorldPoint2D p = randomPoint(rng, kTable);
            const Pose2D start{p.x, p.y, Radians{heading(rng)}};
            const double k = curvature(rng);
            const double l = length(rng);
            if (!checker.arc(start, k, Meters{l}).clear()) continue;
            ++accepted;
            constexpr int kSteps = 1000;
            for (int i = 0; i <= kSteps; ++i) {
                const WorldPoint2D q = CollisionChecker::arcPoint(start, k, l * i / kSteps);
                ASSERT_GE(trueClearance(q, shapes, kTable), kFootprint.required().value - 1e-12);
                const double toOther = std::hypot(q.x.value - other.centre.x.value, q.y.value - other.centre.y.value);
                ASSERT_GE(toOther, kFootprint.required().value + other.radius.value - 1e-12);
            }
        }
    }
    EXPECT_GT(accepted, 50U);
}

} // namespace
} // namespace micro_robot
