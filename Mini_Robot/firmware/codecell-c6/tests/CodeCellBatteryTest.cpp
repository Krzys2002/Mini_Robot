// Host tests of the provisional bench evidence the battery-bench image publishes the CodeCell
// 2.0.4 BatteryVoltageRead() mean under (#309): how the production BatteryMonitor configuration
// treats typical LiPo readings. The conversion itself runs inside the vendor library on the
// board; these tests do not establish the accuracy of the reading (#154/#238).
#include "telemetry/BatteryMonitor.hpp"
#include "telemetry/CodeCellBattery.hpp"
#include <gtest/gtest.h>
#include <cstdint>
#include <optional>

using namespace codecell;
using namespace codecell::telemetry;
using namespace std::chrono_literals;

namespace {
// Stands in for CodeCellBatterySensor: the library's mean in millivolts, never a failure.
class FakeLibrarySensor final : public IBatterySensor {
public:
    std::uint16_t millivolts{0};
    std::optional<std::uint16_t> readMillivolts() noexcept override { return millivolts; }
};
} // namespace

TEST(CodeCellBatteryTest, ProvisionalEvidenceIsUsableAndKeepsItsDocumentedBounds)
{
    constexpr auto e = kProvisionalCodeCellBatteryEvidence;
    static_assert(isUsable(e));
    EXPECT_EQ(e.minPlausibleMillivolts, 3000);
    EXPECT_EQ(e.maxPlausibleMillivolts, 4400);
    EXPECT_EQ(e.lowEnterMillivolts, 3350);
    EXPECT_EQ(e.lowExitMillivolts, 3450);
    EXPECT_EQ(e.maxSampleAge, 500ms);
}

TEST(CodeCellBatteryTest, ProductionConfigurationPublishesAChargedCellWithoutTheLowFlag)
{
    FakeLibrarySensor sensor;
    BatteryMonitor monitor{kProvisionalCodeCellBatteryEvidence, &sensor};
    ASSERT_TRUE(monitor.validated());
    sensor.millivolts = 3901;
    monitor.sample(1s);
    const auto a = monitor.assess(1s);
    EXPECT_EQ(a.quality, BatteryQuality::Valid);
    EXPECT_EQ(a.telemetryMillivolts, std::optional<std::uint16_t>{3901});
    EXPECT_FALSE(a.low);
}

TEST(CodeCellBatteryTest, ProductionConfigurationSetsAndClearsTheLowFlagWithHysteresis)
{
    FakeLibrarySensor sensor;
    BatteryMonitor monitor{kProvisionalCodeCellBatteryEvidence, &sensor};
    sensor.millivolts = 3345;  // Below 3350.
    monitor.sample(1s);
    EXPECT_TRUE(monitor.assess(1s).low);
    sensor.millivolts = 3425;  // Inside the hysteresis band, stays low.
    monitor.sample(1100ms);
    EXPECT_TRUE(monitor.assess(1100ms).low);
    sensor.millivolts = 3465;  // Above 3450, clears.
    monitor.sample(1200ms);
    EXPECT_FALSE(monitor.assess(1200ms).low);
}

TEST(CodeCellBatteryTest, ProductionConfigurationWithholdsImplausibleAndStaleReadings)
{
    FakeLibrarySensor sensor;
    BatteryMonitor monitor{kProvisionalCodeCellBatteryEvidence, &sensor};
    sensor.millivolts = 65;  // The library offset alone: nothing on the divider.
    monitor.sample(1s);
    EXPECT_EQ(monitor.assess(1s).quality, BatteryQuality::Implausible);
    EXPECT_FALSE(monitor.assess(1s).telemetryMillivolts);
    EXPECT_EQ(monitor.lastRawMillivolts(), std::optional<std::uint16_t>{65});  // Still diagnostic.
    EXPECT_EQ(monitor.readFailures(), 0U);
    sensor.millivolts = 4865;  // Above the plausible range.
    monitor.sample(2s);
    EXPECT_EQ(monitor.assess(2s).quality, BatteryQuality::Implausible);
    sensor.millivolts = 3901;
    monitor.sample(3s);
    EXPECT_EQ(monitor.assess(3s + 500ms).quality, BatteryQuality::Valid);
    EXPECT_EQ(monitor.assess(3s + 501ms).quality, BatteryQuality::Stale);
}
