// Host tests of the CodeCell battery conversion, the firmware's failure-aware eight-sample mean
// and the provisional bench evidence the battery-bench image publishes under (#309). The
// conversion is the pinned CodeCell 2.0.4 formula (adc_mV * 2 + 65); these tests pin that
// arithmetic, the mean, and how the production BatteryMonitor configuration treats typical
// LiPo readings. They do not establish the accuracy of the reading on the board (#154/#238).
#include "telemetry/BatteryMonitor.hpp"
#include "telemetry/CodeCellBattery.hpp"
#include <gtest/gtest.h>
#include <cstddef>
#include <cstdint>
#include <optional>

using namespace codecell;
using namespace codecell::telemetry;
using namespace std::chrono_literals;

namespace {
// Stands in for CodeCellBatterySensor: one ADC conversion per read, through the mean.
class FakeAdcSensor final : public IBatterySensor {
public:
    std::uint32_t adcMillivolts{0};
    CodeCellBatteryAverage average;
    std::optional<std::uint16_t> readMillivolts() noexcept override { return average.push(adcMillivolts); }
};

// The sensor's result set directly, for the evidence tests (no averaging between steps).
class FakeMeanSensor final : public IBatterySensor {
public:
    std::optional<std::uint16_t> millivolts{};
    std::optional<std::uint16_t> readMillivolts() noexcept override { return millivolts; }
};

constexpr std::uint32_t kAdcFor3700 = 1817;  // 2 * 1817 + 65 = 3699 mV.
constexpr std::uint16_t k3700 = 3699;

void fill(CodeCellBatteryAverage& average, std::uint32_t adcMillivolts)
{
    for (std::size_t i = 0; i < kCodeCellBatteryAverageSamples; ++i) (void)average.push(adcMillivolts);
}
} // namespace

TEST(CodeCellBatteryTest, ConversionMatchesTheCodeCellLibraryFormula)
{
    EXPECT_EQ(codeCellBatteryMillivolts(0), 65);
    EXPECT_EQ(codeCellBatteryMillivolts(1000), 2065);
    EXPECT_EQ(codeCellBatteryMillivolts(1918), 3901);
    EXPECT_EQ(codeCellBatteryMillivolts(2067), 4199);
}

TEST(CodeCellBatteryTest, ConversionNeverWrapsAndOverflowIsUnrepresentable)
{
    constexpr std::uint32_t kLargestRepresentable = (kUnrepresentableMillivolts - kCodeCellBatteryOffsetMillivolts - 1)
        / kCodeCellBatteryDividerRatio;
    EXPECT_LT(codeCellBatteryMillivolts(kLargestRepresentable), kUnrepresentableMillivolts);
    EXPECT_EQ(codeCellBatteryMillivolts(kLargestRepresentable + 1), kUnrepresentableMillivolts);
    EXPECT_EQ(codeCellBatteryMillivolts(0xFFFFFFFFU), kUnrepresentableMillivolts);
}

TEST(CodeCellBatteryTest, ArduinoZeroIsAFailedReadNotAVoltage)
{
    // analogReadMilliVolts() returns 0 on ADC init, calibration or conversion failure.
    EXPECT_EQ(codeCellBatteryReading(0), std::nullopt);
    EXPECT_EQ(codeCellBatteryReading(1), std::optional<std::uint16_t>{67});
    EXPECT_EQ(codeCellBatteryReading(1918), std::optional<std::uint16_t>{3901});
    EXPECT_EQ(codeCellBatteryReading(0xFFFFFFFFU), std::optional<std::uint16_t>{kUnrepresentableMillivolts});
}

TEST(CodeCellBatteryTest, MeanAveragesOnlyTheFilledSlots)
{
    CodeCellBatteryAverage average;
    EXPECT_EQ(average.filled(), 0U);
    EXPECT_EQ(average.push(1918), std::optional<std::uint16_t>{3901});  // Not diluted by empty slots.
    EXPECT_EQ(average.push(1818), std::optional<std::uint16_t>{3801});  // (3901 + 3701) / 2.
    EXPECT_EQ(average.filled(), 2U);
}

TEST(CodeCellBatteryTest, MeanKeepsTheLastEightReadings)
{
    CodeCellBatteryAverage average;
    fill(average, 1918);  // 3901.
    EXPECT_EQ(average.filled(), kCodeCellBatteryAverageSamples);
    EXPECT_EQ(average.push(1518), std::optional<std::uint16_t>{(7 * 3901 + 3101) / 8});
    for (std::size_t i = 1; i < kCodeCellBatteryAverageSamples; ++i) (void)average.push(1518);
    EXPECT_EQ(average.push(1518), std::optional<std::uint16_t>{3101});  // The old readings have left.
    EXPECT_EQ(average.filled(), kCodeCellBatteryAverageSamples);
}

TEST(CodeCellBatteryTest, AFailedConversionIsReportedAndNeverEntersTheMean)
{
    // #349 review: the library enters a failed conversion as 65 mV, so at 3700 mV its mean
    // falls to about 3246 mV. Here the failure is a failed read and the mean is unchanged.
    CodeCellBatteryAverage average;
    fill(average, kAdcFor3700);
    EXPECT_EQ(average.push(0), std::nullopt);
    EXPECT_EQ(average.push(kAdcFor3700), std::optional<std::uint16_t>{k3700});
    EXPECT_EQ(average.filled(), kCodeCellBatteryAverageSamples);
}

TEST(CodeCellBatteryTest, AnUnrepresentableConversionIsNotEntered)
{
    CodeCellBatteryAverage average;
    fill(average, kAdcFor3700);
    EXPECT_EQ(average.push(0xFFFFFFFFU), std::optional<std::uint16_t>{kUnrepresentableMillivolts});
    EXPECT_EQ(average.push(kAdcFor3700), std::optional<std::uint16_t>{k3700});
}

TEST(CodeCellBatteryTest, EightConsecutiveFailuresEmptyTheMean)
{
    CodeCellBatteryAverage average;
    fill(average, 1918);
    for (std::size_t i = 0; i + 1 < kCodeCellBatteryAverageSamples; ++i) EXPECT_EQ(average.push(0), std::nullopt);
    EXPECT_EQ(average.filled(), kCodeCellBatteryAverageSamples);  // Seven: still kept.
    (void)average.push(kAdcFor3700);                               // A success resets the run.
    for (std::size_t i = 0; i < kCodeCellBatteryAverageSamples; ++i) EXPECT_EQ(average.push(0), std::nullopt);
    EXPECT_EQ(average.filled(), 0U);
    for (int i = 0; i < 100; ++i) EXPECT_EQ(average.push(0), std::nullopt);  // Stays empty, no overflow.
    EXPECT_EQ(average.push(kAdcFor3700), std::optional<std::uint16_t>{k3700});  // No pre-outage readings.
}

TEST(CodeCellBatteryTest, ProductionConfigurationCountsAnAdcFailureWithoutAFalseLow)
{
    FakeAdcSensor sensor;
    BatteryMonitor monitor{kProvisionalCodeCellBatteryEvidence, &sensor};
    sensor.adcMillivolts = kAdcFor3700;
    for (int i = 0; i < 8; ++i) monitor.sample(1s + i * 100ms);
    ASSERT_EQ(monitor.assess(1700ms).quality, BatteryQuality::Valid);
    sensor.adcMillivolts = 0;
    monitor.sample(1800ms);
    const auto failed = monitor.assess(1800ms);
    EXPECT_EQ(failed.quality, BatteryQuality::ReadFailed);
    EXPECT_FALSE(failed.telemetryMillivolts);
    EXPECT_FALSE(failed.low);
    EXPECT_EQ(monitor.readFailures(), 1U);
    EXPECT_EQ(monitor.samples(), 9U);
    EXPECT_EQ(monitor.lastRawMillivolts(), std::optional<std::uint16_t>{k3700});  // The last successful mean.
    // The next eight readings are not pulled towards 65 mV: no false low, the value is unchanged.
    sensor.adcMillivolts = kAdcFor3700;
    for (int i = 0; i < 8; ++i) {
        const auto at = 1900ms + i * 100ms;
        monitor.sample(at);
        const auto a = monitor.assess(at);
        EXPECT_EQ(a.quality, BatteryQuality::Valid) << i;
        EXPECT_EQ(a.telemetryMillivolts, std::optional<std::uint16_t>{k3700}) << i;
        EXPECT_FALSE(a.low) << i;
    }
}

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
    FakeMeanSensor sensor;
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
    FakeMeanSensor sensor;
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
    FakeMeanSensor sensor;
    BatteryMonitor monitor{kProvisionalCodeCellBatteryEvidence, &sensor};
    sensor.millivolts = 67;  // 1 mV at the pin: nothing on the divider.
    monitor.sample(1s);
    EXPECT_EQ(monitor.assess(1s).quality, BatteryQuality::Implausible);
    EXPECT_FALSE(monitor.assess(1s).telemetryMillivolts);
    EXPECT_EQ(monitor.lastRawMillivolts(), std::optional<std::uint16_t>{67});  // Still diagnostic.
    EXPECT_EQ(monitor.readFailures(), 0U);
    sensor.millivolts = 4865;  // Above the plausible range.
    monitor.sample(2s);
    EXPECT_EQ(monitor.assess(2s).quality, BatteryQuality::Implausible);
    sensor.millivolts = 3901;
    monitor.sample(3s);
    EXPECT_EQ(monitor.assess(3s + 500ms).quality, BatteryQuality::Valid);
    EXPECT_EQ(monitor.assess(3s + 501ms).quality, BatteryQuality::Stale);
}
