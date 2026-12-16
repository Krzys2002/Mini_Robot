// Host tests of the CodeCell power state and battery level port (#309 battery-bench image).
// The expectations follow the pinned CodeCell 2.0.4 source (CodeCell::Run power check and
// BatteryLevelRead, commit 795616b). They pin the port, not the accuracy of the vendor scale on
// this pack (#238).
#include "telemetry/CodeCellPower.hpp"
#include <gtest/gtest.h>
#include <cstdint>

using namespace codecell::telemetry;
using S = CodeCellPowerState;

namespace {
constexpr std::uint16_t kUsbRail = 4300;   // Above the library's 4190 mV USB voltage.
constexpr std::uint16_t kHealthy = 3900;   // Battery in range.
constexpr std::uint16_t kLow = 3300;       // Below the library's 3350 mV minimum.
} // namespace

TEST(CodeCellPowerTest, StateCodesMatchTheLibrary)
{
    EXPECT_EQ(static_cast<int>(S::OnBattery), 0);
    EXPECT_EQ(static_cast<int>(S::UsbPower), 1);
    EXPECT_EQ(static_cast<int>(S::Initializing), 2);
    EXPECT_EQ(static_cast<int>(S::BatteryLow), 3);
    EXPECT_EQ(static_cast<int>(S::Charged), 4);
    EXPECT_EQ(static_cast<int>(S::Charging), 5);
}

TEST(CodeCellPowerTest, StartsInitializingWithAnUnknownLevel)
{
    const CodeCellPowerTracker tracker;
    EXPECT_EQ(tracker.status().state, S::Initializing);
    EXPECT_EQ(tracker.status().level, kCodeCellLevelUnknown);
    EXPECT_EQ(tracker.checks(), 0U);
}

TEST(CodeCellPowerTest, BootOnBatteryRunsAtOnceAndReportsTheVendorLevel)
{
    CodeCellPowerTracker tracker;
    tracker.check(kHealthy, false);
    EXPECT_EQ(tracker.status().state, S::OnBattery);
    EXPECT_EQ(tracker.status().level, kHealthy / 8 - 408);  // 79 %.
    EXPECT_EQ(tracker.checks(), 1U);
}

TEST(CodeCellPowerTest, BootOnUsbWithoutBatteryIsUsbPowerAndStaysThere)
{
    CodeCellPowerTracker tracker;
    tracker.check(kUsbRail, false);
    EXPECT_EQ(tracker.status().state, S::UsbPower);
    EXPECT_EQ(tracker.status().level, kCodeCellLevelUsb);
    tracker.check(kUsbRail, false);
    EXPECT_EQ(tracker.status().state, S::UsbPower);
}

TEST(CodeCellPowerTest, ChargePinLowIsChargingWhateverTheVoltage)
{
    CodeCellPowerTracker tracker;
    tracker.check(kHealthy, true);
    EXPECT_EQ(tracker.status().state, S::Charging);
    EXPECT_EQ(tracker.status().level, kCodeCellLevelCharging);
}

TEST(CodeCellPowerTest, ChargingEndsChargedWhileUsbHoldsTheRailHigh)
{
    CodeCellPowerTracker tracker;
    tracker.check(4150, true);
    tracker.check(kUsbRail, false);  // Charger done, USB still present.
    EXPECT_EQ(tracker.status().state, S::Charged);
    EXPECT_EQ(tracker.status().level, kCodeCellLevelFull);
    tracker.check(kUsbRail, false);
    EXPECT_EQ(tracker.status().state, S::Charged);
}

TEST(CodeCellPowerTest, UnpluggingAfterChargedRunsOnBatteryAtOnce)
{
    CodeCellPowerTracker tracker;
    tracker.check(4150, true);
    tracker.check(kUsbRail, false);
    tracker.check(4100, false);
    EXPECT_EQ(tracker.status().state, S::OnBattery);
    EXPECT_EQ(tracker.status().level, kCodeCellLevelFull);  // 4100 mV is 104 %: above 100, the level is kept.
}

TEST(CodeCellPowerTest, UnpluggingWhileChargingNeedsFourChecksInRange)
{
    CodeCellPowerTracker tracker;
    tracker.check(4100, true);
    for (int i = 0; i < kCodeCellBatteryRunChecks; ++i) {
        tracker.check(kHealthy, false);
        EXPECT_EQ(tracker.status().state, S::Charging) << i;
    }
    tracker.check(kHealthy, false);
    EXPECT_EQ(tracker.status().state, S::OnBattery);
}

TEST(CodeCellPowerTest, LowVoltageIsReportedAndNeverActedOn)
{
    CodeCellPowerTracker tracker;
    tracker.check(kHealthy, false);
    for (int i = 0; i < 20; ++i) tracker.check(kLow, false);  // The library would have slept after 10.
    EXPECT_EQ(tracker.status().state, S::BatteryLow);
    EXPECT_EQ(tracker.checks(), 21U);
}

TEST(CodeCellPowerTest, RecoveryFromLowFollowsTheLibraryCounter)
{
    CodeCellPowerTracker tracker;
    tracker.check(kHealthy, true);  // Charging: counter reset.
    tracker.check(kLow, false);     // Counter untouched by a low check.
    EXPECT_EQ(tracker.status().state, S::BatteryLow);
    for (int i = 0; i < kCodeCellBatteryRunChecks; ++i) tracker.check(kHealthy, false);
    EXPECT_EQ(tracker.status().state, S::BatteryLow);
    tracker.check(kHealthy, false);
    EXPECT_EQ(tracker.status().state, S::OnBattery);
}

TEST(CodeCellPowerTest, LevelOnlyFallsOnBattery)
{
    CodeCellPowerTracker tracker;
    tracker.check(3900, false);  // 79.
    tracker.check(3700, false);  // 54.
    EXPECT_EQ(tracker.status().level, 54);
    tracker.check(3900, false);  // A rise is filtered as a spike.
    EXPECT_EQ(tracker.status().level, 54);
    tracker.check(3600, false);  // 42.
    EXPECT_EQ(tracker.status().level, 42);
}

TEST(CodeCellPowerTest, FailureFreeMeanKeepsTheLevelInsteadOfLatchingNearEmpty)
{
    // #349 review: with the library's mean, one failed conversion at 3800 mV gives about
    // 3333 mV, a level of 8 % that the spike filter then holds until the next charge. The
    // firmware's mean leaves the failure out (CodeCellBatteryTest), so the check sees 3800 mV.
    CodeCellPowerTracker tracker;
    tracker.check(3800, false);
    EXPECT_EQ(tracker.status().level, 3800 / 8 - 408);  // 67 %.
    EXPECT_EQ(nextCodeCellLevel(S::OnBattery, 67, (7 * 3800 + 65) / 8), 8);  // What the library mean would latch.
    tracker.check(3800, false);
    EXPECT_EQ(tracker.status().state, S::OnBattery);
    EXPECT_EQ(tracker.status().level, 67);
}

TEST(CodeCellPowerTest, LevelRecoversAfterCharging)
{
    CodeCellPowerTracker tracker;
    tracker.check(3600, false);  // 42.
    tracker.check(4100, true);
    EXPECT_EQ(tracker.status().level, kCodeCellLevelCharging);
    for (int i = 0; i <= kCodeCellBatteryRunChecks; ++i) tracker.check(3900, false);
    EXPECT_EQ(tracker.status().level, 79);
}

TEST(CodeCellPowerTest, LevelIsHeldAtOneOnceEmpty)
{
    EXPECT_EQ(nextCodeCellLevel(S::OnBattery, 50, 3264), 0);   // 408 - 408.
    EXPECT_EQ(nextCodeCellLevel(S::BatteryLow, 0, 3900), 1);
    EXPECT_EQ(nextCodeCellLevel(S::BatteryLow, 1, 3263), 1);
    EXPECT_EQ(nextCodeCellLevel(S::OnBattery, 1, 4000), 1);    // Until a charge resets it.
}

TEST(CodeCellPowerTest, LevelIgnoresValuesOutsideTheVendorScale)
{
    EXPECT_EQ(nextCodeCellLevel(S::OnBattery, kCodeCellLevelUnknown, 3263), kCodeCellLevelUnknown);  // Below 0 %.
    EXPECT_EQ(nextCodeCellLevel(S::OnBattery, kCodeCellLevelUnknown, 4072), kCodeCellLevelUnknown);  // 101 %.
    EXPECT_EQ(nextCodeCellLevel(S::OnBattery, kCodeCellLevelUnknown, 4071), 100);
    EXPECT_EQ(nextCodeCellLevel(S::Initializing, kCodeCellLevelUnknown, 3500), 29);
}
