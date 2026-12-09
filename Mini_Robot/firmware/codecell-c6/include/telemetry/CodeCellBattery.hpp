#pragma once
// CodeCell C6 battery voltage: the provisional bench evidence that lets telemetry publish it
// (#309). Portable C++20; the reading itself is the board adapter in
// src/CodeCellBatterySensor.hpp, which calls the pinned CodeCell 2.0.4 library.
//
// Conversion (source fact, not a measurement): CodeCell 2.0.4 BatteryVoltageRead() (commit
// 795616b) reads the battery node on GPIO4 through a 1:2 divider, computes `adc_mV * 2 + 65`
// and returns the mean of its last eight conversions. The vendor schematic shows the BAT net
// at the module's IO4. The library cannot report a failed conversion: one enters the mean
// as 65 mV, so it can only show up as a low or implausible reading, never as ReadFailed.
//
// Evidence (provisional): the operator approved publishing the battery reading on the bench
// on 2026-11-20 before a reference-meter comparison exists. Only the `battery-bench`
// PlatformIO image (CODECELL_PROVISIONAL_BATTERY) uses it; the default image reports unknown
// and never reads the ADC (src/main.cpp). These values are therefore bench
// bring-up bounds, NOT the multimeter-verified evidence that BatteryMonitor.hpp describes;
// the paired API-versus-meter samples of the hardware record (#154/#238) are still open.
// - Low thresholds: CodeCell 2.0.4 `MIN_BATTERY_VOLTAGE` (3350 mV) to enter, with 100 mV
//   of hysteresis to leave. The flag is informational: neither the firmware nor the desktop
//   takes a protective action on it.
// - Plausible range: a single-cell LiPo between a 3.0 V discharge floor and 4.4 V, which
//   covers the 4.2 V charge voltage and the library's 4190 mV USB indication with margin.
//   Readings outside it stay diagnostic (`Implausible`) and telemetry sends "unknown".
// - Sample age: five telemetry periods, so one or two late samples do not blank the value.
#include "TimingBudget.hpp"
#include "telemetry/BatteryMonitor.hpp"
#include <cstdint>

namespace codecell::telemetry {

inline constexpr std::uint16_t kProvisionalBatteryMinPlausibleMillivolts = 3000;
inline constexpr std::uint16_t kProvisionalBatteryMaxPlausibleMillivolts = 4400;
inline constexpr std::uint16_t kProvisionalBatteryLowEnterMillivolts = 3350;  // CodeCell MIN_BATTERY_VOLTAGE.
inline constexpr std::uint16_t kProvisionalBatteryLowHysteresisMillivolts = 100;
inline constexpr std::uint32_t kProvisionalBatterySampleAgePeriods = 5;

inline constexpr BatteryEvidence kProvisionalCodeCellBatteryEvidence{
    kProvisionalBatteryMinPlausibleMillivolts,
    kProvisionalBatteryMaxPlausibleMillivolts,
    kProvisionalBatteryLowEnterMillivolts,
    static_cast<std::uint16_t>(kProvisionalBatteryLowEnterMillivolts + kProvisionalBatteryLowHysteresisMillivolts),
    timing::kTelemetryPeriod * kProvisionalBatterySampleAgePeriods,
};
static_assert(isUsable(kProvisionalCodeCellBatteryEvidence));

} // namespace codecell::telemetry
