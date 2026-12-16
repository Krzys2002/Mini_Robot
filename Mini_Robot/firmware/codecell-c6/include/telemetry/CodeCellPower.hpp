#pragma once
// CodeCell C6 power state and battery level, for diagnostics only (battery-bench image).
// Portable C++20; the board inputs (the firmware's eight-sample battery mean, which leaves
// failed conversions out, and the charger status pin) come from src/CodeCellBatterySensor.hpp.
//
// Source fact, not a measurement: this is the power-state and level logic of the pinned
// CodeCell 2.0.4 library (CodeCell::Run power check and CodeCell::BatteryLevelRead, commit
// 795616b), ported so that the firmware can report it without running the library's state
// machine. CodeCell::Init() would wake the motor bridges (GPIO18) and reconfigure the motor
// pins, and Run() may deep-sleep the board on a low battery, restart it when USB serial
// reconnects and drive the RGB LED. This port keeps only the classification: it never
// sleeps, restarts, drives the LED or touches the drive. A BatteryLow state is a report, not
// a protective action, exactly like the provisional batteryLow flag (CodeCellBattery.hpp).
//
// One check, as the library runs it once per second, from the averaged battery voltage and
// the BQ24232 charge status pin (GPIO0, low while charging):
// - above the library's USB voltage (4190 mV) or charge pin low: counters reset, then
//   Charging if the pin is low; Charged after Charging/Charged; UsbPower from Initializing;
//   otherwise unchanged (USB without a battery);
// - else from Charged or Initializing: OnBattery at once;
// - else below 3350 mV (MIN_BATTERY_VOLTAGE): BatteryLow (the library would sleep after ten
//   such checks; this port does not);
// - else OnBattery after the fourth consecutive check in range (the library's counter is
//   not reset by a BatteryLow check, so recovery from it can be immediate, as in the library).
//
// Level, updated after each check (library BatteryLevelRead, codes kept): 101 while
// Charging, 102 on UsbPower, 100 when Charged; otherwise `mV / 8 - 408` clamped to 0..100,
// accepted only when it does not exceed the previous level (the library's spike filter, so
// on battery the level only falls), and held at 1 once it has reached 0 or 1. 255 until the
// first accepted value. The linear 3264-4064 mV scale is the vendor's, not a measured
// discharge curve of this pack (#238). Because of the spike filter, a dip in the mean latches
// a lower level until the next charge, as in the library; a failed conversion cannot cause
// such a dip here, because it never enters the mean (CodeCellBattery.hpp, #349 review).
//
// Threading: check() has one writer, the telemetry task. status() may run in any context and
// reads one lock-free atomic.
#include <atomic>
#include <chrono>
#include <cstdint>

namespace codecell::telemetry {

// Values equal CodeCell 2.0.4 PowerStateRead() codes (POWER_BAT_RUN ... POWER_BAT_CHRG).
enum class CodeCellPowerState : std::uint8_t {
    OnBattery = 0,
    UsbPower = 1,
    Initializing = 2,
    BatteryLow = 3,
    Charged = 4,
    Charging = 5,
};

inline constexpr std::uint16_t kCodeCellUsbMillivolts = 4190;         // CodeCell USB_VOLTAGE.
inline constexpr std::uint16_t kCodeCellMinBatteryMillivolts = 3350;  // CodeCell MIN_BATTERY_VOLTAGE.
inline constexpr std::uint8_t kCodeCellBatteryRunChecks = 3;          // CodeCell _chrg_counter limit.
inline constexpr std::chrono::milliseconds kCodeCellPowerCheckPeriod{1000};

// BatteryLevelRead() codes beyond 1-100 %.
inline constexpr std::uint8_t kCodeCellLevelFull = 100;
inline constexpr std::uint8_t kCodeCellLevelCharging = 101;
inline constexpr std::uint8_t kCodeCellLevelUsb = 102;
inline constexpr std::uint8_t kCodeCellLevelUnknown = 0xFF;

struct CodeCellPowerStatus {
    CodeCellPowerState state{CodeCellPowerState::Initializing};
    std::uint8_t level{kCodeCellLevelUnknown};
};

// The library's level for one voltage given the state and the previous level.
[[nodiscard]] constexpr std::uint8_t nextCodeCellLevel(CodeCellPowerState state, std::uint8_t previous,
                                                       std::uint16_t batteryMillivolts) noexcept
{
    if (state == CodeCellPowerState::Charging) return kCodeCellLevelCharging;
    if (state == CodeCellPowerState::UsbPower) return kCodeCellLevelUsb;
    if (state == CodeCellPowerState::Charged) return kCodeCellLevelFull;
    if (previous <= 1) return 1;
    const int raw = static_cast<int>(batteryMillivolts / 8U) - 408;
    if (raw >= 0 && raw <= kCodeCellLevelFull && raw <= previous) return static_cast<std::uint8_t>(raw);
    return previous;
}

class CodeCellPowerTracker {
public:
    // Telemetry task only: one power check (once per kCodeCellPowerCheckPeriod).
    void check(std::uint16_t batteryMillivolts, bool chargePinLow) noexcept
    {
        using S = CodeCellPowerState;
        if (batteryMillivolts > kCodeCellUsbMillivolts || chargePinLow) {
            runChecks_ = 0;
            if (chargePinLow) state_ = S::Charging;
            else if (state_ == S::Charging || state_ == S::Charged) state_ = S::Charged;
            else if (state_ == S::Initializing) state_ = S::UsbPower;
        } else if (state_ == S::Charged || state_ == S::Initializing) {
            state_ = S::OnBattery;
            runChecks_ = 0;
        } else if (batteryMillivolts < kCodeCellMinBatteryMillivolts) {
            state_ = S::BatteryLow;
        } else if (runChecks_ < kCodeCellBatteryRunChecks) {
            ++runChecks_;
        } else {
            state_ = S::OnBattery;
        }
        level_ = nextCodeCellLevel(state_, level_, batteryMillivolts);
        checks_.fetch_add(1, std::memory_order_relaxed);
        published_.store(pack({state_, level_}), std::memory_order_release);
    }

    // Any context.
    [[nodiscard]] CodeCellPowerStatus status() const noexcept { return unpack(published_.load(std::memory_order_acquire)); }
    [[nodiscard]] std::uint32_t checks() const noexcept { return checks_.load(std::memory_order_relaxed); }

private:
    [[nodiscard]] static constexpr std::uint16_t pack(CodeCellPowerStatus s) noexcept
    {
        return static_cast<std::uint16_t>((static_cast<unsigned>(s.state) << 8U) | s.level);
    }
    [[nodiscard]] static constexpr CodeCellPowerStatus unpack(std::uint16_t v) noexcept
    {
        return {static_cast<CodeCellPowerState>(v >> 8U), static_cast<std::uint8_t>(v & 0xFFU)};
    }

    CodeCellPowerState state_{CodeCellPowerState::Initializing};  // Writer only.
    std::uint8_t runChecks_{0};                                    // Writer only.
    std::uint8_t level_{kCodeCellLevelUnknown};                    // Writer only.
    std::atomic<std::uint16_t> published_{pack({})};
    std::atomic<std::uint32_t> checks_{0};
};

[[nodiscard]] constexpr const char* toString(CodeCellPowerState state) noexcept
{
    switch (state) {
    case CodeCellPowerState::OnBattery: return "on_battery";
    case CodeCellPowerState::UsbPower: return "usb_power";
    case CodeCellPowerState::Initializing: return "initializing";
    case CodeCellPowerState::BatteryLow: return "battery_low";
    case CodeCellPowerState::Charged: return "charged";
    case CodeCellPowerState::Charging: return "charging";
    }
    return "unknown";
}

} // namespace codecell::telemetry
