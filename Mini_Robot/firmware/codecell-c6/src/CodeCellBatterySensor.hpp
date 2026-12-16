#pragma once
// CodeCell C6 battery port (#309): the only production code that reads the battery ADC or
// the charger status pin. Compiled into the `battery-bench` image only
// (CODECELL_PROVISIONAL_BATTERY, src/main.cpp).
//
// Voltage: GPIO4 through the board's 1:2 divider, read with analogReadMilliVolts (which applies
// the chip's eFuse ADC calibration) and converted as the pinned CodeCell 2.0.4 library does
// (`adc_mV * 2 + 65`). One conversion per call enters the firmware's eight-sample mean
// (telemetry::CodeCellBatteryAverage, include/telemetry/CodeCellBattery.hpp); a 0 return is
// Arduino's failure value and becomes a failed read, never part of the mean. Charger status:
// GPIO0, the BQ24232 charge output, low while charging, read the way CodeCell::Run does. The
// power state and level derived from both are the portable port in
// include/telemetry/CodeCellPower.hpp.
//
// The CodeCell library is not linked: its BatteryVoltageRead() cannot report a failed
// conversion (#349 review), and its Init()/Run() would wake the motor bridges (GPIO18),
// reconfigure the motor pins, and may deep-sleep or restart the board.
//
// Threading: warmUp() runs once in setup() before the runtime starts its tasks, so the
// first-use ADC unit and calibration setup does not run on a periodic tick and the mean
// starts full. After that readMillivolts() and chargePinLow() are called only from the
// telemetry task, the sole ADC user and the only writer of the mean.
#include "telemetry/BatteryMonitor.hpp"
#include "telemetry/CodeCellBattery.hpp"
#include <Arduino.h>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace codecell::esp {

class CodeCellBatterySensor final : public telemetry::IBatterySensor {
public:
    static constexpr std::uint8_t kBatteryAdcPin = 4;    // GPIO4, the BAT divider tap.
    static constexpr std::uint8_t kChargeStatusPin = 0;  // GPIO0, BQ24232 charge status, low while charging.

    // One new conversion; the mean of the last eight successful ones, or nullopt if it failed.
    [[nodiscard]] std::optional<std::uint16_t> readMillivolts() noexcept override
    {
        return average_.push(analogReadMilliVolts(kBatteryAdcPin));
    }

    [[nodiscard]] bool chargePinLow() const noexcept { return digitalRead(kChargeStatusPin) == LOW; }

    // setup() only, before the telemetry task starts: configure the two input pins as
    // CodeCell::Init does, run one discarded conversion that performs the Arduino driver's lazy
    // ADC initialization and calibration, then fill the mean. Returns whether any conversion read.
    bool warmUp() noexcept
    {
        pinMode(kChargeStatusPin, INPUT);
        pinMode(kBatteryAdcPin, INPUT);
        analogSetPinAttenuation(kBatteryAdcPin, ADC_11db);
        (void)analogReadMilliVolts(kBatteryAdcPin);
        bool read = false;
        for (std::size_t i = 0; i < telemetry::kCodeCellBatteryAverageSamples; ++i)
            read = average_.push(analogReadMilliVolts(kBatteryAdcPin)).has_value() || read;
        return read;
    }

private:
    telemetry::CodeCellBatteryAverage average_;
};

} // namespace codecell::esp
