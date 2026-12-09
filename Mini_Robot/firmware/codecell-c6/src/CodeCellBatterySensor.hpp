#pragma once
// CodeCell C6 battery port (#309): the only production code that reads the battery ADC or
// the charger status pin. Compiled into the `battery-bench` image only
// (CODECELL_PROVISIONAL_BATTERY, src/main.cpp), which links the pinned CodeCell 2.0.4 library.
//
// Voltage: CodeCell::BatteryVoltageRead(), the vendor conversion (GPIO4, 1:2 divider,
// `adc_mV * 2 + 65`) averaged over its last eight conversions; see
// include/telemetry/CodeCellBattery.hpp. Charger status: GPIO0, the BQ24232 charge output,
// low while charging, read the way CodeCell::Run does. The power state and level derived from
// both are the portable port in include/telemetry/CodeCellPower.hpp.
//
// Only these two reads of the library are used. CodeCell::Init() and Run() are never called:
// Init raises GPIO18 (which wakes the motor bridges outside the drive's profile gate) and
// reconfigures the motor pins; Run may deep-sleep or restart the board and drives the LED.
// Constructing the CodeCell object only stores pin numbers. BatteryVoltageRead() touches
// only GPIO4 and the object's own averaging buffer.
//
// Threading: warmUp() runs once in setup() before the runtime starts its tasks, so the
// first-use ADC unit and calibration setup does not run on a periodic tick and the average
// starts full. After that readMillivolts() and chargePinLow() are called only from the
// telemetry task, the sole user of the ADC and of the CodeCell object.
#include "telemetry/BatteryMonitor.hpp"
#include <Arduino.h>
#include <CodeCell.h>
#include <cstdint>
#include <optional>

namespace codecell::esp {

class CodeCellBatterySensor final : public telemetry::IBatterySensor {
public:
    static constexpr std::uint8_t kBatteryAdcPin = 4;    // GPIO4, the BAT divider tap (inside the library).
    static constexpr std::uint8_t kChargeStatusPin = 0;  // GPIO0, BQ24232 charge status, low while charging.

    // One new conversion; the library's eight-sample mean. The library has no failure value.
    [[nodiscard]] std::optional<std::uint16_t> readMillivolts() noexcept override { return codeCell_.BatteryVoltageRead(); }

    [[nodiscard]] bool chargePinLow() const noexcept { return digitalRead(kChargeStatusPin) == LOW; }

    // setup() only, before the telemetry task starts: configure the two input pins as
    // CodeCell::Init does, then fill the library's averaging buffer (its first conversion
    // also runs the Arduino driver's lazy ADC initialization and calibration). Returns whether
    // the filled mean is above the library's 65 mV offset, i.e. any conversion read non-zero.
    bool warmUp() noexcept
    {
        pinMode(kChargeStatusPin, INPUT);
        pinMode(kBatteryAdcPin, INPUT);
        analogSetPinAttenuation(kBatteryAdcPin, ADC_11db);
        std::uint16_t millivolts = 0;
        for (unsigned i = 0; i < AVRG_FILTER_SIZE; ++i) millivolts = codeCell_.BatteryVoltageRead();
        return millivolts > kLibraryOffsetMillivolts;
    }

private:
    static constexpr std::uint16_t kLibraryOffsetMillivolts = 65;

    CodeCell codeCell_;
};

} // namespace codecell::esp
