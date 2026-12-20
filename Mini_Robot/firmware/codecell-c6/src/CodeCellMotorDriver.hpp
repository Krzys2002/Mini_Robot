#pragma once
// CodeCell C6 Drive motor HAL (#160). With main.cpp and EspRuntimeAdapters.hpp, this is
// the only production code that touches the H-bridge pins; the portable bounded drive
// (include/drive/) is host-tested against a fake of this interface.
//
// Board facts, from the vendor schematic shipped in the pinned CodeCell 2.0.4 library
// (hardware/CodeCell C6 Drive/CodeCell C6 Drive Schematics.pdf, commit 795616b):
// - two TI DRV8837 H-bridges: U7 drives M1 (IN1 = GPIO21, IN2 = GPIO22) and U8 drives
//   M2 (IN1 = GPIO2, IN2 = GPIO3). CodeCell's Drive1(22, 21) names U7's pins the other
//   way round; this adapter uses the chip pin names;
// - both nSLEEP inputs are on the +3.3V_SENS rail, an LDO whose enable (SENS_PWR) is
//   GPIO18 with a 10 kOhm pull-down: through reset and boot the bridges are asleep and
//   their outputs high-impedance until firmware raises GPIO18. The same rail powers the
//   BNO085 and VCNL4040 sensors.
// DRV8837 IN/IN control: IN1 = IN2 = 0 coasts (outputs high-impedance), IN1 PWM with IN2 = 0
// drives OUT1 (M+) high, IN2 PWM with IN1 = 0 drives OUT2 (M-) high, and IN1 = IN2 = 1
// brakes (both outputs low). coast() and a zero duty with ZeroOutput::Coast coast; a zero
// duty with ZeroOutput::Brake brakes, which the drive writes only at normal rest with a
// braking profile. The PWM off-phase of a driven channel always coasts.
//
// Transitions are ordered so that no intermediate input pair drives against the motion:
// into a direction the opposite input is lowered first, and into brake the driving input is
// raised first. Each write applies from the next PWM period, so an intermediate pair lasts
// at most one period (50 us). From coast into brake, or from brake into coast, one
// intermediate pair can drive one way for at most that period; this is source analysis,
// not a measurement (#238).
//
// These are source facts, not measurements: pin levels during reset/boot, coasting,
// output timing and the polarity of the installed motors are physical checks (#238).
//
// Power-down (#162): sleep() drives GPIO18 low, which switches the +3.3V_SENS LDO off and
// puts both bridges to sleep (outputs high-impedance, whatever the PWM inputs do). It is
// the last-resort path for faults, shutdown and the task-watchdog ISR, and it is what reset
// and brownout do in hardware through the pull-down. Only enable() at the next boot wakes
// the bridges. Sleeping also removes the sensors' supply; that is acceptable in a state
// that only a reset leaves.
#include "drive/MotorPorts.hpp"
#include <Arduino.h>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <driver/gpio.h>
#include <esp_attr.h>
#include <hal/gpio_ll.h>
#include <soc/gpio_struct.h>

namespace codecell::esp {

inline constexpr std::uint8_t kM1In1Pin = 21;
inline constexpr std::uint8_t kM1In2Pin = 22;
inline constexpr std::uint8_t kM2In1Pin = 2;
inline constexpr std::uint8_t kM2In2Pin = 3;
// SENS_PWR: enables the +3.3V_SENS LDO, i.e. wakes both bridges (nSLEEP).
inline constexpr std::uint8_t kBridgeWakePin = 18;
// PWM as in the reviewed DriveCell 1.1.3 driver: 20 kHz (DRIVE_BASE_FREQ), 8 bit (DRIVE_TIMER).
// The DRV8837 accepts PWM up to 250 kHz. A new duty applies from the next PWM period (50 us).
inline constexpr std::uint32_t kPwmFrequencyHz = 20000;
inline constexpr std::uint8_t kPwmResolutionBits = 8;
static_assert((1 << kPwmResolutionBits) - 1 == drive::kDutyFullScale, "duty counts must match the LEDC resolution");
// A held-high input for braking. Arduino-ESP32 3.x ledcWrite() turns the all-ones duty into
// the full-on value (esp32-hal-ledc.c), so the input stays high for the whole period.
inline constexpr std::uint32_t kInputHighDuty = drive::kDutyFullScale;

class CodeCellMotorDriver final : public drive::IMotorDriver {
public:
    // Call once from setup(), before the runtime starts. Attaches the four bridge inputs to
    // LEDC at zero duty (inputs low). The bridges stay asleep until enable(). False when a
    // pin could not be attached; coast() then reports failure and the runtime faults.
    [[nodiscard]] bool begin() noexcept
    {
        for (const auto pin : kInputPins) {
            if (!ledcAttach(pin, kPwmFrequencyHz, kPwmResolutionBits) || !ledcWrite(pin, 0)) return false;
        }
        attached_ = true;
        return true;
    }

    // Wakes both bridges with every input low (coasting). Runs once, after a valid profile.
    [[nodiscard]] bool enable() noexcept override
    {
        if (!attached_) return false;
        gpio_hold_dis(static_cast<gpio_num_t>(kBridgeWakePin));  // As CodeCell::Init does.
        pinMode(kBridgeWakePin, OUTPUT);
        digitalWrite(kBridgeWakePin, HIGH);
        return true;
    }

    // Immediate disable: all four inputs low, both bridges coast. Non-blocking LEDC writes.
    [[nodiscard]] bool coast() noexcept override
    {
        if (!attached_) return false;
        bool ok = true;
        for (const auto pin : kInputPins) ok = ledcWrite(pin, 0) && ok;
        channels_.fill(ChannelState::Coast);
        return ok;
    }

    [[nodiscard]] bool write(const drive::MotorDuty& duty) noexcept override
    {
        if (!attached_) return false;
        const bool m1 = writeChannel(channels_[0], kM1In1Pin, kM1In2Pin, duty.m1, duty.zero);
        const bool m2 = writeChannel(channels_[1], kM2In1Pin, kM2In2Pin, duty.m2, duty.zero);
        return m1 && m2;
    }

    // Both bridges to sleep. Also valid before enable(): the pin is then not an output and
    // the 10 kOhm pull-down already holds the bridges asleep.
    void sleep() noexcept override { sleepBridgesFromIsr(); }

    // The same register write, callable from an ISR (the task-watchdog hook in main.cpp):
    // no driver call, no lock, IRAM-resident.
    static void IRAM_ATTR sleepBridgesFromIsr() noexcept { gpio_ll_set_level(&GPIO, kBridgeWakePin, 0); }

private:
    // Last input pair written per channel, for the transition order (see the header).
    enum class ChannelState : std::uint8_t { Coast, Forward, Reverse, Brake };

    // Into a direction the input that must be low is written first; into brake the input that
    // was driving is raised first. State is updated only when both writes succeeded.
    [[nodiscard]] static bool writeChannel(ChannelState& state, std::uint8_t in1, std::uint8_t in2,
                                           std::int16_t duty, drive::ZeroOutput zero) noexcept
    {
        const int magnitude = std::abs(static_cast<int>(duty));
        if (magnitude > drive::kDutyFullScale) return false;
        const auto counts = static_cast<std::uint32_t>(magnitude);
        bool ok = false;
        ChannelState next = ChannelState::Coast;
        if (duty > 0) {
            ok = ledcWrite(in2, 0) && ledcWrite(in1, counts);
            next = ChannelState::Forward;
        } else if (duty < 0) {
            ok = ledcWrite(in1, 0) && ledcWrite(in2, counts);
            next = ChannelState::Reverse;
        } else if (zero == drive::ZeroOutput::Brake) {
            ok = state == ChannelState::Reverse ? ledcWrite(in2, kInputHighDuty) && ledcWrite(in1, kInputHighDuty)
                                                : ledcWrite(in1, kInputHighDuty) && ledcWrite(in2, kInputHighDuty);
            next = ChannelState::Brake;
        } else {
            ok = state == ChannelState::Reverse ? ledcWrite(in2, 0) && ledcWrite(in1, 0)
                                                : ledcWrite(in1, 0) && ledcWrite(in2, 0);
        }
        if (ok) state = next;
        return ok;
    }

    static constexpr std::array<std::uint8_t, 4> kInputPins{kM1In1Pin, kM1In2Pin, kM2In1Pin, kM2In2Pin};
    std::array<ChannelState, 2> channels_{ChannelState::Coast, ChannelState::Coast};  // M1, M2.
    bool attached_{false};
};
} // namespace codecell::esp
