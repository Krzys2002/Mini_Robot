#pragma once
// Bounded drive output (#160): the runtime's IDriveOutput for the CodeCell C6 Drive.
// Portable C++20; the only hardware access goes through IMotorDriver.
//
// Each normal step converts the body velocity to wheel speed intent, saturates both wheels
// together, applies the per-wheel rate and reversal limits, maps the result through the
// provisional actuator map with its deadband compensation and quantizes it with exact
// enforcement of the approved per-motor bound. A nonzero limited intent starts at the
// provisioned minimum output; no step can raise the output above what the limited intent maps
// to, or above the bound. disable() is the immediate path (coast, no ramp) and resets the
// ramps, so re-enabling always starts from zero; brakeAtRest() is the braking rest.
//
// Start kick: when a wheel's limited intent leaves zero during a normal command step (from
// rest, or on the step after a reversal reached its exact zero), that wheel's output is raised
// to at least the provisioned kick output for the kick duration, then follows the map again.
// The stop ramp never kicks and ends any running kick, and every disable forgets it.
//
// Thread contract: ActuatorGate calls command(), rampToStop(), brakeAtRest(), disable() and powerDown()
// inside its critical section; configure() runs once in start() before any task. lastDuty() may be
// read from any task (lock-free atomics) for status reporting.
#include "drive/DriveKinematics.hpp"
#include "drive/DriveProfile.hpp"
#include "drive/MotorPorts.hpp"
#include "drive/WheelRateLimiter.hpp"
#include "runtime/RuntimePorts.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <optional>

namespace codecell::drive {

class BoundedDriveOutput final : public runtime::IDriveOutput {
public:
    explicit BoundedDriveOutput(IMotorDriver& motors) noexcept : motors_(motors) {}
    BoundedDriveOutput(const BoundedDriveOutput&) = delete;
    BoundedDriveOutput& operator=(const BoundedDriveOutput&) = delete;

    [[nodiscard]] bool configure(const DriveProfile& profile, milliseconds controlPeriod) noexcept override
    {
        if (validate(profile) != DriveProfileError::None || controlPeriod <= milliseconds::zero()) return false;
        profile_ = profile;
        maxStep_ = runtime::Instant{controlPeriod};
        const double wheelSpeed = profile.maxWheelSpeedMetresPerSecond;
        normal_ = {wheelSpeed / seconds(kNormalFullScaleRampTime), wheelSpeed / seconds(kNormalFullScaleRampTime)};
        // The stop ramp only ever shrinks the output, so it has no acceleration.
        stop_ = {0.0, wheelSpeed / seconds(kStopFullScaleRampTime)};
        configured_ = true;
        return motors_.enable();
    }

    [[nodiscard]] bool disable() noexcept override
    {
        resetRamps();
        record({});
        return motors_.coast();
    }

    // Normal rest with a braking profile: both channels brake (inputs high). Refused before
    // configure() and after powerDown(), like any write.
    [[nodiscard]] bool brakeAtRest() noexcept override
    {
        if (!configured_ || poweredDown_) return false;
        resetRamps();
        record({});
        return motors_.write(MotorDuty{0, 0, ZeroOutput::Brake});
    }

    // Faults and shutdown (#162): sleep the bridges. Every later write is refused, so the
    // runtime cannot wake them before a reset even if it tried.
    void powerDown() noexcept override
    {
        poweredDown_ = true;
        resetRamps();
        record({});
        motors_.sleep();
    }

    [[nodiscard]] bool command(const runtime::BodyVelocity& velocity, runtime::Instant now) noexcept override
    {
        if (!configured_ || poweredDown_ || !velocity.isFinite()) return false;
        const auto wheels = saturate(wheelSpeedsFor(velocity, profile_.trackWidthMetres),
                                     profile_.maxWheelSpeedMetresPerSecond);
        return stepToward(wheels, now, normal_, KickPolicy::MayKick);
    }

    [[nodiscard]] runtime::StopRampStep rampToStop(runtime::Instant now) noexcept override
    {
        if (!configured_ || poweredDown_ || !stepToward({}, now, stop_, KickPolicy::NoKick)) return runtime::StopRampStep::Refused;
        return left_.current() == 0.0 && right_.current() == 0.0 ? runtime::StopRampStep::AtRest
                                                                  : runtime::StopRampStep::Ramping;
    }

    // Last duty handed to the motor driver (zero after a disable), for status output.
    [[nodiscard]] MotorDuty lastDuty() const noexcept
    {
        return {static_cast<std::int16_t>(lastM1_.load(std::memory_order_relaxed)),
                static_cast<std::int16_t>(lastM2_.load(std::memory_order_relaxed))};
    }

    // Current wheel speed intent after the rate limits (commanded, not measured).
    [[nodiscard]] WheelSpeeds wheelIntent() const noexcept { return {left_.current(), right_.current()}; }

private:
    [[nodiscard]] static constexpr double seconds(runtime::Instant duration) noexcept
    {
        return std::chrono::duration<double>(duration).count();
    }

    // Elapsed time since the previous write, clamped to [0, one control period]: a late or
    // first write never earns a larger step, and two writes at one instant change nothing.
    [[nodiscard]] double elapsedSeconds(runtime::Instant now) const noexcept
    {
        if (!lastStep_) return seconds(maxStep_);
        return seconds(std::clamp(now - *lastStep_, runtime::Instant::zero(), maxStep_));
    }

    enum class KickPolicy : std::uint8_t { MayKick, NoKick };

    void resetRamps() noexcept
    {
        left_.reset();
        right_.reset();
        lastStep_.reset();
        leftKickUntil_.reset();
        rightKickUntil_.reset();
    }

    // Output of one wheel for this step. A kick starts when the intent leaves zero (the
    // previous intent mapped to zero output and this one does not) and lasts while
    // now < its end; zero intent or a step that may not kick ends it.
    [[nodiscard]] double wheelOutput(double intent, double previousIntent, std::optional<runtime::Instant>& kickUntil,
                                     runtime::Instant now, KickPolicy policy) noexcept
    {
        const double output = outputFractionFor(intent, profile_);
        if (output == 0.0 || policy == KickPolicy::NoKick) {
            kickUntil.reset();
            return output;
        }
        if (profile_.kickDuration > milliseconds::zero() && outputFractionFor(previousIntent, profile_) == 0.0)
            kickUntil = now + runtime::Instant{profile_.kickDuration};
        if (kickUntil && now < *kickUntil) return kickedOutput(output, profile_);
        kickUntil.reset();
        return output;
    }

    [[nodiscard]] bool stepToward(const WheelSpeeds& target, runtime::Instant now, const RampRates& rates,
                                  KickPolicy policy) noexcept
    {
        if (!isFiniteValue(target.leftMetresPerSecond) || !isFiniteValue(target.rightMetresPerSecond)) return false;
        const double elapsed = elapsedSeconds(now);
        lastStep_ = now;
        const WheelSpeeds previous{left_.current(), right_.current()};
        const WheelSpeeds limited{left_.step(target.leftMetresPerSecond, elapsed, rates),
                                  right_.step(target.rightMetresPerSecond, elapsed, rates)};
        const auto duty = motorDutyForOutputs(
            wheelOutput(limited.leftMetresPerSecond, previous.leftMetresPerSecond, leftKickUntil_, now, policy),
            wheelOutput(limited.rightMetresPerSecond, previous.rightMetresPerSecond, rightKickUntil_, now, policy),
            profile_);
        if (!motors_.write(duty)) return false;
        record(duty);
        return true;
    }

    void record(const MotorDuty& duty) noexcept
    {
        lastM1_.store(duty.m1, std::memory_order_relaxed);
        lastM2_.store(duty.m2, std::memory_order_relaxed);
    }

    IMotorDriver& motors_;
    DriveProfile profile_{};
    bool configured_{false};
    bool poweredDown_{false};
    runtime::Instant maxStep_{};
    RampRates normal_{};
    RampRates stop_{};
    WheelRateLimiter left_{};
    WheelRateLimiter right_{};
    std::optional<runtime::Instant> lastStep_{};
    std::optional<runtime::Instant> leftKickUntil_{};   // End of a running start kick per wheel.
    std::optional<runtime::Instant> rightKickUntil_{};
    // Word-sized so that plain loads and stores are lock-free on the RV32 C6.
    std::atomic<std::int32_t> lastM1_{0};
    std::atomic<std::int32_t> lastM2_{0};
};
} // namespace codecell::drive
