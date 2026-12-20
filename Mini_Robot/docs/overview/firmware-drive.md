# CodeCell C6 bounded drive (actuator contract)

Status: implemented by [#160](https://github.com/Krzys2002/Mini_Robot/issues/160) on top of
the [production runtime](firmware-runtime.md) (#158) and
[identity provisioning](firmware-provisioning.md) (#159). It is open-loop actuation with
software bounds on the **command**. No powered or motor test has been run: every physical
claim below comes from vendor sources or is marked as unverified, and powered acceptance
belongs to [#238](https://github.com/Krzys2002/Mini_Robot/issues/238). Nothing here claims
a measured wheel speed, body speed, acceleration or stopping distance.

## Units on the way to the motors

| Stage | Type | Unit | Meaning |
| --- | --- | --- | --- |
| Body command | `runtime::BodyVelocity` | m/s, rad/s (counter-clockwise positive) | Supervisory setpoint from the desktop |
| Wheel intent | `drive::WheelSpeeds` | m/s of wheel surface, positive rolls the robot forward | Commanded, open loop. Never a measurement |
| Output fraction | `double` | share of the H-bridge supply, `[-1, 1]` | Provisional actuator map with deadband compensation |
| Duty | `drive::MotorDuty` | PWM counts, `[-255, 255]`, per bridge M1/M2 | The value actually written |

Percent appears only in the stored record (`max_output_percent` and `min_output_percent`,
DriveCell's unit) and is converted to a fraction when the profile is built.

## Profile

`drive::DriveProfile` (in [`include/drive/DriveProfile.hpp`](../../firmware/codecell-c6/include/drive/DriveProfile.hpp))
is built from the validated provisioned record by `provisioning::driveProfileFor()`:

| Profile field | Record field | Use |
| --- | --- | --- |
| `trackWidthMetres` | `track_width_um` | Inverse kinematics |
| `maxWheelSpeedMetresPerSecond` | `max_wheel_speed_mm_s` | Wheel saturation and the full scale of the actuator map |
| `maxOutputFraction` | `max_output_percent` / 100 | Approved per-motor bound at the final write |
| `minOutputFraction` | `min_output_percent` / 100 | [Deadband compensation](#deadband-compensation): output of the smallest nonzero wheel command |
| `zeroOutput` | `stop_mode` (0 coast, 1 brake) | Zero duty at [normal rest](#braking-at-rest) |
| `kickOutputFraction`, `kickDuration` | `kick_output_percent` / 100, `kick_duration_ms` | [Start kick](#start-kick) |
| `maxLinearMetresPerSecond`, `maxAngularRadiansPerSecond` | `max_linear_mm_s`, `max_angular_mrad_s` | Body command acceptance (also advertised in Robot Info) |
| `leftReversed`, `rightReversed` | `drive_polarity` bits 0/1 | Wiring correction at the final write |

A default profile is invalid, so an unprovisioned robot never wakes the bridges. The
runtime validates the profile again (`ConfigError::DriveProfileInvalid`), and the drive
validates it a third time in `configure()` (`FaultCode::DriveConfigurationRejected`).
The wheel diameter is stored but not used: open-loop control needs only surface speeds.

## Conversion pipeline

Each control step (10 ms) for a permitted setpoint:

1. **Validation before actuation.** `CommandProcessor` rejects a non-finite velocity
   (`RejectedInvalid`). The gate then checks state, validity and range in the v1 order;
   `|v| > maxLinear` or `|omega| > maxAngular` is `RejectedOutOfRange` (protocol
   `OutOfRange`). A rejected command never changes the setpoint or its deadline.
2. **Inverse kinematics:** `left = v - omega b / 2`, `right = v + omega b / 2`.
3. **Saturation.** If either wheel exceeds `maxWheelSpeed`, both are multiplied by the
   same factor. Signs and path curvature are kept, only the speed drops (as in the
   desktop [differential-drive helpers](differential-drive.md)).
4. **Rate and reversal limits** per wheel (`WheelRateLimiter`): a growing magnitude
   changes by at most the acceleration times the elapsed time, and a shrinking one by
   at most the deceleration. Elapsed time is clamped to one control period, so a late
   write never earns a bigger step. A sign change first ramps to exactly zero; the
   opposite direction starts on a later step, so a zero duty is always written between
   the two directions.
5. **Actuator map** (provisional) with deadband compensation: with
   `s = clamp(speed / maxWheelSpeed, -1, 1)`, `fraction = 0` when `|s| ≤ kZeroIntentShare`
   (1e-9), otherwise `sign(s) × (minOutputFraction + (maxOutputFraction − minOutputFraction) × |s|)`.
   With `min_output_percent` = 0 this is the plain linear map `s × maxOutputFraction`.
   During a [start kick](#start-kick) a nonzero output is raised to at least the kick output.
6. **Polarity, quantization and final enforcement:** the sign is flipped for a reversed
   wheel, the fraction is rounded to counts and clamped to
   `floor(maxOutputFraction × 255)`. Rounding can therefore never add a count above the
   approved bound. Left goes to M2 and right to M1 (#317).

### Deadband compensation

Without compensation a small command may not overcome static friction, so the robot may not
move at all near zero. Robot 8 at 477 mm/s full scale did not move at the app's former
0.1 m/s cap (21 % output). The provisioned `min_output_percent` closes that gap. Any nonzero
wheel intent starts at the minimum output, and the rest of the range is spread linearly up to
the approved bound.

- **Zero intent stays zero.** Wheel intent at or below `kZeroIntentShare` of the wheel speed
  maps to exactly zero. That covers float residue such as the stationary wheel of a pivot
  (`v = ω·b/2`), which would otherwise be raised to the minimum.
- **The bound still holds.** The record requires the minimum to stay below
  `max_output_percent`, so the map rises with the command. The final duty is still clamped
  to `floor(maxOutputFraction × 255)`.
- **The ramp starts at the minimum.** The rate limiter and the stop ramp are unchanged and
  still pass through an exact zero. The first nonzero step of a ramp therefore jumps to
  the minimum output: a deliberate step to a provisioned value, unlike the retired
  prototype's 70 % startup boost, which exceeded the intent and the approved bound. On the
  way down, the last nonzero step is near the minimum, then zero.
- **Provisional value.** It is an operator-chosen value (`0` = off), not a measured
  deadband. Calibrating it belongs to [#167](https://github.com/Krzys2002/Mini_Robot/issues/167).
  The desktop's own bench minimums and kicks ([live visual control](live-visual-control.md))
  now stack with it; lower them when the firmware minimum is set.

### Start kick

Static friction is higher than running friction. On robot 9 a 1.5–2 rad/s in-place turn did
not start from rest, yet the same request kept an already turning robot going
([goal-point controller](goal-point-controller.md#bench-behaviour-on-the-robot)). A floor
high enough to start the motors therefore also sets the slowest running speed. The kick
covers only the start, so the floor can stay at the lower running threshold.

- **Trigger:** a wheel's limited intent leaves zero on a normal command step. That happens
  from rest, and on the step after a reversal has written its exact zero. Each wheel kicks
  on its own.
- **Output:** for `kick_duration_ms` from that step, the wheel's output is
  `sign × max(|mapped output|, kickOutputFraction)`. With 10 ms control steps a 50 ms kick
  covers five writes. After that the wheel follows the compensated map. A held command
  never kicks again; only a new start from zero does.
- **Never during stops:** the stop ramp never kicks and ends a running kick at once, so its
  output only shrinks. Every disable and the braking rest forget the kick. E-stop, faults
  and maintenance are unchanged.
- **Bounded:** the record keeps the kick at or below `max_output_percent` and its duration
  within 1–100 ms (`kMaxKickDuration`, the stop-ramp budget). The final clamp to the
  approved bound still applies.
- **Provisional value:** an operator-chosen value (`0` = off), not a measured breakaway
  threshold; #167 calibrates it. The kick is a deliberate, bounded step at motion start and
  replaces the role of a high floor. The retired prototype's 70 % boost was neither bounded
  by the record nor limited to the start.

### Signs

With no polarity bit set:

| Command | Left wheel intent | Right wheel intent | M2 (left) duty | M1 (right) duty |
| --- | --- | --- | --- | --- |
| Forward `v > 0` | + | + | + | + |
| Reverse `v < 0` | − | − | − | − |
| Counter-clockwise `omega > 0` | − | + | − | + |
| Clockwise `omega < 0` | + | − | + | − |
| Zero | 0 | 0 | 0 (coast, or brake with `stop_mode` 1) | 0 (coast, or brake with `stop_mode` 1) |

A positive duty drives the bridge's OUT1 (M+) high. A set polarity bit flips that
wheel's duty only. The retired prototype drove both bridges M−-positive for forward
(`Drive1.Drive(!forward)`, `Drive2.Drive(forward)` with Drive1's pins swapped), so its
wiring suggested both polarity bits set. That was source analysis of the old code and
was superseded by the #317 observation below.

### Assembled-robot polarity (#317)

On the assembled robot, with left = M2 and right = M1 and no polarity bit set, the
operator observed (wheels lifted) that the right wheel followed every command and the
left wheel ran opposite to every command: a sign inversion, not a channel error. The
fix is per robot, not in code: provision `drive_polarity` = 1 (bit 0, left reversed)
through the [maintenance console](firmware-provisioning.md). With both applied, forward,
reverse, CCW and CW were operator-observed correct on lifted wheels.

This is an operator observation, not a measured per-wheel sign table with captured duty
traces, and not on-floor driving. Polarity is a record field, so another assembly may
need a different value.

### Rates (provisional)

There is no motor, wheel or chassis acceleration evidence. The normal acceleration and
deceleration therefore reuse the #156 stop-ramp budget instead of inventing a value: a
change of the full provisioned wheel speed takes at least `kNormalFullScaleRampTime` =
100 ms (`maxWheelSpeed / 0.1 s`). The stop ramp uses `kStopFullScaleRampTime` = 100 ms,
which `static_assert` ties to `timing::kStopRampMax`. Both are commanded-output limits;
real deceleration, slip and coasting are unmeasured. #167 refines them from calibration.

## Two ways to end motion

| Event | Path | Output |
| --- | --- | --- |
| EmergencyStop, any fault, maintenance, shutdown, boot, latch clear | Immediate `disable()` inside the gate call | Every bridge input low at once, **no ramp step**, ramp state reset |
| Any fault, shutdown, task-watchdog expiry (after the disable, #162) | `powerDown()`: both bridges to sleep (GPIO18 low) | Outputs high-impedance whatever the inputs do; every later write refused until reset ([safety](firmware-safety.md#faults-and-task-failures)) |
| Stop, expiry, session end or replacement (disconnect, notifications off, result overload), a refused stale snapshot | Normal stop ramp (#156 B6) | Each control step moves the output toward zero at the stop rate; at zero the drive rests: disabled (coast), or braking with `stop_mode` 1 ([braking at rest](#braking-at-rest)) |

- The gate records the stop decision time. If the output is not at zero
  `kStopEnforcementLimit` (120 ms) after it, the supervisor faults (`StopRampOverrun`)
  and disables. A control task that stalls during the ramp faults as before
  (`ControlStalled`, B7).
- A ramp step never uses the old setpoint, and its magnitude never increases. An
  E-stop or fault during a ramp disables immediately and the ramp never resumes.
- A new accepted Velocity during a ramp continues from the ramped output at the normal
  acceleration, without a jump.
- From full scale the ramp takes 10 control steps, so the output is zero within
  100 ms plus at most one control period after the decision (B6: ≤ 112 ms).

`RuntimeStatus.stopRamp` and the serial status line (`output=stop_ramp`) show a running
ramp. The status line also prints the last written duty (`duty_m1`, `duty_m2`).

## Motor HAL and board facts

`drive::IMotorDriver` (`enable()`, `coast()`, `write(MotorDuty)`, `sleep()`) is the hardware boundary.
`sleep()` (#162) drives GPIO18 low with one register write, which is also safe from the
task-watchdog ISR.
The production adapter is
[`src/CodeCellMotorDriver.hpp`](../../firmware/codecell-c6/src/CodeCellMotorDriver.hpp).
Board facts come from the vendor schematic in the pinned CodeCell 2.0.4 library
(`hardware/CodeCell C6 Drive/CodeCell C6 Drive Schematics.pdf`, commit `795616b`):

| Item | Source fact |
| --- | --- |
| Bridges | Two TI DRV8837: U7 → M1, U8 → M2 |
| M1 inputs | IN1 = GPIO21, IN2 = GPIO22 (CodeCell's `Drive1(22, 21)` names them the other way round) |
| M2 inputs | IN1 = GPIO2, IN2 = GPIO3 |
| Bridge sleep | Both nSLEEP on `+3.3V_SENS`, an LDO enabled by GPIO18 (SENS_PWR) with a 10 kΩ pull-down. The same rail powers the BNO085 and VCNL4040 |
| PWM | 20 kHz, 8 bit, as in DriveCell 1.1.3. A new duty applies from the next PWM period (50 µs) |

DRV8837 IN/IN control: both inputs low **coasts** (outputs high-impedance), one input
PWM with the other low drives that direction with coasting in the off phase, and both
high **brakes** (both outputs low, motor terminals shorted). Every immediate disable
coasts. A zero duty coasts, or brakes when the profile brakes at rest. The adapter keeps
the last input pair per channel and orders its two writes so that an intermediate pair can
only drive in the motion's own direction:
- into a direction, the opposite input is lowered first;
- into brake, the driving input is raised first.

A new duty applies from the next PWM period, so an intermediate pair lasts at most one
period (50 µs). From coast into brake, or back, one intermediate pair can drive one way for
at most that period. This is source analysis, not a measurement (#238). Braking holds the
input at the all-ones duty, which Arduino-ESP32 3.x turns into full-on.

### Braking at rest

With `stop_mode` = 1 (`drive::ZeroOutput::Brake`) the robot brakes instead of coasting
whenever it is at **normal rest**:
- idle, once the runtime is ready;
- the end of every normal stop ramp: Stop, expiry, session end or replacement;
- a wheel commanded to zero while the other moves, for example the stationary wheel of a
  pivot, or the zero step of a reversal.

The gate decides (`ActuatorGate::restLocked`) and calls `IDriveOutput::brakeAtRest()` only
while the runtime is ready and neither E-stopped nor faulted. Everything else keeps the
immediate disable:
- E-stop, maintenance, faults, shutdown, boot and the E-stop clear all coast, and faults
  still sleep the bridges.
- A latched E-stop keeps coasting on every control step. Braking resumes at the first
  control step after an accepted clear.
- A refused brake write faults like any refused write (`DriveWriteFailed`, coast, then sleep).

The status line shows `output=braked`. With `stop_mode` = 0 the gate makes exactly the calls
it made before schema 2. Braking stops a coasting wheel sooner and holds it against being
pushed, but the stopping distance and holding force are unmeasured (#238).

Start-up order: `begin()` in `setup()` attaches the four inputs to LEDC at zero duty
while the bridges are still asleep. `FirmwareRuntime::start()` then disables and loads
the record. Only a valid profile calls `enable()`, which raises GPIO18 to wake the
bridges with every input low. An unprovisioned board therefore never wakes them, and a
failed attach makes the boot disable fail, so the runtime faults.

From these sources the bridges should be asleep through reset and boot: GPIO18 is
pulled down on the schematic, and the TI DRV8837 datasheet specifies internal
pull-downs on its inputs. That, the actual
coasting behaviour and the output timing are **not measured** (#238). Waking the
bridges also powers the on-board sensors; a future IMU user must keep that in mind.

The channel assignment (left = M2, right = M1) is fixed in `DriveProfile.hpp`
(`kLeftWheelChannel`/`kRightWheelChannel`); the record has no field for it. The
prototype's left = M1 swapped the turn directions on the assembled robot (#317); the
current assignment is operator-observed on lifted wheels only, see
[assembled-robot polarity](#assembled-robot-polarity-317).

## Not covered

- Any powered, wheels-raised or bench motor test, polarity, the electrical output
  against the bound, boot/reset pin levels, disable timing and physical stopping:
  [#238](https://github.com/Krzys2002/Mini_Robot/issues/238), then
  [#166](https://github.com/Krzys2002/Mini_Robot/issues/166).
- Calibrated wheel speed, deadband and kick values and rates: [#167](https://github.com/Krzys2002/Mini_Robot/issues/167).
  The compensation, kick and braking mechanisms exist, but their values are provisional.
- Wheel feedback control: none. The board has no wheel encoders (#154).
- Commands reach the drive only through the v1 [BLE peripheral](firmware-ble.md) (#163).
  Watchdog, E-stop and fault recovery: [safety enforcement](firmware-safety.md) (#162).

## Verification

Host tests (`core` label, [`tests/`](../../firmware/codecell-c6/tests/DriveKinematicsTest.cpp)):

- `DriveProfileTest`, `DriveKinematicsTest`: profile rules and exact boundaries; signs
  for forward, reverse, both rotations and zero; the combined-arc values; saturation
  that keeps curvature; extreme inputs; quantization never above the bound; polarity
  and channel assignment; deadband compensation:
  - zero and residue stay zero;
  - the smallest command gives the minimum and full scale gives the bound;
  - monotonic and odd symmetric, with polarity applied after it;
  - the zero mode carried by `MotorDuty`.
- `WheelRateLimiterTest`, `BoundedDriveOutputTest`: acceleration and deceleration
  boundaries, the elapsed-time clamp, reversal through an exact zero write, the stop
  ramp within B6, no startup boost without a minimum, the minimum as the first step with
  one, an immediate disable that resets the ramps, refusal of non-finite and overflowing
  input, an input sweep against the bound, HAL failures; `brakeAtRest()`, a braking zero
  wheel and a stop ramp that ends braked. Start kick:
  - it lasts its duration from rest, then follows the map;
  - a reversal kicks again after its exact zero;
  - the stop ramp ends a running kick and never kicks;
  - a disable forgets it;
  - it never lowers an output above it and stays within the bound.
- `ActuatorRuntimeTest`: the real drive in the runtime. E-stop during acceleration and
  E-stop or maintenance during a stop ramp coast inside the call with no later write.
  Stop and expiry ramp monotonically to zero within the budget. A stall during the ramp
  faults. A ramp that never ends is enforced (`StopRampOverrun`). Out-of-range commands
  are rejected before the actuator path. A refused HAL write faults and coasts.
  Profile rejection faults before any task starts. With a braking profile:
  - boot coasts, and idle brakes once ready;
  - Stop, expiry and session end end braked without a coast;
  - E-stop and maintenance coast, and a latched E-stop coasts on every step until it is
    cleared;
  - a refused brake write faults and sleeps.

  A coasting profile never brakes.
- `ProvisioningRuntimeTest`: the provisioned record configures the drive profile, and
  records at their exact limits stay valid profiles.

Bench check (USB only, no battery, no motors, 2026-11-15): the production image was
flashed to the unprovisioned board. Status lines reported `start=faulted state=Fault
output=disabled duty_m1=0 duty_m2=0 fault=ConfigurationUnavailable`, so the bridges
were never woken. The board's previous full flash (the `ble-lifecycle` fixture) was
then written back, and an 8 MB read-back matched its SHA-256. This shows the commanded
state only.
