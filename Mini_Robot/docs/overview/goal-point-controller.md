# Baseline goal-point controller

Issue #75 supplies `GoalPointController`, a forward-only `IController`
implementation for the [supervisory loop](supervisory-control.md). It adds no BLE,
GUI, camera, motor, planner or clock dependency. Physical closed-loop commissioning remains separate work. #76 adds
[live application composition and target UI](live-visual-control.md); `main.cpp` never starts
motion automatically.

## Inputs, errors and arrival

`evaluate(measured, target)` is a pure calculation returning optional
`GoalPointEvaluation`: state, errors and a body-frame velocity command. Both poses
use world metres/radians with zero heading along +X and positive rotation CCW.
For world displacement `(dx, dy)`, measured heading `theta` and range `rho`:

```text
rho = hypot(dx, dy)
forwardError =  cos(theta) dx + sin(theta) dy
leftError    = -sin(theta) dx + cos(theta) dy
bearingError = wrap(atan2(dy, dx) - theta)
headingError = wrap(targetHeading - theta)
```

Heading inputs are normalized before subtraction; errors use the existing
`(-pi, pi]` convention. At exactly zero range, bearing error is defined as zero.
Nonfinite poses or nonrepresentable displacement/body-frame errors return no
evaluation. The `calculate(ControlInput)` adapter additionally rejects a missing
pose or Unknown/Stale/Lost tracking. The loop still owns actual age/session checks,
and submission-time gates, freshness and Stop routing.

The pure `evaluate(measured, target)` call is stateless. The `calculate` adapter
retains the goal phase during one run: it enters the position/heading region at
the configured entry tolerance and keeps aligning until the measured distance
exceeds the larger exit tolerance. `reset()` clears that phase before a new run.
This hysteresis prevents position jitter during in-place heading alignment from
switching the command back to approach. It does not filter measurements or
claim physical settling.

Inside the inclusive position tolerance, translation is zero. With
`alignFinalHeading=true`, heading alignment continues until the absolute heading
error is inside its inclusive tolerance; then state is Arrived and both outputs
are exactly zero. With `alignFinalHeading=false`, position alone establishes
arrival. Repeated arrived inputs inside the exit tolerance remain stopped. A
measurement beyond the exit tolerance returns the controller to approach.
Physical settling/noise tuning is not established by ideal convergence tests.

## Feedback law and bounds

All parameters are supplied through `GoalPointControllerConfig`, with no assumed
physical robot gains or limits. Gains, speed limits and tolerances must be finite
and positive. `bearingGainPerSecond > positionGainPerSecond` is required;
heading tolerance is at most pi and the turn-in-place angle is in `(0, pi/2]`.
The position exit tolerance must exceed the entry tolerance; it defaults to
twice the entry value. Constructor validation throws `invalid_argument` otherwise.

The controller and `ControlLoopConfig` each carry speed-cap fields so both the
policy and command-submission boundary can enforce limits. In the desktop app,
`ApplicationConfig::manual` is the shared source: the optional
`manual.maximum_linear_m_per_s` and `manual.maximum_angular_rad_per_s` are loaded
by `ConfigLoader`, then `LiveVisualSettings::fromApplication` copies each value, or
the 0.1 m/s / 1.0 rad/s fallback when unset, into both configs. Each Start bounds
both pairs by the selected robot's advertised Robot Info limits (#336): an unset
axis takes the robot's limit and a set one is lowered to it (`resolveVelocityLimits`). The goal-controller fields are ordinary config members,
not static defaults. Keep this mapping aligned if either config API changes.

Outside position tolerance, using `alpha = bearingError`:

```text
omega = clamp(kBearing alpha, -omegaMax, omegaMax)
if abs(alpha) >= turnInPlaceAngle:
    v = 0
    state = TurningToPoint
else:
    ramp = clamp(1 - abs(alpha) / turnInPlaceAngle, 0, 1)
    v = min(kPosition rho, vMax) ramp
    state = Approaching
```

Thus a point behind the robot is approached by turning in place first, never by
reversing (`evaluate()`, path following, and `calculate()` without bench minimums; see
[Bench behaviour](#bench-behaviour-on-the-robot) for the exception). Except at the exactly opposite bearing, turns follow the shortest
signed angular error. The antipodal tie maps to +pi and chooses CCW. As with any
shortest-turn policy, the preferred direction has a cut at the antipodal error;
this is distinct from a spurious command jump caused by equivalent raw headings
at +pi/-pi. The tests check wrap-equivalent headings and small wrapped errors.

The ramp reaches zero at the turn-in-place boundary, so forward speed does not
jump from zero to half the proportional speed at the threshold. Within the
alignment exit tolerance, final alignment uses
`omega = clamp(kFinal headingError, -omegaMax, omegaMax)` and `v = 0`.
Proportional saturation compares magnitudes before multiplication to avoid
overflow even for extreme finite gains; zero error remains zero when the
saturation threshold underflows. Outputs stay within configured bounds.
The live application injects the same manual-control velocity limits into this
policy and the loop. The policy saturation shapes its requested output; the
loop independently reapplies its command-authority bound before submission.
These are semantic v/omega setpoints, never wheel PID or PWM.

In the ideal continuous, unsaturated approach region,
`rho_dot = -kPosition rho cos(alpha)^2` and
`alpha_dot = kPosition cos(alpha) sin(alpha) - kBearing alpha`.
The gain ordering makes the bearing correction dominate the geometric term
there; the in-place stage reduces larger bearing errors before translation.
Final heading regulation is proportional on the shortest error. This motivates
the baseline; it is not a guarantee for arbitrary sampled periods, gains,
actuator saturation, latency, noise, slip or physical robot behavior. The caller
must select a compatible control period and experimentally validated settings.

## Bench behaviour on the robot

With bench minimums enabled, `calculate()` adapts the law above to the plant
seen in the robot 9 control-run traces of 2026-12-16: about 0.25 s from a
command to the motion it causes, roughly twice the commanded speed once moving,
and static friction that kept 1.5–2 rad/s in-place turns from starting at all
while the same requests kept an already turning robot going. `evaluate()` is
unchanged. `PathTrackingController` turns these adaptations off
(`compensatePlant = false`), so its first and last approach keep the forward-only
bench behaviour, and its own no-progress timeout ends a stalled path.

- **Lag prediction.** `actuationLagSeconds` (`visual_control.actuation_lag_s`,
  0.25 s by default) extrapolates the measured pose by its measured velocity,
  over the observation age plus whatever remains of the lag after the last motion
  request. Velocity comes from captures at least 120 ms apart, with deadbands so
  a stationary robot's jitter is not extrapolated. Precision phases, which wait
  for a settled robot, use the measured pose. Settling, arrival and stall waits
  are extended past the lag.
- **Reverse near the goal.** Inside `reverseApproachRadius` (default twice the
  exit tolerance) a goal more than 90° off the nose, with 0.3 rad hysteresis, is
  approached in reverse on the rear bearing instead of by a half turn toward a
  point a few centimetres away. Reversing continues out to one position
  tolerance beyond that radius, so readings around it do not alternate between
  reversing and turning.
- **Breakaway kicks.** A continuous turn or drive request that has not moved the
  robot within the lag plus 150 ms gets a 100 ms kick above it, then the watch
  restarts. Each unanswered kick is 0.3 rad/s (0.01 m/s) stronger up to the
  velocity cap. The level that started motion is reused for the next stall. A
  stall whose kicks reached the cap teaches nothing, since the robot was held
  rather than breaking away, and once a level is known one stall raises it by at
  most one step.
  Position pulses near the goal that leave the robot in place (under 2 mm) are
  each 0.01 m/s stronger, up to the linear cap; one that moves it lets the next
  step back down by 0.01 m/s, so a raised level does not persist. Near the
  goal 1 mm of capture jitter moves the bearing by about 0.07 rad, so bearing
  pulses, once started, continue until the bearing is 0.1 rad inside the 0.42 rad
  limit, and a precision phase holds out to 5 mm beyond the near-goal radius.
  Otherwise jitter alternates pulses with position moves or continuous turns on
  every capture, and each switch restarts the escalation.
  Heading and bearing pulses escalate up to the angular cap rather than the turn
  minimum, keep their escalation when noise moves the robot between heading
  pulses and arrival confirmation, and stay near the lowest speed that moved it.
- **Turn minimum as a sustain level.** Continuous in-place turns are held
  between the turn minimum and 1.5 times it; above that the robot speeds up
  steeply and overshoots by the lag. A forward request tapered below the forward
  minimum more than half the turn-in-place angle off the bearing becomes an
  in-place turn instead of a wide arc at the minimum.
- **Holding position at the goal.** With final heading alignment, the policy
  estimates the tracked point's body-frame offset from the point the robot turns
  about. In an in-place turn the tracked point circles that point, so two
  captures taken after any translation has played out, at least 0.5 rad apart
  in chord terms, give an offset sample; samples above 30 mm are discarded and
  the rest form a decaying weighted average. Once known, the policy steers the
  turning centre onto the place it must stand for the tracked point to reach the
  goal at the goal heading. Turning at the goal then no longer moves the
  controlled point out of the goal region, and at the goal heading the error
  equals the tracked point's error. A mount offset and a sticking wheel both
  produce such an offset. Arrival still requires the tracked point itself inside
  the position tolerance. When the turning centre is in place but the tracked
  point is not, a heading error that swings the tracked point by more than half
  the tolerance is turned out, which does not move the centre; a smaller one,
  which pulses may not resolve, is closed by approaching further in with the
  centre.
- **Heading bracketing.** Once heading pulses have overshot the target both
  ways, arrival accepts the configured heading tolerance instead of the stricter
  bench band (0.6 of it): the plant's smallest turn from rest can be coarser than
  that band.

`GoalPointRobotPlantTest` drives the production loop against a body-level fit of
that plant (lag, speed gains, static and sustaining turn levels). Six scenarios
taken from the recorded runs (aligned start, goal behind, overshoot just past
the goal, near-side stalls), and five with the tracked point 14 mm ahead of the
turning centre, must reach the goal without stalling or spinning at the
operator's 0.03 rad heading tolerance, and confirm arrival at 0.08 rad. They
must also confirm arrival with the tracked point inside the position tolerance
when it is 25 mm from the turning centre and the heading tolerance is 0.5 rad. At
0.03 rad arrival is not required: the modelled smallest in-place turn from rest
(about 0.1-0.15 rad) is coarser than that band. A disabled sweep varies the lag,
gains and breakaway level across 200 random goals, half with the tracked point
14 mm from the turning centre in a random direction. At 0.08 rad, 98 and 97 of
100 arrive; at 0.03 rad, 57 and 55 of 100 confirm arrival within 40 s. At each
tolerance one offset run is counted as spinning, and the rest are still
correcting the heading at 40 s, nearly all within 10 mm. The model is a fit to
traces, not a physical identification.

## Deterministic verification and limits

`micro_robot_goal_controller_tests` covers error frames/signs, proportional and
saturated output, continuity at the turn boundary, position hysteresis, pose
versus point goals, repeated arrival, heading wrap, invalid/unavailable inputs,
configuration validation and finite extremes. A deterministic integration case
adds bounded pose noise and a three-cycle actuation delay while checking that
heading alignment remains in place within the exit tolerance.

Nine scenarios execute the production `ControlLoop` → `RobotManager` →
`SimulationTransport` boundary with virtual 20 ms steps. The harness integrates
the existing ideal no-slip unicycle derivative and feeds the resulting pose back
through `RobotTracker` as fresh measurements. Starts include forward, backwards
orientation, a point behind the robot, lateral and signed-world goals, heading
wrap, final-heading-only correction, a point-only goal and an already-arrived
robot. Each checks all command bounds and five consecutive arrived zero outputs.
The 80 s simulated horizon is a test bound, not a physical settling-time claim.
No production robot-physics model or extra authoritative WorldModel is added.
The noisy/delayed case is a synthetic stress test, not physical tuning evidence.

Run root core and host presets, plus the standalone core entry point for shared
target registration. Physical camera/radio/motor and native GUI/platform checks
are **NOT RUN** unless separately recorded. Existing physical stopping/integration
validation remains #228 and firmware issues; physical tracking/age acceptance is
#236. No physical acceptance checklist is introduced or duplicated by #75.

## Approved stack

This work is stacked on #74 PR #291 at
`c86ddbdac58b6821ad699ff5396f8c2da765156b`, explicitly approved by the maintainer.
The child branch is `feat/75-goal-point-controller`; its initial PR base is
`feat/74-supervisory-control-loop`. The parent was open, non-draft, with no review
or check rollup when inspected. Its local results are recorded in the supervisory
guide, not presented as remote CI. Merge #291 first, then verify actual master
source and review/rebase or replay the child-only diff as appropriate. Retargeting
or remote history changes require approval; no parent merge is performed here.
