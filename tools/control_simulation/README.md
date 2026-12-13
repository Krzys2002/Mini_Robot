# Visual controller and control loop analysis

The existing bench minimums improved point-goal reachability in this model, but every
bench run that reported arrival finished outside the 0.03 rad heading tolerance. The
same settings had no effect on the tested path, which stalled before the first
waypoint in every high-drag run. These outcomes identify two different failure modes
to address before using the controller's arrival announcement as an accuracy metric.

## Versions and execution path

The desktop baseline is [`2acb442`](https://github.com/Krzys2002/Mini_Robot/commit/2acb442),
which includes the drawn-path implementation from [PR #345](https://github.com/Krzys2002/Mini_Robot/pull/345).
The standalone simulator built against CodeCell C6 firmware
[`5e53d19fd1f42c7467306f9a851e8d546164e651`](https://github.com/Krzys2002/Mini_Robot/commit/5e53d19fd1f42c7467306f9a851e8d546164e651),
the head of [PR #340](https://github.com/Krzys2002/Mini_Robot/pull/340) when checked on
2026-12-13. The drive, runtime and timing files relevant to this study also had
identical content on the desktop baseline. The model uses the portable firmware's
`BoundedDriveOutput` itself for differential mixing, proportional wheel saturation,
per-wheel slew and reversal limits, the stop ramp, 8-bit PWM quantization, polarity,
and channel mapping (left M2, right M1). It injects a host motor driver into that
portable class. The desktop and robot production targets are outside the simulation build.

1. [RobotTracker](../../Mini_Robot/src/tracking/RobotTracker.cpp) ingests a delayed
   metric pose into [WorldModel](../../Mini_Robot/src/world/WorldModel.cpp) using
   its capture timestamp. The simulation uses the application's default filter gains of 1.
2. [LiveVisualController](../../Mini_Robot/src/app/LiveVisualController.cpp) chooses the
   point or path policy, resolves configured and advertised velocity ceilings, and
   submits Stop after the policy reports arrival. This driver mirrors that composition
   with actual core classes and a virtual clock. It models the
   [Qt scheduler](../../Mini_Robot/src/app/QtControlLoopScheduler.cpp) timer cadence.
   The production coordinator can also poll through event-driven refresh.
3. [ControlLoop](../../Mini_Robot/src/control/ControlLoop.cpp) checks the frame,
   pose freshness, monotonic clock, and ready session before calculating. It
   checks the gates again before submission, applies the enabled minimums,
   and scales requested linear and angular velocity jointly to stay within the
   caps. The loop retains its schedule phase and skips missed periods.
   A tracking or session failure inhibits the loop and attempts Stop. Controller
   and clock faults latch until acknowledged, and inhibition requires an explicit restart.
4. [RobotManager](../../Mini_Robot/src/app/RobotManager.cpp) routes commands to the
   injected [SimulationTransport](../../Mini_Robot/src/simulation/SimulationTransport.cpp).
   The transport quantizes the body command to mm/s and mrad/s and enforces the
   simulated device deadline. The harness delivers that setpoint to the firmware
   drive model every 10 ms. The two wheel plants turn signed PWM into independently
   varying speed. Their mean yields chassis translation, and their difference
   divided by the 40 mm track yields yaw rate.

### The two policies

| Policy | Approach | Near the goal |
| --- | --- | --- |
| [Point goal](../../Mini_Robot/src/control/GoalPointController.cpp) | Turns in place for errors at or above 60°. Below that angle, requests forward speed proportional to range with bearing-dependent reduction, and angular speed proportional to bearing. | Enters heading alignment at 5 mm and can remain there out to 10 mm. With heading alignment enabled, declares arrival when measured heading error is within 0.03 rad while in that region. |
| [Drawn path](../../Mini_Robot/src/control/PathTrackingController.cpp) | Approaches the first waypoint as a position-only goal, then advances a bounded projection along the drawing. Pure pursuit uses a nominal 60 mm lookahead and couples yaw rate to forward speed to preserve curvature. | Uses the position-only point policy near the endpoint and applies the 5 mm endpoint tolerance. It has no final heading requirement. |

The default gains are 1/s for range, 3/s for bearing, and 2/s for final heading.
The proportional setting uses them directly. The bench setting uses the same gains
and caps with the existing launch minimums from [main.cpp](../../Mini_Robot/src/app/main.cpp).
Point runs raise forward commands above 10 mm/s to at least 60 mm/s. Both policies
can raise nonzero turns in place to 2.5 rad/s, including point-goal final alignment.
Path mode skips the linear minimum, including during approach to its first waypoint.

## Experiment

- A 1 m × 1 m synthetic tabletop holds four independently controlled robots in separate
  lanes. They run a point goal with a final heading, a four-waypoint drawn path,
  the same type of path with a 600 ms camera dropout, and a path with a 500 ms pause
  in desktop polling. The interruptions begin at 2 s. The camera is still
  streaming during the simulated missing poses, and the camera and firmware continue
  through the scheduler pause. Routes share no intentional crossings.
- Both settings use seeds 0–63 with paired start-pose, plant, and camera draws.
  Each even seed uses low drag and each odd seed uses high drag.
  The two wheels get separate ±12% gain variation, 60–110 ms first-order
  time constants, and filtered independent speed perturbations. The low-drag
  dead zones span 1–4% of the provisioned PWM range and the high-drag zones
  span 18–28%. These are synthetic inputs. The high-drag range was chosen to
  exercise stiction around the behavior described in the
  [provisioning bench record](../../Mini_Robot/docs/testing/firmware-functions-309-record.md).
- Body and wheel caps use the recorded provisional 100 mm/s, 5 rad/s,
  60% maximum output and 40 mm track profile. Command validity is 250 ms on
  the desktop and capped to 200 ms at the simulated receiver. The point/path
  request period is 50 ms, firmware updates use 10 ms, and physics uses 5 ms.
  Pose samples are generated at a 33 ms nominal cadence with about 35–65 ms of
  delivery delay and independent bounded ±1.5 mm spatial and ±0.012 rad heading
  noise. Ordinary runs had pose ages up to 95 ms at the loop.
- The driver stops unresolved runs at 24 s, then observes the plant through 25 s.
  **Reported arrival** is the production policy's camera-based decision.
  **In tolerance at rest** directly checks simulated truth at the end of the run
  against 5 mm and, for point runs, 0.03 rad. For paths, RMS is computed from
  ground-truth distance to the nearest drawn segment after the initial approach
  and before the run ends. Only the uninterrupted path contributes RMS to
  the table. Median arrival times only include controller-reported arrivals.

## Reference results

128 tabletop trials produced 512 robot outcomes.

| Task | Drag | Reported arrivals, proportional / bench | At rest in tolerance, proportional / bench | Median final position error, proportional / bench |
| --- | --- | ---: | ---: | ---: |
| Point goal | Low | 19/32 / 32/32 | 3/32 / 0/32 | 4.45 / 3.53 mm |
| Point goal | High | 0/32 / 32/32 | 0/32 / 0/32 | 21.42 / 2.69 mm |
| Drawn path | Low | 32/32 / 32/32 | 27/32 / 27/32 | 4.67 / 4.67 mm |
| Drawn path | High | 0/32 / 0/32 | 0/32 / 0/32 | 570.77 / 570.77 mm |
| Path with scheduler pause | Low | 32/32 / 32/32 | 20/32 / 20/32 | 4.75 / 4.75 mm |
| Path with scheduler pause | High | 0/32 / 0/32 | 0/32 / 0/32 | 570.54 / 570.54 mm |

- **Point goal.** The bench setting added 45 reported arrivals in the paired runs.
  The median error in the reported pose at arrival was 0.02 rad, while the
  median ground-truth heading error had already reached 0.13 rad by that same
  instant and reached 0.33 rad after stopping. This is consistent with the
  unconditional in-place floor during final alignment, stale-by-design camera
  observations, and continued turning through the stopping transient. Among the
  45 proportional timeouts, 32 remained in approach and 13 in heading alignment.
- **Drawn path.** The low-drag runs reached the endpoint in a median 16.98 s and
  had a median 3.68 mm cross-track RMS in both settings. Every high-drag run
  remained in the first-waypoint approach. For that phase the path uses
  proportional position control without the linear floor. Near the waypoint,
  the requested wheel output fell below the simulated dead zone.
- **Camera dropout.** Every run inhibited 275 ms after the first missing-capture
  interval started, submitted Stop, and reached zero simulated PWM a further
  15–35 ms later. No new motion command followed camera recovery. The 250 ms
  freshness limit is measured from the last accepted capture, and the simulated
  scheduled poll detects the first violation.
- **Scheduler pause.** The simulated watchdog expired 205 ms after the last
  desktop motion request (5 ms to the next firmware tick plus 200 ms of
  validity). PWM reached zero 10–30 ms after expiry. Each resumed loop skipped
  nine missed periods and issued a fresh command when polling resumed with
  current tracking. There was no desktop inhibition in this case.
- **Workspace clearance.** Minimum sampled edge clearance was 72.03 mm and
  inter-robot envelope clearance was 123.51 mm for the chosen lanes with a
  36 mm radius. The simulator measures clearances without applying collision
  forces. These fixtures exercise parallel independent control, leaving shared
  path coordination and obstacle avoidance outside the experiment.

### Controller changes suggested by the evidence

First test a phase-specific turn profile for final alignment. Limit the yaw rate as
the heading error closes, then only announce arrival after a confirmed low-motion
interval and a fresh observation inside the final tolerance. A separate path test
should use a stiction-aware first-waypoint approach that keeps the coupled
forward/angular behavior of the pursuit phase intact. Measure the PWM-to-speed
curves and yaw stopping transient per wheel before selecting compensation or
acceptance values for a physical robot. The threshold values in this study are
simulation inputs and should not be used as actuator settings.

### Coverage and limits

The adapter's simulated telemetry carries its active setpoint. It is not motor
feedback. The drive model uses firmware PWM and the plant uses synthetic gains,
stiction, lag and noise. The run exercises the real desktop control policies and
supervisory state machine and the pinned firmware's portable drive output. It does
not execute the embedded BLE stack, FreeRTOS supervisor, physical drivetrain,
camera calibration, or Qt event dispatcher. The model routes its timer-only
camera safety checks at 50 ms and detects device expiry at the 10 ms firmware
update. The motor figures are modeled duty counts and settled pose, not measured
stopping times or hardware acceptance. A separate firmware host test run covers
portable runtime safety behavior.

## Reproduce

From the repository root, use the exact firmware revision above. A local
`git fetch --no-tags origin refs/pull/340/head` can retrieve the PR if the object
is missing. Check the revision printed by Git before substituting a later head.

```sh
run_dir="$PWD/build/control-loop-simulation"
firmware="5e53d19fd1f42c7467306f9a851e8d546164e651"
mkdir -p "$run_dir/firmware-pr-340"
git archive "$firmware" Mini_Robot/firmware/codecell-c6/include |
  tar -xf - -C "$run_dir/firmware-pr-340"
cmake -S tools/control_simulation -B "$run_dir" -DCMAKE_BUILD_TYPE=Release \
  -DCODECELL_INCLUDE_DIR="$run_dir/firmware-pr-340/Mini_Robot/firmware/codecell-c6/include"
cmake --build "$run_dir" --target control_simulation --parallel
"$run_dir/control_simulation" "$run_dir/reference" 64 0
python3 tools/control_simulation/report.py "$run_dir/reference" --plots \
  > "$run_dir/reference/summary.md"
```

The simulator requires C++20 and CMake 3.24. Python 3 generates the summary.
The `--plots` option uses Matplotlib, verified with version 3.10.7. The two last simulator arguments
select the number of seeds and the representative seed to trace. Use seed 0 for
the low-drag example or seed 1 for the high-drag example.
`runs.csv` contains per-robot metrics including terminal controller phase,
`trace.csv` contains PWM and wheel motion for the selected seed, and `routes.csv`
stores the workspace goals and drawings. Negative metric fields mean the event
or measurement did not occur. Figures are `workspace.png`, `settled-errors.png`
and `interruptions.png`.

The reference build used Apple Clang 21 and Release mode. The same run reproduced
all three CSVs and the Markdown summary byte for byte. The desktop core preset
passed 794 tests. The exact firmware PR's standalone host suite passed 351 tests
with warnings treated as errors.
