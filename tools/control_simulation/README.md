# Visual controller and control loop analysis

The first sweep exposed two failures. The old bench settings reported arrival while
the robot was still turning, and the path controller stalled before its first waypoint
under high drag. The follow-up retests both fixes using the same seeds and includes a
third setting with faster turn requests.

## Representative route benchmark

The simulator repeats straight, curved, S-turn, and mixed routes across seeds.
Each consecutive low- and high-drag seed pair uses the same geometry. The
CSV records per-run cross-track RMS, mean and maximum error from the first
waypoint handoff through path execution. It also records completion time and
the modeled distance traveled during pursuit divided by the drawing length.
The report groups these measurements by route, drag, and controller setting.

The benchmark writes desired waypoints and physical-model pose samples for a
representative seed of each geometry at the requested trace seed's drag level.
The pose trace includes cross-track error during pursuit. Vision samples use
simulated capture delay and pose noise. The controller parameters and wheel
disturbance settings are described below. The earlier tables report single-geometry experiments with a 5 mm position tolerance.

During the scheduler pause the simulator records whether a nonzero command was
still active at the boundary. The tuner requires any active command to expire
within its validity and firmware-tick bound. It also requires modeled motor
duty to reach and stay at zero before the scheduler resumes. An idle command
at the boundary needs zero duty during the pause. These checks cover the
simulated transport and drive model. Physical watchdog timing and stopping
remain open.

## Offline controller auto-tuning

`autotune.py` runs the actual controller in the standalone simulator and
produces a recommendation for the existing visual tuning fields. It searches
81 combinations of forward gain, bearing gain, final heading gain, and path
lookahead. The evaluation uses the four scenarios, 1-second and 2-second wheel
disturbances, a 0.15 m/s forward cap, a 0.10 m/s minimum, and a 5 rad/s turn cap.
The tolerances and robot model stay fixed during the search.

The tuner ranks candidates by verified point arrivals, then by the weakest
point result across disturbance intervals and drag levels, high-drag path
time and cross-track error, and point-goal time. A candidate must preserve
verified path and post-pause arrivals in each interval and drag group. The
checks also cover false arrival reports, workspace and robot clearances,
camera-loss inhibition, and resumption after a scheduler pause. The tuning
uses simulated pose and controller outcomes throughout.

```sh
mkdir -p "$run_dir/autotune"
python3 tools/control_simulation/autotune.py "$run_dir/control_simulation" "$run_dir/autotune" \
  > "$run_dir/autotune/report.md"
```

By default the search uses seeds 0–63 and checks the single training winner
against the baseline on seeds 64–127. The candidate must improve the
holdout score without losing verified point arrivals at either disturbance
interval. If it fails, the recommendation retains the baseline.
`--train-seeds` and `--holdout-seeds` accept even counts to retain equal
low- and high-drag samples. The script uses Python 3.10 or later. It writes
`recommendation.json` and `candidates.csv` in the output directory.

In the default sweep, the training winner improved verified point arrivals
from 71 to 79. On the holdout seeds it completed 66 versus 74 for the baseline,
so the tuner retained the original gains. An expanded run with 192 training
seeds and 128 holdout seeds also retained the baseline. Its candidate raised
the total holdout point count from 137 to 140, while at the 2-second interval
it fell from 68 to 63.

The recommendation maps to **Forward gain**, **Bearing gain**, **Final heading
gain**, and **Path lookahead** in the desktop tuning panel. The tool writes
simulation files only. Applying a recommendation to a robot requires validating
the wheel model and the real control behavior for that setup.

## Path tuning for 1- and 2-second disturbances

The original bench path controller could spend several seconds alternating
brief turn requests and settling waits near a waypoint. At low wheel output,
some of those short turns barely overcame the modeled deadband. Bench path
waypoints now use continuous, bounded in-place steering while the measured
bearing is outside the forward approach range. Forward pulses still wait for
a fresh pose captured after the stop and settling interval. Position tolerance,
arrival confirmation and the point-goal policy are unchanged.

The comparison uses seeds 0–63, the same firmware model, a 0.15 m/s forward cap,
a 0.10 m/s forward minimum, and the same 24-second cutoff.

| Wheel disturbance redraw | Confirmed high-drag paths before | Confirmed high-drag paths after | Median high-drag arrival before | Median high-drag arrival after | Median high-drag cross-track RMS before / after |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 s | 28/32 | 32/32 | 15.025 s | 13.325 s | 4.96 / 4.81 mm |
| 2 s | 27/32 | 32/32 | 15.05 s | 13.70 s | 4.74 / 4.35 mm |

All 32 tuned runs per interval were within 5 mm of the endpoint at rest. The
tuned setting also finished 32/32 high-drag runs at each interval on seeds
64–127. The 0.06 m/s minimum with the faster wheel model and 2-second
disturbances had one fewer confirmed completion, from 11/32 to 10/32, with
12/32 within endpoint tolerance at rest in both runs. The 7.5 rad/s cap paired
with that smaller forward minimum gave the same path results.

## Wheel disturbance redraw interval

The simulator defaults to a new independent disturbance for each wheel
every **1 second**. Pass `2000` for a 2-second interval or `5` to reproduce
the original 5 ms runs. Each wheel holds its own draw until the next boundary.
The existing filter and wheel dynamics continue updating every 5 ms. The
per-wheel gain, deadband, time constant, and camera noise model use the same
seeded draws as before.

The 64-seed reruns across all six settings produced 1,536 outcomes per interval.
The table highlights the forward-speed setting from the turn-cap study.

| Wheel disturbance redraw | Confirmed point arrivals | Confirmed high-drag paths | Median confirmed high-drag path time |
| --- | ---: | ---: | ---: |
| 5 ms | 37/64 | 30/32 | 13.75 s |
| 1 s | 37/64 | 28/32 | 15.03 s |
| 2 s | 34/64 | 27/32 | 15.05 s |

All reported point arrivals for this setting met the modeled position and
heading tolerances at rest. The slower redraws held each wheel's speed bias
longer and reduced path completions within the 24-second cutoff.

```sh
for interval in 5 1000 2000; do
  output="$run_dir/disturbance-${interval}ms"
  "$run_dir/control_simulation" "$output" 64 1 "$interval"
  python3 tools/control_simulation/report.py "$output" --plots > "$output/summary.md"
done
```

In the wheel plot, dashed lines show the sampled values and solid lines show
the filtered disturbance applied to each wheel. Both are also in `trace.csv`.

## Turn-cap and forward-speed tests

The +50% **cap-only** case raises the commanded turn ceiling from 5 to 7.5 rad/s.
It keeps the normal turn gains, 2.5 rad/s coarse minimum, 0.10 m/s forward cap,
and 0.06 m/s forward minimum. The separate forward-speed case uses a 0.15 m/s
cap and a 0.10 m/s minimum while keeping the turn cap at 5 rad/s.

The firmware drive model needs a 0.15 m/s wheel-speed ceiling for either case.
At 40 mm track width, turning in place at 7.5 rad/s needs 0.15 m/s at each wheel.
The benchmark therefore includes a matched control with that same wheel model
and the original body caps and minimums. The modeled PWM-to-speed calibration
changes with the wheel ceiling, so compare the two cases with this matched
control. The original 0.10 m/s wheel profile and earlier +50% gain/minimum
setting are retained in the output.

| Metric across seeds 0–63 | Matched control | 7.5 rad/s turn cap | 0.15 m/s max, 0.10 m/s min forward |
| --- | ---: | ---: | ---: |
| Peak submitted turn | 5.00 rad/s | 7.50 rad/s | 5.00 rad/s |
| Peak submitted forward speed | 0.100 m/s | 0.100 m/s | 0.150 m/s |
| Point arrivals confirmed within both tolerances at rest | 36/64 | 35/64 | 37/64 |
| High-drag path first waypoint reached | 32/32 | 32/32 | 32/32 |
| High-drag path arrivals confirmed | 11/32 | 11/32 | 30/32 |
| High-drag paths in endpoint tolerance at rest | 13/32 | 13/32 | 31/32 |
| Median confirmed high-drag path time | 22.10 s | 22.10 s | 13.75 s |

The higher turn cap produced 86 commands above 5 rad/s across seven point-goal
runs. It had no effect on the tested paths. The faster forward setting submitted
5,642 commands above 0.10 m/s. Its peak modeled forward speed reached 0.169 m/s
because the cap applies to the command and the open-loop plant applies wheel
gain and disturbances after the firmware output. None of these profiles changes
the production limits or establishes a physical speed.

Both wheels have independently sampled gain, deadband, time constant, and a
new random disturbance every 5 ms. The disturbance is filtered before it
multiplies each wheel's speed. The `left_drift_fraction` and
`right_drift_fraction` columns in `trace.csv` expose the two disturbances.
Identical seeds produced the same per-wheel disturbances at every sampled
time across the settings. The wheel plot shows both independent variations and
the resulting speeds.

To generate this comparison with the build described below:

```sh
"$run_dir/control_simulation" "$run_dir/limits" 64 1 5
python3 tools/control_simulation/report.py "$run_dir/limits" --plots \
  > "$run_dir/limits/comparison.md"
```

The expanded suite ran 1,536 robot outcomes. A rerun produced identical CSVs,
and the 768 original outcomes matched on every previously recorded field.

## Follow-up with the same seeds

- **Final heading:** The controller uses the minimum for coarse turns, then uses
  short, adaptive corrections near the target angle. Each precision move has a
  70 ms command lifetime at the 50 ms loop period. Between moves, the controller
  requests zero and waits for a new pose captured after the settling interval.
  Arrival requires two distinct in-tolerance observations at least 50 ms apart
  after a longer zero-velocity hold. The alignment phase keeps its position
  hysteresis while turning and checks position again before reporting arrival.
- **Path start:** The forward minimum now applies during first-waypoint approach.
  The handoff radius is at most 12 mm and shrinks with the lookahead and first
  segment length. The pursuit policy applies the minimum within both caps while
  preserving curvature. Near the endpoint it uses the same precision approach
  and confirmed stopping behavior as position-only point control.
- **Settings:** The proportional setting uses both minimums disabled.
  The repaired bench run uses 60 mm/s forward and 2.5 rad/s for coarse in-place
  turns. The **+50% turn** run keeps 60 mm/s and sets the coarse turn minimum
  to 3.75 rad/s, bearing gain to 4.5/s, and final heading gain to 3.0/s.
  The ceiling stays at 5 rad/s. Pure-pursuit arcs retain their velocity ratio.
  The faster setting is in the simulation. The desktop keeps its existing
  launch values and tuning fields.

The follow-up produced 768 robot outcomes using seeds 0–63, the same firmware,
poses, drag draws, delays and sensor noise, and the same 24 s cutoff. Every
original proportional metric matched the previous run. The counters also
recorded 33,304 and 33,298 cruise commands at the forward minimum, and 785
and 434 coarse turns at the respective angular minimums.

| Metric | Previous bench | Repaired bench | Repaired +50% turn |
| --- | ---: | ---: | ---: |
| Point arrivals confirmed by 24 s | 64/64 | 37/64 | 33/64 |
| Confirmed arrivals also within both tolerances at rest | 0/64 | 37/37 | 33/33 |
| Median settled heading error among confirmed arrivals | 0.328 rad | 0.007 rad | 0.005 rad |
| Point runs in tolerance at rest, including timeouts | 0/64 | 41/64 | 39/64 |
| High-drag path first waypoint reached | 0/32 | 32/32 | 32/32 |
| High-drag path endpoint in tolerance at rest | 0/32 | 32/32 | 32/32 |
| Median high-drag path arrival | — | 18.15 s | 17.80 s |

Every arrival confirmed by either repaired setting also met both tolerances
at rest. Some timeouts were within tolerance when evaluated at rest.
At 24 s, 27 point runs had not confirmed arrival in the repaired bench setting
and 31 had not confirmed arrival with faster turns. Most of those runs still
showed heading alignment as the controller phase. The faster turns reduced
median high-drag path time by 0.35 s and produced four fewer confirmed point
arrivals. In a separate check using seeds 64–127, the normal and faster settings
confirmed 35 and 38 point arrivals respectively, all within tolerance at rest.
Both completed 32/32 high-drag paths again. The two samples show no consistent
point-arrival advantage from raising the turn rate.

Camera dropouts still inhibited every run with no commands after recovery.
All scheduler pauses exercised the simulated watchdog. Its expiry was
75–205 ms after the last request in the repaired bench setting and 205 ms in
the faster setting for the simulated pause instant. The desktop issued a
new command when polling resumed with fresh tracking. These timings describe
the simulation, including its setpoint and duty model.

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
| [Point goal](../../Mini_Robot/src/control/GoalPointController.cpp) | Turns in place for errors at or above 60°. Below that angle, requests forward speed proportional to range with bearing-dependent reduction, and angular speed proportional to bearing. | Uses a 10 mm position tolerance and a 20 mm exit tolerance for heading alignment. With heading alignment enabled, declares arrival when measured heading error is within 0.03 rad while in that region. |
| [Drawn path](../../Mini_Robot/src/control/PathTrackingController.cpp) | Approaches the first waypoint as a position-only goal, then advances a bounded projection along the drawing. Pure pursuit uses a nominal 60 mm lookahead and couples yaw rate to forward speed to preserve curvature. | Uses the position-only point policy near the endpoint and applies the 10 mm endpoint tolerance. It has no final heading requirement. |

The default gains are 1/s for range, 3/s for bearing, and 2/s for final heading.
The proportional setting uses them directly. The **previous bench** setting used the same gains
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
  against the position tolerance recorded in the run and, for point runs, 0.03 rad. For paths, RMS is computed from
  ground-truth distance to the nearest drawn segment after the initial approach
  and before the run ends. Only the uninterrupted path contributes RMS to
  the table. Median arrival times only include controller-reported arrivals.

## Previous reference results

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

### Changes identified in the first sweep

The follow-up implements a phase-specific final turn and a first-waypoint approach
that carries the bench minimum into path mode. The modeled drag, lag and noise
are simulation inputs. Physical wheel response and stopping behavior still need
measurement before evaluating real-robot accuracy with these settings.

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
"$run_dir/control_simulation" "$run_dir/repaired" 64 0 5
python3 tools/control_simulation/report.py "$run_dir/repaired" --plots \
  > "$run_dir/repaired/summary.md"
```

To regenerate the earlier baseline and include it in the comparison:

```sh
mkdir -p "$run_dir/previous-source"
git archive 04db9b9 Mini_Robot tools/control_simulation |
  tar -xf - -C "$run_dir/previous-source"
cmake -S "$run_dir/previous-source/tools/control_simulation" -B "$run_dir/previous-build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCODECELL_INCLUDE_DIR="$run_dir/firmware-pr-340/Mini_Robot/firmware/codecell-c6/include"
cmake --build "$run_dir/previous-build" --target control_simulation --parallel
"$run_dir/previous-build/control_simulation" "$run_dir/reference" 64 0
python3 tools/control_simulation/report.py "$run_dir/repaired" --baseline "$run_dir/reference" --plots \
  > "$run_dir/repaired/comparison.md"
```

The simulator requires C++20 and CMake 3.24. Python 3 generates the summary.
The `--plots` option uses Matplotlib, verified with version 3.10.7. Supply the
seed count, the representative seed to trace, and optionally the disturbance
redraw interval in milliseconds. Use seed 0 for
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
