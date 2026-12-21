# CodeCell C6 BLE peripheral and session lifecycle

Status: implemented by [#163](https://github.com/Krzys2002/Mini_Robot/issues/163) on top of
the [production runtime](firmware-runtime.md) (#158), [identity provisioning](firmware-provisioning.md)
(#159), the [bounded drive](firmware-drive.md) (#160), the [v1 codec](firmware-protocol.md)
(#161) and [safety enforcement](firmware-safety.md) (#162). It is the robot side of the
[BLE GATT contract](../protocol/ble-gatt.md) (#64), under the restricted-lab v1 profile
defined by [#157](https://github.com/Krzys2002/Mini_Robot/issues/157)
([security profile](../protocol/security-profile.md), merged in PR #274).
Profile enforcement and its attack tests are [#165](https://github.com/Krzys2002/Mini_Robot/issues/165)
(evidence matrix: [security profile section 10.1](../protocol/security-profile.md#101-enforcement-evidence-165)),
[telemetry publication](firmware-telemetry.md) is [#164](https://github.com/Krzys2002/Mini_Robot/issues/164), the HIL
suite is [#166](https://github.com/Krzys2002/Mini_Robot/issues/166) and powered checks are
[#238](https://github.com/Krzys2002/Mini_Robot/issues/238).

**v1 is unauthenticated and has no guaranteed encryption.** Any central in radio range
can connect while the robot advertises. The enforceable controls are one accepted
application-controller connection per robot and the readiness rule below, not
authenticated ownership. The operating restrictions of the profile still apply.
The [F1 decision recorded in PR #274](https://github.com/Krzys2002/Mini_Robot/pull/274#issuecomment-6922939151)
is approved and its policy text is included in this branch. Integration still depends
on the desktop security-scaffolding companion [PR #287](https://github.com/Krzys2002/Mini_Robot/pull/287).

## Files

| File | Contents |
| --- | --- |
| [`include/ble/GattProfile.hpp`](../../firmware/codecell-c6/include/ble/GattProfile.hpp) | v1 UUIDs, properties and value lengths, advertising data, scan response, link-parameter hint, Robot Info firmware version |
| [`include/ble/SessionPolicy.hpp`](../../firmware/codecell-c6/include/ble/SessionPolicy.hpp) | `restricted-lab-v1` profile and the readiness rule |
| [`include/ble/PeripheralController.hpp`](../../firmware/codecell-c6/include/ble/PeripheralController.hpp) | Portable session lifecycle behind `IPeripheralLink`; host-tested |
| [`src/NimBlePeripheral.hpp`](../../firmware/codecell-c6/src/NimBlePeripheral.hpp) | NimBLE-Arduino 2.3.6 adapter: GATT server, advertising, callbacks into the controller |
| [`scripts/gatt_conformance_host.py`](../../firmware/codecell-c6/scripts/gatt_conformance_host.py) | BlueZ conformance run against a USB-only board |

The controller holds the only `protocol::v1::CommandSession` and calls the single
motion-command authority (`IMotionCommandSink`). No BLE handle, UUID or address reaches the
runtime, and nothing else in the image commands motion.

## GATT layout and advertising

Exactly the [v1 table](../protocol/ble-gatt.md#service-and-characteristic-layout):

| Characteristic | Properties | Maximum value | Notes |
| --- | --- | --- | --- |
| Robot Info `4d520002` | Read | 18 B | Provisioned record; firmware version `0.1.0` (#164) |
| Command `4d520003` | Write, Write Without Response | 512 B | Oversized frames get `MalformedLength`, never an ATT error |
| Emergency Stop `4d520004` | Write, Write Without Response | 512 B | Any write latches |
| Telemetry `4d520005` | Read, Notify (CCCD) | 18 B | Periodic and state-change frames on the shared counter while ready ([telemetry](firmware-telemetry.md), #164); Read returns the latest frame of the session, empty outside one |
| Command Result `4d520006` | Notify (CCCD) | 9 B | One per written frame while ready |

- The written characteristics accept the ATT maximum (512 bytes). A longer write would be
  refused by the NimBLE server with an ATT error before any callback. That would let an
  oversized Emergency Stop write skip the latch.
- Writes go straight from the host's write buffer to the controller (`DirectWriteCharacteristic`
  overrides `writeEvent`). NimBLE-Arduino's own path first copies the value into a heap buffer
  that grows on demand. That would be an allocation on the callback path (B15), and it would
  come before the latch.
- Advertising data: Flags `0x06` and the complete list of 128-bit UUIDs with the service
  (21 bytes). Scan response: Complete Local Name `MR-<robotId>`. Connectable, undirected.
- A robot without a validated record has no identity and does not start BLE at all
  (`BLE start=unprovisioned`). A runtime that faulted for any other reason still advertises.
  Its authority refuses motion, and the central sees `RobotFault`.

## Session lifecycle

```mermaid
stateDiagram-v2
    [*] --> Stopped
    Stopped --> Advertising: start()
    Stopped --> AdvertisingFailed: stack refused
    Advertising --> Connected: first central (advertising stopped)
    Connected --> Ready: both CCCDs enabled (session opened)
    Ready --> Connected: either CCCD disabled (ended as for Stop)
    Ready --> Closing: CommandResult could not be queued (ended, link terminated)
    Connected --> Advertising: disconnect
    Ready --> Advertising: disconnect (ended as for Stop)
    Closing --> Advertising: disconnect
```

| Event | Behaviour |
| --- | --- |
| First connection | Becomes the owner. Advertising is stopped explicitly. Link parameters are requested once. |
| Any other connection while an owner exists | Promptly terminated; never becomes ready or takes ownership. Its ordinary Command writes and CCCD changes have no effect, including on the owner's subscriptions. Exception: its dedicated E-stop still latches. Its disconnect changes nothing. |
| Both CCCDs enabled (notification bit) on the owner | `CommandSession::open()`: new #162 session token, `lastAccepted` unset, transmit counter at 0 |
| Either owner CCCD disabled | `end(NotificationsDisabled)`: stop as for Stop, latch kept, pending motion/Clear intent and session/security state invalidated. The owner stays connected/unready, with no advertising or ownership transfer. Re-enabling both CCCDs starts a fresh session; new motion needs fresh Velocity, never auto-resume. |
| Owner disconnect (any reason) | `end(Disconnected)`, reason and time since the last write recorded (I10), then advertising restarts |
| Repeated connect, subscribe, disconnect or `start()` | Idempotent: no new session, no second end, the counter keeps running |

- Readiness is decided by `sessionMayBeReady()`: the owner, not closing, and both CCCDs.
  Link encryption is deliberately not an input (F6).
- Indications are not part of v1. Only the CCCD notification bit counts.
- NimBLE reports a subscription as ended for each CCCD before it reports the disconnect.
  The session then ends once, on the first of those events. Events for a closed handle are
  foreign and ignored.

### Before readiness

Command writes still go through the v1 session, with no CommandResult, because there is no
notification channel yet (v1):

- Stop and EmergencyStop take effect.
- Velocity and ClearEmergencyStop carry no ready token, so the authority refuses them. No
  motion and no result.
- Ordinary Command writes from a non-owner are never applied. Exception: any
  connected central's dedicated Emergency Stop write still latches immediately.

## Emergency Stop path

- Every write to the Emergency Stop characteristic calls `emergencyStop()` first, whatever
  its length or content. Before that call, the controller only checks whether an answer
  channel exists (two comparisons). The payload is not looked at. The drive is disabled when
  the call returns (B8).
- While ready, the answer is one CommandResult: type `0x03`, `Accepted`, the frame's sequence
  for a well-formed v1 EmergencyStop and `0` otherwise.
- A write that arrives before readiness, or from a connection that does not own the link,
  latches without an answer.
- The approved F1 decision explicitly preserves F4: a dedicated Emergency Stop write
  from **any connected central**, including a rejected newcomer awaiting termination,
  latches before parsing, queueing or authorization. Non-owner ordinary Command writes
  and CCCD changes still have no effect. This permits a non-owner to stop the robot,
  never to clear the latch, submit motion or take ownership.

## Command results and overload

- While ready, exactly one CommandResult per Command or Emergency Stop write, queued from
  inside the callback to the owner, on the session's one robot transmit counter (B11).
- If the stack cannot queue a result (NimBLE `notify()` fails, for example when its buffers
  are exhausted), the #156 overload policy applies: the session ends as for Stop
  (`ResultQueueExhausted`, counted as `session_overload`), then the link is terminated. The
  state is `Closing` until the disconnect: no result is buffered or retried, CCCD changes
  cannot revive the session, and Emergency Stop still latches.
- A larger negotiated MTU is never used for longer or concatenated frames. Every frame is
  at most 20 bytes.

## Link parameters

After each owner connection the robot requests 15–30 ms, latency 0 and a 6 s supervision
timeout (`kLinkParameterRequest`). These are hints only. The request outcome
(`link_request=requested|refused`) and the values the stack reports for the owner
(`negotiated=interval_us=… latency=… timeout_ms=… in_request=…`) are printed on the `BLE`
status line along with the ATT MTU. `requested` means the local stack accepted the
request for submission. Compare the negotiated fields to confirm the result.

The previous request was 7.5–30 ms with zero latency and a 400 ms timeout. The
new request meets Apple’s published accessory parameter ranges. The measured
720 ms timeout is below Apple’s recommended accessory request range. The
central controls the negotiated parameters. See
[Apple’s accessory parameter guidance](https://developer.apple.com/forums/thread/784671).

### Robot 9 macOS observation (2026-12-20)

Before the change, Robot 9 disconnected roughly 9.5 seconds after the app
connected. macOS reported a connection timeout, followed by Qt reporting an
invalid Robot Control service. The robot reported a supervision timeout.

```text
Before: negotiated=interval_us=30000 latency=0 timeout_ms=720 in_request=0
After:  negotiated=interval_us=30000 latency=0 timeout_ms=720 in_request=0
```

The app stayed connected for the five-minute observation after the change.
Both sides still reported 720 ms, so the run establishes stability for that
window at 720 ms. A controlled radio-loss and reconnect test at a negotiated
6 s remains pending.

A robot can retain the connection and remain unavailable for discovery until
its negotiated supervision timeout expires. The
[command-expiry bound (B5)](../protocol/timing-budgets.md#budget-table) applies
even before the disconnect callback.

## One accepted application connection per robot (F1)

The maintainer's [2026-11-16 F1 decision](https://github.com/Krzys2002/Mini_Robot/pull/274#issuecomment-6922939151)
replaces the original mandatory stack limit of one with exactly **one accepted
desktop/application-controller connection per robot**. No observer connections,
secondary application sessions or concurrent command owners are supported. One desktop
may connect to several different robots; the limit is per robot.

The Arduino-ESP32 3.3.7 libraries are prebuilt, and their `sdkconfig.h` defines
`CONFIG_BT_NIMBLE_MAX_CONNECTIONS 3` (and every NimBLE role on). NimBLE-Arduino 2.3.6 reads
its configuration from that header on ESP platforms, so a `-D` build flag is redefined and
has no effect. The build showed exactly that, as a redefinition warning in every file.
Changing it would need a custom sdkconfig, and with it a rebuilt framework. The
approved policy allows this compiled capacity of three physical links; it does not
permit three usable application sessions.

Exclusivity is enforced by the controller instead:

- advertising is stopped when the owner connects and restarted only after its disconnect was
  processed;
- any additional physical link the stack reports is promptly terminated. Its ordinary
  commands (including motion/Clear) and CCCD changes have no effect, and it never
  becomes ready or takes ownership. **Exception:** its dedicated E-stop still latches;
- readiness loss ends the owner's session and pending intent but retains its physical
  connection and ownership, with advertising off. Only actual owner disconnect releases
  ownership for a different central; nothing transfers or resumes automatically.

The boot line states both values: `BLE ... accepted_centrals=1 stack_max_connections=3`.

### AT-03 acceptance and evidence

A transient additional physical link may be reported and terminated, but a second
usable application session or owner is never permitted. Test that the newcomer cannot
submit motion or ClearEmergencyStop, change the owner's subscriptions, become ready or
take ownership, including while the owner is CCCD-unready. Its disconnect must leave the
owner's session intact. Its dedicated E-stop must still latch immediately before parsing,
queueing or authorization, and its Clear must not release that latch.

The host fakes cover second-central rejection and permissive non-owner E-stop; they
are not two-radio evidence. The **second-independent-central hardware test remains
unverified**, owned by #165/#166. F1 policy approval is not a hardware pass or approval
of the entire PR, authentication/encryption, powered tests, public/unattended operation
or unresolved timing deviations. Additional application/observer connections require
a separate reviewed policy change.

## Security settings

- Restricted-lab v1 (`profile=restricted-lab-v1` on the boot line): no pairing requirement,
  no encryption, no authorization on any characteristic.
- Stated explicitly rather than inherited: `setSecurityAuth(false, false, false)` and
  NoInputNoOutput. Without bonding no keys are stored, so BLE writes no flash while motion is
  possible (#162 watchdog note). A central can still obtain unauthenticated Just Works
  encryption; no behaviour depends on it.

## Session security extension points (#157 review)

v1 has no authenticated controller ownership and no guaranteed encryption. The review of
#274 requires the eventual implementation to have real interfaces and call sites now, with
an explicit temporary mock. [`ble/SessionSecurity.hpp`](../../firmware/codecell-c6/include/ble/SessionSecurity.hpp)
defines `ISessionSecurity`. The controller calls it on every real path:

| Path | Call | Refusal |
| --- | --- | --- |
| Both CCCDs enabled | `beginSession()` before the session opens | Link stays `connected` and unready |
| Command write of a ready session | `verifyIncoming()` before the frame is parsed | `RobotFault` result; nothing acts |
| Velocity, ClearEmergencyStop | `authorize()` (through `protocol::v1::ICommandAuthorizer`), after the sequence check and before the authority | `RobotFault` result; the sequence is not recorded |
| Every CommandResult | `protectOutgoing()` before it is queued | Handled like a full queue: the session ends and the link is terminated |
| Every session end | `endSession()` | — |
| Emergency Stop write | none before the latch | Never refused (F4) |

Stop is verified and its result protected, but it is not subject to authorization: it only
removes motion. v1 has no "unauthorized" result code and its frames are frozen, so a refusal
reports `RobotFault`. Before readiness there is no security session; Stop and E-stop still
act and Velocity/Clear are refused by the authority as before.

The image runs `RestrictedLabPassThroughSecurity`, selected explicitly by
`ble::kSecurityMode = SecurityMode::RestrictedLabPassThrough`. It permits every operation,
returns the bytes unchanged and reports `bypassed`, never authenticated or encrypted. It is
**not** security. `SecureRequired` refuses it: the controller then enters `security_refused`
and never advertises. Nothing falls back to the pass-through after any failure.

The insecure mode is visible:

- the boot line `SECURITY mode=restricted-lab-pass-through policy=restricted-lab-pass-through
  authenticated=no encrypted=no TODO: authentication and encryption are not implemented;
  restricted-lab pass-through security is active.`;
- one `SECURITY session=<n> TODO: …` line per new pass-through session. It is printed by
  `loop()` from a counter, never from the BLE callback;
- `security=bypassed|established|none`, `security_sessions` and `security_refusals` on the
  `BLE` status line.

Profile enforcement and the attack tests are #165. The profile has a single definition and a
compile-time guard (`CODECELL_SECURITY_PROFILE` must be `restricted-lab-v1`), the `IDENTITY` line
prints `profile=restricted-lab-v1`, and CI runs `.github/scripts/check_firmware_credentials.py`
to reject credential material and pairing calls in the production tree. The owner of the real
implementation is a future secure-profile issue for mutual authentication, confidentiality plus
integrity, session-bound replay protection, enrollment and key storage, revocation and
recovery. Any wire or GATT change needs a coordinated protocol version decision
([security profile in PR #274](https://github.com/Krzys2002/Mini_Robot/pull/274), section 9).
The desktop companion [PR #287](https://github.com/Krzys2002/Mini_Robot/pull/287)
provides the matching hooks in `transport/ble/BleSessionSecurity.hpp` and is an
integration dependency, not part of this firmware branch. The host tests in
`BlePeripheralTest` (`BleSessionSecurityTest.*`) prove the hooks are called, that the
pass-through is unchanged and reports insecurity, that refusals prevent motion, Clear and
delivery, and that E-stop bypasses them. They are not cryptographic security validation.

## Threading and resources

- Every controller callback runs in `nimble_host` (priority 21, below the supervisor). It
  never logs, blocks or allocates. A host test counts zero allocations across 1,000 complete
  lifecycle cycles.
- The initial `start()` runs from `setup()` in `loopTask`, after the host is running. It
  publishes `advertising` before advertising starts, so a connection that the host task
  processes before `startAdvertising()` returns keeps its `connected`/`ready` state; a
  failure becomes `advertising_failed` only if nothing changed the state meanwhile.
- All BLE heap is allocated in `setup()`: NimBLE initialization, the GATT database and the
  two written characteristics. The controller lives in static storage.
- `loopTask` prints a `BLE` line on a link change (at most once per second) and with every
  periodic status line, about 330 B (B13).
- The production image grew from 355,362 B to 808,662 B of flash (61.7 % of the app
  partition) and uses 29,504 B of static RAM. That is NimBLE. (The bench image below was
  808,134 B and 29,472 B, before the review fixes.)
- The ATT MTU is read from the stack at connect, because NimBLE can report the central's
  MTU exchange before the connect callback (seen on the bench in most connections).
- For the same reason a CCCD write can be reported before the connect callback. The
  controller holds such changes per connection handle (`early_cccd` in the `BLE` line, also
  counted in `foreign`) and adopts them when that handle becomes the owner, so a central that
  subscribed early is ready at connect. They are dropped when the handle disconnects or is
  refused as a second central. NimBLE reports subscriptions only for connections it holds.

## Serial lines

Recorded on the bench (BlueZ 5.85 central):

```text
BLE start=started profile=restricted-lab-v1 accepted_centrals=1 stack_max_connections=3 name=MR-7
BLE state=ready cccd_result=1 cccd_telemetry=1 mtu=256 link_request=requested negotiated=interval_us=30000 latency=0 timeout_ms=400 in_request=1 last_disconnect=none connections=1 rejected_centrals=0 sessions=1 results=0 result_failures=0 unanswered=1 estop_writes=1 foreign=0 adv_failures=0 terminate_failures=0
```

`start` is one of `started`, `unprovisioned`, `robot_info_unencodable` or `stack_failed`.
`state` is one of `stopped`, `advertising`, `advertising_failed`, `connected`, `ready` or
`closing`. An advertising failure is reported and not retried. The robot is then unreachable
until reset, with its outputs unaffected.

## Not in this issue

- Telemetry publication, its rate limits and the shared counter's use: [#164](firmware-telemetry.md).
  The controller builds and queues Telemetry in the same host context as CommandResults, so
  `CommandSession` stays single-threaded.
- Final F1–F11 enforcement and the AT-01…AT-15 attack tests, a second physical central:
  #165.
- HIL conformance with stopping measurements: #166. Powered checks: #238.

## Verification

Host tests (`core` label, [`tests/`](../../firmware/codecell-c6/tests/BlePeripheralTest.cpp)):

- `BleGattProfileTest`, `BleSessionPolicyTest`: UUIDs, properties, CCCDs, value lengths,
  default-MTU fit, advertising and scan-response bytes, link-parameter units, Robot Info
  bytes from the provisioned record, and the readiness truth table.
- `BlePeripheralTest`, with a fake link and the real runtime behind the controller:
  - advertising start and stop, an advertising failure;
  - a second central: terminated, no effect on the owner's session, counter or advertising;
  - readiness in either CCCD order, idempotent lifecycle events;
  - Velocity ignored before readiness, while Stop and E-stop act;
  - one result per frame on one counter, the shared #64 vectors over the GATT path;
  - E-stop for every payload kind behind a 24-write backlog: latched and disabled on return;
  - result-queue exhaustion: session ended before termination, nothing buffered;
  - disconnect, CCCD disable and host callback order: stop, no retained intent, fresh
    sequences, advertising only after the session ended, latch kept until an explicit clear;
  - link-parameter hint, refusal and reporting;
  - 1,000 lifecycle cycles with zero allocations and no state left over.

Bench check, 2026-11-15 (USB only, no battery, no motors, one CodeCell C6 Drive; Ubuntu
26.04.1, kernel 7.0.0-43, BlueZ 5.85 on the built-in adapter). Commanded state and radio
behaviour only. No pin was measured, and the only accepted Velocity was 0 mm/s, 0 mrad/s.

1. Took a full 8 MB backup of the board (it ran the `ble-lifecycle` fixture, ID 1).
2. Flashed the production image. Unprovisioned boot: `BLE start=unprovisioned ... name=none`,
   `state=Fault output=disabled fault=ConfigurationUnavailable`. A 15 s BlueZ scan filtered
   on the service UUID found no advertiser.
3. Provisioned the host-test fixture values (`validConfig()`, RobotId 7, 200 ms ceiling; not
   calibration data). The restart reported `BLE start=started ... name=MR-7`,
   `state=advertising`, `start=running ready=1 state=Idle output=disabled`.
4. `scripts/gatt_conformance_host.py --robot-id 7 --max-validity-ms 200 --cycles 20`:
   **46/46 checks passed** on the image before the MTU fix (SHA-256 `884e1118…a3a951`).
   On the final image with the fix (SHA-256 `2d0b24b7…6a16fe`), **45/46** passed: in one of
   the 20 reconnect cycles BlueZ aborted its own connection attempt
   (`le-connection-abort-by-local`). The robot kept advertising, Idle, with no session, and
   the next cycle connected. The checks:
   - discovery by service UUID and name, every property and both CCCDs;
   - the Robot Info bytes `010101070000000000009600b80bc8006400`;
   - with only the Command Result CCCD on, no result for Velocity, and an E-stop that latches;
   - readiness with both CCCDs, then an explicit clear;
   - the shared vectors: `velocity_seq258` → `InvalidValidity`, `stop_seq259` → `Accepted`, the
     older Velocity → `StaleSequence`, `estop_seq260` on Emergency Stop → `Accepted`, latched;
   - a zero Velocity → `Moving`, then watchdog expiry with `expired_flag=1`;
   - E-stop writes of 0, 1, 4, 7, 20 and 64 bytes: each latched, answered with sequence 0;
   - a 40-byte Command → `MalformedLength`, JSON → `UnsupportedVersion`;
   - 50 write-without-response frames → 50 results, and the robot counter had no gap or
     repeat over 71 results;
   - a Telemetry CCCD disable ended the session with no further result, and re-enabling
     started a new one at sequence 0;
   - disconnect → advertising again, and each reconnect a fresh session.
5. Negotiated values reported by the robot: interval 30 ms, latency 0, timeout 400 ms
   (within the request), ATT MTU 256. The 64-byte E-stop write arrived as an ATT long write,
   so the 512-byte path was used.
6. A 100-cycle reconnect soak (connect, subscribe, Stop, E-stop, clear, disconnect) on a
   local, **uncommitted** diagnostic build that also printed the heap (SHA-256 `34f1be26…`):
   0 failures. Free heap while advertising was 340,108 B before and 340,108 B after. The
   minimum free heap stayed at 336,568 B after the first connection, and at 336,536 B at the
   end. The same build showed the MTU event arriving before the connect callback.
7. Restored the original flash in 1 MB chunks. The 8 MB read-back matched the backup's
   SHA-256 (`3685aaf1…8fd1b5`), and the fixture boots again (`id=1 profile=normal`).

**After the bench check**, a review found two callback orderings the image above mishandled:
CCCDs enabled before the connect callback left the session unready, and a connection
processed during the first `start()` could be overwritten by `advertising`. Both are fixed and
covered by host tests with fake links (the second also with a re-entrant fake link), and the
conformance script now refuses a validity ceiling of 250 ms or more, so `velocity_seq258` is
always refused. The fixed image was built but has not been rerun on the bench; the results
above are from the earlier image and its `BLE` line has no `early_cccd` field.

**NOT RUN:**

- the conformance script and soak on the image with the review fixes;
- a second independent central (one adapter only): AT-03, hardware validation outstanding for #165/#166;
- the Qt desktop (#65/#66) against this image, and macOS (#166, #187);
- forcing the default 23-byte MTU on BlueZ: it negotiates 256. The 23-byte case is covered by
  the host tests and the frame sizes;
- notification saturation on the radio, and B8/B11 timing on the device (#166);
- any powered, motor or electrical check (#238).
