# M3.3-F.4 — Bounded GZBridge callback lifecycle repair

Status: **offline repair built and published for review; live execution closed**.
GPS qualification and M3.4 production readiness remain **BLOCKED**.
Qualification attempts **0/2**; overhead sessions **0/2**. No PX4 process,
simulation world, XRCE Agent or ROS GPS capture was launched for this repair.
The standalone Transport test is an offline synthetic message test.

## Recovery and preservation

Fetched `origin/main` and verified merged [PR #31](https://github.com/msake592/aerotwin/pull/31)
against its actual merge commit `8eddfaebb191e3199769d2d281c5bc248bd3188c`.
Its four historical CI checks were SUCCESS; these do not validate this repair.
Created `fix/m3-gps-callback-lifetime` in the separate worktree
`/private/tmp/aerotwin-f4-repair`. No published history was rewritten.
The original checkout remains on `feature/m3-gps-acquisition-hook-design` at
`7c1caebeeadc01cb8cedb436ab3f1b18a4c7eda9`.

Unrelated user files were neither copied into the commit nor edited. Their
before/after SHA-256 values agree:

| User file | SHA-256 |
| --- | --- |
| README.md | `b4d0d4c6abf2f2f637a96bc4dbffd23113646f3879d705eaf03ee79cb2e179c3` |
| docs/guides/aerotwin-muhendislik-calisma-rehberi-tr.md | `75ed3c15fb844ca7ba6d8a803e6eefd2d7714756df28a151e674e12170a254d6` |

The updated authorization explicitly allows this branch/new draft PR and the
directly related GZBridge ownership repair. Earlier F.2–F.4 reports, images and
raw evidence remain historical records; annotations below link to this package.

## Root cause and complete subscription scope

The [original R1 review](m3-gps-acquisition-final-gate.md#2-implementation-review-blocking-finding)
correctly rejected F.3's quiescence claim. At pinned Transport 13.6.0 source
`35fef7ea10c2e133498e9010bd2e397a0ce0c3bf`, `RecvMsgUpdate` copies shared
handlers under its mutex, releases that mutex, then calls `TriggerCallbacks`.
The local `PublishThread` also invokes retained handlers. `Node::Unsubscribe`
delegates to `NodeShared::Unsubscribe`; removing registrations/queued handlers
neither joins an executing callback nor revokes a copy already dispatched.
`SubscriptionHandler::RunLocalCallback` invokes the stored function. Retaining
a handler keeps its closure alive, not its raw target object.

The retained source, installed-library disassembly and package verification
were reviewed again. The installed Transport library hash still matches
`cc52b779cf78bd891681c12f8f117234cbd9f8b04bab1f9f9026e879fcc545ed`;
`dpkg -V libgz-transport13` reports no changes. No Gazebo source was modified.
Primary source: [receive and dispatch](https://github.com/gazebosim/gz-transport/blob/35fef7ea10c2e133498e9010bd2e397a0ce0c3bf/src/NodeShared.cc),
[stored callback invocation](https://github.com/gazebosim/gz-transport/blob/35fef7ea10c2e133498e9010bd2e397a0ce0c3bf/include/gz/transport/SubscriptionHandler.hh).

The original observer returned tickets without retaining state, then stop joined
only its writer and reset a unique_ptr that active callbacks still dereferenced.
The same Transport semantics expose existing GZBridge raw-this callbacks and
its owned subobjects. A counter or enabled flag inside that target cannot make
a delayed entry safe.

All subscriptions on GZBridge's Node are covered:

| Owner | Callback paths and owned data |
| --- | --- |
| GZBridge, 11 registrations | clock, pose, IMU, magnetometer, odometry, laser scan, lidar distance, airspeed, pressure, NavSat, optical flow; clock flags, coordinate/reference/noise state, parameters and uORB publishers |
| Owned ESC helper | motorSpeedCallback; mutex and esc_status publisher |
| Owned wheel helper | wheelSpeedCallback; mutex and wheel encoder publisher |
| Owned gimbal helper | gimbalIMUCallback; mutex, attitude and angular-rate state |

Every one of these 14 callbacks can complete, or begin delayed entry, after
unsubscribe returns. The repair stays entirely inside the existing GZBridge
directory; it needs no changes to Transport, other PX4 modules or estimator code.

## Ownership, admission and happens-before argument

[ADR 0012](../adr/0012-gzbridge-callback-lifetime.md) records the contract.
Each registered `std::function` captures a strong shared pointer to an independent
`CallbackGate`, plus the target pointer and member-function pointer. Transport's
retained handler therefore retains the gate even after the owner and Node die.
The wrapper enters the gate **before dereferencing its target**. Only admitted
callbacks invoke the target; closed admission returns using gate state alone.

The gate stores a closed bit and active count in one lock-free uint64 atomic.
An acquire `fetch_add` linearizes entry against shutdown's acq_rel `fetch_or`.
An entry observing open owns a move-only RAII lease; its release decrement
occurs after callback work. An entry observing closed immediately undoes its
count without reading target memory. Shutdown waits for the low bits to become
zero using acquire loads. Release sequences on that same atomic make all
admitted operations' writes happen-before teardown. A later rejected entry may
occur even after wait returns, but touches only its independently retained gate.
The count assumes fewer than 2^63 simultaneous entries, far beyond the pinned
runtime's address-space/resource capacity. There is no retry loop in entry.

Observer admission uses the same mechanism. An admitted move-only ticket owns
both an observer lease and shared State. `finish` is static and accesses only
ticket-owned state, never the Observer member pointer. A ticket is finished at
most once by its owning operation; duplicate finish marks an error. An abandoned
admitted ticket increments both loss and error counters before releasing its
lease. No accepted observation disappears without drainage or invalid evidence.
Start/stop are serialized owner operations; begin may race with stop while its
Observer object lives. Restart after stop and stop from a ticket-holding thread
are unsupported. Delayed Transport entry is fenced by the outer bridge gate.

Shutdown on the owner work queue, or on initialization failure before delete:

1. Close the shared bridge gate, then unsubscribe all Node topics.
2. Wait for admitted bridge/subobject callbacks, holding no Transport, callback
   or work-item mutex. Late closures reject independently of the target lifetime.
3. Close observer admission and wait for its tickets. Only then signal writer
   stopping, drain, join the writer, close FIFO and release observer state.
4. Unregister owned work-item callbacks, clear schedules, then delete the bridge.
   The destructor repeats the idempotent fence as a fallback.

All supported production delete paths explicitly fence **before** invoking the
destructor: `Run` before `exit_and_cleanup`, and `task_spawn` before init-failure
delete. Normal owner/helper Runs share `rate_ctrl`, so another helper Run cannot
be executing concurrently with owner shutdown. Pinned WorkQueue releases its
queue lock before invoking Run; ScheduleClear alone does not join an active Run.
Consequently the three mixer workers now start only after all initialization
succeeds, and gimbal periodic scheduling follows successful callback registration.
No worker is scheduled on a failed initialization path. Gimbal unregisters its
uORB scheduling callback before clearing its schedule. Arbitrary external delete
or concurrent control-plane start/stop is not an added supported interface.

ESC/wheel/gimbal mutexes are statically initialized before subscription, avoiding
an already-dispatchable callback touching a not-yet-initialized mutex. Callback
bodies never acquire a shutdown-held lock. Observer writer code uses a stable
State pointer and only nonblocking FIFO writes. Queue release/acquire slots
remain unchanged. Producer completion precedes the writer's final count/footer
snapshot; worker join precedes descriptor/state destruction. No thread is
cancelled or detached, and there is no timeout followed by unsafe freeing.
Drainage after producers finish retains the existing two-host-second output
retry limit. A stuck admitted callback can delay shutdown: no hard scheduler
or callback-completion deadline is claimed.

## Exact patch and behavior preservation

The complete reproducible patch now modifies **13 files**, all under
`src/modules/simulation/gz_bridge`:

- Existing CMakeLists.txt, GZBridge.cpp/.hpp, GpsAcquisitionObserver.cpp/.hpp.
- New CallbackGate.hpp.
- GZGimbal.cpp/.hpp, GZMixingInterfaceESC.cpp/.hpp,
  GZMixingInterfaceWheel.cpp/.hpp, and GZMixingInterfaceServo.cpp.

This is the smallest reviewed closure fence covering the whole Node, including
owned feedback callbacks. Servo changes only defer initial worker scheduling;
it has no Transport subscription. The complete container diff equals the
exported patch, which applies to the retained clean pinned upstream files with
`git apply --check --whitespace=error-all`. It is not a vendored firmware tree.

GPS generation, ENU/NED conversion, RNG calls, noise state, first HRT statement
inside navSatCallback, SensorGps timestamp assignments and single uORB publish
retain their original code. Actual payload copying, event association and the
8,192-slot bounded MPSC queue retain the F.3 schema. Full/contended queue losses
and abandoned operations are explicit. No blocking output is added to callbacks.

The closure fence also applies when observation is disabled or compiled out.
Its atomic admission/refcount cost precedes the original callback HRT read and
is **not measured by the existing post-HRT probes**. Startup scheduling is now
ordered after successful initialization. These necessary lifecycle changes
preserve sensor-processing results but do not establish zero timing perturbation
or identical scheduling/noise trajectories. A future approved overhead review
must include the pre-HRT cost; no new physical timing claim is made here.

## Focused offline verification

The actual patched gate, wrapper and observer are compiled, not a substitute
lifecycle model. Real generated SensorGps/protobuf types and installed Transport
are used in Linux ARM64. Tests launch no PX4 firmware or Gazebo simulator.

| Check | Result |
| --- | --- |
| Existing native observer scenarios | PASS, all original 12 retained |
| New native observer scenarios | PASS, 6: active ticket across stop; abandoned ticket/loss; missing FIFO; non-FIFO; no reader; full FIFO/header failure |
| Total observer scenarios | **18 PASS**; active case confirms retention, blocked stop, rejection after close, final drainage and state release; disabled and repeated stop covered |
| Callback lifecycle groups | **5 PASS**, including empty/repeated close, retained closure after target/gate-owner destruction, two active subscription paths across unsubscribe, 200 barrier-start admission/destruction races, and lock ordering |
| Actual installed Transport | PASS; subscribed function stays active after actual Unsubscribe returns, finishes before target deletion; retained same wrapper rejects after Node/target destruction |

Promise/condition-variable barriers control active and delayed entries; timeouts
are deadlock guards, not scheduling assumptions. The 200 racing runs allow either
valid atomic order; separate ordered cases force both boundary outcomes. Existing
slow/broken FIFO stress fixtures retain their bounded sink delays. Native tests
also retain actual byte/signed-zero/timestamp and queue-loss checks. Tests do not
instantiate full GZBridge/PX4: source review and incremental compilation establish
that every real registration uses the tested wrapper. This limitation is explicit.

| Sanitizer | Actual result |
| --- | --- |
| Linux GCC ASan + UBSan | PASS: all 18 observer scenarios and 5 gate groups |
| Linux GCC TSan | PASS: all 18 observer scenarios and 5 gate groups; no reported races |
| macOS Clang ASan + UBSan | PASS: 5 gate groups |
| macOS Clang TSan | PASS: 5 gate groups |
| Full PX4 or prebuilt Gazebo libraries under sanitizers | **NOT_RUN**; no whole-firmware rebuild or sanitized dependency build authorized |
| Forced std::thread-construction/allocation failure | **NOT_RUN**; catch/cleanup reviewed, no deterministic failure injection added |

No sanitizer dependency was installed. The installed-Transport test passes
normally; the prebuilt Transport library itself is not sanitized. Its lack of an
external network interface produces loopback-discovery warnings in the isolated
container, but the real local callback test completes.

## Incremental build and runtime provenance

Docker Desktop 29.9.3 was started. Used a new network-disabled container
`aerotwin-f4-repair-build`, two CPUs, 6 GiB, no original shared volumes, cloned
from the immutable F.3 image. Verified pinned PX4 HEAD
`d6f12ad1c4f70ad3230afd7d86e971421e02fef4`, full recursive submodule inventory,
Transport integrity, original F.3 executable digest and the existing 504 MiB
Ninja cache before changes. No dependency or Gazebo package was changed.

At `/work/PX4-Autopilot`, with `/work/venv/bin` prepended to PATH:

```sh
cmake -S . -B build/px4_sitl_default -DAEROTWIN_GPS_OBSERVER=ON
ninja -C build/px4_sitl_default -n modules__simulation__gz_bridge px4
cmake --build build/px4_sitl_default --target modules__simulation__gz_bridge --parallel 2
cmake --build build/px4_sitl_default --target px4 --parallel 2
```

Reviewed first dry plan: 18 incremental actions. First module/relink passed in
5.572 / 3.068 seconds. After the startup-order review adjustment, the reviewed
15-action incremental plan passed in **6.310 / 3.152 seconds**, final command
time **9.462 seconds**; cumulative child max RSS **770,176 KiB**. Overall target
command time across both revisions **18.102 seconds**, excluding configure,
tests and snapshot creation. Python monotonic/subprocess/resource checkpoints
record exact commands, statuses and durations. No clean/full rebuild ran.
Metadata/event-dependent logger/MAVLink recompilation remained cache-managed;
those source files were not modified.

| Artifact | Verified identity |
| --- | --- |
| Corrected patch SHA-256 | `fba3583ceb50580b1eadbf501771d79c4fbc0fc5ef27f3c234ee5f9024b4684a` |
| Corrected executable SHA-256 | `6d47e7692c24964f265cb6b0d7a4efb900f84216300c8a5a1e7f42f8d85125d0` |
| Corrected runtime image | `sha256:32b209258d0ec333003b2855146a576a7510f5a91db442c8b1c4d2d0c6ae8bfa` |
| Convenience tag | `aerotwin/m33f4-lifecycle-repair:fba3583ceb50` |
| Preserved F.3 image | `sha256:d66443dc476b2626fec1d699b7a5e5f3396dd4d1786dd69b69e6dff2f17c45aa` |
| Preserved F.3 executable SHA-256 | `e135f23733977f56b07b3c63bd1686897d6db8bada09fe483c6b0fb0f1c3f35a` |
| Preserved original image | `sha256:7212db2bb758fb941de919bbc5077907de0f773c94bcd415d703383031bf93ef` |
| Preserved original executable SHA-256 | `babe228be6179e8f7abf8af0912ee6b6fae701e9e18cbacfb4d092670ac74402` |

The corrected image has distinct phase/parent/patch/binary labels, observation
compiled ON but environment **AEROTWIN_GPS_OBSERVER=0**. A read-only, network-off
introspection verified its actual binary, complete diff, upstream and cache
configuration without launching PX4. Original container metadata compares
byte-for-byte unchanged before/after. Its executable was freshly copied/hash
verified. F.3 image inspect manifests compare unchanged; historical F.3 binary
and patch identities remain attached to the original evidence. The owned build
container is stopped. No prior image was overwritten or retagged.

## Regression verification

| Requested check | Actual result |
| --- | --- |
| Full Python pytest | **196 PASS**, no skips, isolated editable worktree environment |
| C++ Debug build / CTest | **230/230 PASS** |
| C++ Release build / CTest | **230/230 PASS** |
| Native observer / lifecycle / installed Transport | **18 + 5 groups + 1 PASS**, as detailed above |
| Available sanitizers | PASS in the stated harness scope; unsupported full-runtime configurations NOT_RUN above |
| Ruff lint / format | PASS, 82 Python files |
| Dependency consistency | PASS, no broken requirements |
| Docker Compose config | PASS with explicit offline-only fixture variables; no services launched |
| Documentation local links / anchors | PASS, 9 changed Markdown files, 102 local links and 10 anchors |
| Git whitespace and applied firmware whitespace | PASS |

C++ core/examples/tests are byte-identical between the original checkout and
verified merged main, so their existing Debug/Release caches were reused; build
and CTest both ran. A temporary worktree build symlink made the same timing
executable available to Python's full suite. The first Python attempt failed
editable-metadata identity and skipped timing cases in the unprepared worktree;
after creating its isolated editable environment and exposing the existing
binary, the complete final run passed. No test was weakened for that issue.
The historical temporary E.2 venv no longer had importable pytest. Existing
project dev packages were reused; only the already-declared setuptools build
backend and wheel were installed into the new temporary environment. No project
runtime dependency or user environment was changed.

## Separate adversarial review and remaining gate

A separate source review pass checked both P1 findings after implementation,
including late closures, active operations, release sequences, all 14 real
registrations, init-failure delete, same-work-queue shutdown, queue/footer
ordering, mutex initialization and worker/FIFO resource release. The initial
review exposed early scheduled workers on init failure; the final patch fixes
that within the same module and was rebuilt/retested. **No remaining P0/P1 was
identified in the bounded callback-lifetime contract.** This pass was performed
by the implementing agent, not a separately delegated reviewer; independent
reviewer acceptance remains a prerequisite for live use. Sanitizer success
alone does not establish the ownership argument above.

Remaining blockers are independent acceptance of the complete patch and runtime,
reviewed run-specific capture/Compose/ingress export provenance, actual receiver
and parameter readbacks, installed event/state semantics, pre-HRT observer cost
and a defensible uncertainty/overhead assessment. No live physical error,
cadence, noise-trajectory invariance or source-to-wire GPS capture is claimed.

Recommendation: reconsider the **offline implementation prerequisite** using this
corrected identity; **do not open the live execution gate in this package**.
Before resuming F.4, obtain fresh explicit live/overhead authorization and freeze
reviewed fixture/capture manifests bound to the corrected patch, image and binary.
Retain two independent sessions, each at least 60 simulation seconds and 1,800
accepted matches, zero ambiguous/unmatched/lost records under the frozen coverage
rules, the 500 microsecond registration budget and maximum two attempts.
Original coverage/gap/startup/epoch/uncertainty requirements remain authoritative
in the [qualification guide](../guides/m3-gps-hook-qualification.md). This repair
consumes **0/2** attempts and authorizes no production GPS adapter or next milestone.

Raw logs, source-review inputs, build checkpoints, sanitizer/native/pytest logs,
image/container manifests and file hashes are outside Git at
`/private/tmp/aerotwin-f4-repair-evidence`. Historical F.3 and F.4 evidence is
untouched. Archive these temporary evidence directories before host cleanup.
Publication commit/PR/CI identities are recorded separately in publication.json;
final hosted CI is reported in the draft PR and delivery message, rather than
claiming that historical CI validated this new patch.
