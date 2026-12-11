# Tracking

The device follows one explicitly armed pass at a time. It plans the pass in
the pure core, freezes the accepted plan before moving, executes it on the
firmware's output task independently of any browser, and reports pointing
deviation, recovery and a final summary to every viewer. Execution uses the
same output boundary as manual control, so the
[control contract](CONTROL_CONTRACT.md) applies unchanged. The policy is
validated on the host; board timing and installation measurements follow the
[commissioning checklist](CALIBRATION.md#bench-verification), and the
[known model limits](CALIBRATION.md#known-model-limits) record where execution
departs from prediction.

The installation is an 80 cm parabolic dish with a custom helical feed that
can track over the top. Every numerical default below is a provisional
engineering choice until commissioning replaces it; modeled support is never a
claim of receiver lock or RF alignment. Recording, receiver tuning and terrain
or building obstruction are outside this design.

## Selection and ownership

- The device keeps at most one selected pass. Manual mode may have no
  selection; Tracking mode requires exactly one. Selecting a forecast row
  previews its plan; entering Tracking arms it. There is no queue, no automatic
  next pass and no automatic park move. Selecting a pass never moves the dish.
- [`TrackingLifecycle`](../crates/ezal-core/src/tracking/lifecycle.rs) owns the
  Manual/Tracking mode, the exclusive
  [`OperatorLease`](../crates/ezal-core/src/operator.rs), which lasts
  [`OPERATOR_LEASE_MS`](CONTROL_CONTRACT.md#ownership-and-recovery), and the
  command mailbox. Another connection cannot displace a valid lease. Expiry is
  exclusive, so a heartbeat at the deadline cannot resurrect it; reads,
  repeated claims and expired grants never renew it. Only a fresh, single-use
  WebSocket Ping/Pong renews the original grant.
- The operator lease is separate from the run. Browser disconnection, page
  suspension or lease expiry releases operator authority and inhibits manual
  movement, but leaves an armed or executing pass running. A new lease holder
  manages the existing run; claiming the lease neither stops it nor changes
  the selection. An old socket's close or delayed request cannot release a
  newer grant.
- Only the lease holder may select, replace, arm, prepare early, rehearse, cancel or
  change mode. Other viewers observe position, deviation and tracking state.
  Fault handling and physical power removal never need a lease.
- Tracking mode rejects manual movement and manual stop messages on the
  device, and the dashboard hides the manual controls. Cancel and Return to
  Manual stay available throughout planning, preparation and execution; either
  inhibits pending and active output, returns to idle Manual mode and keeps the
  result for inspection. Return to Manual keeps the selection, whose preview
  keeps replanning; Cancel clears it, so nothing replans. Another run needs a
  fresh arm.
- Once armed, a pass starts and finishes even if the device loses Wi-Fi, its
  DHCP address or internet access. Network loss revokes browser control and
  stops manual movement, while the armed pass retains its schedule and cached
  inputs. Reconnection permits a new controller to claim and cancel the same
  pass. Missed time synchronizations and estimated oscillator drift do not
  cancel an armed pass. Reset always boots in Manual mode with no selection,
  run or persisted permission.

### Operator requests

Every mutation carries the connection-bound lease generation and a strictly
increasing, nonzero request number. Select, Arm, Prepare now and Rehearse also carry the
current state revision and a telemetry proof younger than
[`COMMAND_MAX_AGE_MS`](CONTROL_CONTRACT.md#ownership-and-recovery), and
Select must name a row the device currently offers. Cancel and Manual ignore
the revision and the proof's age, so automatic replanning or a stale view
cannot prevent a stop, but they still require the current lease and request
order. An exact retry of the last request returns its original outcome; older
requests are rejected without repeating their effect. Replacing a pass stops
the old run before admitting its replacement. The transport binds the token to
its actual connection identity: lease serials order requests, they do not
authenticate them.

### Pass identity

A selection gets an opaque event identity that survives forecast refreshes.
A refreshed row is the same event only when it has the same catalog number,
overlaps the reception window and has AOS and LOS within 300 seconds of the
**original** selected window, so repeated refreshes cannot walk the identity
to another orbit. The comparison uses a complete forecast and ignores row
order. A missing, ambiguous, invalid or over-capacity forecast blocks
preparation with an explicit reason; a different satellite or orbit is never
selected silently.

## Planning

The [planner](../crates/ezal-core/src/tracking/planner.rs) is an incremental,
finite search in the pure core. It searches 24 route candidates: conventional,
inverted, and over-the-top bridges entered at 80°, 85° or 88° from either
orientation, each at three azimuth turns. Azimuth is unwrapped continuously,
geometry is refined near zenith and the azimuth wrap, and interpolation stays
inside the installed mechanical range. Mechanical angles are kept separate
from sky bearings: the direction `(A, E)` is also `(A + 180°, 180° - E)` where
travel permits, but changing representation alone does not reduce the azimuth
rate of a near miss of zenith. An over-the-top bridge may offset the sky
direction on purpose, and every following-error check includes that offset.

The planner needs a serviced, settled copy of the output owner's actuator
and fresh feedback acquired after coast. It copies relay
availability, duty and supervision history and never mutates live outputs.
Each candidate is evaluated with the production follower and actuator across
nine motor and measurement scenarios: nominal, slow and fast rates, mixed axis
rates, initial gearbox engagement, fixed and alternating one-code offsets, 0 to
150 ms acquisition latency and up to 150 ms channel skew. The follower accounts
for minimum pulse completion, target velocity, startup and coast, requires a
further 0.15° predicted improvement before a pulse, and waits for post-coast
feedback before another correction. The scenarios share the
[provisional motor profile](HARDWARE.md#provisional-tracking-profile); they do
not cover every intermediate combination or prove hardware performance.

Checks are at most
[`PlanningConfig::step_ms`](CONTROL_CONTRACT.md#ownership-and-recovery) apart,
with earlier output and acquisition deadlines and exact AOS/LOS boundaries.
Between checks the error is bounded using the axis-rate vector and an assumed
sky-rate bound of 2°/s, plus a 0.002° numerical allowance. An observed
violation of the sky-rate bound rejects the job; an unobserved one remains
outside the guarantee. Among supported routes the planner prefers the smaller
bounded peak error, then fewer reversals, fewer output transitions and a
shorter preparation.

Support requires every scenario to complete through final coast. Any interval
not established within the pointing budget is a predicted gap; the report keeps
the worst scenario's total gap time and up to 16 intervals, flagging
truncation. An unsupported attempt can never become an armable plan. A source,
work or storage failure invalidates the whole job, including earlier
candidates. Exhausting the search means no supported route was found, not that
every physical route is impossible.

Work and memory are bounded: at most 2,048 route points, nine scenarios and 16
gap intervals; one step performs at most one sky look-up and one simulator
service, or bounded route bookkeeping; a job stops at 20 million steps.
Preparation probes are limited to 300 s and reception windows to 30 minutes.

The device plans against a
[`PlanningTrack`](../crates/ezal-core/src/tracking/inputs.rs): the job's own
orbit, station and window, with SGP4 run once a minute and cubic Hermite
interpolation of TEME position and velocity between those states. A plan looks
at the sky hundreds of thousands of times, and on the Pico's software floating
point one propagation costs about ten times the observer transformation. Counted
on a Cortex-M33 under QEMU, interpolation cuts planning a 13-minute pass from
80 to 27 billion instructions: about three minutes at 150 MHz, rather than ten.
It departs from full propagation by about 0.00001°, and the host suite bounds it
below 0.0001°. A look-up propagates at most the two states either side of it,
each once per job. A frozen run and reacquisition propagate every look-up.

The offline timing tool,
[`examples/tracking-plan.rs`](../crates/ezal-core/examples/tracking-plan.rs),
plans synthetic passes and a pass from the recorded orbital fixture on the
host, with a synthetic full-travel calibration, and prints each report and the
planner's storage. `--candidate-timing` evaluates the proposed relay timing; it
never configures the device:

```bash
HOST=$(rustc --print host-tuple)
cargo run --locked -p ezal-core --target "$HOST" --example tracking-plan
cargo run --locked -p ezal-core --target "$HOST" --example tracking-plan -- --candidate-timing
```

### Pointing budget

`70 × wavelength / diameter` gives about 15.4° full half-power beamwidth at
1.7 GHz for an 80 cm dish, and the simple main-lobe model gives about 0.45 dB
loss at 3° offset; the coefficient depends on feed illumination, so these are
models, not measurements of the custom feed. Both approximations are in
[JPL IPN report 42-216C, PDF page 9](https://www.nasa.gov/wp-content/uploads/2026/02/42-216c.pdf);
the keyhole rate relationship is in
[JPL antenna positioning, section 2.2](https://deepspace.jpl.nasa.gov/dsndocs/810-005/302/302E.pdf).

The operational target is 3° total pointing deviation. 1° is reserved for
alignment, orbital and clock uncertainty, and the modeled path offset plus
controller following error must fit the remaining 2° allocation, including
feedback latency, quantization, backlash and coast. Commissioning establishes
whether the reserve is sufficient.

### Preparation

Preparation is scheduled before AOS, with an optional Prepare now for an armed
pass:

```text
preparation_lead = max(60 s, estimated_preparation + 20 s)
preparation_start = AOS - preparation_lead
```

Preparation probes estimate the worst readiness time from the current position,
chosen route, backlash, startup, coast and relay state, including a 2 s
settled dwell. Each complete verification then simulates the scheduled
preparation and the pass in one run, keeping on-time and relay holds at AOS.
Far-future idle waiting is skipped with its actual rest credit. From motors
with their full duty allowance and settled relays, starting sooner repeats the
same preparation and only lengthens the wait before AOS, so the verification
also covers Prepare now from then on, provided every scenario ended that wait
still for the relay off-time and two readings. Otherwise Prepare now requests a
separately evaluated `Immediate` plan, so it cannot spend rest that the
scheduled start would have gained. A ready dish may wait at the preparation
pose beyond the probe limit; the planning job keeps its fixed work bound, so a
long early wait can fail with an explicit work-limit reason. Late preparation,
duty exhaustion, motion faults and travel violations produce explicit
rejections naming the scenario and phase.

Rehearse, next to Prepare now, prepares immediately and runs the selected pass's
motion early at real speed. It is available for a supported selection in Manual
or an armed pass. A fresh `Immediate` planning job evaluates the actual relay and
duty history; the rehearsal uses the normal preparation lead, including its
settling margin, followed by the entire selected pass duration. Orbital targets
use the selected future pass's time, while feedback, relay deadlines, duty and
clock supervision use real device time.

The button is disabled unless preparation, the complete rehearsal and final
coast fit strictly before scheduled live preparation. The device supplies a
countdown, rechecks the deadline on admission and planning publication, and
inhibits rehearsal work at the live preparation deadline. Closing the browser
does not stop a rehearsal; Cancel or Return to Manual does. A successful
rehearsal retains the selection and returns to Manual, or restores Armed if the
pass was already armed, requesting a fresh live plan from the final measured
pose and consumed duty. Cancellation or a fault never rearms it.

### Updating and freezing the plan

Before preparation the device replans the selected pass automatically, in
either mode, whenever orbital elements or the measured starting state change,
or a clock sample stops vouching for the plan's timeline (see
[Execution clock](#execution-clock)). A routine NTP synchronization does not
replan: planning takes minutes on the Pico, and a sample every five minutes
would otherwise restart it for ever. Each planning ticket binds the selection
to orbital and starting-state revisions and the preparation schedule. Publishing newer inputs
immediately withdraws the previous plan's permission to prepare; only the
latest job can publish, even if an older job finishes later; an unsupported or
failed replacement never falls back to an older success. A change in feedback
health or consumed duty invalidates a preview's starting
state, and so does any output the device drives, and a measured pose more than
2° from the pose planning started from, or the motion monitor's calibrated
speed-comparison noise allowance if larger, plus 0.001° for conversion rounding.
Five ADC counts span about 2.04°
of installed azimuth travel. Keeping the full noise span avoids repeated
restarts when the first sample after a move is at either edge of that span.
The corresponding slew takes under 0.75 s, inside the extra 20 s scheduled
beyond the slowest rehearsal. Fresh ADC timestamps and that flicker do not
restart planning, while slow drift adds up until it does.

After movement, the worker waits for a fresh position acquired after both
axes finish coasting. Live capture and simulation share this admission check;
an acquisition still covering coast-down cannot leave planning stuck on a
rejected starting state.

Each published plan carries an exclusive `freeze_before_ms` deadline: its own
admission deadline, AOS or one millisecond after a late-acquisition entry. The
plan stays armable only before that instant, while it is the current ticket,
while its preparation time still fits and its inputs meet the applicable
preview or armed timing policy.

Preparation atomically accepts the latest complete, valid plan and freezes its
orbital elements, observer, clock mapping, motion profile and mechanical route.
Later forecast, observer and clock updates leave the frozen run intact. The
run compares the actuator's installed configuration with the frozen one by
value and stops with `InstallationChanged` when they differ.

### Lifecycle events

Normal phases are Armed, Preparing, Ready, Following, Reacquiring and Complete;
cancellation and faults end with an explicit terminal reason.

| Event | Behaviour |
|---|---|
| Scheduled preparation becomes due | Freeze the current supported plan and issue a new run token |
| Prepare now | Start now if the plan's verification covers it; otherwise request an `Immediate` plan and start only after that schedule passes evaluation |
| Rehearse | Prepare now and replay the selected trajectory at real speed before live preparation; retain the selection and restore an already armed pass on success |
| Measured readiness | Enter Ready after 2 s of distinct fresh, settled samples at the preparation pose; keep the frozen route |
| AOS while Ready | Enter Following, independently of operator presence |
| AOS during preparation without readiness | Enter a late-acquisition recovery episode counted from AOS |
| AOS without a valid frozen plan | Stop with `LatePreparation`; never execute an older or unsupported route |
| LOS while Following | Inhibit, return to Manual and keep the result and selection |
| Cancel, replacement or interruption | Invalidate old jobs, callbacks and commands; preserve an unconsumed stop |

At LOS, and after a cancellation, the dish stays where it stops, allowing for
normal mechanical coast. The mailbox keeps inhibition ahead of refreshes.
Execution commands are bound to the current run and keep their original source
deadline of at most
[`MOVEMENT_LEASE_MS`](CONTROL_CONTRACT.md#ownership-and-recovery); LOS and
cancellation are checked again on drain. The production actuator remains
responsible for feedback, motion, relay and duty constraints, so a
change of command source never resets physical accounting.

## Execution inputs

A planning snapshot ([`ExecutionInputs`](../crates/ezal-core/src/tracking/inputs.rs))
owns the selected satellite's validated SGP4 constants, observer geometry,
clock anchor, ticket, window and planning assumptions; there are no mutable
orbit or clock accessors, and the browser cannot supply an orbit or a plan.
Only a complete framed download publishes elements to the
[catalog](../crates/ezal-core/src/catalog.rs); each accepted entry carries a
device-owned revision and monotonic completion time, and reading or failing to
refresh the cache changes neither. Orbital freshness uses the **TLE epoch**:
the one-day future-epoch and seven-day age limits must cover now through LOS,
widened by the admitted timing error. Publishing a result requires the same
selection, revisions, satellite, fractional AOS/LOS mapping and configuration
as its snapshot.

[`TrackingRuntime`](../crates/ezal-core/src/tracking/runtime.rs) wraps the
lifecycle with this input boundary and enforces it before preparation, before
admitting execution commands and on every mailbox drain. It takes coherent
device observations, with the timestamped network gate required for new
operator intent. Armed execution does not depend on network readiness or its
recovery generation. The firmware publishes complete source revisions before
servicing a simultaneous preparation deadline and supplies current clock and
network observations on every drain.

### Execution clock

[`ntp`](../crates/ezal-core/src/ntp.rs) keeps millisecond UTC, the original
monotonic receipt instant, a never-reused synchronization revision and an error
estimate: half the network delay after server processing, half the nonnegative
root delay, root dispersion, server precision and a rounding allowance
([RFC 5905](https://www.rfc-editor.org/rfc/rfc5905.html#section-7.3)). SNTP is
unauthenticated and assumes honest time service and bounded drift. A sample
announcing a leap second stays usable for display but cannot authorize
tracking.

[`ExecutionClock`](../crates/ezal-core/src/tracking/clock.rs) reserves part of
the planner's uncertainty allocation for time:

| Assumption | Default |
|---|---|
| Local oscillator drift bound | 100 ppm |
| Maximum age of retained good time evidence | Six hours, exclusive; previews also enforce the angular budget |
| Alignment/orbit share of the 1° reserve | 0.5° |
| Timing share of the 1° reserve | 0.5° |
| Assumed maximum sky rate | 2°/s |
| Resulting maximum timing error | 250 ms |

Error grows from a sample by `elapsed × drift_ppm / 1,000,000`: 6 ms per
minute at 100 ppm, so a sample with 50 ms initial error covers about 33 minutes
from receipt for strict preview admission.

A plan keeps the millisecond anchor it was captured with, and propagation
always uses it. Before arming, a newer sample's discrepancy from that mapping,
plus its uncertainty and estimated drift, must fit the timing share now.
Arming commits to the schedule: missed synchronizations and drift beyond the
angular budget do not block preparation, replanning or execution. Replanning
uses retained good time evidence; it does not fall back to strict preview
admission.

The runtime retains the last sample whose error bound vouches for the timeline.
That evidence must remain younger than six hours (or the configured shorter
limit). An imprecise sample cannot extend its age or cancel the pass merely for
being imprecise. A new sample contradicts the timeline only when its entire
reported uncertainty interval falls outside the timing allowance. Before
motion starts, such a correction requests a replacement plan using the new
clock; during execution it stops the run. Acceptable samples never shift a
frozen run's targets or deadlines. A disarmed or reversed clock, a leap warning
or unusable orbital data still blocks preparation or stops execution.

Estimated timing error beyond the angular budget sets `clock_holdover` in live
telemetry and remains recorded in the final summary. The dashboard explains
that the planned pointing budget was exceeded, even if the pass reaches LOS.

## Deviation and reacquisition

Fresh paired feedback is compared with the frozen ephemeris at the oldest
channel's acquisition time, as the spherical angle between the measured
boresight and the satellite direction, so the estimate holds through azimuth
overlap and over-the-top travel. Each reading carries an uncertainty: the
plan's alignment/orbit/time reserve, the calibration's ADC resolution and the
worst-case azimuth travel during the paired-read latency bound. Missing, stale
or failed feedback removes the current reading and stops execution; the
retained maximum stays in the summary.

| Condition | Behaviour |
|---|---|
| Estimated deviation exceeds 3° | Show the deviation warning immediately |
| Deviation stays above 3° for 1 s of fresh samples | Enter Reacquiring |
| Deviation at most 2° for 2 s of fresh samples after the validated route join | Return to Following |
| An episode reaches 30 s without recovery, or LOS arrives | Stop and retain the reason |
| Feedback, motion supervision, timing or another output permission fails | Inhibit and stop; reacquisition never clears a fault |

Repeated reads of one sample add no dwell, and unobserved intervals break it.
Each episode owns `min(entry + 30 s, LOS)`; retries, replanning and browser
lease expiry never move that deadline. The runtime keeps observed time outside
tolerance and a final summary bound to the exact run, event and termination
reason; selecting or executing another pass does not relabel it.

### Intercept procedure

[Recovery](../crates/ezal-core/src/tracking/recovery.rs) is a finite search on
the **same frozen mechanical route**:

1. Inhibit and wait for coast to end and a post-coast feedback pair. Copy the
   serviced actuator, keeping relay holds, supervision and duty.
2. Set a launch 2 s ahead while the search runs incrementally. Try future
   joins at 1 s intervals: slew toward each future point, then rejoin the route
   at its original time.
3. Evaluate every configured scenario through the remaining pass and final
   coast, one propagation and one simulation service per step. The two-second
   computation lead permits at most 3,564 units with the default
   `PlanningConfig::recovery_steps_per_second`: the provisional device budget
   of 18 units per 10 ms, with 20 ms reserved to publish before launch. An
   unfinished search holds with `WorkLimit`; a missed wall-clock launch still
   holds with `MissedLaunch`. From the join onward, the intersample pointing bound
   must fit the smaller of 2° and the plan's allocation, leaving time for the
   recovery dwell.
4. Accept the earliest qualifying candidate in this search. At launch, require
   the same measured pose, policy and uninterrupted idle
   history; a changed start, missed launch or missed control deadline discards
   the path.
5. Follow only that validated target with the existing follower and actuator.
   If measured recovery misses the predicted join plus the dwell and the
   feedback age allowance, inhibit and retry. A search that finds nothing
   retries after 1 s within the original episode; nothing resets duty or
   faults.

On return to Following, the recovery follower continues as the normal
follower, keeping its physical pulse and coast history.

## Partial-pass admission

When no complete route qualifies, or the pass is already past AOS, a second
search ([`planner/partial.rs`](../crates/ezal-core/src/tracking/planner/partial.rs))
may admit **one consolidated missed interval**: initial late acquisition, or a
supported prefix, a bounded planned gap and a supported suffix. For every
scenario it replays preparation and the prefix, inhibits and waits for coast and
settled feedback, then runs the intercept search from that actuator copy
through original LOS and final coast. Prefix duty and relay history carry into
recovery; a nominal failure is never relabelled as support. Complete routes are
always preferred; within the partial search the first qualifying route wins.
The nested work shares the job's step limit. Each recovery search also obeys
the same computation ceiling as live execution, including rejected join candidates,
every scenario, the remaining pass and final coast. A mechanically feasible
suffix that cannot be validated within that budget remains unsupported, even
when browser-assisted planning computes it quickly. The throughput assumption
must be checked on the board with full recovery propagation and executor load;
the host instruction model is not a hardware timing guarantee. The throughput
is frozen with the plan and included in versioned browser snapshots; accelerated
host simulations must explicitly declare their own worker rate.

A [partial plan](../crates/ezal-core/src/tracking/reception.rs) keeps the
original pass identity, AOS, LOS and route, and exposes the missed interval
relative to AOS, a fixed recovery entry and its 30 s or LOS deadline, the
earliest and latest validated joins, and the usable prefix and suffix. The
missed interval ends at the latest join plus the recovery dwell and the
feedback age allowance. For late acquisition the entry is
`max(AOS, snapshot time + 5 s)`; arming allows the device to freeze and begin
recovery at that entry with no preparation movement, and a missed entry
expires the plan rather than shifting it. A pass that rose before the device
started cannot be joined: its AOS has no uptime, so capture refuses it with
`TimingError::BeforeBoot`. At a planned gap the run enters
Reacquiring, clears queued following commands and revalidates a live intercept
from actual settled feedback; an earlier unexpected recovery keeps its own
token and deadline. Summaries keep the original window and the complete or
partial prediction beside measured deviation; reaching LOS never turns a
partial forecast into a complete-reception claim.

## Firmware execution

All shared tracking and forecast users run on the core-0 thread executor;
thread-mode borrows keep interrupts enabled and never span an await or I/O.

The output task services preparation, readiness, following and recovery
independently of browsers, publishing feedback and motion health before it
issues or drains a command. Each turn drains current inhibition and
permissions, services and applies the actuator, generates a tracking command
from that coherent snapshot (`execution_command` produces both following and
recovery commands), then drains again with the actual current time. Every
intermediate output transition reaches the GPIOs and the active follower's
history, and only then is the watchdog fed. The
[contract](CONTROL_CONTRACT.md#ordering-and-time) sets the idle and tracking
service periods; relay, feedback, network, preparation, recovery-launch and LOS
deadlines shorten them. A recovery launch is generated and drained at its
scheduled millisecond. If normal following misses the plan's maximum interval,
[`PlanningConfig::step_ms`](CONTROL_CONTRACT.md#ownership-and-recovery), the
run stops with `ExecutionDeadline`, and a stale command cannot start a pending
relay on drain; recovery instead discards late work and holds or retries within
its episode. A stalled executor cannot cut output until it resumes or the
watchdog resets the board, so that interval is an execution requirement, not a
physical release guarantee.

The separate `tracking` task polls a `coordination::PlanningWorker`, which
owns the statically bounded preview planner. Each poll performs one bounded
unit of recovery work (`step_reacquisition`) or, when there is none, of preview
planning, and the task yields after each. It never touches GPIO or the watchdog. Downloads yield
after every bounded parsing chunk and forecasting keeps its own task; complete
forecasts and their orbital snapshots publish atomically. A once-per-minute
`tracking timing maxima` log reports output service time, active service gap,
planning and recovery unit times, worker poll time and planning units.

## Dashboard

The dashboard selects exactly one device-offered pass by NORAD number and its
complete AOS/LOS window; selection stops any held manual input and previews
feasibility. The preview shows the route, modeled error bound, pointing
allowance, predicted reception and missed intervals and the UTC preparation
time; a partial plan is also named on the arming button. **Enter Tracking**
arms, **Prepare now** starts preparation early, **Return to Manual** stops
the run and keeps the pass selected, and **Cancel tracking** stops it and clears
the selection.

Every viewer sees the selection, preview, phase, measured and desired pointing
at the same ADC sample time, spherical error and its uncertainty, peak error
and time outside tolerance. Feedback expiry removes the current deviation
rather than showing a stale value. Reacquisition shows the attempt count,
search or hold reason, the episode's remaining time and a predicted intercept
ETA, distinguished from measured recovery, in text rather than colour alone.
The last finished run's summary survives later previews and runs. Disconnect,
page hiding and telemetry loss never cancel tracking; reconnecting restores
device state and never resends an earlier intent, and the dashboard never
retries an action automatically. A rejected or unacknowledged action is
visible.

### Planning feedback and browser calculation

The planning status identifies the immutable device job and reports its phase,
route/scenario counters, work steps, elapsed time and time since work last
advanced. Waiting for fresh, settled feedback is distinct from active search.
Ten seconds without work produces a possible-stall or recovery-pause message;
stale telemetry reports unavailable status rather than pretending work is
continuing. Job restarts include their count and changed-input reason, with
repeated restarts called out after three. An attempt counter makes the switch
to browser validation, and a rejected upload's local fallback, visible too.
Terminal input, propagation, geometry-capacity and work-limit failures retain
the lifecycle's explicit blocked reason. Unsupported search results remain
separate from planner errors.

ETA is an estimate from completed candidates and elapsed time, available after
two candidates and one second. Early rejection makes route costs vary, and a
partial-reception fallback adds a second search round. Until there is enough
evidence the UI says it is estimating; waiting inputs have no ETA. A separate
work-limit ceiling extrapolates the remaining hard step allowance at the
measured rate. Neither is a guaranteed wall-clock deadline or an execution
permission.

**Calculate in this browser** starts the same `ezal-core::tracking::Planner`
inside a Web Worker. The controller receives a device-issued, versioned snapshot
of the exact resting actuator (including relay, motion-monitor and duty history),
calibration, scenarios, preparation schedule, execution window, station geometry
and minute-spaced orbital state knots. Integers and IEEE float bits are encoded
explicitly, without Rust memory layout or decimal conversions. The ordinary
planner remains a fallback while the browser searches. Export happens after
geometry has populated every knot, so it adds no burst of SGP4 propagation.
`PlanningTrack` and its portable `PreparedTrack` call the same interpolation
function. Live execution still propagates the frozen orbital inputs directly.

An uploaded plan is compact: job identity, finite candidate index, complete or
partial search, and a fingerprint of the full chosen result. The candidate is a
reproducible recipe for the route, so the browser need not upload thousands of
knots or authoritative feasibility claims. The device independently rebuilds
and simulates that candidate, including every scenario, preparation, partial
recovery and final coast, and requires the result to match. The fingerprint is
an equivalence check, not a security credential. This offloads route search;
the winning candidate's validation still takes device time. Independent
validation proves that candidate's feasibility; it does not prove that an
untrusted browser searched every candidate or chose the highest-ranked one.
The shipped WASM runs the complete unchanged search, and equivalence tests
check its selected result against native Rust.

The current controller lease, connection, fresh observation, network generation
and immutable ticket gate uploads. One upload can enter validation per job;
duplicate, stale, replaced and cancelled jobs cannot publish. A mismatch or
unsupported candidate resumes local search and disables further uploads for
that job. Verification waits for the next candidate boundary, then reuses the
same workspace while retaining the original resting snapshot, completed
candidates and best local result. Publication still uses the existing source, clock, starting-state,
preparation, expiry and rehearsal checks. Uploading never arms a pass or moves
the dish. Closing or hiding the page cancels its worker; device planning and
armed execution continue. Accepted plans retain their browser-validation
provenance in telemetry until their bound job is replaced.

Firmware built with `--features browser-planner` compiles `ezal-wasm` from the
same checkout and embeds the module and worker script at `/planner.wasm` and
`/planner-worker.js`. Both assets support ETag revalidation, so repeated
calculations can reuse downloaded bytes and a reflash invalidates cached
content. The UF2 build script enables this feature; checks and editor builds
omit it. The
input slot is bounded to 4 KiB. Seven HTTP acceptors retain the existing
192 KiB stack reserve; WASM occupies flash and executes in the browser.

## Wire contract

The `/ws` connection carries manual and tracking traffic, and each `/api/passes`
row carries its `norad_id` as a decimal string. Tracking intent fits the
256-byte receive bound with full-width identities:

```text
track:<proof>:<lease>:<sequence>:<revision>:select:<norad>:<aos_unix_s>:<los_unix_s>
track:<proof>:<lease>:<sequence>:<revision>:arm
track:<proof>:<lease>:<sequence>:<revision>:prepare
track:<proof>:<lease>:<sequence>:<revision>:cancel
track:<proof>:<lease>:<sequence>:<revision>:manual
```

`proof` is `telemetry.freshness.token`; `lease` and `revision` are
`telemetry.tracking.operator` and `.revision`. Every identity is a decimal
string in JavaScript, and intent sequences use `BigInt`. The server derives the
connection identity from the socket, checks the live lease generation and
applies the [request rules](#operator-requests). Network recovery invalidates
earlier proofs.

A `tracking_result` acknowledgement carries `sequence`, `ok`, `revision` and
`error`, and no freshness proof. The next coherent telemetry frame is
authoritative for mode, selection and execution state, and the browser waits
for it before admitting further movement. Its `tracking` projection carries:

- `revision`, `operator`, `mode`, `phase`, `run` and at most one `selection`;
- `plan.status`, an explicit blocked `reason`, a small supported `preview`,
  and optional `progress` for a pending or accepted device job;
- `clock_holdover` (also retained in `summary`), `feedback_stale`,
  `feedback_age_ms`, `deviation`, `recovery`, `termination`
  and the retained `summary`.

Reception windows and missed intervals are milliseconds relative to their own
`aos_unix_s`; recovery times are remaining milliseconds at the device
observation. Reasons are closed Rust enums written in their `Debug` form and
explained by the browser; no browser-provided string reaches server JSON or
HTML. The projection copies less than 1 KiB and no route or orbital snapshot,
performs no propagation or transition and cannot renew a lease. It is captured
with the feedback and output telemetry under one thread-mode borrow and encoded
outside it into the bounded telemetry buffer; an encoding failure closes the
session without touching the running pass.
[`tracking-telemetry.json`](../crates/ezal-core/tests/fixtures/tracking-telemetry.json)
pins the format and feeds the dashboard tests.

Browser planning uses the same connection:

```text
plan:<proof>:<lease>:<job>:get
plan:<proof>:<lease>:<job>:put:<candidate>:<partial-0-or-1>:<digest>
```

Input replies are ordered binary WebSocket messages: a little-endian `job`
(u64), `offset` (u16) and `total` (u16), followed by up to one configured chunk
of snapshot bytes. The dashboard reads candidate, input and chunk limits from
`dashboard-config.js`. A JSON `planning_result` carries `job`, `upload` and
`ok`; a successful download acknowledgement means every chunk was sent, and a
successful upload acknowledgement means queued for validation. Subsequent
telemetry is authoritative for acceptance. These frames issue no freshness
proof and renew no authority.

## Verification

Host tests must exercise the production follower, actuator and tracking
runtime with synthetic and recorded passes covering:

- exact zenith passes and near misses, azimuth overlap and pre-positioning
  from both mechanical extremes;
- slower and faster motors, backlash, pulse supervision and stalls;
- bounded reacquisition that succeeds and that fails;
- automatic plan updates racing preparation or cancellation, and stale client
  commands;
- lease expiry and transfer with tracking continuing, clock steps, duty
  exhaustion and LOS.

[`end_to_end.rs`](../crates/ezal-core/tests/end_to_end.rs) runs a recorded
pass through the device's planning worker, coordination, feedback validation
and actuator with the installed settings, while the readings flicker by an ADC
code. Planning proceeds at the Pico's measured speed, the pass is selected an
hour ahead and NTP synchronizes every five minutes, as on the bench. It also
checks that Cancel clears the selection and Return to Manual keeps it
replanning.

Dashboard tests must preserve the deviation and recovery displays, stale
deviation removal and Cancel staying available. Commissioning repeats the
pass with downloads, forecasting and several viewers active, and compares
simulated and measured trajectories, in the
[bench verification](CALIBRATION.md#bench-verification).

The host acceptance matrix in
[`planner/acceptance.rs`](../crates/ezal-core/tests/planner/acceptance.rs) and
[`tracking_inputs/execution/acceptance.rs`](../crates/ezal-core/tests/tracking_inputs/execution/acceptance.rs)
runs with the host suite. To print its predicted and executed comparisons:

```bash
./scripts/test-host.sh --test planner --test tracking_inputs acceptance -- --nocapture
```

Synthetic routes run a separate 10 ms driver around the production follower
and actuator, with quantized ADC pairs, latency, skew, startup, coast, backlash
and duty, and check the whole route and post-LOS coast against the 20 ms
planning result. The recorded run drives the full coordination runtime and
leased API through a 751 s METOP-B window from the recorded catalog, with the
browser disconnecting after arming, an ADC pair every 200 ms arriving with
100 ms latency, and output every 10 ms. The motor model is shared with the
planner, so these are integration checks under shared physical assumptions,
not evidence for those assumptions. They use synthetic 450°/180° travel and
confirmed-AC duty; the installed travel, relay timing, tolerance and scenarios
are unchanged.


`./scripts/test-planning-wasm.sh` compares native Rust, the actual WASM module
with multiple batch sizes, and the served worker script. The corpus covers
nominal and nine-scenario complete plans, partial reception, unsupported search,
invalid configuration and propagation failure through a maximum-length window.
Native checks also compare the complete report against lazy device knots and
compare every field of the winning plan against independent candidate replay.
`planning_offload.rs` exercises upload admission, delayed publication, stale
jobs, duplicates, malformed snapshots and mismatched-result fallback. These are
software equivalence checks; device/browser timing and stack high-water use
still need measurement on the installed hardware.
