# Whole-bit CAN contract

## Status and boundary

The Stage 1–2 baseline was frozen on 2026-11-28. The 2026-11-29 review steps
extend it with recovery transitions, independent completion, bounded digital
inputs, continuous observation and precise vehicle integration.
This document describes the current implementation. Verify it with
`python3 tools/check_can_stages12.py`; the command keeps its original name.
The [joint plan](stages-1-2-node-bus-plan.md) records historical closure, and the
[review](general-can-model-review.md) records the follow-up work. This remains
a functional digital subset, not ISO certification.

Use one ideal shared bus, standard 11-bit Classical CAN data frames, DLC 0–8,
and 2 microsecond bits by default. Dominant wins resolution. Controllers own
transmit streams/cursors, receive progress, counters and error recovery.
The OMNeT++ adapter stores absolute eligibility times for suspension. The coordinator
may store their logically separate FIFO queues in one container.

The reference is [Bosch CAN Specification 2.0](https://tekeye.uk/downloads/can2spec.pdf),
Part B: error frame (printed pages 50–51), interframe spacing (53–54), error
handling (59–60) and confinement (61–63). Those sections support the selected
flag/recovery and counter rules below. Message validation follows Part B,
printed page 57; overload and intermission follow pages 51–54.

## Sampling and event order

For each supported bit, the coordinator:

1. Collects drives from transmitters, eligible ACK receivers and error flags.
2. Resolves the common dominant/recessive bus value once.
3. Samples each node's decoder or recovery state and each transmitter's bit
   comparison. Decoder progress is local; no counter or application delivery
   is committed until all frame and recovery observations are collected.
4. Commits counter changes, deliveries, arbitration outcomes and error starts.
   New error drives take effect in the next bit, never the bit of detection.
5. Advances to the next boundary.

One shared drive/resolve/sample/commit loop serves normal traffic, recovery
and idle. Nodes select their own drives and report whether they reserve the
bus; completion of an attempt does not require every node to detect an error.
Sampling occurs 1 ns after bit start in this shared loop. This is an ordering
offset, not propagation. At initial idle admission the coordinator
collects releases for 1 ns. After a completed frame or recovery, admission runs
on the free boundary with priority `SHRT_MAX-1`, after same-time application
releases and deliveries. Application release priorities must be lower. The
bridge barrier uses `SHRT_MAX`; STEP2 implements the Stage 6 timing contract.
A request released exactly on a free boundary participates on that boundary.
An eligibility wake-up must not hold new traffic until another ECU's suspension
ends. While receivers recover on an otherwise idle bus, sample recessive idle
bits until their recovery completes or eligible traffic starts.

## Experiment inputs

- `txIn`: validated `tx_request` events, containing configured ECU name,
  standard CAN ID, DLC, bytes and stable frame UID. Unknown ECU, invalid frame
  or other event type is rejected.
- `initialCounters`: optional `ECU,TEC,REC` entries separated by semicolons.
  Entries must be unique, TEC in 0–256, REC in 0–255. Unspecified nodes start
  at zero. This initializes state; it does not demonstrate how that state arose.
- `sampleFaultIn`: optional `sample_override` event for one configured,
  eligible node. It replaces that node's next observed bit with the
  event's `dominant` value. Arrive before the sample; a same-time fault must
  have an earlier event priority. One pending override per node is allowed.
  It changes neither the shared bus nor other nodes' observations. Overrides
  without a pending sample, on bus-off nodes, for unknown nodes or with a
  duplicate pending override fail explicitly. Frame, tail and recovery observations use the same
  override boundary. This is a digital observation fault, with no electrical claim.
- `digitalIn[]`: finite independent dominant-drive or recessive-release intervals
  with whole-bit duration, usable during frames, recovery and idle. Inputs must
  align to an active bit boundary; paused-clock inputs establish a boundary.
  Bounds and expiration are defined in [the input contract](digital-inputs-and-timing.md#whole-bit-digital-input).
- The legacy compatibility drive gate remains limited to the next normal frame
  bit. Its restrictions do not apply to `digitalIn[]`. Arbitrary sub-bit pulses
  remain outside the profile.

STEP2 retains the default frame/delivery path. The optional
[controlled-node extension](external-node-interface.md) connects the same native
admissions through STEP3 and exports bounded diagnostic observations. Local
overrides remain instrumentation; this does not add electrical capabilities.

## Node transitions

`CanNode` owns its transmit stream/cursor, receiver, counters, sample override
and activity (idle, receiving, transmitting, recovering or detached). Activity
is separate from active/passive/bus-off confinement. Sampling advances only
that node's cursor; arbitration loss preserves receive progress.

A node uses its own decoder during reception and its own `CanErrorRecovery`
after detecting an error. It does not acknowledge or start another frame during
recovery. Output gates select application deliveries, not physical participants.

| Current condition / observation | Node action and next state |
|---|---|
| Eligible at a new SOF | Idle receivers recognize a dominant sample locally. Queued transmitters start on an admitted boundary; recovering or bus-off nodes do not join. |
| Lose arbitration | Retain the frame for a later attempt and continue as a receiver; no error-counter change. |
| Valid receive | Accept at EOF bit 6; deliver once and adjust REC once. A later transmit failure does not retract acceptance. |
| Successful transmit | Complete at EOF bit 7; adjust TEC once and retain bus occupancy through intermission. A still-passive transmitter waits eight more bits before initiating another frame. |
| Detect ordinary receive error | Reject this copy, REC +1; start the node's active or passive flag on the next bit. |
| Detect ordinary transmit error | Abort this attempt, TEC +8; start its flag unless bus-off. Queue the same UID for retry with an incremented attempt number. |
| Active flag | Drive six dominant bits. A local recessive observation reports a flag bit error, applies the role-specific +8 and starts a new flag after commit. |
| Passive flag | Drive recessive and observe until six consecutive equal sampled bits have occurred. Other nodes may continue a valid frame or signal their own errors. |
| Delimiter, before first recessive | Observe overlap and extended dominant runs. First-after-error-flag and repeated-run counter context is reported locally. There is no artificial convergence timeout. |
| Delimiter, after first recessive | A middle dominant bit reports a form error and restarts signaling. A dominant eighth delimiter bit starts overload without an initial counter increase. |
| Intermission | Dominant in bits 1–2 starts overload; dominant in bit 3 is a new receive SOF. Three recessive bits complete recovery. |
| Recovery complete | Reset only this node's decoder and become idle after intermission. A passive former transmitter waits eight additional bits before retry; reception remains eligible. |
| Bus-off | No transmission, ACK, flag drive or automatic recovery. Remove pending frames and reject new requests. Optional explicit manual reinitialization is admitted only on a quiescent bus. |

Error flags use the state immediately before the detecting error's counter
update, except a transition to bus-off suppresses participation immediately.
TEC >=128 or REC >=128 means passive; TEC >=256 means bus-off. Successful
transmission decrements nonzero TEC. Successful reception decrements REC 1–127;
for REC >=128 this model selects the reference-permitted value 119.

A passive transmitter's missing ACK initially leaves TEC unchanged. If a
dominant sample is subsequently observed during its passive flag, add TEC +8
once and record that context. Receivers can accept while that transmitter
recovers and retries. Missing ACK by itself does not cause bus-off.

The default retry policy automatically retains failed requests. Per-node
`one_shot` instead drops a request after an error or arbitration loss while
preserving normal confinement, reception and recovery. Per-node `no_ack`
suppresses ACK without disabling reception/error signaling. The global ACK
switch remains authoritative. Configuration and explicit reset semantics are
in the [policy contract](controller-policies-and-application-boundary.md).

The logical queue policy is globally bounded admission with drop-newest when
full, per-ECU FIFO heads in arbitration, and failed attempts ahead of their ECU's
later frames. A retry reservation counts once, even while its failed attempt
still provides trace provenance. The bus can serve other eligible ECUs during
a passive transmitter's suspension; that transmitter can receive their frames.

## Required supported sequences

| Sequence | Required outcome |
|---|---|
| Healthy and competing traffic | Arbitration, ACK, decoder-based delivery and FIFO/retry identity remain deterministic. |
| Passive receiver observation fault | Only that receiver rejects its copy; unaffected receivers can deliver it. The affected node recovers and accepts a later frame. |
| Active receiver observation fault | It starts a flag; other receivers and the transmitter detect their own sampled errors later. Their flags can start on different bits. |
| Passive transmitter observation fault before CRC | It releases the bus; receivers continue decoding and can detect their own errors and start active flags. Each node completes its own recovery; the transmitter suspends and retries. |
| Missing ACK | The transmitter applies its local ACK result and counter context; accepting receivers continue independently during passive signaling. |
| Late EOF mismatch | Receiver acceptance at bit 6 persists if a transmitter rejects bit 7. The retry retains its UID and can produce another accepted copy. |
| Recovery disturbance | Flag bit errors, delimiter errors and extended dominance update the affected node; counters can reach passive or bus-off during recovery. |
| Overload | Six dominant flag bits and delimiter delay further admission; initial overload detection does not change TEC/REC or undo earlier success. |
| Concurrent same-ID frames | Independent streams either succeed together or detect mismatches and signal errors; the coordinator does not preselect by payload. |
| Seeded bus-off state or threshold crossing | Existing participation guards block requests, ACK and flag drives; queued frames are removed. This is not a full escalation experiment. |

## Recovery counter context and remaining scope

A delimiter restart applies an ordinary role-specific error update. Flag bit
errors and extended dominance use the +8 signaling update. Counter changes
are committed after all nodes sample; a bus-off transition immediately stops
drive and removes that ECU's pending retry and later queued frames. No
additional retry is enqueued for each recovery restart.

Overload signaling reuses the flag/delimiter machinery and drives dominant even
for passive nodes. The implementation responds to observed overload conditions;
it does not request overloads for application buffer pressure. It does not impose
a two-frame cap on externally repeated overload conditions. The passive ACK
exception ends when a dominant passive-flag sample is observed, and is charged
only once for that flag.

The shared adapter admits FIFO heads at a new scheduled SOF. Local receivers
recognize SOF in intermission bit 3; joining a pending transmitter midway into
another source's SOF is outside the present admission API. Automatic bus-off
recovery remains disabled. Optional manual reinitialization does not model its
timed recovery qualification. CAN FD, remote/extended frames, analog waveforms,
independent clocks and sub-bit pulses remain outside this profile.

Whole-bit inputs, continuous observation and exact bridge timing are implemented
as documented in [Digital inputs and timing](digital-inputs-and-timing.md).
Two supplied 800-tick live CARLA runs validate default-workload delivery,
freshness expiry/resumption and motion, with measured RTF above 1.0. Braking
causality and sustained/high-utilization performance remain unverified; see
[the evidence record](digital-inputs-and-timing.md#supplied-complete-live-runs--reviewed-2026-11-29). The
batch codec remains an offline helper and does not gate local outcomes.

## Reserved field and local ACK interpretation

Standard data-frame transmitters emit dominant r0. Receivers and passive header
readers accept either r0 polarity; the actual sampled value still participates
in destuffing and CRC verification. RTR and IDE remain outside this profile.

A transmitter decides ACK from its own observed sample, including a configured
local observation override. Recessive means ACK error; dominant means ACK was
observed. No shared-wire format guard can override that local outcome.
Offline decoding still requires
a dominant ACK by default. Concurrent acceptance and retry are modeled as
separate local outcomes.

## General digital boundary and precise transport

`digitalIn[]` accepts finite independent whole-bit drive intervals during any
bus state. Receivers decode their resolved observations without application
frame metadata. If an independent source wins arbitration, registered losers
retain their requests for retry and reception continues. Receiver-owned
provenance is unknown when no unique registered source can be identified.

The observer covers every scheduled sample and compresses only truly quiescent
idle as explicit spans. Optional node traces distinguish intended drive,
resolved bus and local observation before committing outcomes. `STEP2` preserves
release and acceptance nanoseconds, receiver, source provenance, UID and attempt.
The Python scheduler keeps integer DBC deadlines and sends all due releases.
Control freshness uses acceptance time; application follows the reached CARLA
boundary and cannot affect an earlier physics interval. The linked digital/timing
contract contains bounds, grammar, scope and reproduction commands.
