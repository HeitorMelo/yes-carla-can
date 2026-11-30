# Digital inputs, observation and precise vehicle timing

## Status

Review step 5 and the timing implementation are complete for the selected
whole-bit model. The five-point audit below ties the protocol work to the
vehicle boundary. Native simulation and the production Python/native pipeline
are checked. Two supplied complete live CARLA runs cover 800 ticks each,
freshness expiry/resumption, motion and default-workload RTF, with and without
rendering. The earlier 500-tick log remains historical timing smoke evidence.
See the complete-run evidence below for the braking and performance limits.

## Five-point audit

| Point | Implementation and connection | Verification |
|---|---|---|
| 1. Protocol rules | Reserved-bit acceptance and transmitter-local ACK remain in the codec/receiver/controller. No batch decoder gates runtime delivery. | Fixed reference vectors, local ACK disagreement and arbitration-stuff exception checks. |
| 2. Node ownership | `CanNode` owns sampling and transmit progress; `CanNodeRecovery` implements local recovery. The adapter holds each receiver's frame provenance separately from protocol state. | Independent cursor, counter, recovery, bus-off and ambiguous-source checks. |
| 3. Shared loop | All node and independent digital drives enter one resolver. Every node samples once before any outcome is committed. Idle receivers recognize SOF from samples. | Participant-order tests, exact sample counts and independent digital arbitration. |
| 4. Recovery and completion | Local error/overload transitions update counters and retry state. EOF bit 6 accepts reception; bit 7 completes transmission. Accepted copies survive later failures. | Flag/delimiter/extended-run, recovery bus-off, late EOF, accepted retry and passive ACK checks. |
| 5. Digital boundary and observation | Bounded whole-bit intervals, local observations, complete sampled history and explicit idle spans feed timestamped deliveries. `STEP2` retains release/acceptance time into Python; CARLA applies controls at the reached boundary. | Raw-frame, driver-resolution, trace and observer-off cases; native standalone/coarse/fine equality; all 17 DBC producers through the production Python/native pipeline. |

The audit found and corrected two integration assumptions: all registered
transmitters may lose arbitration to an independent source, and receive
provenance must follow each receiver's frame rather than whichever contender
happens to be first in the adapter. Coincident identical transmitters are not
reported as a uniquely identified sender.

```mermaid
flowchart TD
    App[Scheduled application frames] --> Queue[Per-ECU FIFO heads]
    Queue --> Nodes[Node-owned transmit streams]
    Digital[Bounded digital intervals] --> Resolve[One shared digital resolver]
    Nodes --> Resolve
    Resolve --> Sample[Each node samples its own observation]
    Sample --> Commit[Commit recovery, counters and independent outcomes]
    Commit --> Nodes
    Resolve --> Observer[Passive samples and compressed idle spans]
    Commit --> Receive[Accepted payload and receiver-owned provenance]
    Receive --> Transport[STEP2: exact release and acceptance nanoseconds]
    Transport --> Python[DBC decode and acceptance-based freshness]
    Python --> Boundary[Advance CARLA to target, then apply accepted controls]
```

## Whole-bit digital input

`CanBusModule.digitalIn[]` accepts a `CanEvent` with:

- `eventType = "digital_drive"`;
- `ecu`: an independent digital source identifier, not an ECU authentication claim;
- `dominant`: dominant drive or recessive release;
- `durationBits`: a positive whole-bit count.

An interval starts at its arrival time and covers `[start, end)`. While the
clock runs, inputs must arrive on its bit boundary, before the sample. While
paused, a new interval establishes a boundary. The source expires before the
first sample outside its interval. Active source identifiers must be unique;
replacement at the prior interval's end is allowed. Defaults bound concurrent
sources to 64 and an interval to 65536 bits. Invalid configuration, overlapping
same-source intervals, excess capacity and mid-bit inputs fail explicitly.

All sources enter the same dominant-wins resolver. Recessive release cannot
cancel another source's dominant drive. The input never normalizes supplied
bits into a valid frame or changes a controller's counters directly. It works
during frames, recovery and idle. Sub-bit pulses and electrical behavior remain
outside the plan.

`sampleFaultIn` remains separate: a one-shot local observation override changes
one controller's next pending sample, including recovery or an idle sample.
It neither drives the bus nor changes other observers. Bus-off nodes cannot
participate. Source names and frame UIDs use bounded printable identifier tokens.

## Observation and identity

The passive observer records every resolved sample while the bus clock runs,
including recovery and sampled idle. Records include sample time, nominal bit
start/duration, bus activity and best-effort field decoding. Decoder validity
is a field-classification result, not a controller acceptance decision.

Long quiescent periods use `idle_span` records with explicit start and end;
there are no implied omitted fault/recovery samples. A final open idle span is
closed at capture end. `traceNodeSamples=true` adds intended drive, resolved
value, locally observed value, activity and counters before commit. Protocol
outcome records describe the committed counter/state changes.

`ecu` identifies the node making a protocol decision. `source_ecu`, frame UID,
attempt and release time are simulator provenance. Actual accepted ID/payload
come from that receiver's decoder. Receiver provenance is retained across later
transmit failure and updated after arbitration. With raw or ambiguous sources,
source/UID are empty in trace records, release time is `-1`, and the transport
uses `-` tokens. It does not invent an authenticated sender. Independent input
records use the separate `digital_source` field.

## Precise transport

The old `STEP` protocol remains available for compatibility. The vehicle
coordinator uses `STEP2` by default. The opt-in
[controlled-node interface](external-node-interface.md) adds STEP3 without
changing this default transport contract:

```text
STEP2 target_ns
FRAME release_ns ecu decimal_can_id payload_hex frame_uid
```

```text
OK2 target_ns
RX accepted_ns release_ns decimal_can_id payload_hex source_ecu receiver_ecu frame_uid attempt
```

A `-` payload denotes DLC zero. Header, window, field and capacity validation
happens before the native bridge submits any frame. Release times may cover
`[current_ns, target_ns]`; native events execute at their stated time, not at
the harvest boundary. The barrier follows same-time releases, bus admission
and deliveries. Each delivery is harvested once. Requests are limited to 65535
bytes and 4096 frames. Pending network activity continues across step calls.

`ReleaseSchedule` advances integer nanosecond deadlines. Every due periodic
release is submitted, even when several occur inside one CARLA step. A
nonperiodic DBC message has one startup release. Boundary releases are submitted
once, and UIDs derive from producer, CAN ID and release time. Values are held
from the CARLA snapshot at the start of the window; this model does not predict
future sensor values inside a fixed physics step.

## Vehicle boundary and causality

Network time starts at zero and maps to the captured CARLA snapshot origin.
For each window the coordinator:

1. Encodes releases using the current vehicle snapshot and commands.
2. Advances the network to the exact integer target and records actual acceptance times.
3. Advances CARLA using the controls already applied at the previous boundary.
4. Verifies the returned world frame/time and applies newly accepted controls at the reached boundary.

A delivery inside a window cannot affect the physics interval that preceded its
acceptance. Application is quantized to CARLA's fixed tick; sub-tick vehicle
actuation is not claimed. Freshness uses acceptance nanoseconds, not harvest
time. `control_apply` reports the application boundary, actual CARLA timestamp,
clock representation error and latest control acceptance times.

The nominal network clock is integer nanoseconds. CARLA's floating-point fixed
delta can accumulate representation error; frame count is checked exactly and
time checks allow that error while reporting it. Another client advancing the
world is rejected by the frame-sequence check.

## Review path and reproduction

Read in this order:

1. `src/can/CanNode.h`, `CanNode.cc`, `CanNodeRecovery.cc` — local ownership and transitions.
2. `src/apps/CanBusModule.cc`, `CanBusInputs.cc` — one loop and input boundary.
3. `CanBusNodes.cc`, `CanBusTrace.cc`, `PassiveObserver.cc` — acceptance, identity and observation.
4. `src/can/CosimProtocol.h`, `src/apps/CosimBridge.cc` — exact native release/harvest behavior.
5. Root `can_cosim.py`, `phase1_bridge.py`, `bridge_manager.py` — periodic deadlines, integer freshness and causal world advancement.

```bash
python3 tools/check_can_stages12.py
./scripts/build_omnet.sh
python3 tools/check_can_cosim.py
python3 tools/check_phase1_pipeline.py
python3 -m pytest -q tests
```

The two transport checks need local sockets and pyzmq; the production pipeline
check also uses the project's CARLA Python SDK and cantools, with an explicit
world double. Build dependencies are unchanged. Generated evidence stays in
ignored `results/` directories; selected supplied live archives are tracked.
The complete live checks below complement these checks. Braking causality,
sustained/high-utilization performance and broader repeatability remain open.

### Live CARLA check on another computer

For a more complete automated run, use the
[16-second live check](live-carla-check.md). It starts the native bridge itself,
varies commands, checks freshness fallback and records wall-clock RTF.

Use the same checkout, build OMNeT++, and install the CARLA Python SDK matching
that computer's server, plus `cantools`, `pygame` and `pyzmq`. Start CARLA with
an available map and no other client advancing its synchronous world. Run the
native bridge and Python coordinator in separate terminals from the repository
root (the native ZeroMQ endpoint is local, port 5557):

```bash
# Terminal 1
bash scripts/run_phase1_cosim.sh

# Terminal 2: replace the host/port if CARLA is remote
mkdir -p results/live-carla
python3 phase1_bridge.py --host 127.0.0.1 --port 2000 \
  --fixed-delta 0.02 --max-ticks 500 > results/live-carla/vehicle.jsonl
```

Check that the run finishes without a synchronous-boundary error, that
`control_apply` frames advance once per tick, and that acceptance timestamps
never exceed their application boundaries. Inspect `clock_error_ns` and vehicle
response, including fallback when control messages become stale. The JSONL file
also contains human-readable progress output; select JSON records when parsing.
Repeat with the representative workload and measure wall time before making
any RTF claim. The supplied run below covers the timing smoke check only.

### Historical smoke run — reviewed 2026-11-29

Evidence: `results/live-carla/vehicle.jsonl`, supplied by the user from another
computer. SHA-256:
`63146078ade12b3a23a8f9895c8bc399dc39482b1e7420b0a40b281a3d8b020c`.
The log does not identify the remote source revision or server version.

- 500 control applications at exact 20 ms network boundaries, reaching 10 s.
- Consecutive CARLA frames 180–679; reported clock error ranges from 0 to
  -224 ns relative to the captured origin.
- All seven control acceptance timestamps are present, nondecreasing, no later
  than their application boundary and within configured freshness limits.
- 310 telemetry deliveries: 10 GNSS and 100 each of IMU acceleration, gyro and
  compass. Every release precedes or equals acceptance; harvesting occurs at
  the first 20 ms boundary at or after acceptance.
- Telemetry release-to-acceptance latency ranges from 0.714002 to 2.540002 ms.
- The final progress line reports tick 500. No traceback or error text appears
  in this stdout log; process exit status and stderr were not supplied.

This supports live lockstep/timestamp integration. Controls remain constant,
including brake 1.0, so it does not establish commanded vehicle motion or a
stale-input fallback transition. Wall-clock duration is absent, so RTF cannot
be computed. The log reports only four telemetry types and seven control
acceptance times; it alone does not establish delivery of all 17 DBC messages.

### Supplied complete live runs — reviewed 2026-11-29

The selected live reports/logs were tracked in original commit `e04181b`
(now `3ebebaf` after attribution correction). Both report
base revision `a432fe3`; the rendering run additionally records the updated
runner hash corresponding to the rendering option committed with the evidence.
The production coordinator, signal mappings, DBC and manifest hashes matched
the source at that review checkpoint. Subsequent application rejection and
controller policies are checked separately below and were not live rerun. These are supplied runs, not live runs repeated during
the documentation reconciliation.

| Run | Evidence | Simulated time | Measured loop wall time | RTF |
|---|---|---|---|---|
| Without rendering | [report](../../results/live-carla-complete/report.json), [vehicle log](../../results/live-carla-complete/vehicle.jsonl), [native log](../../results/live-carla-complete/native.log) | 16 s / 800 ticks | 1.047260 s | 15.28 |
| With rendering | [report](../../results/live-carla-rendered/report.json), [vehicle log](../../results/live-carla-rendered/vehicle.jsonl), [native log](../../results/live-carla-rendered/native.log) | 16 s / 800 ticks | 3.834266 s | 4.17 |

Both use CARLA client/server 0.9.15, Town10HD_Opt, Tesla Model 3 and a 20 ms
fixed step. Independent log review confirms consecutive frames, ordered
release/acceptance/harvest timestamps, no duplicate delivery UIDs, 1,265 accepted
deliveries covering all 17 DBC messages, and a maximum clock error of 358 ns.
Each run omits 20 throttle releases and demonstrates freshness expiry followed
by resumed nonzero throttle. Native exit status is zero and the reports contain
no functional failures. Vehicle speed exceeds 1 m/s and steering changes heading
by about 13.5 degrees during the steering interval.

Limits of this evidence:

- The vehicle is already at approximately 0.011 m/s before braking starts.
  Final stopped speed therefore does not establish braking-induced deceleration.
- Seven control mappings and four actor-state telemetry types are active. The
  other transported messages use defaults, not event-driven sensor/body logic.
- The workload delivers about 79 frames/s. Passing RTF 1.0 here does not
  establish sustained or high-utilization performance, nor hardware independence.
- RTF excludes initial vehicle/server setup and final world teardown; it includes
  loop validation/logging and STOP. Rendering also updates the spectator.
- The supplied complete runs predate the optional STEP3 controlled-node
  extension and do not exercise its digital-drive/observation interface.

### Historical development verification

- Native build and strict C++17 core warning checks.
- All 90 Python tests and 38 standalone scenarios.
- Native standalone/coarse/fine equivalence, acceptance boundaries, arbitration
  and legacy transport compatibility.
- All 17 DBC producers through the production Python/native pipeline with
  20 ms and 7 ms windows and a deterministic vehicle world.
- All eight existing standalone profiles, plus run archival and manifest checks.

Those counts describe the step-5 development checkpoint. The subsequent live
runner added eight Python cases; the last recorded development suite passed
98 tests. The later application-boundary/controller-policy follow-up passes
110 Python tests, 51 standalone scenarios, strict C++17 core checks, native
transport/equivalence and the production deterministic-world pipeline. The
pipeline now also submits unknown-ID and short-payload frames through native
CAN and verifies application rejection without freshness refresh. No new live
CARLA run is claimed. See [the policy contract](controller-policies-and-application-boundary.md)
and [remaining work](../../integration/OMNET_CARLA_IMPLEMENTATION_PLAN.md).
