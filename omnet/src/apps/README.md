# OMNeT++ application modules

## Bus and node responsibilities

`CanBusModule` schedules shared-bus events, application queues and deliveries.
Each ECU owns a reusable `CanNode` from `src/can`, containing its own transmit
stream and cursor, receiver, counters, protocol activity and error recovery.
The adapter adds only frame identity for tracing and an absolute eligibility
time for suspension. No protocol object depends on OMNeT++ or CARLA.

`CanBus::resolve` combines the current drives into one dominant/recessive sample.
`CanNode::sample` interprets that sample and advances only that node's
transmit cursor or receiver. The coordinator collects outcomes before committing
arbitration, delivery and error starts. Losing arbitration switches a node to
reception without resetting the header it already sampled.

The coordinator is organized by responsibility:

- `CanBusModule.h`: adapter metadata, queues and scheduling interface.
- `../can/CanNode.h`, `.cc` and `CanNodeRecovery.cc`: reusable node activity and recovery.
- `CanBusConfig.cc`: parameter validation and node setup.
- `CanBusModule.cc`: event dispatch and shared drive/resolve/sample/commit flow.
- `CanBusInputs.cc`: bounded digital intervals and local observation input.
- `CanBusQueue.cc`: frame admission, queues, and transmission attempt selection.
- `CanBusNodes.cc`: node observations, recovery commits, success and delivery.
- `CanBusErrors.cc`: error signaling, independent recovery and retry.
- `CanMessages.h`: shared conversion between CAN frames and OMNeT++ messages.
- `CanBusTrace.cc`: trace records and passive-observer messages.

Review the code in this order:

1. `CanNode.h`: ownership, activity states and public operations.
2. `CanNode.cc`: `beginFrame`, `startTransmit`, `drivesDominant`, `sample`,
   `beginError`, `commitRecovery`. Idle/receiving/transmitting/recovering/detached activity is
   separate from error-active/error-passive/bus-off confinement.
3. `CanBusQueue.cc::beginAttempt`: select FIFO heads and start their node streams.
4. `CanBusModule.cc::resolveBit`: collect drives, resolve, sample nodes and commit.
5. `CanBusNodes.cc`: record receive/transmit success and deliver frames.
6. `CanBusErrors.cc`: begin local errors, observe recovery and schedule retries.
7. `CosimProtocol.h` and `CosimBridge.cc`: validate versioned steps, schedule exact
   releases and return timestamped accepted deliveries.

Normal traffic, error signaling and idle recovery use the same `resolveBit`
cycle. It collects each node's `drivesDominant`, resolves once, samples every node
once, then commits recovery, errors, arbitration and completion. `beginBit` checks
local `reservesBus` results before finishing an attempt or admitting queued work.
Idle sampling stops when no recovery or queued work remains.

Each receiver accepts at EOF bit 6; each transmitter completes at EOF bit 7.
Receive delivery is final even if a later sample makes the transmitter retry.
The attempt's failure flag is diagnostic; it cannot veto another node's success.
Batch decoding is an offline check and does not gate local protocol outcomes.

## Network applications

`CanLabNetwork.ned` connects four synthetic ECU applications, an
`ActuatorGateway`, the bit-level bus, and a read-only `PassiveObserver`. The
observer has one input gate and no output gate. It records resolved samples,
their simulation times, and decoded field positions in
`wire-observations.jsonl`; it does not participate in bus resolution.

Applications release frames using simulation-time timers. Specifications use
`CAN_ID,period_ns,phase_ns,DLC,payload_hex`; a zero period produces one event.
The missing-input control limits chassis releases to one per message. The
gateway records fresh brake deliveries and a stale event after 150 ms without
a new brake delivery. These records are diagnostics, not a CARLA actuator
policy.

The bus resolves simultaneous FIFO heads bit by bit. Arbitration losers retain
their frames for retry without a counter penalty. Identical same-ID frames can
complete together. Differing payloads interact through their node-owned streams,
bit mismatches and local error responses. Receive validation precedes delivery;
transmit success and completed bus intervals are recorded separately. A no-ACK control checks error reporting
and retries without any successful delivery.

The model uses ideal synchronized sampling. Each node observes its own flag,
delimiter and intermission; there is no fixed global error-recovery timeout or
blanket decoder reset. A passive receiver can recover while unaffected nodes
finish a frame. A passive transmitter can release the bus, observe independent
receiver error responses, recover, suspend and retry. An isolated passive
transmitter also obeys the missing-ACK counter exception while unaffected
receivers can accept. Delimiter and flag errors restart local signaling;
extended dominance applies further counter updates. Overload and third-bit
intermission SOF are explicit transitions. No fixed recovery horizon is imposed.
See the current contract in `omnet/docs/whole-bit-can-contract.md`.

The optional `initialCounters` parameter and `sampleFaultIn` input make focused
experiments reproducible. `sample_override` changes one node's next local
observed bit, including during recovery; it does not drive the shared bus. The normal topology leaves this
input unconnected. Run `python3 tools/check_can_stages12.py` for the current
standalone checks, including seeded bus-off participation guards.

Existing legacy driver source remains in the tree, but the active topology
does not instantiate it or connect a drive gate. The revised Phase 1 runner
uses only the passive network profiles in `omnetpp.ini`.

## Formatting and shared conversions

The C++ style is recorded in `omnet/.clang-format`: four-space indentation,
100-column lines and separate control-flow statements. Use a single blank line
between validation, decoding, state updates, output and scheduling. Keep each
guard with its return/throw, and keep declarations for one operation together.
Trace writers group run metadata, frame data, event details and counters into
separate append statements. Clang-format preserves these manually chosen
boundaries; it cannot choose logical groups itself. Generated `CanEvent_m`
files are excluded from manual formatting.

`CanMessages.h` copies frame fields once for applications, delivery and the
co-simulation boundary. `CanPayload.h` provides shared hexadecimal parsing and
rendering. A synthetic release stores a `CanFrame` directly, and its timer is
looked up in the owned timer list rather than encoding an index in a void pointer.

## Digital and vehicle boundary

`CanBusInputs` admits finite whole-bit intervals independently of application
frames. Each receiver retains its own simulator provenance through arbitration
and completion; raw/ambiguous sources remain unknown. Idle receivers recognize
SOF locally. `CanBusTrace` separates input sources, per-node sample observations
and committed protocol outcomes.

`CosimProtocol` parses `STEP2` and scheduled releases; `CosimBridge` returns exact
acceptance timestamps rather than stamping the harvest window. Root `can_cosim.py`
and `phase1_bridge.py` preserve DBC deadlines and apply controls only after CARLA
reaches the corresponding tick boundary. See
[`digital-inputs-and-timing.md`](../../docs/digital-inputs-and-timing.md) for the
five-point audit, wire grammar and validation limits.

`CanBusPolicies` parses per-node retry/ACK/reset settings and admits explicit
native reset requests only on a quiescent bus. Python separately validates
accepted frames against the application DBC before updating controls/freshness;
rejected frames retain their CAN acceptance. See
[the policy and application contract](../../docs/controller-policies-and-application-boundary.md).
