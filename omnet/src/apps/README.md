# OMNeT++ application modules

## Bus and node responsibilities

`CanBusModule` is the OMNeT++ coordinator. It schedules shared-bus events and
stores a separate node containing a `CanController`, `CanReceiver`, and
`CanErrorRecovery` for each
configured ECU. All configured nodes sample the bus independently of whether an
application is connected to their receive output.
The physical bus is represented by `CanBus::resolve`: it combines drives into
one dominant or recessive sample. Each controller and receiver interprets that
sample using its own state. They are C++ objects owned by the coordinator, not
separate OMNeT++ modules.

The coordinator is organized by responsibility:

- `CanBusModule.h`: shared data and the interface between responsibilities.
- `CanBusModule.cc`: initialization, event dispatch, and shared bit resolution.
- `CanBusQueue.cc`: frame admission, queues, and transmission attempt selection.
- `CanBusNodes.cc`: node reception, ACK eligibility, success, and error outcomes.
- `CanBusTrace.cc`: trace records and passive-observer messages.

Start with `handleMessage()` and follow `beginAttempt()`, `beginBit()`, and
`resolveBit()`. The latter resolves the bus once, then passes that sample to
the node-specific logic. Error handling retains the limitations described below.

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
proceed together; differing same-ID payloads are rejected as unsupported.
Receiver validation precedes delivery at EOF, and the trace records the full
resolved frame, including intermission. A no-ACK control checks error reporting
and retries without any successful delivery.

The model uses ideal synchronized sampling. Each node observes its own flag,
delimiter and intermission; there is no fixed global error-recovery timeout or
blanket decoder reset. A passive receiver can recover while unaffected nodes
finish a frame. A passive transmitter can release the bus, observe independent
receiver error responses, recover, suspend and retry. An isolated passive
transmitter also obeys the missing-ACK counter exception. Unsupported delimiter
violations, completion-boundary interactions and broader error combinations
stop explicitly. See the frozen contract in `omnet/docs/whole-bit-can-contract.md`.

The optional `initialCounters` parameter and `sampleFaultIn` input make focused
experiments reproducible. `sample_override` changes one node's next local
observed bit; it does not drive the shared bus. The normal topology leaves this
input unconnected. Run `python3 tools/check_can_stages12.py` for the current
standalone checks, including seeded bus-off participation guards.

Existing legacy driver source remains in the tree, but the active topology
does not instantiate it or connect a drive gate. The revised Phase 1 runner
uses only the passive network profiles in `omnetpp.ini`.
