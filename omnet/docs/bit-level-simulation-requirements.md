# Bit-level CAN simulation requirements

## Goal and scope

Extend the existing custom OMNeT++ model so that it can reproduce and observe
the behavior of Classical CAN controllers when frames and bus signals do not
follow the normal path. The first target is a reproducible digital simulation
of standard 11-bit data frames. It is not a model of CAN_H/CAN_L voltages,
transceiver circuitry, propagation, or complete ISO 11898 conformance.

This document describes simulation capabilities and their acceptance criteria.
It does not prescribe scenarios that actively manipulate a real or simulated
network. Implement and validate the core independently of CARLA first.
The selected whole-bit behavior and policies are defined in the
[protocol contract](whole-bit-can-contract.md).
The joint implementation plan for Stages 1 and 2 is in
[the node and bus plan](stages-1-2-node-bus-plan.md).

## Current starting point

- `CanCodec` serializes frames, including CRC and stuffing; `CanBus` resolves
  simultaneous dominant and recessive drives at an ideal sample point.
- `CanBusModule` owns per-ECU controller and receiver objects, schedules bit
  events, handles arbitration, and connects several error, retry, and counter
  paths. `CanController` implements state and counter rules.
- The active standalone topology has synthetic ECUs and a passive observer.
  The CARLA prototype uses the same bus engine through a separate bridge.
- Stages 1–2 now support per-node recovery, passive receiver-local errors,
  a passive-transmitter failure with receiver responses, and ordinary flag
  superposition. The frozen contract lists the bounded supported sequences.
  Broader error interactions and differing concurrent same-ID frames remain
  explicitly unsupported.
- Receiver and transmitter completion cannot yet be assumed to occur at
  distinct protocol-defined EOF positions: the current receiver completes
  after all seven EOF bits. Validate the applicable rule and correct the model.
- The passive observer receives selected frame samples, not a continuous
  record of every bus state. The fixed-duration synchronized sampling model
  cannot represent arbitrary sub-bit pulses or independent node bit timing.
- Earlier controller fixtures and standalone runs are historical evidence;
  they do not demonstrate end-to-end bus-off or validate the CARLA bridge.
  See [Phase 1 progress](phase1-progress.md).

## Required capabilities

### 1. Shared bus and signal timing

1. Preserve dominant-wins digital resolution and define the order of drive,
   resolution, sampling, and state transitions for every simulated event.
2. Support simultaneous transmitters, including common arbitration and
   subsequent differing frame content, with explicit per-node observations.
   Retain a clear unsupported result for combinations not yet implemented.
3. Represent externally supplied, bounded digital signal disturbances as
   simulation inputs. Define their time resolution and interactions with the
   normal bus without making assumptions about electrical waveforms.
4. Use whole-bit, synchronized behavior. Sub-bit transitions, individual node
   sample points, variable pulse widths, and independent node bit timing are
   outside the current plan and must not be claimed as supported.

### 2. Per-controller protocol progress

1. Track each controller's transmission, reception, error signaling, recovery,
   and eligibility independently. A receiver that rejects a frame must not
   force an unaffected receiver to reject it without a modeled reason.
2. Define ACK eligibility, receiver resynchronization, and re-entry to normal
   traffic after an error, including when only passive signaling occurs.
3. Account for arbitration loss separately from errors. Preserve frame identity
   across attempts, and retain independent attempt and delivery records.
4. Distinguish receiver acceptance from transmitter completion at the positions
   required by the selected protocol reference. Preserve an already accepted
   delivery if later events make the transmitter's outcome different.

### 3. Error handling and confinement

1. Model the supported detection rules and their consequences for each affected
   transmitter and receiver: unsuccessful frames, error signaling, recovery,
   retransmission policy, and per-node state changes.
2. Complete passive-only error continuation. Support the case where a passive
   receiver's local error does not necessarily stop unaffected nodes, and define
   the separate behavior when the transmitter detects an error.
3. Specify and implement the supported active/passive flag combinations,
   delimiter, intermission, suspension, and flag overlap. Explicitly reject
   any sequence outside the implemented subset rather than treating a fixed
   recovery delay as universally correct.
4. Connect actual error context to TEC/REC changes, including applicable
   exceptions. Preserve the distinction between missing ACK and other errors;
   repeated missing ACK alone must not be assumed to cause bus-off.
5. Enforce error-active, error-passive, and bus-off participation rules at all
   relevant paths, including queued and new transmissions, ACK, and signaling.
   Declare the bus-off recovery and retransmission policies in configuration.

### 4. Observation and results

1. Provide a read-only timeline for resolved signal changes and samples during
   frames, idle periods, error signaling, and recovery, at the resolution the
   model actually supports. Report gaps and unsupported timing explicitly.
2. Record per-node detection, frame acceptance, transmitter outcome, attempts,
   counter changes, state transitions, retry eligibility, and bus-off blocking.
   Preserve exact simulation timestamps and frame/attempt identities.
3. Observer enablement must not change the protocol outcome. Provide concise
   summaries separately from optional detailed traces to bound runtime costs.

### 5. CARLA integration

1. Preserve network state, per-node outcomes, and in-flight frames across step
   boundaries. Deliver only frames accepted by the configured endpoint.
2. Return exact simulated delivery timestamps and document step-boundary event
   ordering. Current coordinator-window timestamps and periodic-release
   rounding are prototype limitations, not the intended final timing contract.
3. Define the actuator's freshness and fallback policy separately from CAN
   controller state. Measure end-to-end performance with representative traffic
   before making real-time claims.

## Implementation order and acceptance criteria

| Stage | Work | Acceptance evidence |
|---|---|---|
| 1 — complete for selected profile | Define event ordering, node outcomes, input contract, and supported error sequences. | Frozen whole-bit contract, referenced transition rules and explicit unsupported cases. |
| 2 — complete for selected profile | Extend per-node reception and error recovery, including passive-only continuation. | Reproducible receiver-local and passive-transmitter cases, independent recovery, retries, ordering and participation checks. |
| 3 — selected profile implemented | Local recovery restarts, overload, extended dominance, confinement context and concurrent streams. | Focused traces establish counter updates, retry identity, recovery bus-off and independent node outcomes; see the current whole-bit contract. |
| 4 — selected profile complete | Receiver acceptance at EOF bit 6 and transmitter success at bit 7. | Healthy timing and late-EOF cases preserve accepted deliveries across a failed transmit attempt and retry. |
| 5 — selected profile complete | Bounded whole-bit inputs, per-node observations and passive coverage of samples plus explicit idle spans. | Raw input, independent arbitration, observer-on/off and recovery timeline checks; standalone/coarse/fine observation equality. |
| 6 — implemented; live timing smoke check passed | Exact release/acceptance transport, integer freshness and causal tick-boundary application. | Native standalone/stepped equality and all 17 DBC producers through the deterministic production pipeline; supplied live CARLA log covers 500 ticks. Dynamic response, fallback transitions and performance remain unverified. |

Stage 1–2 evidence and its reproduction command are in the
[completion record](stages-1-2-node-bus-plan.md). Acceptance evidence for
Stages 3–5 is recorded in the checker and the [five-point audit](digital-inputs-and-timing.md).
Stage 6 implementation is checked with a deterministic world and real native
transport. The supplied live CARLA log also passes the timing smoke check;
dynamic response, fallback transitions and performance remain unverified.
The current assumptions and remaining admission/physical limitations are
explicit in [the contract](whole-bit-can-contract.md).
