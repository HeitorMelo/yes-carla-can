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

## Current implementation — reconciled 2026-11-29

- `CanCodec` serializes frames, including CRC and stuffing; `CanBus` resolves
  simultaneous dominant and recessive drives at an ideal sample point.
- Each `CanNode` owns transmit progress, reception, counters and recovery.
  `CanBusModule` schedules one shared sample loop, queue admission and commits.
- The active standalone topology has synthetic ECUs and a passive observer.
  CARLA uses the same engine through STEP2 and exact scheduled releases.
- Recovery includes local active/passive continuation, delimiter restarts,
  extended dominance, overload and independent concurrent same-ID streams.
  The contract defines the selected subset, not full protocol conformance.
- Receivers accept at EOF bit 6; transmitters finish at bit 7. An accepted copy
  survives later transmitter failure and can be followed by an accepted retry.
- The passive observer covers every scheduled sample and explicit quiescent
  idle spans. Optional traces distinguish each node's local observation.
- Native bounded inputs are available through the opt-in
  [controlled-node STEP3 interface](external-node-interface.md), including
  diagnostic observations. The default live path remains STEP2.
- Supplied 800-tick live runs cover delivery, freshness expiry/resumption,
  motion and default-workload performance, with and without rendering. Their
  scope and braking limitation are in the [evidence record](digital-inputs-and-timing.md#supplied-complete-live-runs--reviewed-2026-11-29).
- [Earlier source-branch results](phase1-progress.md) are historical. Seeded
  bus-off/threshold checks do not demonstrate a full escalation from zero.

The [integration plan](../../integration/OMNET_CARLA_IMPLEMENTATION_PLAN.md)
is the current status index and follow-up backlog. Required capabilities below
describe acceptance criteria; the stage table distinguishes implementation
from the evidence available for it.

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
   Document per-node retry/one-shot, ACK/no-ACK and disabled/manual reset
   policies. Automatic timed bus-off recovery is not implemented; explicit manual
   reinitialization is a separate operation on a quiescent bus.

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
   ordering. STEP2 and integer DBC deadlines implement this; timestamp rounding
   to harvest windows is a superseded prototype limitation.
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
| 6 — implemented and live checked for the default workload | Exact release/acceptance transport, integer freshness and causal tick-boundary application. | Native standalone/stepped equality, all 17 messages, and two supplied 800-tick CARLA runs. Freshness expiry/resumption and motion checks pass; measured RTF is 15.28 without rendering and 4.17 with rendering. Braking causality and sustained/high-utilization performance remain unverified. |

Stage 1–2 evidence and its reproduction command are in the
[completion record](stages-1-2-node-bus-plan.md). Acceptance evidence for
Stages 3–5 is recorded in the checker and the [five-point audit](digital-inputs-and-timing.md).
Stage 6 implementation is checked with a deterministic world and real native
transport. The supplied complete live runs extend that evidence to the default
vehicle workload; they do not establish every broader integration requirement.
The current assumptions and remaining admission/physical limitations are
explicit in [the contract](whole-bit-can-contract.md).
