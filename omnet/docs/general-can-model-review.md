# General review of the digital CAN model

## Purpose and review boundary

Initial review: 2026-11-28; status reconciled 2026-11-29. This review follows
bus and controller responsibilities rather than a catalogue of experiment
categories. It covers the CAN core,
OMNeT++ coordinator, experiment inputs, observation, verification and CARLA
boundary. Review steps 1–5 and precise bridge timing are implemented for the
selected digital profile. The five-point audit and current validation boundary
are in [Digital inputs and timing](digital-inputs-and-timing.md). Native and
stepped execution agree. Two supplied 800-tick live CARLA runs cover the default
workload, freshness expiry/resumption and motion, with RTF 15.28 without
rendering and 4.17 with rendering. Braking causality and sustained/high-load
performance remain unverified. Historical implementation sections below retain
their original counts and limitations; the current contract supersedes them.

The present model is an ideal digital medium plus a bounded controller profile.
`CanBus::resolve` combines dominant/recessive drives. It does not model voltage,
transceiver electronics, propagation, independent clocks or sub-bit pulses.
Those remain optional scope extensions. A general whole-bit protocol model can
be improved substantially before adding any of those physical effects.

## Findings confirmed during the review

### 1. Reserved-bit receive behavior (corrected in step 1)

Before the correction, `CanReceiver.cc` and `CanCodec.cc` rejected recessive
r0, as did both passive header readers. The focused Stage 1–2 fixture used
this check as an error trigger. However, [Bosch CAN 2.0, Part B, printed page 46](https://tekeye.uk/downloads/can2spec.pdf)
distinguishes the transmitted value from accepted receive values: receivers
accept either polarity for the reserved bits.

A temporary core probe built a correctly stuffed frame with recessive r0 and
matching CRC. Both decoders rejected it as a form error; the incremental decoder
rejected wire bit 14. Step 1 now accepts both r0 values across all four readers. Frozen reference
vectors check valid CRCs for both values and reject a stale CRC. The fixture
now targets a genuine stuffing violation at wire bit 17; its timings have been
updated. This correction does not establish general CAN conformance.

### 2. Missing ACK used the shared bus instead of the transmitter sample (corrected in step 1)

Before the correction, `CanBusModule.cc::resolveBit` used a node's observed value for its transmit-bit
comparison, but later used `resolution.dominant` for the missing-ACK decision.
The ACK comparison itself could not report missing ACK: recessive sent/recessive
observed is classified as an ordinary match.

A focused standalone run used the existing sample-fault input to make only the
transmitter observe recessive at the ACK slot while the shared ACK remained
dominant. The run produced zero ACK errors and three transmit successes. The
first attempt should instead follow that transmitter's missing-ACK path.
That established the original bug. Step 1 now classifies ACK from the
transmitter's local observation, including during error-path sampling. At that
milestone the coordinator's final batch checks skipped ACK validation; subsequent
work removed batch validation from runtime delivery entirely. Regression cases cover both disagreement
directions: a locally missing ACK on a dominant wire causes error/retry; a
locally present ACK on a recessive wire permits transmit success. The original
audit run is in ignored `results/can-general-review`.

The original audit probes used unmodified production source and excluded the
ZeroMQ bridge. At step 1, corrections passed 23 standalone scenarios plus core
reference checks. Steps 2–5 and timing were subsequently implemented; the
expanded checker reached 38 scenarios at step 5 and now contains 51 including
controller policies. The sections below distinguish that
implementation history from current limitations.

## Current architecture and remaining limits

| Area | Implemented | Remaining boundary |
|---|---|---|
| Node ownership | Each node owns TX/RX progress, counters, recovery, drives and outcomes. | The adapter owns absolute timing and FIFO admission at a new SOF. |
| Shared loop and SOF | One resolve/sample/commit loop covers normal traffic, recovery and idle; idle receivers recognize SOF locally. | Pending transmitters do not join another source's already-started SOF. |
| Concurrent streams | Same-ID streams can succeed together or detect their own mismatches. | Only standard Classical CAN data frames are serialized. |
| Recovery | Local flag/delimiter errors, extended dominance, overload and intermission transitions are implemented. | Per-node retry/one-shot and explicit manual reset exist; automatic timed bus-off recovery is outside scope. |
| Completion | Receiver acceptance at EOF bit 6 and TX completion at bit 7 are independent. | An accepted retry may legitimately produce another application delivery. |
| Digital inputs | Bounded whole-bit drives and one pending local observation override per node. | The optional [controlled node](external-node-interface.md) transports these inputs through STEP3. Sub-bit timing is outside scope. |
| Observation | Every scheduled wire sample, explicit idle spans, optional local samples, independent accepted content and source provenance. | STEP3 optionally exports bounded diagnostic events/counters; it does not authenticate wire identity. |
| Frame readers | Field/CRC helpers and consecutive-bit bookkeeping are shared; independent vectors exercise the different readers. | Batch full-frame validation and incremental acceptance intentionally differ; neither establishes full controller conformance. |
| Vehicle timing | Exact release/acceptance nanoseconds, integer deadlines/freshness and causal tick-boundary application. | Actor values are held over a window; actuation is quantized to the physics tick. |
| Configuration/application | DBC layout and ownership are checked; a global bounded queue and seven control mappings are active. | Manifest declarations are not runtime policy. Native policies now configure retry/ACK/reset; Python rejects incompatible frames without updating controls/freshness. Per-node queue capacities remain absent. |
| Live evidence | Two 16-second default-workload runs pass timing, delivery, freshness and motion assertions. | Braking assertion needs a moving precondition; sustained/high-utilization performance and broader repeatability remain open. |

## Implemented core structure

```text
Application frame request              Bounded digital source
          |                                    |
   Per-node controller                         |
   - own TX cursor and RX decoder              |
   - protocol activity and recovery            |
   - independent confinement state             |
   - queue and retransmission policy           |
          | intended drive                     | drive
          +----------- digital bus resolver ---+
                              |
                    common resolved sample
                              |
             per-node digital observation port
                 (ideal identity by default)
                              |
                     controller.sample()
                              |
           node events: acceptance, error, retry, state
                              |
                    application / trace sink
```

One coordinator and one shared queue container may remain. Separate OMNeT++
modules for every controller are unnecessary. A node's activity state (sending,
receiving, flag, delimiter, intermission, suspension or idle) is separate from
its confinement state (active, passive or bus-off).

Conceptually the coordinator only needs:

1. Collect each participant's current drive.
2. Resolve the bus once.
3. Obtain each port's observed sample.
4. Collect node outcomes, then commit them.
5. Schedule the next required boundary or external event.

No step consults an experiment category. No global expected frame determines
whether a receiver's interpretation is valid. A precomputed valid transmit
stream remains an appropriate optimization when owned by its transmitter.

The digital observation port is not an electrical transceiver model. It gives
local observation faults a precise place and allows a later timing model without
rewriting protocol rules. Sub-bit clocks, analog effects and topology should
remain optional until a concrete study needs them. Idle intervals can be
compressed when that preserves every node's state and timestamps.

## Implementation sequence and current completion

1. **Complete:** correct reserved-bit receive behavior and local ACK decisions,
   replace the strict-r0 fixture trigger, and establish reference-based vectors.
2. **Complete:** introduce `CanNode` with its own transmit stream/cursor,
   receive parser, activity, confinement counters, sample override and recovery.
   Retain existing codec, queue policy and recovery primitives. The coordinator
   no longer owns a transmit `WireFrame` or cursor. Standalone traces match the
   previous implementation; node-ownership checks cover independent progress.
3. **Complete:** one normal/error/idle coordinator cycle with node-owned
   drives, reservations and independent transmit streams.
4. **Complete for the selected profile:** recovery transitions, counter context,
   overload and distinct EOF outcomes. Success and retry follow each node's
   observations, without a shared-frame validation veto.
5. **Complete for the selected whole-bit profile:** bounded independent digital
   inputs, per-node observation, continuous samples/idle spans and receiver-owned
   provenance. No additional controller policy is imposed.
6. **Implemented and live checked for the default workload:** exact
   release/acceptance nanoseconds, periodic deadlines and causal tick-boundary
   application. Native standalone, coarse/fine stepping and the production
   Python/native pipeline agree with constant source snapshots. The supplied
   complete live runs cover 800 ticks each, with/without rendering. The braking
   precondition, sustained load and broader repeatability still need evidence.

Review steps 2–4 implement the selected protocol work in roadmap Stages 3–4.
Review step 5 maps to Stage 5 and precise integration to Stage 6. These selected
capabilities are delivered; the broader validation and interface backlog is in
the [current integration plan](../../integration/OMNET_CARLA_IMPLEMENTATION_PLAN.md).

## Step 2 implementation and readability follow-up (historical)

`src/can/CanNode.h` and `.cc` contain the reusable node. The adapter keeps
application frame metadata, queues, retry ordering and OMNeT++ timestamps.
Activity is idle, receiving, transmitting, recovering or detached; confinement
remains a separate active/passive/bus-off state. Recovery completion detaches
only that node until the next admitted SOF. Arbitration loss preserves receive
progress. Node sampling consumes its own override and advances its own cursor.

After extraction, the adapter was simplified: one sampling method serves frame
and error paths; ACK eligibility and recovery context live in the node; repeated
format guards and admission scheduling share helpers. Contenders now contain
only pending-frame metadata. Message ownership uses scope guards, and redundant
request validation was removed after checking the original integer ID/DLC ranges.

Verification uses the existing 23 standalone scenarios plus focused core checks.
All 22 event trace files match the pre-change traces, including timestamps,
counters, payloads, frame identities and attempts (independent row order ignored).
The invalid-configuration scenario produces no event trace. New core checks
exercise independent cursors, one-shot local samples, arbitration-to-reception,
local error/recovery, detachment and bus-off isolation. The core also compiles
with standard C++17 without OMNeT++ headers. CARLA execution is outside this check.

This completes review step 2. It does not complete roadmap Stages 3–6 or review
step 3: global phase labels, separate coordinator paths, same-ID restrictions,
common completion and bounded error sequences remain as documented.

## Whole implementation refactor (historical step 2 follow-up)

The follow-up refactor covers the custom CAN core, OMNeT++ applications, CARLA
Python bridge, build/run entry points and supporting check/archive/analyze tools.
It retains the selected protocol behavior and does not implement review step 3.

| Area | Structure after refactoring |
|---|---|
| Digital CAN primitives | `BitRun` handles consecutive logical bits; `CanFormat` shares logical fields, payload extraction and CRC comparison. Codec serialization builds one logical stream. Receiver status derives from its phase. |
| Adapter boundary | `CanPayload` shares hex conversion; `CanMessages` shares OMNeT++ frame conversion. Synthetic releases store a `CanFrame` and use an owned timer lookup. |
| Bus coordinator | `CanBusConfig`, `CanBusModule`, `CanBusQueue`, `CanBusNodes`, `CanBusErrors` and `CanBusTrace` separate setup, samples, admission, delivery, recovery and output. |
| Co-simulation | `CosimBridge` separates request parsing, frame submission, barrier replies and delivery recording. The STEP wire format and harvest semantics stay the same. |
| Vehicle bridge | `can_vehicle_signals.py` supplies one mapping for command encode/decode/expiry and shared value bounds. `phase1_bridge.py` separates due releases, delivery processing and stepping; `bridge_manager.py` retains CARLA/UI lifecycle. |
| Tools | Shell runners share environment activation. The checker has named scenario groups. The analyzer separates one-event counter checks from trace continuity. Archiving uses the actual current source/test paths. |

Verification after refactoring:

- All 23 standalone scenarios pass; all 22 event trace files match the prior
  implementation including timestamps, counters, payloads and attempt identity.
- A separate before/after probe compares 256 generated frames across DLC 0–8,
  every single-bit mutation, every truncation and an extra-tail case. Serialized
  metadata, batch outcomes, incremental outcomes and both observer outputs match.
- Python 3.9 comparisons cover all 17 DBC messages, 60 step exchanges, control
  expiry and the same 22 analyzer traces. No CARLA server is needed for these
  deterministic checks; they do not establish full CARLA runtime agreement.
- The complete native build (using temporary ZeroMQ development files and the
  installed runtime library), all configured runner profiles, analyzer, archiver,
  manifest freshness and shell syntax checks pass. `NoAckPassiveLimit` retains
  its expected explicit unsupported-case failure. Installer validation is syntax
  only; it is not reinstalled as part of refactoring.
- A real localhost ZeroMQ exchange verifies an early barrier, two arbitrating
  frame deliveries, one-time harvest and STOP/BYE through the co-simulation runner.
- The existing Python suite passes 65 tests. Its preexisting exact comparison of
  `1.1 - 1.0` against `0.1` was reproduced from HEAD and corrected to use
  `pytest.approx`; surveillance production behavior was not changed.

Generated evidence, temporary verification programs and downloaded build files
remain outside source control. Full CARLA execution and the later roadmap
capabilities are still separate work.

## Validation based on model properties

Preserve the existing healthy traffic and queue regressions. Add checks for
properties of the simulated system:

- Permuting participant order leaves bus resolution and node outcomes unchanged.
- Each node's decisions follow its own observations, including ACK.
- A node's drive change after detection first affects the next applicable bit.
- Arbitration loss preserves the pending frame and does not itself change counters.
- A receiver accepts a given attempt at most once; a separate retry is separately identifiable.
- A passive receiver's unobservable signaling does not itself abort other nodes.
- Bus-off blocks all bus drives, acknowledgements and new transmissions.
- Protocol progress does not depend on which transmitter appears first in a container.
- Continuous standalone execution and stepped execution agree on the same inputs.
- Independent reference vectors include ordinary, unusual-but-accepted, malformed
  and recovery sequences. Passing self-generated serializer/decoder pairs alone
  is insufficient evidence of protocol accuracy.

The two confirmed discrepancies above demonstrate why these properties and
reference vectors are needed alongside the focused Stage 1–2 scenarios.

## Shared simulation loop (step 3, historical baseline)

Only admission (`StartBus`), boundary scheduling (`BeginBit`) and sampling
(`ResolveBit`) remain as self-events. `resolveBit` collects each node's drive,
resolves the bus once, samples all nodes once, and commits the observations.
There is no separate normal, error or idle sampling loop. Recovery counter and
activity updates are deferred until all samples are collected.

`CanNode::drivesDominant` handles transmission, local ACK eligibility, error
flags and idle. `reservesBus` keeps active transmissions and required recovery
sequences on the bus. A passive receiver's recovery does not reserve the bus
against unaffected traffic. Each transmitter emits its own completion event;
its serialized intermission still reserves the bus before further admission.
Attempt metadata and trace labels stay in the adapter.

The frozen protocol profile is preserved: seventh-EOF acceptance for both roles,
explicit rejection of differing simultaneous same-ID data and unsupported error
sequences, and coordinator admission of a new SOF. This change completes the
shared-loop replacement, not the remaining protocol extensions or Stages 3–6.

Verification: the existing 23 standalone scenarios pass, and their event and
observer traces match the saved pre-change traces (independent row order and
run metadata ignored). Core checks additionally cover local ACK drive, deferred
transmit/recovery commits, local bus reservations and completion. The native
build and strict C++17 warnings check pass. The localhost ZeroMQ check passes
STEP boundaries, arbitration/payload ordering, one-time delivery harvest and STOP.

## Step 4 — recovery transitions and independent completion (historical record)

Implemented on 2026-11-29 in `CanErrorRecovery`, `CanNode`, `CanReceiver` and the
shared coordinator. The [current contract](whole-bit-can-contract.md) supersedes
the narrower unsupported-sequence list in the historical sections above.

- Recovery returns explicit observations. Commit handles role-specific counter
  updates, flag restarts, overload, local SOF reception and immediate bus-off.
- The coordinator no longer imposes a recovery convergence deadline, rejects
  differing same-ID payloads, or requires all nodes to fail together.
- Receiver acceptance and transmitter completion are independent. Accepted
  payloads persist through a later failed transmit attempt and retransmission.
- Batch decoding remains available for offline checks; it does not decide
  application delivery or transmit success.

The checker retains its Stage 1–2 filename and now covers this follow-up too.
It checks healthy timing, late EOF failure and accepted retries, passive missing
ACK with accepting receivers, concurrent streams, recovery restarts, overload,
and bus-off during recovery. Core checks cover the counter exceptions and each
new recovery event. Observation and precise CARLA timestamp work remain steps
5–6. The admission, formats and physical assumptions stay explicit in the contract.

Step 4 verification: all 31 standalone scenarios and embedded core checks pass.
The native OMNeT++ build and strict C++17 warning check pass. A real localhost
ZeroMQ run checks the barrier immediately before receiver acceptance, delivery
at EOF bit 6, no duplicate delivery at the transmitter's EOF bit 7, one-time
harvest and clean STOP. These checks exercise the bridge without running CARLA.

## Step 5 and timing — five-point audit and refactor

The [implementation record](digital-inputs-and-timing.md) defines input bounds,
observation coverage, provenance and `STEP2`. It also maps all five review points
to their connections and checks. `CanBusInputs.cc` separates input handling from
the shared loop; `CanNodeRecovery.cc` separates recovery from ordinary sampling.
`SimulationName` shares identifier validation, `CosimProtocol` provides native
request parsing, and root `can_cosim.py` owns integer schedules and transport.
The vehicle manager now retains integer acceptance times for freshness. The
archiver includes the Python coordinator and the complete validation sources.

No completed receiver outcome depends on a global expected frame or assumed
winner. Registered transmitters can all lose to an independent digital source.
Ambiguous or raw sources retain explicit unknown provenance. Idle sampling and
all recovery samples are observable; quiescent intervals are represented as spans.

The subsequent supplied complete CARLA runs validate default-workload timing,
freshness and motion, with measured RTF above 1.0 on that host. They do not
establish braking-induced stopping, worst-case load or general real-time
guarantees. See the [current evidence](digital-inputs-and-timing.md#supplied-complete-live-runs--reviewed-2026-11-29).
