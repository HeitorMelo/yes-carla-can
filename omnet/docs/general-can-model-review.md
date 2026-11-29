# General review of the digital CAN model

## Purpose and review boundary

Review date: 2026-11-28. This review follows the bus and controller responsibilities
rather than a catalogue of experiment categories. It covers the CAN core,
OMNeT++ coordinator, experiment inputs, observation, verification and CARLA
boundary. Review steps 1–2 and the shared-loop portion of step 3 are implemented below.
The remaining architecture changes are proposals and do not expand the selected Stage 1–2 protocol profile.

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
transmitter's local observation, including during error-path sampling. The
coordinator's final batch format checks skip ACK validation because the node
already made that decision. Regression cases cover both disagreement
directions: a locally missing ACK on a dominant wire causes error/retry; a
locally present ACK on a recessive wire permits transmit success. The original
audit run is in ignored `results/can-general-review`.

The original audit probes used unmodified production source and excluded the
ZeroMQ bridge. The authorized step 1 follow-up now corrects these two findings
and passes 23 standalone scenarios plus core reference checks. Review step 2
below also introduces reusable node ownership. The remaining parts of step 3 and steps 4–6 remain proposals.

## Architectural limitations

| Priority | Current implementation | General limitation | Change to make |
|---|---|---|---|
| Step 3, partial | Nodes own their streams, drive decisions, bus reservations and completion observations. One loop samples all activities. `active` labels traces; `failed` retains bounded attempt validation. | Distinct receiver/transmitter EOF outcomes and broader simultaneous error cases remain unsupported. | Extend local protocol transitions within an explicit updated contract. |
| Complete | Normal reception, recovery and idle share `resolveBit`. Each node chooses its drive and samples once. `reservesBus` controls attempt completion without requiring all nodes to detect an error. | Selected recovery sequences remain bounded by the current contract. | Shared-loop replacement complete; extend protocol rules separately. |
| First | `validateSameIdContenders` rejects differing same-ID frames before their bits reach the bus. | A protocol interaction is rejected using application metadata. Different bitstream lengths still cannot safely share the coordinator's common phase and completion paths. | Let independently advancing transmitters interact through their actual drives. Controllers determine arbitration loss, bit mismatch and resulting signaling. |
| First | `beginAttempt` resets eligible receivers; normal bit scheduling ends at the serialized frame length. | Frame starts, idle eligibility and resynchronization depend partly on coordinator knowledge. | Nodes recognize SOF and bus availability from their protocol states and samples; the coordinator only schedules time and external releases. |
| Next | `CanErrorRecovery` stops on delimiter/intermission violations and extended overlap. `beginNodeError` refuses another error while recovery is latched. | Further protocol error events terminate the simulation rather than being represented as transitions. | Add the selected standard recovery, overload and confinement transitions with explicit observed counter context. Retain failure for truly unmodeled capabilities and invalid configuration. |
| Next | Both receivers and transmitters complete on the seventh EOF sample; delivery is checked against a globally decoded frame. | Receiver acceptance, transmitter success and subsequent retry cannot always differ. | Make those separate node events. A later transmitter failure must not retract an already recorded receiver acceptance. Keep batch decoding for offline checks. |
| Next | Frame requests must pass `CanFrame::validate`; bit inputs and local observation overrides are restricted to normal-frame windows. | Inputs cannot describe general digital activity outside the serializer's accepted frames or during recovery. | Keep validated application frame requests, and add a separate bounded digital driver interface usable during normal traffic, errors and idle. The protocol controller applies CAN rules; the bus input mechanism does not silently normalize supplied streams. |
| Next | `CanNode` now owns and consumes local overrides in its shared frame-sampling method; recovery sampling still receives the common bus value. | The distinction between a bus drive and a local receive fault is not uniform. | Add a small digital port boundary: intended drive -> shared resolution -> optional local observation transformation -> controller sample. Default is the same ideal sample for all nodes. |
| Next | `CanReceiver` and batch decoding now share `CanFormat` field/CRC helpers and `BitRun` bookkeeping; acceptance and signaling phases remain separate. | Phase-specific behavior can still diverge. | Keep independent vectors for both paths; add controller policies only for documented differences. |
| Next | The passive observer receives normal frame samples, not every error/idle interval. Trace payloads and identities default to one active transmission record. | Signal history and node conclusions are incomplete or tied to a single source frame. | Emit bus observations independently of frame metadata, then separate per-node observations, detection, accepted content and transmit outcomes. Preserve source UIDs only as simulator bookkeeping. |
| Later integration | `CosimBridge` returns ID/payload only; Python stamps delivery with the harvest window and rounds periodic release to step boundaries. | Vehicle applications cannot yet use precise network delivery timing. | Carry original network timestamps and preserve release/boundary semantics when completing the CARLA integration. |

## Proposed core structure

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

## Recommended implementation sequence

1. **Complete:** correct reserved-bit receive behavior and local ACK decisions,
   replace the strict-r0 fixture trigger, and establish reference-based vectors.
2. **Complete:** introduce `CanNode` with its own transmit stream/cursor,
   receive parser, activity, confinement counters, sample override and recovery.
   Retain existing codec, queue policy and recovery primitives. The coordinator
   no longer owns a transmit `WireFrame` or cursor. Standalone traces match the
   previous implementation; node-ownership checks cover independent progress.
3. **Shared loop complete; protocol extensions pending:** normal/error/idle
   sampling uses one coordinator cycle. Nodes choose ACK and error drives,
   report bus reservations and emit local completion observations. Broader
   concurrent streams and distinct EOF outcomes remain future work.
4. Extend protocol transitions for repeated errors, delimiter/intermission
   conditions and selected confinement rules. Counter changes must arise from
   observations and role, rather than a global failure label.
5. Generalize bounded digital inputs, observation and trace identities. Add
   documented controller policies only where the study requires differences.
6. Complete exact timestamps and step equivalence at the CARLA boundary.

Steps 2–4 reorganize and complete the remaining protocol work represented by
Stages 3–4; they should replace category-specific patches. Continuous trace
coverage still relates to Stage 5, and CARLA agreement to Stage 6. This review
is a proposed direction, not an assertion that those stages have been delivered.

## Step 2 implementation and readability follow-up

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

## Whole implementation refactor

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

## Shared simulation loop (step 3, requested structural change)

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
