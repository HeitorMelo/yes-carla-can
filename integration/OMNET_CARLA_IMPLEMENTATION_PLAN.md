# CAN simulation and CARLA integration: implementation plan and status

## Status — reconciled 2026-11-29

This is the current status index for the custom bit-event backend. It replaces
superseded prototype protocol, timing and file-layout proposals in the initial
plan. The original delivery split remains:

1. **Standalone network:** a synthetic multi-ECU CAN network and a passive
   observer, runnable without a CARLA server or external traffic producer.
2. **CARLA integration:** the same CAN engine connected to timestamped vehicle
   inputs and accepted command deliveries through a causal lockstep coordinator.

The selected standalone profile and precise integration are implemented.
Native checks and two supplied live CARLA runs establish the bounded results
below. This does not complete every broader experiment, lifecycle requirement,
configuration policy or physical behavior contemplated by the initial plan.
This plan describes simulation capabilities and validation, not active scenario
implementations. Keep the observer read-only.

### Where to read the current truth

| Document | Responsibility |
|---|---|
| [Whole-bit contract](../omnet/docs/whole-bit-can-contract.md) | Implemented protocol rules, event order, inputs and explicit limits. |
| [Capability roadmap](../omnet/docs/bit-level-simulation-requirements.md) | Six capability stages and their acceptance boundary. These are not six delivery phases. |
| [Digital boundary and timing](../omnet/docs/digital-inputs-and-timing.md) | Five-point implementation audit, STEP2 grammar and current validation evidence. |
| [Controlled node](../omnet/docs/external-node-interface.md) | Optional native participant, Python control hooks and bounded STEP3 interface. |
| [Live runner](../omnet/docs/live-carla-check.md) | Reproduction commands, functional checks and RTF measurement scope. |
| [Stage 1–2 record](../omnet/docs/stages-1-2-node-bus-plan.md) | Historical closure of the original node/bus milestone, followed by current status. |
| [General model review](../omnet/docs/general-can-model-review.md) | Review steps 1–5 plus timing, implementation history and architectural limits. |
| [Historical Phase 1 results](../omnet/docs/phase1-progress.md) | Earlier source-branch evidence; not the current feature matrix. |

## Selected model

Use one ideal shared bus, Classical CAN standard 11-bit data frames, DLC 0–8,
and 500 kbit/s by default. Controllers own their transmit progress, receiver,
TEC/REC and error recovery. One shared drive/resolve/sample/commit loop serves
normal traffic, recovery and sampled idle. Quiescent idle is explicitly logged
as spans. The receiver accepts at EOF bit 6; the transmitter finishes at bit 7.

Implemented recovery includes active/passive signaling, delimiter restarts,
extended dominance, overload, intermission and passive transmit suspension.
Automatic retransmission and ACK participation are configurable per controller.
Bus-off reset defaults to disabled; optional manual reinitialization waits for
a quiescent bus. Automatic timed bus-off recovery remains outside this profile.
The supported sequences and exceptions are in the contract. Do not infer full
ISO 11898 conformance from this functional subset.

Sub-bit pulses, independent sample clocks, variable bit widths, electrical
transceivers, voltage, propagation, CAN FD, remote and extended frames are
outside the selected profile. Timing and electrical extensions are optional
and not planned here.

## Current architecture and configuration

```text
Standalone: synthetic ECU releases -> per-ECU FIFO heads -> CanNode objects
Live: CARLA snapshot/commands -> Python release schedule -> STEP2 -> same nodes

Node drives + connected digital inputs -> shared resolver -> local samples
   -> independent recovery / TX outcomes / accepted RX
   -> passive observations and traces
   -> actuator delivery -> Python freshness -> CARLA boundary application
```

- Powertrain, Chassis, ADAS and Body are application roles; ActuatorGateway is
  a fifth controller and the live receive endpoint. These are project roles,
  not a reconstruction of a vehicle's hardware.
- DBC ownership identifies producers; it is not authenticated wire identity.
  Raw or ambiguous receive sources retain unknown simulator provenance.
- `data/carla_multi_ecu.dbc` and the exported manifest supply validated message
  ownership, layout and periods to Python. Native standalone traffic remains
  configured in NED. C++ does not load the manifest as a runtime configuration.
- The bus enforces one global bounded queue with per-ECU FIFO ordering. Manifest
  per-node capacities and ACK settings are not loaded as runtime policy. Native
  `controllerPolicies` now configures retry, ACK participation and manual reset
  independently; a global ACK-disable switch still takes precedence. Per-node
  queue capacities remain unimplemented.
- Seven control signals affect CARLA. Four telemetry message types derive from
  actor state. Other message types use default values; transported messages do
  not imply event-driven sensors, doors, lights or autopilot are implemented.
- The default live path uses STEP2. An opt-in `ExternalCanNode` connects the
  existing admission handlers to Python through STEP3, including bounded
  diagnostic observations. It has its own registered controller; it does not
  change the passive observer or the selected protocol subset.

## Implemented integration contract

| Area | Actual implementation |
|---|---|
| Transport | One authoritative ZeroMQ REQ/REP path. Default STEP2 and OK2/RX; opt-in STEP3 adds timed inputs, command results, bounded observations and ERR3 request errors. Legacy STEP retained; no session handshake or reconnect protocol. |
| Releases | Python owns the live integer-nanosecond DBC deadlines and sends exact release times. Standalone synthetic apps own their native timers. There is no duplicate live release producer. |
| Nonperiodic messages | One startup release in the current Python scheduler; callback/on-change production remains separate work. |
| Payload sampling | Values held from the CARLA snapshot/commands at the start of each window; no prediction of intra-window sensor values. |
| Boundary convention | Requests allow releases in [current, target]. Same-time releases, admission and deliveries precede the target barrier. Scheduler state prevents resubmitting a boundary release. This supersedes the original half-open proposal. |
| Delivery | Exact release/acceptance nanoseconds, receiver, source provenance, UID and attempt. In-flight frames survive steps; harvested deliveries are returned once. |
| Vehicle causality | Advance the network, tick CARLA using the prior boundary's applied control, then apply newly accepted controls at the reached boundary. No sub-tick vehicle actuation. |
| Freshness | Hold the last accepted value while fresh; after more than max(two DBC periods, one tick), use the mapped per-signal fallback. This supersedes the initial hold-last-only proposal. It is not a certified vehicle safety policy. |
| Lifecycle | Native request waiting is inside the bridge's barrier handler. Python has socket timeouts and STOP/teardown. The live runner owns its native child and records failures; server-side peer-loss recovery remains absent. |

## Completion and evidence

| Area | Status and evidence |
|---|---|
| Capability stages 1–2 | Original contract/node ownership milestone complete; historical baseline had 23 scenarios. |
| Stages 3–5 | Selected recovery, independent EOF completion, digital inputs and observation implemented. Expanded checker records 51 scenarios plus embedded core checks, including controller policies. Seeded threshold cases are not full escalation from zero counters. |
| Stage 6 | Exact transport and causal integration implemented. Native standalone/coarse/fine comparisons and the production Python/native pipeline cover release/acceptance boundaries and all 17 DBC messages. |
| Python checks | 138 passing Python tests including the controlled-node interface; native transport and deterministic pipeline checks also pass, including CAN-accepted unexpected-frame rejection. |
| Live CARLA | Two supplied runs: CARLA client/server 0.9.15, Town10HD_Opt, Tesla Model 3, 800 ticks at 20 ms per run. All 17 messages delivered, freshness expiry/resumption and motion observed; native exit 0. |
| Performance | 16 simulated seconds in 1.047 s without rendering (RTF 15.28) and 3.834 s with rendering (RTF 4.17), on the supplied host and default DBC workload. Maximum reported clock error 358 ns. |

Live reports/logs were originally committed in `e04181b` (now `3ebebaf` after
attribution correction). Their recorded base revision is `a432fe3` (now
`12bbf1f`). The rendering run records the additional runner change by source
hash. These live reports predate the application-boundary and policy follow-up;
that follow-up is checked natively and with a deterministic world, not a new
live server run. See the [evidence record](../omnet/docs/digital-inputs-and-timing.md#supplied-complete-live-runs--reviewed-2026-11-29)
for file links and limitations. The earlier 500-tick log is historical smoke
evidence and is superseded for current live coverage by the complete runs.

## Remaining work, separate from completed core stages

These are follow-up items, not claims that the earlier milestones are unfinished.
The application-boundary and selected policy follow-ups are now implemented;
see the [policy and acceptance contract](../omnet/docs/controller-policies-and-application-boundary.md).
The remaining rows retain their separate scope.

| Priority | Work | Acceptance boundary |
|---|---|---|
| Complete | Robust application receive handling | Unknown IDs, length/decode/range failures and invalid control mappings produce application rejection records without changing control freshness or terminating the batch. |
| Complete for selected inputs | Generic input and observation boundary | Optional native participant plus Python hooks carry bounded frames, whole-bit drives, local instrumentation and own-controller reset over STEP3. No scenario logic or separate process service; generic file replay remains separate. |
| 3 | Configuration alignment | Enforce or remove descriptive manifest queue/ACK/timeout policies; validate actual runtime settings. Keep per-ECU queue ordering distinct from per-ECU capacity. |
| Complete for selected policies | Controller policies | Per-node retry/one-shot, ACK/no-ACK and disabled/manual reset are implemented. One-shot also drops arbitration losers. Manual reset is explicit reinitialization, not automatic timed bus-off recovery. |
| 5 | Broader protocol evidence | Validate sustained/repeated inputs from initially healthy counters and distinguish shared-wire inputs from local observation fixtures. |
| 6 | Stronger vehicle/performance evidence | Require meaningful speed before braking, record obstruction/collision context, and measure sustained/high-utilization RTF and repeated-run trajectory tolerances. Account for steering quantization. |
| Separate scope | Event-driven applications and lifecycle features | Sensor callbacks, on-change body messages, configurable scenario/seed archives, peer-loss recovery and protocol handshakes are not supplied by transporting the current 17 messages. |

The supplied vehicle was nearly stopped before its braking phase; its final
speed check does not establish braking-induced deceleration. The approximately
79 delivered frames/s also do not establish performance at bus saturation.

## Actual review paths and execution

```text
omnet/src/can/                 independent protocol core
omnet/src/apps/               coordinator, apps, observer, CosimBridge
omnet/ned/canlab/              standalone and live topologies
omnet/simulations/             standalone profiles and cosim.ini
can_cosim.py                  integer release schedule and transport validation
can_vehicle_signals.py        control mappings and actor-state telemetry
bridge_manager.py             CARLA/UI lifecycle and freshness policy
phase1_bridge.py              production network/vehicle coordinator
attack_controller.py          optional Python controlled-node interface
tests/omnet/stage12/           native fixture and reference checks
tests/                        Python tests
tools/check_can_stages12.py    standalone/core checks
tools/check_can_cosim.py       native transport/equivalence checks
tools/check_external_node.py   optional participant and STEP3 checks
tools/check_phase1_pipeline.py production pipeline with deterministic world
tools/check_live_carla.py      supervised live check and RTF report
```

Use `scripts/build_omnet.sh` and `scripts/run_omnet.sh` for standalone profiles.
The normal executable links ZeroMQ even for standalone runs; the standalone
checker builds a variant without the ZeroMQ bridge. A standalone scenario needs
no ZeroMQ peer or CARLA process.

For manual live use, start CARLA, `scripts/run_phase1_cosim.sh`, then
`phase1_bridge.py`. For the supervised live check, start CARLA only and follow
[the live instructions](../omnet/docs/live-carla-check.md); the runner starts
its native child itself. Keep the original SocketCAN launch path separate.

Generated runs normally stay in ignored `results/`; selected supplied live
archives are tracked evidence. Do not treat all generated results as source or
infer that every result directory has been committed. External dependency
repositories and unrelated working-tree content are outside this work.
