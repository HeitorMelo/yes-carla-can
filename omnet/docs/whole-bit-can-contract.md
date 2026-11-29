# Whole-bit CAN contract: Stages 1–2

## Status and boundary

This is the selected Stage 1–2 profile, frozen on 2026-11-28. Its verification
command is `python3 tools/check_can_stages12.py`. The [joint plan](stages-1-2-node-bus-plan.md)
records closure; the [roadmap](bit-level-simulation-requirements.md) retains
Stages 3–6. This profile is a functional digital subset, not ISO certification.

Use one ideal shared bus, standard 11-bit Classical CAN data frames, DLC 0–8,
and 2 microsecond bits by default. Dominant wins resolution. Controllers own
transmit streams/cursors, receive progress, counters and error recovery.
The OMNeT++ adapter stores absolute eligibility times for suspension. The coordinator
may store their logically separate FIFO queues in one container.

The reference is [Bosch CAN Specification 2.0](https://tekeye.uk/downloads/can2spec.pdf),
Part B: error frame (printed pages 50–51), interframe spacing (53–54), error
handling (59–60) and confinement (61–63). Those sections support the selected
flag/recovery and counter rules below. The reference's separate receive and
transmit completion positions are deliberately deferred to Stage 4.

## Sampling and event order

For each supported bit, the coordinator:

1. Collects drives from transmitters, eligible ACK receivers and error flags.
2. Resolves the common dominant/recessive bus value once.
3. Samples each node's decoder or recovery state and each transmitter's bit
   comparison. Decoder progress is local; no counter or application delivery
   is committed until the normal receive and transmit observations are collected.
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
existing bridge barrier uses `SHRT_MAX`; full stepped execution remains Stage 6.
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
  eligible node. It replaces that node's next normal observed bit with the
  event's `dominant` value. Arrive before the sample; a same-time fault must
  have an earlier event priority. One pending override per node is allowed.
  It changes neither the shared bus nor other nodes' observations. Overrides
  during shared error recovery, unknown nodes and duplicate pending overrides
  fail explicitly. This is a digital observation fault, with no electrical claim.
- The existing whole-bit bus drive input affects the next normal bit interval.
  It remains separate from local observation faults. Idle and error-recovery
  interventions are rejected; arbitrary pulse timing is outside this profile.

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
| Eligible at a new SOF | Reset its decoder and join that attempt; recovering or bus-off nodes do not join. |
| Lose arbitration | Retain the frame for a later attempt and continue as a receiver; no error-counter change. |
| Valid receive | Deliver the decoded payload once to any connected application; adjust REC once. |
| Successful transmit | Adjust TEC once; retain bus occupancy through three intermission bits. A still-passive transmitter waits eight more bits before initiating another frame. |
| Detect ordinary receive error | Reject this copy, REC +1; start the node's active or passive flag on the next bit. |
| Detect ordinary transmit error | Abort this attempt, TEC +8; start its flag unless bus-off. Queue the same UID for retry with an incremented attempt number. |
| Active flag | Drive dominant and sample six bits; an unexpected recessive sample is unsupported. Then release the bus and observe the delimiter. |
| Passive flag | Drive recessive and observe until six consecutive equal sampled bits have occurred. Other nodes may continue a valid frame or signal their own errors. |
| Delimiter, before first recessive | Continue observing; ordinary flag superposition is allowed. A receiver observing dominant immediately after its own flag adds REC +8 once. More than seven waiting dominant bits is an unsupported extended sequence. |
| Delimiter, after first recessive | Require seven further recessive bits, then enter intermission. Dominant inside this continuation is unsupported. |
| Intermission | Require three recessive bits. Dominant here is unsupported; overload behavior is deferred. |
| Recovery complete | Reset only this node's decoder. A passive former transmitter waits eight additional bits before retry. The node may join reception at the next new SOF, never inside the existing frame. |
| Bus-off | No transmission, ACK, flag drive or automatic recovery. Remove pending frames and reject new requests with trace reasons. |

Error flags use the state immediately before the detecting error's counter
update, except a transition to bus-off suppresses participation immediately.
TEC >=128 or REC >=128 means passive; TEC >=256 means bus-off. Successful
transmission decrements nonzero TEC. Successful reception decrements REC 1–127;
for REC >=128 this model selects the reference-permitted value 119.

A passive transmitter's missing ACK initially leaves TEC unchanged. If a
dominant sample is subsequently observed during its passive flag, add TEC +8
once and record that context. The integrated missing-ACK case in this milestone
has no eligible accepting receivers; the core checker also covers the dominant
context. Missing ACK by itself must not be presented as causing bus-off.

The logical queue policy is bounded admission with drop-newest when full,
per-ECU FIFO heads in arbitration, and failed attempts ahead of their ECU's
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
| Missing ACK | An active transmitter counts the error; an isolated passive transmitter obeys the ACK exception and retries after recovery/suspension. |
| Seeded bus-off state or threshold crossing | Existing participation guards block requests, ACK and flag drives; queued frames are removed. This is not a full escalation experiment. |

## Explicit unsupported outcomes and later work

Differing concurrent frames with the same ID, errors while multiple transmitters
remain, arbitration-error combinations, EOF/intermission errors, and accepting
receivers during passive missing ACK fail explicitly. So do dominant delimiter
or intermission violations, extended dominant overlaps, and frame completion
during shared error recovery. Ordinary staggered flags and the selected
passive/active response above are supported; arbitrary repeated-error and
confinement sequences remain Stage 3.

Stage 2 currently accepts receivers and transmitters on the seventh EOF sample.
Stage 4 must introduce distinct completion positions and their associated
outcomes. Continuous observation is Stage 5. CARLA delivery timestamps, step
agreement and performance are Stage 6. Analog waveforms, independent clocks,
sub-bit pulses, CAN FD, remote/extended frames and overload frames are outside
this selected profile.

## Reserved field and local ACK interpretation

Standard data-frame transmitters emit dominant r0. Receivers and passive header
readers accept either r0 polarity; the actual sampled value still participates
in destuffing and CRC verification. RTR and IDE remain outside this profile.

A transmitter decides ACK from its own observed sample, including a configured
local observation override. Recessive means ACK error; dominant means ACK was
observed. Final coordinator format guards explicitly skip ACK validation so a
shared-wire check cannot override that decision. Offline decoding still requires
a dominant ACK by default. This does not expand the unsupported passive-ACK
completion sequences listed above.
