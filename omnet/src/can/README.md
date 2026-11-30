# CAN core library

This C++17 library is the protocol primitive layer used by OMNeT++ adapters. It
does not depend on OMNeT++, CARLA, ZeroMQ, or SocketCAN, so codec and controller
rules can be checked in a normal compiler environment.

## Public interface

- `CanNode.h`, `.cc` and `CanNodeRecovery.cc`: reusable per-ECU protocol object. It owns a serialized
  transmit stream and cursor, receive parser, confinement counters, one-shot
  sample override and error recovery. `drivesDominant` selects its frame, ACK,
  flag or idle drive; `reservesBus` reports local participation. `sample` returns
  observations for every activity through one interface. After all participants
  sample, the caller commits arbitration/errors, `commitReceive`, `commitTransmit` and
  `commitRecovery`. Queue ownership, frame UIDs and absolute scheduling stay in
  the adapter.
- `ControllerPolicy.h`: per-node retry, ACK and explicit reset choices. Defaults
  retain automatic retry, ACK participation and persistent bus-off. One-shot
  drops the request after an error or arbitration loss; no-ACK still receives.
- `BitRun.h`: shared consecutive-bit bookkeeping for serialization, batch and
  incremental reception, and passive observers. Each caller retains its own
  protocol phase and chooses when stuffing applies.
- `CanFormat.h`: shared logical-field reads, payload extraction, CRC comparison,
  fixed-bit rules and field names. Batch validation and incremental signaling
  still have separate timing responsibilities.
- `CanPayload.h`: standard-frame hexadecimal parsing and rendering for adapters.
- `CanFrame.h`: standard identifier, data frame, DLC 0–8, and payload bytes.
- `CanCodec.h`: `CanCodec::serialize(frame)` returns a `WireFrame` with every
  sampled bit, field, logical bit index, and a `stuffed` marker. Dominant is
  represented by `true`. `unstuffed_crc_input` is SOF through data, MSB first.
  `crc_start` and `crc_end` delimit the stuffed CRC sequence in `bits`.
- `CanCodec::decodeBusBits(samples, false)` validates a prefix ending at the
  CRC delimiter, so a controller can decide whether it may assert ACK. The
  default validates through intermission; pass `(samples, true, false)` to
  validate all seven EOF bits offline without requiring intermission.
  `AckCheck::Skip` as the fourth argument checks format without rechecking ACK;
  only callers that already handled the transmitter's local ACK should use it.
- `CanController.h`: counter/state operations, transmit bit comparison, and
  arbitration-loss and local ACK-error classification. ACK is decided from the
  transmitter's observed sample. Arbitration loss has no counter penalty;
  mismatch after arbitration is a bit error. The adapter reports detected
  errors and successful frames through the explicit counter methods. Error
  context arguments expose the documented ACK and flag exceptions. An
  error-passive transmitter reports an eight-bit suspend interval after a
  successful frame.
- `CanBus.h`: order-independent wired-AND resolution for all drivers at one
  sample point. A dominant value from any driver resolves dominant.
- `CanErrorRecovery.h`: one controller's active/passive flag, delimiter and
  intermission observations, with error restarts, extended dominant runs,
  overload and SOF recognition. It reports transitions and counter context;
  it never updates another controller or chooses a global outcome.
- `PassiveWireDecoder.h`: classifies already observed wire samples, including
  stuffing and field positions, without a transmit or intervention interface.

Run `python3 tools/check_can_stages12.py` from the repository root for the
current core rule checks and focused multi-node scenarios. The earlier branch's
larger historical suite is separate from this checker.

## Deliberate limits

The codec rejects extended identifiers, remote frames, and DLC above eight.
It emits SOF through intermission for standard data frames, with dominant r0.
Both receive decoders and passive header readers accept either r0 value; its
actual value remains subject to stuffing and CRC rules. The shared bus
resolver models an ideal single sample point without propagation or oscillator
effects. The OMNeT++ adapter provides ideal simultaneous drive/resolve/sample
ordering, ACK receivers, retries, ordinary flag superposition, receiver-local
passive recovery and a passive-transmitter failure with active receiver
responses. The selected subset and explicit unsupported sequences are in
`omnet/docs/whole-bit-can-contract.md`. The controller class supplies counter
rules; each node's recovery object supplies protocol progress.
This subset is not a claim of complete ISO 11898 conformance.

The implemented confinement profile uses TEC +8 on transmit errors, with the
passive ACK and arbitration stuff exceptions supplied as event context. REC
increments for receiver errors and supports the specified +8 flag conditions.
Successful transmission decrements TEC; successful reception decrements REC
below 128 and returns it to 119 above that threshold. Error passive begins at
128 and bus-off at TEC 256. The adapter applies the eight-bit suspend interval and queue blocking.
Nodes stop bus-off participation and interpret their own errors. Additional
errors during signaling use role-specific counter updates; recovery can itself
reach bus-off. Initial overload detection does not increase counters.

## Node activity and review order

Read `CanNode.h`, then `CanNode.cc`; use `CanController`, `CanReceiver` and
`CanErrorRecovery` for the underlying rules. Activity is explicit:

```text
Idle -> Receiving -> Transmitting
          ^               |
          +-- arbitration loss
Receiving / Transmitting -> Recovering -> Idle -> Receiving at next observed SOF
Receiving / Transmitting -> Idle after completed intermission
```

Bus-off is a confinement state that blocks participation across activities.
A node completes its own recovery before becoming eligible for the next SOF.
Idle receivers recognize SOF locally; the coordinator admits queued transmitters
on free boundaries. A single coordinator loop collects drives,
resolves, samples and commits for normal traffic, recovery and idle. Each node
advances its own transmit cursor once per frame sample. Sampling another node or
its recovery does not advance that cursor. Receivers accept at EOF bit 6,
ignore the final EOF value, then interpret intermission. Transmitters complete
at EOF bit 7 only if their own observations remain valid. An accepted receive
is preserved across a later transmit failure and retry. The batch codec remains
an independent offline checker, with strict full-frame validation semantics.

`DigitalInput` is a bounded set of independent whole-bit drives; `SimulationName`
shares safe identifier tokens across configuration and transport. `CosimProtocol`
is the pure C++ parser for exact scheduled releases. These helpers contain no
OMNeT++ dependency. The digital input, observation and timing contract is in
`omnet/docs/digital-inputs-and-timing.md`.

`CanNode::resetBusOff` permits explicit reinitialization only under the manual
policy. The adapter waits for a quiescent bus, clears stale metadata and retains
the node's policy; removed frames are not restored. This does not implement
automatic timed bus-off recovery. See
[the policy contract](../../docs/controller-policies-and-application-boundary.md).
