# Controller policies and the Python application boundary

## Application acceptance is separate from CAN acceptance

`Phase1Bridge.receive_delivery()` receives frames that the gateway's CAN
controller has already accepted. Python then checks its own DBC/application
contract before changing controls or freshness:

1. The CAN ID must exist in the loaded DBC.
2. Payload length must exactly equal the DBC message length; trailing bytes are
   not silently ignored and short payloads are not padded.
3. Decode numerically, without replacing choice values with string labels.
4. Active decoded signals must be finite and inside declared DBC bounds.
5. A control message must match the mapped CAN ID and contain its control signal.
   Boolean controls accept only 0/1; throttle/brake/steering must fit their CARLA
   control ranges. Invalid values are rejected rather than silently clamped.

Rejection emits an `application_reject` JSON record with a stable reason,
original ID/payload, release/acceptance/harvest times, UID, attempt and source/
receiver provenance. It returns false, preserves control values and acceptance
times, and permits processing of later deliveries in the same batch. Reasons
are `unknown_can_id`, `payload_length_mismatch`, `payload_decode_error`,
`nonfinite_signal`, `signal_out_of_range`, `control_mapping_mismatch` and
`invalid_control_signal`.

This does not retract CAN acceptance or generate a CAN error/counter update.
Unknown simulator provenance is not an application rejection: CAN does not
authenticate a source. Existing freshness fallback still applies if no valid
replacement arrives. Broken transport grammar/timestamps remain protocol
errors; programming and configuration failures are not caught indiscriminately.

## Per-controller policy configuration

`CanBusModule.controllerPolicies` contains semicolon-separated entries:

```ini
# ECU, retry mode, ACK participation, bus-off reset
**.bus.controllerPolicies = "Powertrain_ECU,one_shot,ack,disabled;Chassis_ECU,retry,no_ack,manual"
```

Entries require a known, unique ECU and all three explicit policy values.
Unknown names, duplicate entries, invalid tokens and missing fields fail during
initialization. Omitted ECUs retain the original defaults:

| Policy | Default | Alternative | Meaning |
|---|---|---|---|
| Retry | `retry` | `one_shot` | Retain or discard a failed application request after an error **or arbitration loss**. |
| ACK | `ack` | `no_ack` | Permit or suppress ACK drive by this receiver. |
| Bus-off reset | `disabled` | `manual` | Remain isolated, or allow explicit reinitialization on a quiescent bus. |

Policies belong to each `CanNode`; queue actions and absolute reset timing
remain in the adapter. They are experiment choices, not a claim about every
commercial CAN controller. The global `ackEnabled=false` still disables all
ACK drives regardless of per-node settings. `no_ack` does not mean listen-only:
the node still receives and follows its normal error-signaling rules.

### Retry behavior

One-shot mode discards only that request. Error detection, confinement,
signaling and recovery still occur, and later application releases are eligible.
Arbitration loss remains counter-neutral and the loser becomes a receiver.
The terminal `tx_failed` reason is `one_shot_error` or
`one_shot_arbitration_lost`. Automatic mode retains the existing UID/attempt
and queue-order behavior. Bus-off still suppresses retries in either mode.

### Explicit bus-off reinitialization

Native `controllerIn` accepts a `CanEvent` with `eventType="controller_reset"`
and the configured `ecu`. A request is eligible only for a bus-off node with
manual reset enabled. Disabled, healthy or duplicate-pending requests emit
`controller_reset_rejected` with `reset_disabled`, `not_bus_off` or
`reset_already_pending` respectively. Unknown nodes or event types fail as
invalid control input.

An eligible request emits `controller_reset_requested`. It is applied only
after the current attempt, node reservations/recovery and finite digital inputs
finish. Reinitialization clears TEC/REC, TX/RX/recovery state, pending local
overrides and adapter provenance, retaining the node's policy. It does not
restore removed/blocked frames. Subsequent releases can transmit normally.
`controller_reset` records the original counters and resulting state.

This is a coarse explicit reinitialization operation. It does **not** implement
automatic recovery or the timed 128-by-11-recessive-bit qualification procedure.
Default reset-disabled behavior is unchanged. The live STEP2 topology does
not expose controller requests; a native source must be connected to this gate.

## Review and reproduction

- `phase1_bridge.py`: DBC validation, rejection output and atomic control update.
- `src/can/ControllerPolicy.h`, `CanNode`: defaults, ACK gating and reinitialization.
- `src/apps/CanBusPolicies.cc`: parsing, request admission and deferred reset.
- `CanBusErrors.cc`: automatic/one-shot queue behavior.

From the repository root, use the existing Python and standalone checkers:

```bash
python3 -m pytest -q tests
python3 tools/check_can_stages12.py
bash scripts/build_omnet.sh
python3 tools/check_can_cosim.py
python3 tools/check_phase1_pipeline.py
```

The native fixture covers explicit defaults, one-shot errors/arbitration,
per-node/global ACK, invalid policies, default reset rejection, idle reset and
deferred/duplicate reset. Python cases check rejection without control/freshness
mutation, continuation within a batch, and valid unknown-provenance reception.
Supplied live CARLA reports predate these changes and remain historical evidence;
no new live server run is performed by this implementation.
