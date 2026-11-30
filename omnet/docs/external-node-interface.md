# Optional controlled CAN node

The extension supplies two modules and a typed interface, with no scenario or
attack strategy implemented:

- [`ExternalCanNode`](../src/apps/ExternalCanNode.h): an OMNeT++ application and
  digital-input adapter. Its CAN controller is a separate `CanNode` registered
  in the shared bus, just like the existing five controllers.
- [`AttackController`](../../attack_controller.py): a Python command queue with
  `plan_window(now_ns, target_ns)` and `on_result(result)` extension hooks.
  It runs outside OMNeT++, inside the Python coordinator process.

```mermaid
flowchart LR
    Plugin[Python AttackController] -->|timed NodeCommands| Coordinator[Phase1Bridge]
    Coordinator <-->|STEP3 / OK3 over existing ZeroMQ| Bridge[CosimBridge]
    Bridge -->|scheduled command| External[ExternalCanNode]
    External -->|frame / digital input / instrumentation / reset| Bus[CanBusModule admissions]
    Bus <--> Nodes[Existing CanNode controllers + External_ECU]
    Bus -->|submission result + passive observations| External
    External -->|bounded window results| Bridge
    Coordinator -->|NodeStepResult| Plugin
    Bus -->|accepted gateway frames| Bridge
```

## Enable and extend

Build with `bash scripts/build_omnet.sh`. With the usual CARLA setup, start the
native side with:

```bash
bash scripts/run_phase1_cosim.sh --**.externalNodeEnabled=true
```

Then start the coordinator with the existing vehicle options plus:

```bash
python phase1_bridge.py --attack-controller attack_controller:AttackController
```

The base class queues nothing by itself. For custom Python logic, subclass it
in an importable module and pass `--attack-controller your_module:YourClass`.
An ordinary-frame example of the extension interface is:

```python
from attack_controller import AttackController

class ExampleController(AttackController):
    def __init__(self):
        super().__init__()
        self.send_frame(time_ns=1_000_000, can_id=0x123, payload=b"\x55")

    def on_result(self, result):
        # Inspect result.commands and result.observations here.
        pass
```

The frame goes through normal queuing, arbitration, retransmission and
controller confinement. If the DBC does not contain its ID, the Python vehicle
boundary logs an application rejection and keeps running.

The default queue is thread safe and supports other Python components calling
its helpers. It holds up to 4096 commands, selects at most 128 per window and
rejects duplicate pending UIDs and past deadlines. A committed window cannot
be changed by another thread. Override `plan_window` to produce commands
directly, preserving its timing and count contract; call the base method if
you also use the queue. Exceptions stop the coordinator through its existing
cleanup path. Commands are consumed on planning, without transport retries.

There is one clock owner and one REQ/REP connection. There is no second socket,
separate process service, code upload, `eval`, or runtime native-code loader.
Loading a Python class is an explicit local configuration choice.

## Input capabilities

[`NodeCommand`](../../can_cosim.py) is immutable and uses integer simulation
nanoseconds. Commands must fall in `[current_ns, target_ns]`.

| Python helper | Native input | Semantics |
|---|---|---|
| `send_frame(time_ns, can_id, payload)` | `tx_request` | Standard 11-bit data frame, 0–8 bytes; bound to this node's own ECU identity. |
| `drive_bits(time_ns, dominant, duration_bits)` | `digital_drive` | Bounded interval, 1–65536 whole bits; dominant contributes to shared wired resolution, recessive releases this source. |
| `override_local_sample(time_ns, ecu, dominant)` | `sample_override` | Privileged observation instrumentation for one eligible node's next pending sample. It does not change the shared wire. |
| `reset_controller(time_ns)` | `controller_reset` | Requests reinitialization of this node only; requires its configured manual-reset policy and bus-off state, and waits for bus quiescence. |

A frame command obeys the controller's bus-off rules. An independent digital
drive models a separate digital source and is not gated by that controller.
It cannot override another source's dominant level with a recessive level.
Overlapping intervals from the same source and unaligned drives are rejected.
When the bus clock runs, align drive starts to its actual bit phase, not simply
to multiples of 2000 ns. A wire sample at `t` belongs to the bit beginning at
`t - 1 ns`; its next boundary is `t - 1 ns + bit_ns`.

The external ECU name defaults to `External_ECU`; configure
`--**.externalNodeName=\"Your_ECU\"` if needed. Its normal controller defaults
to retry, ACK enabled, and reset disabled. Existing `controllerPolicies`
configuration applies to this registered ECU too.

## Results, observation and timing

`NodeStepResult` contains node name, bit duration, accepted gateway deliveries,
command results, diagnostic observations and a dropped-observation count.

- `submitted` means the bus input handler processed the command. It does **not**
  mean transmission succeeded, the queue admitted a frame, or a reset occurred.
  Inspect `tx_success`, `tx_queue_reject`, `tx_blocked_bus_off`,
  `controller_reset_rejected` and other protocol observations for those outcomes.
- `rejected` means expected input validation failed, with a token reason such
  as `unaligned_drive`, `invalid_digital_interval` or `invalid_local_sample`.
  Other simulator failures remain failures, rather than being hidden as input
  rejection.
- Observations carry time, event, ECU, TEC/REC, state, and available frame
  identity/content. Counters and bookkeeping are simulator diagnostics, not
  information authenticated or necessarily observable by a physical device.
  Local observation overrides are also explicit instrumentation privileges.
- Wire samples are disabled by default. Enable
  `--**.externalObserveBits=true` for whole-bit samples and idle events.
  Sub-bit pulses, analog effects and independent sample clocks remain outside
  the model. This extension does not extend the underlying CAN protocol subset.
- The observation buffer keeps the first 2048 records per window by default;
  later records increment `dropped_observations`. Configure
  `--**.external.maxObservations=65536` at most, shorten windows, or disable wire
  export when necessary. Command results have their own 128-entry bound. Dropped
  observations do not stop sampling, controller processing, or native hooks.

Python receives observations **after the complete network window**. It can
plan the following window, never retroactively change the completed one.
Preplanned commands at a window's target run before its barrier. Commands
submitted after that barrier at the same timestamp cannot change events that
have already been processed.
Use smaller windows or the compiled native hook for reactions inside a window;
the interface does not promise wall-clock real-time control or an RTF.

### Compiled native extension point

Subclass `ExternalCanNode` and register the class with OMNeT++. Declare a NED
simple type extending `ExternalCanNode` with `@class(your::Class)`, then select
it with `--**.externalNodeType=\"your.package.YourType\"`. The
[`IExternalCanNode`](../ned/canlab/ExternalCanNode.ned) interface fixes the gates
and parameters. Add its sources to the build and its NED directory to the search
path when kept outside this repository's existing source/NED directories.
`onObservation(const CanEvent&)` receives passive events before buffer dropping.
`submitInput(CanEvent*)` takes ownership of an immediate native input and binds
its source to this node (except an explicit sample-override target). Construct
events using the existing `CanEvent`/`frameEvent` helpers. Normal bus validation
and whole-bit alignment still apply. Native inputs have generated `native:*`
frame UIDs and a 128-per-window bound, separate from external commands.
`onInputResult(const CanEvent&)` receives their submission results, without
creating unsolicited Python command acknowledgments. The base hooks are empty.
Inputs submitted in response to a sample affect subsequent processing; they
cannot change the sample that has already been resolved.

## Wire protocol

The pure parsers are in [`CosimProtocol.h`](../src/can/CosimProtocol.h),
[`ExternalControl.h`](../src/can/ExternalControl.h) and
[`can_cosim.py`](../../can_cosim.py). Requests remain bounded to 65535 bytes.

```text
STEP3 target_ns
FRAME release_ns ecu decimal_id payload_hex_or_- frame_uid
NODE time_ns command_uid SEND decimal_id payload_hex_or_-
NODE time_ns command_uid DRIVE dominant_0_or_1 duration_bits
NODE time_ns command_uid LOCAL_SAMPLE ecu dominant_0_or_1
NODE time_ns command_uid RESET
```

`FRAME` and `NODE` lines are optional and may repeat within their limits.
Node command UIDs must be unique within a batch. The response is:

```text
OK3 target_ns
RX accepted_ns released_ns decimal_id payload_hex_or_- source receiver frame_uid attempt
NODE node_name bit_ns
CMD time_ns command_uid submitted_or_rejected reason
OBS time_ns event ecu dominant duration_ns tec rec state decimal_id payload_hex_or_- frame_uid attempt reason
DROPPED count
```

`RX` retains STEP2 semantics. Missing string metadata is `-`; wire records have
TEC, REC and CAN ID `-1`. The command and observation lists preserve their own
event order, rather than forming one merged timeline. Gateway deliveries are
processed through the normal DBC/vehicle validation path before `on_result`.

A malformed STEP3 batch returns `ERR3 current_ns invalid_request`; a disabled
extension returns `ERR3 current_ns external_node_disabled`. These errors leave
the simulator paused without admitting any batch inputs. A corrected request
or `STOP` may follow. Existing STEP/STEP2 clients remain supported; an enabled
node's observations are drained and discarded when using those old modes.

## Validation

```bash
python -m pytest -q tests
python tools/check_external_node.py --output results/external-node
python tools/check_can_stages12.py --output results/external-stages12
python tools/check_can_cosim.py --output results/external-cosim
python tools/check_phase1_pipeline.py --output results/external-pipeline
```

The external-node check covers disabled compatibility, recoverable malformed
batches, ordinary frame delivery/provenance, invalid and overlapping inputs,
wire observation, buffer dropping, subsequent healthy windows and coarse/fine
delivery equivalence. The pipeline
check also loads the controller into the production bridge with a deterministic
world and checks callbacks alongside all 17 DBC producers and causal controls.
No CARLA server or vehicle runtime check was performed for this extension;
live execution remains a check to run on the CARLA host.
