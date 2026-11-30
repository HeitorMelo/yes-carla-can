# OMNeT++ Classical CAN experiment

This directory contains the standalone Phase 1 CAN simulation. It uses a
custom bit-event backend; see [the implementation plan](../integration/OMNET_CARLA_IMPLEMENTATION_PLAN.md).
See the [current contract](docs/whole-bit-can-contract.md) for model limits and
[validation record](docs/digital-inputs-and-timing.md) for current evidence.
[Phase 1 progress](docs/phase1-progress.md) records historical source-branch results.
CARLA, the external ECU repositories, and SocketCAN are not needed to run this experiment. The shared executable requires ZeroMQ development headers and library at build time.

## Install the headless toolchain

On Ubuntu 22.04, install the native build tools if they are missing:

```sh
sudo apt-get update
sudo apt-get install build-essential bison flex curl ca-certificates libzmq3-dev pkg-config
```

Then install the official OMNeT++ 6.0.2 core locally and build this project:

```sh
./scripts/install_omnet.sh
./scripts/build_omnet.sh
```

Run these commands from the repository root. The installer downloads a 74 MB
upstream archive, checks the release checksum, and builds a headless release
under `.tools/omnetpp-6.0.2`. It does not install globally. `OMNET_TOOL_ROOT`
can choose a different install parent; set `OMNETPP_ROOT` to the resulting
versioned directory when building/running, and use `OMNET_BUILD_JOBS` to limit
parallel compilation. Qt and optional IDE Python packages are not required.
The download requires network access.
OMNeT++ 6.0.2 identifies this distribution as its Academic Public License
edition, which excludes commercial use; review its bundled license for your
intended use.

## Run and inspect

```sh
./scripts/run_omnet.sh --config Baseline --seed 1 --output results/p1-baseline
```

Choose a new output directory for each run; the launcher refuses to overwrite
an existing event trace. The scripts are the intended entry points while the
model is being developed. Refer to the source READMEs for the currently
supported behavior and known limitations; this
model is not a claim of full ISO 11898 conformance. The passive observer has
only an input gate; `--observer off` disables observation for an equivalence
check. `wire-observations.jsonl` records observed sample times, intervals,
field positions, stuffing, and decoded identifiers. `freshness.jsonl` records
the gateway's fresh/stale brake-command observations. It is a diagnostic sink,
not a vehicle-control fallback.

The selected capability stages 1–5 are implemented: local node ownership,
shared normal/recovery/idle sampling, active/passive recovery and confinement,
independent EOF completion, bounded digital inputs and passive observation.
Stage 6 precise timing is implemented and live checked for the default DBC
workload. Read the [roadmap](docs/bit-level-simulation-requirements.md) for the
acceptance boundary; these capability stages differ from the original two
standalone/integration delivery phases. Reproduce native/core checks with
`python3 tools/check_can_stages12.py`; that temporary build excludes ZeroMQ.

## CARLA integration with the Phase 1 CAN engine

The `phase1_bridge.py` coordinator uses the bit-event engine through a ZeroMQ
request/reply step protocol. Install `libzmq3-dev` and `pkg-config` to build the
OMNeT++ executable, and install `pyzmq`, `pygame`, `carla`, and `cantools` in
the CARLA Python environment. Set `OMNETPP_ROOT` when the local OMNeT++ 6.0.2
installation is outside this checkout. Build with `./scripts/build_omnet.sh`.

Start CARLA separately, then run `./scripts/run_phase1_cosim.sh` and, from
another terminal, `python phase1_bridge.py --rendering --controls-window`.
The coordinator uses `data/carla_multi_ecu.dbc` and checks its message
producers and hash against `integration/omnet/ecu_manifest.json` at startup.
For a custom DBC, pass matching files with `--dbc` and `--manifest`; producers
must also be among those accepted by the OMNeT++ bridge. The ECU roles are
project simulation roles, not a description of CARLA vehicle hardware.
Use `--max-ticks 100` for a bounded smoke run. Focus the controls window and
use WASD/arrows and space. The coordinator selects or creates a vehicle and,
with `--rendering`, follows it with the spectator camera. Close the controls
window or interrupt the coordinator to stop OMNeT++; stop CARLA separately.

Each STEP2 request includes exact release times for all due DBC frames through
the target, including multiple releases inside a window. Payload values are
held from the starting CARLA snapshot. OMNeT++ returns exact acceptance times,
full payloads and receiver/provenance metadata; in-flight frames survive step
boundaries. Python freshness uses acceptance times. CARLA ticks with the prior
applied controls, then applies the newly accepted controls at the reached
boundary. Periodic releases and delivery timestamps are not rounded to 20 ms.
See the [timing contract](docs/digital-inputs-and-timing.md).

Seven signal mappings affect CARLA controls; four telemetry message types are
sampled from actor state, not attached sensor devices. Other message types use
default signal values. Callback-driven sensors/body events and per-ECU
application subscriptions remain separate work. Native digital inputs/local
observation overrides are not exposed by STEP2 or wired in the live topology.

### Live verification and current limits

For a supervised run, start CARLA only and use
`python3 tools/check_live_carla.py --output results/live-carla-new`.
The runner starts its own OMNeT++ child; do not also start the manual runner.
Use an empty CARLA world and see [the instructions](docs/live-carla-check.md)
for rendering, dependencies and expected artifacts.

Two supplied CARLA 0.9.15 runs on Town10HD_Opt complete 800 ticks each at 20 ms.
Both deliver all 17 DBC messages, exercise freshness expiry/resumption, and pass
motion/timing assertions. RTF is 15.28 without rendering and 4.17 with rendering;
maximum reported clock error is 358 ns. These results apply to that host and
the default workload. The vehicle was nearly stopped before braking, so the
final-speed assertion alone does not validate braking-induced deceleration.
Sustained/high-utilization RTF and broader repeatability remain unverified.
See [the evidence](docs/digital-inputs-and-timing.md#supplied-complete-live-runs--reviewed-2026-11-29).

The bridge still waits synchronously for the next request; it has no native
peer-loss timeout or reconnect protocol. Python socket timeouts and the
supervised runner provide bounded client/child cleanup. Unknown DBC IDs and incompatible accepted payloads now emit application
rejections without changing controls/freshness or terminating the batch. Native
retry, ACK and reset policies are configurable per node; see the
[policy contract](docs/controller-policies-and-application-boundary.md). Manifest
per-node queue capacities and ACK declarations are still not loaded at runtime.
The [integration plan](../integration/OMNET_CARLA_IMPLEMENTATION_PLAN.md)
tracks these follow-ups without reopening completed core stages.

Earlier 2026-11-27 smoke runs and a CARLA shutdown segmentation fault are
historical observations. The new runner leaves the server running, so those
archives do not establish that the old server-interruption issue is resolved.
The existing SocketCAN modules are not part of this launch.

## Implementation review path

Start with [`src/can/README.md`](src/can/README.md) for the reusable digital CAN
objects, then [`src/apps/README.md`](src/apps/README.md) for the OMNeT++ flow.
Configuration, normal samples, delivery, error recovery and tracing are in
separate files. `omnet/.clang-format` records their formatting style.

At the vehicle boundary, read `can_vehicle_signals.py` for the shared control
mappings and signal bounds, `bridge_manager.py` for CARLA/UI lifecycle and
control expiry, and `phase1_bridge.py` for periodic release, STEP exchanges and
received deliveries. `can_cosim.py` owns integer deadlines and STEP2 validation.

The build/run entry points share `scripts/omnet_env.sh`. The Stage 1–2 checker
is grouped by behavior; the analyzer separates per-event counter rules from
trace continuity; the archive tool follows the current source/test layout.
