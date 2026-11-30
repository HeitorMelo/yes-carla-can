# Repeatable live CARLA check

## Run on the CARLA computer

Use the same source checkout and rebuild the native simulation. The Python
environment needs a CARLA SDK matching the server, `cantools`, `pygame` and
`pyzmq`. Start CARLA with an empty world and no other ticking client. Choose a
map whose first spawn point has room to accelerate and steer briefly; geometry
or collisions can legitimately cause the motion checks to fail.
Start the server in windowed mode for a visible run; pass `--rendering` below
to disable CARLA's `no_rendering_mode` during the check.

The runner refuses a world containing vehicles, spawns its own vehicle, and
restores world settings and destroys that vehicle on normal exit or a handled
exception. It runs without rendering. Do not start `run_phase1_cosim.sh`
separately: this runner starts and stops its own native process on a temporary
local ZeroMQ port.

```bash
bash scripts/build_omnet.sh
python3 tools/check_live_carla.py \
  --host 127.0.0.1 --port 2000 \
  --output results/live-carla-complete --rendering
```

Use the Python interpreter from your configured CARLA environment. Replace the
host/port for a remote CARLA server; OMNeT++ runs on the Python runner's computer.
Use a new output directory for each run: existing directories are never
overwritten. A non-default OMNeT++ installation needs `--omnet-root PATH`.

## Scenario

| Network time | Action |
|---|---|
| 0–2 s | Settle with full brake. |
| 2–6 s | Accelerate with throttle 0.45 and brake released. |
| 6–7 s | Continue accelerating and steer 0.12. |
| 7–8 s | Straighten. |
| 8–10 s | Stop producing throttle frames; other message schedules continue. |
| 10–12 s | Resume throttle production at 0.35. |
| 12–16 s | Release throttle and apply full brake. |

The source gap exercises application freshness and recovery without altering
CAN delivery or controller states. Frames already in flight still complete.
The production coordinator controls sampling, scheduling, transport, freshness,
world advancement and application. The harness adds observations and checks.

## Checked outcomes

- All 800 ticks complete at the default 20 ms interval. The production bridge
  checks consecutive CARLA frames and simulated time against network time.
- Every DBC message reaches the actuator endpoint at least once. All recorded
  deliveries match their submitted ID, payload, source and release time.
- Every submitted frame released at least 5 ms before the end has a delivery.
  Later releases may still be in flight at STOP.
- The timestamped protocol validates release/acceptance/harvest ordering.
- Applied controls match decoded deliveries or the existing freshness fallback,
  evaluated independently by the harness for all seven control signals.
- Throttle expires to zero during the gap and becomes nonzero after resuming.
- CARLA's reported control for each completed physics tick agrees with the
  previous boundary's throttle, brake and steering, within float tolerance.
- The vehicle exceeds 1 m/s during acceleration, changes heading by more than
  0.5 degrees during steering, and finishes braking below 0.5 m/s.

These are integration acceptance checks, not calibrated vehicle-dynamics bounds.
They depend on clear spawn geometry and an otherwise uncontrolled world.

## Performance and artifacts

`report.json` separates `functional_pass` from `performance_pass`. The default
performance threshold is RTF >= 1.0. `--min-rtf 0` disables a minimum performance
requirement while still recording measured RTF.

RTF is 16 simulated seconds divided by wall time from timing initialization
through loop completion and the STOP exchange. It excludes initial server
connection, vehicle setup and world teardown, and includes Python validation
and JSON logging. Network-step and vehicle-advance wall times are reported
separately. Native detailed tracing is off, matching production defaults.
A passing 16-second run does not guarantee sustained or worst-case RTF.

Exit status is zero only when both functional and performance checks pass.
Handled failures also produce a report. Share these files:

- `report.json`: results, measured RTF, server/client versions, map, source
  revision, source hashes and native binary hash.
- `vehicle.jsonl`: every received frame, control application, source omission
  and vehicle motion sample, plus normal coordinator progress lines.
- `native.log`, and `error.log` if present: native output and runner exception.

Generated output normally belongs in ignored `results/`. Selected supplied
archives in `results/live-carla-complete/` and `results/live-carla-rendered/`
are tracked evidence. Both 800-tick runs pass the runner's functional and
performance assertions; the [reviewed evidence and limits](digital-inputs-and-timing.md#supplied-complete-live-runs--reviewed-2026-11-29)
record RTF 15.28 without rendering and 4.17 with rendering.

The current braking assertion only checks final speed. In the supplied runs
the vehicle was already nearly stopped before that phase, so a meaningful
pre-braking speed and obstruction/collision context are still needed to validate
braking-induced stopping. The 16-second default workload is not a sustained or
high-utilization benchmark. Native and deterministic-world checks remain
separate evidence from these supplied live runs.
