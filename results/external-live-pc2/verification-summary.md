# External CAN node verification

Date: 2026-11-30

Tested source revision: `4fb7bcc0968fe5be791a586b4cb5008a3cf91ef9` (`origin/phase1-bit-carla-clean` at test time).

## Results

- OMNeT++ 6.0.2 build: passed.
- `python -m pytest -q tests`: 138 passed; one `pygame`/`pkg_resources` deprecation warning.
- `tools/check_external_node.py`: PASS (admission, transport, observations, bounds and disabled compatibility).
- `tools/check_phase1_pipeline.py`: PASS (DBC producers, application rejection, production transport, timing and causal controls).
- CARLA integrated smoke test: completed 200 lockstep ticks (4.00 simulated seconds).
- External command `external:1`: `submitted`; frame `0x123` from `External_ECU` observed `tx_success` at 1,148,002 ns.
- `unknown_can_id` for `0x123` was expected at the application boundary because that valid CAN frame is not in the application DBC.
- No Python traceback or runtime error appeared during the 200-tick run.

The run used CARLA 0.9.15 with offscreen rendering, OMNeT++ 6.0.2, and `n4s_env`. The native and Python integration logs are in this directory. The no-CARLA script outputs are under `../external-node-pc2/` and `../external-pipeline-pc2/`.

CARLA stopped after Ctrl-C; its process emitted SIGSEGV while shutting down. The RPC port was released and the test had already completed successfully. This shutdown-only crash did not occur during the co-simulation run.

The smoke controller in `node_smoke.py` sends one ordinary CAN frame; it contains no attack behavior. This test did not measure RTF.
