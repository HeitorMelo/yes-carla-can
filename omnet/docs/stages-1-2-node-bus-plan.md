# Stages 1–2: vehicle CAN contract and independent node behavior

## Objective and completion boundary

**Stages 1 and 2 are complete for the selected whole-bit profile as of
2026-11-28.** Stage 1 freezes the rules in the [contract](whole-bit-can-contract.md).
Stage 2 implements and verifies independent node reception, error signaling,
recovery and retry for those rules. The [roadmap](bit-level-simulation-requirements.md)
retains Stages 3–6 and their broader acceptance criteria.

A subsequent [general model review](general-can-model-review.md) identified
reserved-bit receive and local ACK discrepancies. Step 1 of that review is now
complete: all readers accept either r0 value, transmitter ACK decisions use its
local sample, and the fixture triggers a real stuffing error. Independent
reference vectors and both local/shared ACK disagreement cases verify the
corrections. Review step 2 is also complete: reusable `CanNode` owns each
transmit stream/cursor and protocol activity; the adapter retains queues and
scheduling. Its 23 scenarios and core ownership checks pass with matching event
traces. Review steps 3–6 remain future work; these are separate from the original
roadmap stage numbers.

The vehicle model has Powertrain, Chassis, ADAS and Body application roles plus
an actuator gateway on one ideal Classical CAN bus. These are project roles,
not a description of CARLA vehicle hardware. DBC ownership is validated by the
Python bridge against the exported manifest. Configured controllers participate
regardless of application output connections.

```text
Vehicle inputs / CARLA state
             |
       ECU applications
             |
    per-ECU FIFO heads / retries
             |
 CanNode: own TX cursor + receiver + counters + error recovery (per ECU)
             | drive                    ^ sample
             +---- shared bus resolver -+
             |
 accepted deliveries -> configured application outputs
```

One OMNeT++ module may coordinate the node objects. Their state remains
independent. A shared queue container is acceptable when per-ECU FIFO,
retry ordering and participation are enforced. Separate modules, physical
transceivers and queue storage relocation are not completion requirements.

## Fixed closure checklist

This checklist was fixed during the 2026-11-28 audit to stop later-stage work
from repeatedly expanding the milestone. Each item now has implementation and
verification evidence from the final source.

| Item | Completion requirement | Result |
|---|---|---|
| C1: contract | Define initial states, input timing, transitions, counters, queue/retry policy and unsupported outcomes. | Complete: frozen contract, reference sections, selected sequences and exact event ordering. |
| C2: independent recovery | Replace the fixed error delay and blanket reset with each node observing its flag, delimiter, intermission and eligibility. | Complete: `CanErrorRecovery` is owned by each node and sampled on normal, error and idle paths. Only the recovering node resets its decoder. |
| C3: passive receiver | A receiver can reject its copy while unaffected receivers deliver; it must recover and accept later traffic without joining an existing frame. | Complete: local fault, unchanged wire samples, unaffected gateway delivery, recovery, and later REC adjustment are checked. A node stays detached until a new SOF. |
| C4: passive transmitter | Support an ordinary pre-CRC transmitter error with other receivers present, including their independent responses, recovery, suspension and retry. Preserve isolated missing-ACK behavior. | Complete: a passive transmitter releases the bus, receivers detect their own errors and signal active flags, all nodes recover, and the original UID retries after suspension. |
| C5: deterministic outcomes | Collect observations before committing outcomes; verify release ordering, boundary admission, logical queue ownership, ACK participation and existing bus-off guards. | Complete: node-order and observer comparisons, competing release orders, free-boundary admission, queue limits, retry identity, reception during suspension and seeded bus-off checks. |
| C6: verification and documentation | Check each claimed sequence and explicit unsupported cases against the final implementation; reconcile the documentation. | Complete: 23 simulation scenarios plus core rule checks, standalone build, manifest validation and Python compilation passed. |

## Reproduce verification

From the repository root, with the local OMNeT++ 6.0.2 toolchain installed:

```sh
python3 tools/check_can_stages12.py
python3 tools/export_omnet_manifest.py --check
python3 -m py_compile bridge_manager.py phase1_bridge.py tools/check_can_stages12.py
```

The checker copies production source into a temporary build and adds the
checked-in `tests/omnet/stage12` fixture. It does not modify production source.
The standalone build excludes `CosimBridge.cc`, which requires ZeroMQ headers,
and the unconnected legacy driver. Override the toolchain with `--omnet-root`
or `OMNETPP_ROOT`. Full CARLA/ZeroMQ execution is not part of these results.

Simulation logs, JSONL traces and `summary.json` are written to the ignored
`results/can-stages12` directory. They are local output, not implementation
files. Every successful run must end with `Stage 1-2 checks passed` and exit 0;
expected unsupported scenarios must fail with their specific reason.

## Expected sequences and observed results

The focused network sends ID `0x123`, DLC 1, payload `55` every millisecond.
Its initial attempt starts at 1 ns; sample n occurs at `2 + 2000*n` ns. A local
fault at 34,001 ns changes only the selected node's sample of recessive stuff
bit 17 to dominant. The normal wire remains recessive at that bit.

| Case | Independently expected behavior | Result from final run |
|---|---|---|
| Healthy / gateway-only output | Four nontransmitting controllers receive even though only the gateway has an application output. | Three transmissions, twelve physical receive acceptances, three gateway updates in 3 ms. |
| Passive receiver, initial REC 128 | Local stuffing error rejects its copy and starts passive recovery; other nodes see a valid frame. | REC 128→129 at 34,002 ns; transmitter succeeds at 104,002 ns; receiver recovers at 122,002 ns and later valid reception selects REC 119. Shared wire samples match healthy traffic. |
| Passive transmitter, initial TEC 128 | Transmitter stops after its local bit mismatch. Receivers see recessive continuation, detect six consecutive recessive bits at sample 22, and start their own active flags. | TEC 128→136 at 34,002 ns; four receiver errors at 44,002 ns; recovery ends at 78,002 ns. Retry begins at 96,001 ns after eight suspend bits and succeeds at 200,002 ns, TEC 136→135. |
| Active receiver originator | Other controllers detect later flag bits; their flags extend beyond the originator's flag. | Receiver detects at 34,002 ns; transmitter detects at 38,002 ns and other receivers at 46,002 ns. Originator observes dominant immediately after its own flag at 48,002 ns, REC 1→9. Nodes recover at 80,002 ns and retry succeeds at 186,002 ns. |
| Locally missing ACK, dominant wire | Transmitter follows its own recessive ACK sample. | ACK error at 88,002 ns, TEC 0→8, same UID retries and succeeds at 230,002 ns; wire ACK was dominant. |
| Locally present ACK, recessive wire | Local dominant ACK permits success despite the shared wire value. | One transmit success, no ACK error or receiver acceptance; offline format guard leaves ACK to the transmitter. |
| Isolated passive missing ACK | No dominant flag observation means no TEC increase. | Repeated attempts keep TEC 128; seeded bus-off receivers never ACK, deliver or start flags. |
| Seeded threshold crossing | Initial TEC 248 plus one transmit error reaches bus-off; participation stops. | TEC 248→256, no transmitter flag or retry; queued frames are removed and later requests blocked. This is guard evidence, not a complete error-escalation experiment. |
| Arbitration / admission | Lower-ID head wins, losing head stays queued; releases at a free boundary are not delayed. | Winner/loser delivery order, stable frame/attempt identity, reversed release priorities and exact-boundary admission pass. Queue pressure admits two requests and rejects the third. |

The core checks include frozen r0=0/r0=1 frames with independently computed
CRCs, stale-CRC rejection, passive header classification and local ACK
classification. Node ownership checks cover independent transmit cursors,
arbitration-to-reception without decoder reset, one-shot overrides, local recovery,
detachment and bus-off isolation. They also exercise six-bit active flags, passive equal-polarity counting,
eight delimiter bits, three intermission bits, bounded overlap, the passive ACK
counter exception and its dominant context, CRC ACK suppression and signaling
timing, wired-bus order independence, and explicit unsupported recovery inputs.

The original three-second standalone topology still completes 245 frames and
980 physical receive acceptances without errors. Its queue-pressure run records
181 completed frames and 70 admission rejections. Observer-off and reversed
node-order cases preserve protocol outcomes; independent trace rows at the
same timestamp may appear in different orders.

## Work retained for later stages

- Stage 3: comprehensive confinement/escalation, broader concurrent transmitter
  errors, repeated errors, extended flag overlaps, delimiter-error recovery and
  overload behavior. Existing bus-off participation guards are already checked.
- Stage 4: distinct receiver/transmitter EOF completion and accepting receivers
  during passive missing ACK. Stage 2 retains common seventh-EOF acceptance
  and rejects unsupported completion-boundary interactions explicitly.
- Stage 5: continuous passive observation across all bus states.
- Stage 6: verified CARLA lockstep, exact delivery timestamps, actuator policy
  and representative performance.

No analog voltages, independent sample clocks, sub-bit timing, CAN FD or
extended/remote frames are implied by Stage 1–2 completion.
