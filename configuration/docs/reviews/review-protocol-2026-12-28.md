# MAC and application protocol review: optimisation and simplification (2026-12-28)

Read-only review of a frozen copy of `main` (hub and node). Nothing was built, run or flashed, so every "would happen" below is from reading the code, unless a test vector or a log is named. Line counts are approximate. Paths: `hub:` = `hub/local_components/`, `node:` = `node/main/`.

Not re-reported: H5 (development fleet key, public hub repo), D10 secrets, the single-blind STOP without an immediate copy (being built), group key rotation and the other items left open by decision (project-state 7b).

## Ranked findings

| id | finding | kind | gain | effort | risk |
|---|---|---|---|---|---|
| PR1 | A STOP waits behind a sysop in flight | robustness | STOP goal | S | low |
| PR2 | A room STOP skips a member in re-login, and that member's older move survives | robustness | STOP goal | S | low-medium |
| PR3 | The `request_register` detour is unnecessary for a provisioned node | simplify | 2-3 frames per config change, one path less | M | medium |
| PR4 | `hub_rebooted` is true on every re-login | bug | no needless Mode B demote or key loss | S | low |
| PR5 | Listen-while-moving and `immediate_stop` are still two switches | simplify | no silent loss of the STOP guarantee | S | low |
| PR6 | Bench and debug surface in production | simplify | about 400 lines deleted, about 3000 moved out | S-M | low |
| PR7 | MAC ACK is about twice the size it needs to be | optimise | about 10-15 ms per ack, slot margin | M | wire change |
| PR8 | Several LOGIN recovery ladders stacked, partly because of one rate limit | simplify | about 100 lines, one strategy | M | medium |
| PR9 | A 5- or 6-member room STOP exhausts the TX pool | robustness | room sizes 5-6 work | S | low |
| PR10 | Dead branches and duplicate uplinks | simplify | small | S | low |
| PR11 | Owner decision: what the room/group path costs for one room of two | simplify | about 2300 lines | L | loses features |

### PR1. A STOP waits behind a sysop in flight
- `ctl_submit_` (`hub:lora_client/lora_client_delivery.cpp:213-225`) queues every request that is not "cover op over cover op" (`admitControl`, `DeliveryPolicy.h:346`).
- Sysops (status, mode, debug, sense mode, OTA, nightly SLEEP) use 4 retries of 3 s or more (`kControlMaxRetries`, `kControlWaitMs`). One lost sysop ack therefore holds a later STOP for several seconds, up to about 15 s or more.
- With 4 requests waiting and no cover op among them, the STOP is refused outright (`ctl_enqueue_`, `ControlQueue::Push::Full`).
- This also applies to the room path's unicast and fallback members.
- **Fix:** let STOP preempt: start it at once, and requeue (or for OTA, leave unresolved) the sysop. Check that the immediate-STOP change now being built does not sit behind the same gate.

### PR2. A room STOP skips a member in re-login
- `group_view` reports `session_ok = confirmed && !relogin_pending` (`lora_client_group.cpp:24`). `classify` returns `NoSession` (`GroupPlan.h:104`), so that member gets no placed copy and no unicast (`GroupCoordinator.cpp:307` sends only `Disp::Unicast`).
- The room result is still `Sent`, so `issue()` does not fall back (`GroupHubHost.cpp:153-171`).
- `purgeCover` runs only for framed members. A move for that member that is `deferred_until_login` therefore survives, and runs **after** the room STOP.
- The node keeps its room key until it accepts the new LOGIN, so a group copy would still reach it.
- **Fix:** for STOP, classify by key and grid, not by session. For every command, purge the member's older cover op even when the member is not framed. Add a test with a member in re-login.

### PR3. Remove `request_register` for provisioned nodes
- Today, on a changed config hash: LOGIN(`request_register`) → REGISTER → LOGIN → acked config push.
- For a provisioned node the REGISTER only *defers* the push until a session is confirmed (`lora_client_session.cpp:880-900`, `send_deferred_config_push_` at `:185`). A normal LOGIN already gives that session.
- The detour also needs `schedule_config_sync_relogin_` (a re-LOGIN only to set the flag, `:1121-1140`), the `session_request_register` deadlock guard (`:606`) and `config_push_pending_` bookkeeping. It was the path behind the 368 s login in `hub-to-node-issues-2026-11.md`.
- **Proposal:** at session confirm, if `!config_synced_`, push ClientConfig and CoverConfig acked. REGISTER stays for unprovisioned nodes and nodes that have no session.
- **Lost:** nothing found. Old node firmware keeps working, since the flag is simply never set. Unprovisioned bootstrap is unchanged. Estimated removal 80-150 hub lines, plus proto field 2 reserved.
- **Related:** the hub already hash-gates the push (`restore_config_sync_`, `lora_client.cpp:193`), so no new version field is needed.

### PR4. `hub_rebooted` is a constant
- `do_login_and_arm_retry` sets `login_acked = false` (`lora_client_session.cpp:281`) before `send_login`, which sends `hub_rebooted = !login_acked` (`:619`). The comment at `:609-618` says the opposite.
- Known as step-2 review F5 and worked around by re-installing the group key (concept, line 174). **New:** the same bit also demotes a Mode B node on every re-login (`node:SessionEntity.cpp:505`), and clears all three `cmd_id` guards (`MacReceiver.cpp:1255-1264`).
- **Fix:** a separate "no session confirmed since hub boot" flag. About 5 lines and one test. Then a re-login keeps grid, key and guards.
- **Alternative:** seed the hub's `cmd_id` counter from wall time or a boot counter, so ids never restart and the guard reset can go. The bit then only demotes, which the startup demote sweep already does.

### PR5. Make listen-while-moving and the immediate STOP unconditional
- `CONFIG_BLINDS_RX_WHILE_MOVING` defaults to `n` (`node:Kconfig`), and the hub has a YAML `immediate_stop` (`lora_group/__init__.py:34`).
- This has already failed once: fw 1.1.87 shipped without the option (project-state 7b, "Listen-while-moving was missing").
- **Proposal:** delete both switches and the `feature` parameter of `RxMovePolicy.h`. The unicast immediate STOP now being built should use the same send function as the room STOP, not a second path.
- **Lost:** the option to trade STOP latency for receive current during moves. Removes about 40 lines.
- **Keep** the mark-placed STOP copies: a member holding a group start (up to 5 s) is not yet moving, so it does not listen continuously.

### PR6. Bench and debug surface
The production YAML has about 440 of its roughly 1430 non-blank lines in bench scripts and buttons (`loradevices.yml:307` onwards).

| item | proposal | size | lost |
|---|---|---|---|
| CAD probe test (`CadProbe.h`, `runCadProbe`, `ModeTest.cadProbe`, `CadProbeClass`, hub table, 6 buttons, 4 scripts) | delete: it served the channel-sense design, now shipped | about 400 lines | ability to re-measure; recoverable from git |
| Channel sense modes (`CMD_DEBUG_SENSE_*`, 6 buttons, `chansense::Mode`) | delete, keep CAD+RSSI | about 80 lines | live A/B comparison |
| ModeTest and MAC ping (`lora_client_bench.cpp` 937, `BenchStreams.h` 255, `BenchTools` about 770, `ModeTestPolicy.h` 536, `MacSublayers.h` 106) | compile-time bench option and a YAML package (`!include`) | about 2800 lines out of production | nothing on the bench; needed for the planned RF on-time work |
| Debug idle current, trace arm, dry run (12 buttons) | move to the same YAML package | about 60 YAML lines | buttons in the normal UI |

With the bench compiled out, `MacControl`, `MAC_CONFIG` and the "MAC-2 off for control frames" path are absent from deployed nodes. That also shrinks the attack surface.

### PR7. Shrink the MAC ACK
- Every ack carries the full `PhaseReport`, including group acks (`node:TelemetryBuilder.cpp:225-248`).
- `errUs`, `spreadUs` and `ppmEstimate` are `int32` (`blinds.proto:446-450`), so a negative value is a 10-byte varint. The shared `mac_ack` vector shows it: 25 body bytes, 49 on air (`MacWireVectors.h:50`).
- With two or three negative values plus `key_id`, an ack is about 64 B, about 44 ms at the uplink preamble (computed). That is above `kAckAirUs = 40 ms` (`GroupStagger.h`) and close to the 50 ms slot.
- Performance review (c) noted the varint cost. The slot was widened; the encoding is unchanged.
- **Proposal:** new `sint32` fields (do not retype the old numbers), and omit `phase` from group acks, or reduce it to `timedRxActive` and `demotionReason`. Result: about 26-38 B, 25-30 ms.
- **Lost:** phase evidence from group acks only; unicast acks and beacons still carry it. Both ends and the vectors change.

### PR8. One LOGIN recovery strategy instead of four
- In use now: aimed-at-uplink LOGIN, REGISTER-placed/unplaced alternation, 4-step LOGIN phase sweep, the startup demote sweep (`lora_client_timing.cpp:366-400`), plus the onboarding gate.
- The demote sweep should make the LOGIN sweep unnecessary, but the node honours GridDemote only once per hour (`MacManagement.h:127`), so a second hub restart within the hour is ignored.
- **Proposal:** lower the limit to about 60 s, then delete the LOGIN phase sweep (`sweep_base_us_`, `send_swept_`, `kFastLoginRetries`). With PR3 the REGISTER alternation also becomes rare.
- **Risk:** a forged GridDemote every minute keeps a node in Mode A (more power only; a jammer can do worse). Verify with the restart soak before deleting anything.
- **Lost:** recovery for a node that missed all 4 demote bursts; it then relies on the ordinary ladder and its own demotion.

### PR9. TX pool too small for large rooms
- A STOP with `immediate_stop` queues one immediate and one train copy per placed member in one call (`GroupCoordinator.cpp`, the `immediate` and `placed_order` loops). The pool holds 8 (`tx_pool.h:26`), `kMaxMembers` is 6.
- From 5 members, train copies are likely refused, including the answered last copy, and the members go straight to unicast fallback. At 4 members no repeats fit. Not tested.
- **Fix:** with PR5, send immediate copies only to members believed moving, or one immediate copy per burst of slots; or size the pool as 2 x `kMaxMembers` + 2. Add a 6-member STOP test with the real pool size.

### PR10. Small items
- `const bool train = true;` (`GroupCoordinator.cpp:123`): every `!train` branch is dead, and so is `nextClearT0`'s reply-window argument. About 15 lines.
- The node answers a LOGIN with both a wake beacon and `ClientAvailable` (`node:SessionEntity.cpp:432-433`, `:514-520`). The hub accepts any session uplink as the login ack. Drop `ClientAvailable` (reserve the case): one uplink less per login and one collision chance less when two nodes onboard.
- `ScheduleEntry.kind` is display only and travels to the node. Reserve it if the hub does not need it echoed.
- The Wi-Fi password is also a literal Kconfig default in the tracked `node:Kconfig:84` (D10 covered `sdkconfig` only). Replace it with an empty default if the earlier "ignore" did not mean this too.

### PR11. Owner decision: the group path
- Room files alone: about 2300 lines (`Group*`, `lora_group/`, `lora_client_group.cpp`, node `Group*.h`), plus its own counter space, key install channel, two extra `cmd_id` guards, ack `key_id`, slot scheme, fallback and purge rules. It serves one room of two blinds.
- What it buys: a common start of the two motors, and one command whose acks do not collide. With listen-while-moving, two unicast immediate STOPs about 50 ms apart would also meet 2 s.
- Not recommended for removal as things stand: the common start was asked for, and the path is verified on hardware. Raise it only if "no paths for one or two cases" outweighs the common start. If it stays, converge in one direction: one STOP send function and one preemption rule for unicast and group (PR1, PR2, PR5).

## Looked at, no change proposed
- **Header and tags:** 12 B header and 8 B CMAC are compact next to LoRaWAN (13 B overhead with a 4 B MIC, no burst fields). The longer tag is worth its cost.
- **Modes A, B, C:** they map to LoRaWAN A/B-like behaviour for different power budgets. Listen-while-moving is in effect a temporary Class C. None is redundant today; Mode B's power benefit is still the thing to prove.
- **17-copy burst vs one long preamble** (wake-on-radio, as in FLiRS or CSL): a single long-preamble frame would remove the per-copy restamp and retag and the burst dedupe classes. It would also keep every sleeping node in RX for up to 1.5 s on each frame addressed to another node, and changes the timing reference. Not measured; not recommended without a bench comparison.
- **Multicast:** acked, slotted group commands with a unicast fallback go beyond LoRaWAN multicast (unacked). That is appropriate for actuators.
- **Security:** nothing new that outweighs H5. LOGIN has no freshness beyond the 8-entry superseded-nonce ring (known, review H2); a captured older LOGIN can desynchronise a node until the hub re-logs it in. After PR4, a replayed re-LOGIN would no longer carry the bit that clears the guards and demotes.

## Suggested order
PR1, PR2 and PR4 (small, serve the STOP goal), then PR5 together with the immediate-STOP change, PR6, PR3 and PR8 (verify with the restart soak), and PR7 at the next lockstep wire change.
