# Review: Mode B status probe, warm-up tally, STOP in burst gaps (2026-12-31)

Read-only review. Nothing was flashed, sent or committed. No connection was made to the hub or to COM6.

**Sources**
- Hub `timing-fixes-tests`: `7d279e9` (status probe), `b8e5711` (tally), `c4accd0` (STOP in gaps), with `a1095ce` as context.
- Node `timing-fixes`: `c23638b` (vendored `TxQueue.h`) and `48a8ce3` (fw 1.1.89, node 1).
- Logs, read only: `logs/20261231_090620_tally`, the running `logs/20261231_101124_probe`, `logs/20261228_102414_stop189_motor` and `logs/20261230_224936_gapstop`.
- Earlier review: `review-timing-2026-12-30.md`. F1 and F3 there are not repeated here.

**Experiments.** All ran on a scratch copy (`local_components` + `tests/proto_sim`, built in WSL `~/psbuild_review`). Tracked files were not touched.
- Hub suite against the node tree: every existing test passed. 2115 tests ran. `layer_lint_hub` and `restart_soak_selftest` cannot run from the copy because `tools/` was not copied.
- Two review tests were added. Both fail as intended (F2).
- Seven mutations of the probe code were run.
- A gap-fit calculation was run with the hub's own `txqueue::Queue::popInGap` and `loratiming` air times (F1).

Tags: **[V]** = verified, and how; **[I]** = inferred from code or arithmetic, not measured.

## Verdict

| Commit | Keep on the hub | Push |
|---|---|---|
| `b8e5711` tally | yes | yes |
| `7d279e9` probe | yes | after F2's small guard and F3's log line, or with F2 recorded as a known issue (it predates the probe for ordinary sysops) |
| `c4accd0` gap STOP | yes (harmless) | yes, but **do not count it as progress on the 2 s STOP goal**. On real air times it almost never fires (F1). |

No finding makes the running hub worse than the build before it, except the narrow reorder in F4. The goal "STOP halts every blind within 2 s" is still not met while another node's burst is on the air.

## Findings, ranked

### F1. A STOP almost never fits a real burst gap (should fix) [V arithmetic, I for the overhead]

**Where.** `lora_tracker.cpp:658-680` (`sendUrgentInGap_`: deadline `next_copy_us - kStampLeadUs`, lead `kStampLeadUs`), `lora_tracker.cpp:1331-1336` (`next_copy_us`), `TxQueue.h:160-179` (`popInGap`).

**Arithmetic.** A gap copy must start at least 10 ms after "now" (`kStampLeadUs`) and end at least 10 ms before the next copy. The stride is 88 ms. Air times at SF7/BW500/CR4/8 come from `LoraTiming.h`, which pins them with `static_assert`:
- 40 B: 30.8 ms
- 42 B: 32.8 ms
- 44 or 45 B: 34.9 ms
- 57 B: 41.0 ms
- 61 B: 43.1 ms

On-air sizes from the logs: a cover STOP is 45 B (`stop189_motor`). Most burst frames are 40 to 44 B; GridSync is 57 to 61 B; ScheduleConfig is 91 to 95 B.

`popInGap` was run with these numbers. ε is the time from the burst copy's TxDone to the `pop_in_gap` call (TxDone poll, `noteTxAccuracy_`, `lora_receive`, the mutex).

| Burst | Copy size | Result |
|---|---|---|
| Placed | ≤ 40 B | fits, ε ≤ 1 ms |
| Placed | 42 B | fits only when ε < 0.3 ms |
| Placed | ≥ 44 B | never fits: another node's cover-op burst, GridSync, ScheduleConfig |
| Unplaced | any, gaps after copy 1 to 15 | never fits. Copy k leaves at `wake + k·88 ms + 10 ms` (the stamp lead), but the deadline is taken from `wake + (k+1)·88 ms`, so 20 ms of every gap is lost. |
| Unplaced | any, gap after copy 0 | fits. `wake_us` is taken after copy 0's TxDone. That is one gap of sixteen, about 3 % of the burst. |

The earlier review's F2 premise was "40 B is about 20 ms on air, about 65 ms per gap". That figure is wrong: 40 B is 30.8 ms.

**Why the tests did not show it.** The `RealTrackerGap` rig gives every copy zero air time and uses a 45 ms stride ("a copy takes no air time and vTaskDelay no time"). The tests pin the control flow. They cannot pin feasibility.

**Failure scenario.** Node 1 (Mode A or burst fallback) gets an OPEN burst; a placed 45 B frame takes 1.45 s. The user presses STOP for node 2, whose motor is running.
- The immediate STOP copy finds no gap that fits.
- It waits for the end of the burst.
- `holdAfterBurst_` then lets it go.
- Total: up to about 1.45 s of queueing, plus the 0.5 to 1.8 s fade. That is over 2 s, the same as before `c4accd0`.

**Fix.**
1. Send the gap copy **unstamped** (`fire_stamp` off for that copy). A moving node listens continuously, and the stamp is what costs the 10 ms start lead. Fire it at once.
2. Base the end margin on the next copy's real prepare need (radio start 0.44 ms plus the SPI prepare, a few ms), not on `kStampLeadUs`.
3. For unplaced bursts, compute `next_copy_us` as `wake + (k+1)·stride + kStampLeadUs` when the copies are stamped.

With items 1 and 2, a 45 B STOP behind a 45 B burst needs about 34.9 + ε + 1 + 34.9 ms, which is under 85 ms.

Pin it with a rig in which `lora_waitTxDone` advances the sim clock by `downlinkTimeOnAirUs(len)` and the stride is 88 ms. The real check is slot-design section 7 step 5 on hardware.

### F2. A sysop between a room command and its unicast fallback makes the fallback unsendable (should fix; the probe makes it automatic) [V host test]

**Where.**
- `lora_client_delivery.cpp:284`: `generation = forced_cmd_id` when one is given.
- `lora_client_group.cpp:66-84`: the fallback is submitted under the room's `cmd_id`.
- `TxQueue.h:309-318`: `isCurrent` is `gen >= newest`.
- `lora_client.cpp:2189-2192`: the probe's busy check does not look at pending room commands.

**Mechanism.**
1. A room command takes `cmd_id` G.
2. Before its fallback (about 1.5 s of burst + reply, plus a grace of 1 s for a STOP or 2 s for a move), the supervisor's Succeeded tick sends the probe, which takes P = `next_cmd_id()` > G. The tracker notes (key 18, P).
3. The member that missed the group frame gets the fallback. `group_send_fallback` sees a sysop in flight, not a cover op, so it submits. The probe is quiet, so the fallback replaces it with generation **G < P**.
4. `serviceTxQueue` and `sendGapCopy_` drop every copy of the fallback as superseded.
5. The ladder runs with nothing on the air and ends in "Tracked op not acknowledged — marking failed" (session kept). The blind ignores the room command. For a room STOP, that blind runs to its end stop.

**Verified.**
- `ReviewProbe.AProbeBetweenARoomCommandAndItsFallbackSupersedesTheFallback` (scratch `group_host_test.cpp`) feeds the shim tracker's recorded policies into a real `txqueue::SupersedeTable`. Result: `isCurrent(18, G)` is false.
- `ReviewProbe.PreExistingARealSysopBetweenARoomCommandAndItsFallbackDoesTheSame` shows the same outcome with a debug sysop. There the fallback waits in `ctl_queue_` and starts after the sysop's ack. **The bug predates `7d279e9`.** The probe adds an automatic trigger. The node side is not involved: its sysop guard is separate (`FrameAdmission.h` `unicastCmdIdAlreadyHandled`).

**How likely.** It needs a Succeeded tick within about 3 to 4 s after a room command, and a member that missed the group frame. That is rare, but silent apart from the failed-command flag.

**Fix.** Separate supersession from the wire identity:
- Give `ControlCommand` a `tx_gen` that is always `next_cmd_id()` (fresh, hub-wide, monotone).
- Keep `cmd_id = forced_cmd_id ?: tx_gen` on the wire.
- Use `tx_gen` in `tracked_op_policy_`.
- `group_purge_cover_op`'s `supersede(addr, G)` stays correct, because the purged cover op's `tx_gen` is below G.

Belt and braces: `mbs_ask_mode_` skips the probe while `GroupHubHost` has a pending entry naming this node. Add both review tests to the suite.

### F3. Nothing logs the probe's answer, and "phase report 0" is ambiguous (should fix, small) [V code; I cause]

**Where.** `lora_client.cpp:2246-2250`, `on_ctl_acked_` (`lora_client_delivery.cpp:168`).

The Succeeded line prints `have_phase_report && node_timed_rx`. "No report" and "the node reports it is not timed" both print 0. This morning's run (`20261231_090620_tally`) shows node 1 succeeding five times with `node phase report 0`, a new warm-up every about 6 min. The probe's ack updates the belief silently.

- If node 1 really holds Mode B and only the announcement was lost, the probe ends the loop.
- If node 1's own decision is "not timed" (a demotion reason on fw 1.1.89), the loop continues as before, now with one extra 17-copy burst per cycle. The logs would not tell the two cases apart.

**Fix.** When a quiet command is acked, log `timedrxactive` and `demotionreason` from the PhaseReport. Print the two parts of "phase report" separately (present / timed).

### F4. The listen after a burst can end before the STOP it ends for is eligible (minor) [I code]

**Where.** `lora_tracker.cpp:731-745` and `776-779`, `TxQueue.h:218-228`.

`holdAfterBurst_` returns as soon as an urgent copy is due before the end of the listen. `serviceTxQueue` then pops whatever is **eligible**. `send_stop_now_` places its copy at now + 30 ms, so it is eligible only 15 ms later.

**Failure scenario.** A placed burst (or an unplaced one queued earlier, which `held_` does not hold for a later-queued STOP) is eligible at that moment. It takes the radio, and the STOP waits for it. That is about 1.45 s for a placed burst of 44 B or more (F1). Before `c4accd0` the listen ran out and the STOP won on priority. An unplaced burst is mostly rescued by the gap after copy 0.

**Fix.** When ending early, wait until the urgent entry's `earliest_us - kPrepareLeadUs`. Or let `held_` hold any burst for an urgent entry that falls due within its air time, regardless of `seq`; it is a single copy, so this cannot starve.

### F5. A probe in flight is not purged by a room command and can delay a room STOP (minor) [I code]

**Where.** `lora_client_group.cpp:86-91` (purges cover ops only).

The probe goes out as a 17-copy burst: without a timed PhaseReport the node gets no single shot. If a room STOP is issued for a room containing that node while the probe burst is queued or on the air, the room frames wait behind it, since the gap rarely fits (F1).

**Fix.** A room command also cancels and supersedes a quiet probe of each member (it is only a question).

### F6. Gap copies ignore `expects_reply` and listen windows (minor) [I code]

**Where.** `lora_tracker.cpp:685-728`.

In practice only copies that expect no reply reach a gap:
- `send_stop_now_`
- group immediate copies and repeats

The tracked STOP and the train's last copy are placed past the running burst by the clear floor. A future producer could change that, and the node's ack would then meet the next burst copy, and Rule 4 would mark the node single-shot-unacked. Guard `gap_air_us` with `!tx_expects_reply` in `drainHandoffQueue_`.

### F7. Tally glue: lease loss is named by accident; the line repeats forever (minor) [V code]

**Where.** `lora_client.cpp:2214-2223` and `2203-2212`.
- `Warming` → lease lost returns `DropOut` with `commonGate` = `Ok`. `mbs_gate_name(Ok)` falls to `default`, which is "token lost". It is correct, but only because of where the default happens to be. Pass an explicit reason.
- After the first warm-up, the tally logs every 5 min for as long as the hub runs: 288 lines a day per node. Consider logging on change plus hourly.

### F8. Test gaps

- A mutation that sets `command_failed_` on a refused or abandoned probe (`lora_client_delivery.cpp:195`) **survives** all `ModeBProbeAsk` tests [V]. The other six mutations are killed:
  - `keep_session`
  - the warm-up hold-off
  - the failure flag on send, on ack and on give-up
  - the probe blocking a command

  Add an ACK_ERROR test.
- Missing:
  - SLEEP and OTA replacing a probe in flight (and OTA staying at-most-once)
  - a relogin during the probe's ladder
  - a late ack of a replaced probe not completing its replacement
  - the room-fallback case (F2)
  - a probe while a room command is pending
- `RealTrackerGap` needs air time and the 88 ms stride (F1).
- `ModeBTally` covers every exit of `Supervisor`. The listener tests cover the VerifyDropped and restart lines. The "warm-up abandoned (token lost)" glue line is not pinned.

## Item 1 in detail: the probe against the Control slot (checked)

**Sound [V code; tests where noted]:**
- **Replacement.** A real command replaces a quiet one through `ctl_begin_`: a new `next_cmd_id` generation above the probe's, and `forget_ack_ids`.
  - The probe's queued or running burst is superseded and cut at the next copy boundary (`lora_tracker.cpp:1296`).
  - A late probe ack no longer matches. Its PhaseReport is still taken (`dispatch_mac_payload_` notes it for every ack).
  - Test `ACoverOpGoesOutAtOnce…` covers this.
- **The queue.** The probe is sent only when `delivery_busy_()` is false and `ctl_queue_` is empty, so it is never queued. A command arriving while it flies does not queue behind it. Exception: a forced lower `cmd_id` (F2).
- **Relogin.** The probe uses `kSysopPolicy` with `keep_session` → `FailKeep`. A relogin during its ladder defers the retry (`DeferRelogin`) and re-packs it under the new session; a sysop is not at-most-once. At Succeeded, `session_ok` is true, so `deferred_until_login` cannot apply at submit time.
- **Sleep.**
  - The nightly SLEEP replaces a probe in flight at once (`try_start_sleep_` → `send_tracked_sysop_`).
  - A probe is never started while a SLEEP is in flight or queued (busy check).
  - `refuse_while_asleep_` cannot fire, because Succeeded requires `awake`.
  - `more_traffic_owed_` reads true while the probe awaits its ack. That only affects `sleepOk` in TimeSync, which matters to auto-mode nodes, and supervised nodes are never in auto mode.
- **OTA.** A probe is never started while an OTA is in flight. An OTA issued during a probe replaces it with a fresh request; the frame is cleared in `deliver`, so `resendable` and at-most-once are intact.
- **`command_failed_`.** Untouched by the probe on send, ack, give-up and abandon. Tests pin it, except abandon (F8).
- **Warm-ups.** No arbiter hold-off: `mbs_yield_to_op_` is skipped. `deliver`'s `yields_warmup` only reaches `yieldToOp`, a no-op in Idle.
- **Ack latency.** The probe is a burst, so `mark_us` is 0 and nothing is recorded in the latency history.
- **Node fw 1.1.89 (`48a8ce3`)** [V code]:
  - `CMD_STATUS` maps to `SYSCMD_STATUS`, returns `Executed` and is acked OK (`AppController.cpp:59`).
  - The ack carries `fillPhaseReport` → `timedrxactive = timedRxActive()` (`TelemetryBuilder.cpp ack_`).
  - The hub's `note_phase_report` sets `have_phase_report` and `node_timed_rx`, which `mbs_inputs_` reads as `promoted`, so `idle()` stops re-arming.
  - A lost ack is retransmitted, and the duplicate is re-acked with a freshly filled report.
  - The code paths are the same on fw 1.2.1 and node HEAD: `CmdDispatcher.cpp`, `AppController.cpp`, `TelemetryBuilder.cpp` and `FrameAdmission.h` are unchanged since `48a8ce3`.
- **Side effect on the node.** `SYSCMD_STATUS` calls `startBatteryMonitoring()` → `spawnTaskBatteryMonitor()`. The task already runs from boot, so this is one "already running — skipping spawn" warning on the node and nothing else.
- **The node's `cmd_id` guard.** A sysop moves only `last_sysop_cmd_id_`. Cover ops and group frames compare against the cover and group guards (`FrameAdmission.h:270-297`), so the probe's id never makes a later STOP or room command look stale on the node. Later sysops always take higher ids.

**Hub-only vs node change.** The hub fix is sound for the case it targets: a node in Mode B whose single, unconfirmed announcement (`CmdDispatcher::announceModeChangeIfPending`) was lost. It asks with an acked, retried request and needs no node update, which matters for node 1 (OTA only).

The opposite direction is covered elsewhere. A demotion announcement lost while the hub believes "timed" costs one unacked single shot; then Rule 4 puts the node back on bursts.

A node change is therefore optional. A cheap one is to repeat the announcement on the next one or two uplinks after a change: the PhaseReport already rides every beacon and ack. Do it only with the next planned OTA. First settle F3: whether node 1 really promotes is not established.

## Item 2: the tally (checked) [V code + `ModeBTally`]

`started` is counted only at Queued → Warming. Every exit from Warming or Verifying counts exactly one outcome:
- Warming: yield; lease lost; drop-out by gate; restart.
- Verifying: success; failure; drop-out by gate (`VerifyDropped`); restart.
- Queued: exits count nothing.

No assignment to `phase_` bypasses a count, so the invariant holds. The two new warnings appear on every path that ends silently; the restart path logs from `mbs_restart_`.

## Item 3: `c4accd0` beyond F1 (checked)

- **Threads.** `txqueue::Queue` is touched only on the send task: `drainHandoffQueue_`, `pop_in_gap` and `urgent_due_by` all run there. The supersession table and the calendar keep their mutex.
- **Gap copy handling.**
  - `sendGapCopy_` restores the burst's stamp accounting (`stamped_acc_`).
  - It leaves the calendar and `last_tx_expects_reply_` as they were.
  - It re-arms RX afterwards.
  - It drops a superseded copy, as the main path does.
- **Priority.** On a peek timeout, `sendUrgentInGap_` returns with the task at `kFirePriority`. This is harmless: the next step either blocks (`vTaskDelayUntil`) or reaches `firePacket`, which lowers it after the TX write.
- **Supersession.** A same-node STOP sent in a gap is followed at the next copy boundary by the existing abort of the superseded burst.
- **Node `c23638b`.** Only the `TxQueue.h` copy changed; node firmware does not use `popInGap`. `txqueue_drift_hub_vs_node` passes.

## Item 4: the 2 s STOP goal, what still defeats it

1. Any burst for another node on the air: F1 (gap rarely fits) and F4.
2. A STOP to a node off the grid is itself a 17-copy burst and is not gap-eligible (`c4accd0` notes say so).
3. A room STOP fallback lost to a sysop or probe issued after the room command (F2).
4. A probe burst queued before a room STOP (F5).
5. The fade of 0.5 to 1.8 s (two figures not yet reconciled, earlier review F2) leaves about 0.2 to 1.5 s for everything else.

## Could not check

- Anything on hardware:
  - The gap path has never fired on the air.
  - No probe was sent in the running `20261231_101124_probe` recording up to 10:37: both nodes reported themselves timed.
  - ε, the TxDone-to-gap overhead.
- Whether production command bursts to node 1 are placed or unplaced at each moment, and which frames the 40 B and 42 B bursts in the logs are.
- Node 1's real promotion state (no serial).
