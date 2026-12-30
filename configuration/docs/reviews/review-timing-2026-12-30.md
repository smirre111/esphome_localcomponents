# Review: slot timing work of 2026-12-30 and the open frame-timing problems

Read-only review. Nothing was built, flashed or run. Sources: hub `timing-fixes-tests` at `b656ba2` plus the uncommitted `nextClearT0ForSlotUs` change in progress; node `timing-fixes` at `3684ba0`. Logs: `logs/20261230_094014_ulparr`, `20261230_114953_ulprun`, `20261230_125544_acq121` and `20261230_161451_traffic121`.

Tags: **[V]** = verified, with how; **[I]** = inferred from code or arithmetic, not measured.

## Summary

- On an idle node 2, slot timing is now under 1 ms once its clock rate is known. Every beacon in the acq121 and traffic runs was under 1 ms. The tracking residuals are at the beacon measurement noise (about ±0.25 ms).
- The open problems are mostly not in microsecond timing. They are in the hub's **ordering rule** and in what the node **forgets after a reboot**:
  1. An unplaced burst is released straight over frames that were already placed. All 13 `placed late` events of the traffic run fall into this class.
  2. The node relearns its clock rate after every reboot and every deep-sleep wake. Until then, timing is 2 to 3 ms off.
- For the 2 s STOP goal, the binding terms are queueing behind a burst and a single copy that goes out off its mark. Slot accuracy is not the limit.

## Findings, ranked

### F1. Unplaced bursts are released over placed frames [V]

**Mechanism [V, code].**
- `txqueue::Queue::popDue` makes an unplaced frame (`earliest_us = 0`) eligible at once.
- A placed frame becomes eligible only `kPrepareLeadUs` (15 ms) before its instant.
- Whenever the send task is free, it therefore starts any queued unplaced burst. A 17-copy burst takes 1.45 s, plus the 400 ms `postTxHoldMs` hold during which `sendTask` serves nothing.
- `TxScheduler::deferred_start` (`tx_scheduler.h:205`) checks **only the listen windows**: `after_listen_locked_` returns `now_us` when no window is in the way. The placed reservations (`reservations_`, `placed_busy_until_us_`) are consulted only by placements (`first_clear`), never when an unplaced burst is released.

**Every `placed late` of the traffic run, traced [V, hub.log TRACE/stamped-frame lines].** The counters reset at each hub restart. There are 13 events in total:

| When | Count | What was displaced | By what |
|---|---|---|---|
| 16:37:47 | 2 (1.67 s, 216 ms) | node 1 warm-up marks 78 and 79 (t0 168.6 s, 170.1 s); they went out 47 ms apart | ModeTest STOP burst, fcnt 104 |
| 16:38:55 | 1 (753 ms) | node 2 mark 79 (t0 237694172; TX write at 238452504) | ModeTest STOP burst, started 236554370 |
| 16:44:40, 16:51:39 | 1 each (1.37 s, 0.90 s) | node 1 warm-up marks | ModeTest STOP burst (STOP logged 2 s earlier each time) |
| 16:43:35 | 1 (734 ms) | **node 2's placed TimeSync** (placed 1312 ms out at 16:43:32.954) | node 1's ModeTest START burst: TX writes 95534560 to 96987117; the TimeSync then left at 97433518 |
| at each boot | 3, 2, 2 (692, 426, 424 ms) | not fully traceable: the API log starts about 6 s after boot | see the next paragraph |

**The boot events [I].** At 16:35:05 a LOGIN aimed at node 1's receive window (`send_on_uplink_mark`, single copy) was queued while the boot bursts ran. The burst went out first, and a one-copy LOGIN followed about 2 s later (16:35:07.235). The 424 to 426 ms values are about the 400 ms post-burst hold. Both fit the same class: aimed, swept or placed frames whose placement does not check the calendar, or which fall due inside the hold.

**Correction to an earlier review.** `review-slot-design-2026-12-28.md` S4 says of `reserve_placed`/`reserve_listen`: "bursts respect them". That holds for the listen windows only.

**Why it matters.**
- *Measurement.* Five of the 13 are ModeTest leftovers. They are harmless to the clock, because late copies lose the mark claim and are stamped. They do waste air.
- *Commands to a Mode B node.* The 16:43:35 case is real traffic: one node's burst displaced another node's placed command-path frame. A placed **single shot** displaced by more than the 14 ms guard is still sent, off its mark (`burstClaimsMark_` sends it with `on_mark` false), at an instant when an idle Mode B node is not listening. The command is then lost until the ack wait expires and the retry is placed on a later mark, which costs about 1.5 s or more [I].
- *Beacons.* These are placed frames too. A beacon displaced the same way is missed by every node. None was in these runs [V: all 7 beacons -240 to +89 µs on air].
- *Production.* Unplaced bursts are routine there: commands and config to Mode A nodes, the Mode B supervisor's warm-up START/STOP bursts after every hub restart or node wake, LOGIN/REGISTER and the demote sweep, GridSync withdrawals, and the burst part of a room command.

**Fix.** Make the release rule symmetric with the placement rule:
- An unplaced burst whose span `[now, burstEnd(now)]` overlaps a live placed reservation is not eligible until that reservation ends.
- Check this at pop time as well as in `send()`, because placements arrive after the burst was accepted. `deferred_start` already has the loop for listen windows; extend it to `reservations_`.
- **Starvation guard.** ModeTest marks every round would otherwise hold a burst forever. Give bench and measurement placements a "yields to bursts" flag (they are Background traffic). Also cancel the stream's queued marks when ModeTest stops: give the stream a supersede key, so leftovers are dropped instead of sent 1.7 s late.
- **A placed single copy that misses its instant by more than the guard.** Drop it and hand it back to delivery for an immediate re-place on the next clear mark. Sending it off-mark reaches nobody.

Host tests: reproduce 16:43:35 (placed TimeSync, then an unplaced burst accepted 130 ms later) and 16:37:47 (marks queued, then the stream's stop burst).

### F2. A STOP can queue behind a burst on the air for up to about 1.85 s [I, code]

- `send_stop_now_` (`lora_client_delivery.cpp:100`) and `GroupCoordinator::planImmediate_` place the immediate STOP at `now + kImmediateLeadUs` (30 ms). Neither checks the calendar.
- The send task is serial. If a burst for another node, a warm-up START/STOP, a login or the demote sweep is on the air, the immediate copy waits for the rest of it plus the 400 ms hold.
- Supersession aborts a running burst only for the **same** node (`is_current` between copies).
- The STOP budget in `review-slot-design-2026-12-28.md` S10 (about 0.7 s) leaves this term out. With a fade of 0.5 to 1.8 s (the two figures recorded on 2026-12-21 and in S10 disagree, so reconcile them), the 2 s goal fails whenever a burst is running.

**Proposal.** Interleave urgent single copies into the gaps of a running burst:
- The stride is 88 ms and a copy of about 40 B is about 20 ms on air at SF7/BW500, which leaves about 65 ms per gap [I, airtime arithmetic].
- A moving node listens continuously (`RxMovePolicy.h`, now unconditional), so it needs no mark.
- `sendPacketBurst` already runs a check between copies (supersession). Add "an urgent copy is due" there and send it in the gap. The burst's own copies keep their instants, so its geometry (`burstIndex × stride`) is untouched.
- The cost is about 20 ms of the hub's listen time in that gap.

This, together with F1, is worth more to the STOP goal than further sub-millisecond work.

### F3. On-mark late: mechanism confirmed, the fix point is right; add a margin [V]

**Trace [V].**
- Node 1 mark `t0 = 99599432`. Prepare at 99591549, only 3.7 ms before the fire instant.
- TX write at 99599513, which is 4.24 ms after the fire instant 99595272. That is exactly the counter's `last 4241 us`.
- The ModeTest tick fell about 10 ms before node 1's T0. The mark chosen was therefore about 6 ms out, inside the prepare lead, and `stampCopy_` pushed the copy to `now + kStampLeadUs` (10 ms).
- The timer stream keeps its phase to the round, so it repeated for the whole warm-up.

**Effect on the node clock: none [V].**
- The copies are stamped with the instant they really left.
- Node 1's warm-up report after the 22 late marks read phase p50 312 µs, p99 989 µs. The warm-up without late marks (16:44:37) read p50 310 µs, p99 891 µs.
- So the cost was placement accuracy (about 4 ms of the 14 ms guard), not clock damage.

**The fix point (five-argument `nextClearT0ForSlotUs`, now searching from `now + kPrepareLeadUs + kDownlinkPreambleToT0Us`) is right, and it covers every live placement [V].**
- The two-argument overload is reached only from `msUntilNextClearT0`, which has no caller: dead code, so delete it.
- Every producer of placed frames goes through the five-argument form: `send_aligned` (commands, TimeSync, ScheduleConfig via `next_placement_t0`), GridSync (`grid_sync_planned_t0_` → `nextPlacementT0_`), the bench streams, and room trains (`group_next_mark` → `next_placement_t0`).
- Already correct: `send_on_uplink_mark`, `send_burst_on_uplink_mark`, `send_burst_at_phase` and the Class A path add `kPrepareLeadUs` themselves.
- The beacon refuses a lead under 15 ms in `beacon_due_`. In practice it is queued about a round ahead.

**What the fix does not cover.**
- *No margin.* The new test pins the boundary at exactly 0 µs of slack. Between choosing T0 and `send()` a producer still builds, seals and sometimes NVS-saves: GridSync chooses its T0 in `encode_grid_sync_` before the frame is packed and sealed, and the logs show `NVS save` lines next to placements. On the hub the hand-off to the send task (same priority as the loop on core 1) adds up to a tick. Use a few ms of margin.
- *No counter at the source.* Count, in `send()`, any placed frame accepted with `earliest_us < now + kPrepareLeadUs`, by producer. The next instance of this class then shows where it starts rather than as `on-mark late`.
- *A late unstamped frame still claims its mark.* `tx_mark_late_` counts copies more than 3 ms late, but a placed frame below the 14 ms guard keeps its mark claim. That is harmless for stamped frames. For an unstamped one (the beacon declares its round and is not stamped) a few ms late would teach the node a wrong offset. The beacon's own lead check keeps this from happening today. Keep it, or drop the mark claim when a copy is more than 3 ms late.
- `tx_mark_late_` measures from the TX write (`last_fire_us_`), about 440 µs before the air start. The air-time lateness is therefore the counter plus about 0.44 ms. Minor.

### F4. The node forgets its clock rate at every reboot and every deep-sleep wake [V code; V logs]

- `clock_rate_ppb_` is a plain member of `Mac0Access` (`Mac0Access.h:191`), not in RTC memory.
- Until the first beacon after a GridSync the node runs at rate 0 against a crystal that is +9.2 to +10.1 ppm off. That is up to 3.3 ms at a beacon interval of 349.5 s.
- Logs [V]: the first beacon read +3121 µs (ulparr) and +2384 µs (ulprun). In acq121 it read +737 µs only because the beacon came 88 s after the GridSync.
- Production nodes deep-sleep every night, so every wake starts with about 6 minutes above 1 ms.
- **Fix.** Keep the learned rate in `RTC_DATA_ATTR`: it survives deep sleep and soft resets, and needs no NVS change. Seed `clock_rate_ppb_` from it, treat it as "rate known, acquisition still runs", and leave the three-beacon acquisition to refine it.
  - Node 2's rate has stayed within about ±1 ppm across days, so a stale rate gives at most about 0.35 ms at the first beacon.
  - A new RTC variable moves the RTC layout. Check the OTA position-loss trap (fixed in 1.1.61) before any OTA.
- **Related [V code, I effect].** At beacon 1, the rate is the residual over the GridSync → beacon-1 span, taken whole. The error scales with 1/span: a 0.28 ms anchor error over 88 s is 3.2 ppm, which is about 1.1 ms by beacon 2. In acq121 it was 1.1 ppm, and beacon 2 still read +480 µs. With a seeded rate, beacon 1 should not overwrite it from a span under about 300 s.

### F5. RateFit can override the beacon loop's rate [V code; latent]

- `learnRateFromStamped_` replaces `clock_rate_ppb_` and the anchor whenever the stamped-frame fit differs by more than 1 ppm. The fit needs 8 points, 300 s and a standard error of 1.5 ppm or less.
- The tracking loop holds the rate to about 0.1 to 0.2 ppm. In the traffic run the rate moved between +9195 and +9309 ppb across four beacons, with per-beacon residuals of ±0.56 to 0.92 ppm, i.e. measurement noise [V].
- A fit with σ = 1.5 ppm overriding that is a downgrade. Stamped frames also come in correlated bursts: the 2026-12-29 note records a 128 s fit that was 4 ppm off.
- It did not fire in any of today's logs [V: no `from N stamped frames` line]. ModeTest runs and restarts reset it before it reached 300 s. Under steady production traffic it would.
- Five mechanisms steer the same anchor and rate: GridSync, the provisional resolve, the beacon acquisition and PI loop, RateFit, and trial re-centring.
- **Fix.** Allow RateFit only before beacon acquisition is done, or require its σ to beat the loop's and `|step| > 3σ`. Log every override.

### F6. The co-processor (ULP) arrival stamp works; its cost and side effects are open [V code; I effects]

**Works [V, notes and logs].**
- 91/94, 15/16 and 29/29 frames had a reading.
- Samples against their neighbours fall within -0.21 to +0.35 ms.
- The logic is sound: one edge only, a 10 ms age limit, the fixed correction as fallback, and a boot check that the program runs through a light sleep.

**Open points.**
- **Power, continuous rather than per window [V code].** `init()` sets `ESP_PD_DOMAIN_RTC_PERIPH` and `RC_FAST` to ON once, for every light sleep, not only while a receive window is open. `stop()` does not revert it. Only `beforeDeepSleep()` does, and that path has not been exercised on hardware in these runs.
  Measure three builds under the production profile: baseline, the ULP option, and `CONFIG_BLINDS_DIAG_AWAKE_RX` (no light sleep while a window is open, already the rule for beacon windows). A Mode B window is 29.4 ms per 1.5 s (1.96 %), so staying awake for it may cost no more than the ULP option. It also needs no RTC-memory change, no 16-bit counter with its 0.5 s span limit, and no extra program, and node 1 could get it by OTA [I].
- **Not reproducible from the tracked config [V].** `CONFIG_BLINDS_ULP_ARRIVAL_STAMP` is default off, and the tracked `sdkconfig` has `CONFIG_ULP_COPROC_ENABLED` unset. Node 2's running build exists only in `C:\hsnode_121`. A rebuild from the tree silently drops the option.
- **RTC layout [V Kconfig help].** The option reserves RTC slow memory, "which moves what else is stored there". Treat switching it on or off like any RTC layout change before an OTA.
- **The fallback constant does not fit this sleep configuration [I].** With RC_FAST kept on, the measured wake delay is a median of 1640 µs (p90 3050). The 2350 µs fallback was measured in the normal configuration. The difference, about 0.7 ms, is roughly what the 8 MHz oscillator's start-up wait would add when it is off. The few frames without a reading in ULP builds are therefore biased by about -0.7 ms. That is rare (3 to 6 %), but use a separate constant, or skip those samples.
- **Loop period [I].** It is averaged over the whole window (`(t1 - t0) / loops`), while the age spans the wake transition. If the RC_FAST frequency shifts between the sleep and awake supply levels, the age error is about age × Δf/f, around 0.05 to 0.15 ms at a few percent. The neighbour comparison above bounds it at roughly that. Acceptable.

### F7. The fixed wake correction is wrong for builds without the co-processor [V notes]

- Corrected stamps spread from -1.6 to +3.5 ms (2026-12-29 analysis), and the wake delay is not constant (ULP data: p10 1597 µs, p90 3050 µs, max 5126 µs).
- For node 1 and any build without the ULP option, do not correct wake-delayed stamps. Exclude them from the phase statistics and from RateFit, and keep the windows that matter (beacons, already done) awake.
- Node 1 (fw 1.1.89, none of today's node changes) read warm-up phase p99 of 789, 891 and 989 µs today [V ModeTest reports]. That is at the 1 ms line.

### F8. Tracking loop and acquisition: fine, on thin evidence [V logs; I statistics]

- Three-beacon acquisition on hardware: one run, five beacons, all under 1 ms. The offline replay agrees.
- Tracking: beacon errors alternate in sign (+257, -95, +272, -150 µs). That is what a proportional gain of 1/2 does with white measurement noise: half of each beacon's noise goes into the anchor, about 0.1 ms. That is acceptable for 1 ms. A gain of 1/4 would halve it at the cost of a slower step response. Not urgent.
- "First after time sync" beacons after the three restarts: +288, -226 and +160 µs [V].

### F9. Still unmeasured

- Timing during motor moves on the new stack. The DFS/`esp_timer` error of about 2450 ppm during moves is in review S3; that review proposed an APB lock, and whether it was built is not stated in the notes.
- Node 1.
- A full night: deep sleep with the ULP option, then the morning re-acquisition.
- Co-processor current.
- Uplink placement as the hub sees it under load.
- A run long enough for a tail claim. 3000 samples are needed for "99.9 % under 1 ms" (review S6). The acq121 and traffic runs together have about 12 beacons and about 40 frame samples.

## Errors or loose statements in existing notes

1. `review-slot-design-2026-12-28.md` S4, "bursts respect them": wrong for placed reservations (F1). Its S10 STOP budget omits queueing behind a burst on the air (F2).
2. `slot-design.md`, traffic-run note: "placed late 2 to 6 per restart … neither investigated". All 13 now classify (F1 table). Only one of them, 16:43:35, involved another node's command-path frame. Also, the "ModeTest STOP" in that note is the stream's stop burst, not a blind STOP. Say so, or readers will take it for STOP latency.
3. `slot-design.md` 4.7: the sentence "A Two modes." is garbled, and section 4.5 sits after 4.7.
4. `slot-design.md`, "the first rate, 11.28 ppm, came from one time sync frame": it comes from the GridSync → first-beacon span. The error depends on that span as much as on the frame (F4).
5. Finding 1 as stated ("searches from `now` without the preparation time") is correct. Add that the two-argument overload is dead code, so the five-argument fix covers every live placement.

## Recommended order

1. Finish the on-mark fix with a few ms of margin, the per-producer "handed over late" counter in `send()`, and deletion of the dead overload. This is small and in progress.
2. Release rule (F1): unplaced bursts respect placed reservations at pop time; bench marks yield; ModeTest stop cancels its queued marks; a single shot late beyond the guard is re-placed rather than sent off-mark. Add host tests for 16:43:35 and 16:37:47.
3. STOP interleaving into the gaps of a running burst (F2). Then run slot-design section 7 step 5: STOPs at random times during moves and during other nodes' bursts.
4. Node: keep the rate in RTC memory across deep sleep, and do not let beacon 1 overwrite it from a short span (F4). Gate RateFit (F5). One node build, with host tests in the existing `unit_mac0_access_test`.
5. Power: baseline vs ULP option vs awake-in-window, then choose. Put the chosen option in the tracked `sdkconfig` and check the RTC layout before any OTA to node 1 (F6).
6. Measure what is listed in F9, with node 1 included once it runs the chosen build.
