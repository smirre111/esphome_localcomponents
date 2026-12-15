# Review (c): performance of the room group command (branch `group-wire`)

Read-only review, 2026-12-15. Hub `group-wire` at `63fa46d`, node `group-wire` at `a7dcecc` (fw 1.1.63; contains the NodeClock re-anchor `9e8da03`). Scope: node radio on-time (RX and TX), hub airtime and duty cycle, latency from command to motion, node CPU/motor behaviour, key install/rotation, fallback and retry waste. Inputs: `docs/subnet-groupcast-concept.md` sections 15-16, `docs/power-analysis.md`, `docs/reviews/2026-12-group-step2-opus.md` (F1-F12; nothing below repeats a finding that is already fixed there), and `git diff main...group-wire` in both repos.

Numbers marked **code** come from constants in the tree. Numbers marked **est.** are my estimates, with the assumption given. Nothing here was measured on hardware.

## 0. Verdict

- **Node energy: the feature is energy-neutral per command on interactive nodes.** A room command changes a member's radio-on time by about +10 ms RX (a longer frame) and about +2 ms TX (a longer ack), less the foreign bursts it no longer overhears. That is about 0.1 µAh against an interactive baseline of 28.8 mAh/day (measured, `power-analysis.md` section 3). Mode B's 1.96 % RX duty is untouched. The one node-energy item that matters is the **room key install sent on every wake of a deep-sleeping (auto-mode) member** (P3). It extends every auto wake and is useless, because a sleeping member is never served by the group path.
- **Hub airtime is the real gain.** A 2-member Mode A room uses one burst instead of two: 663 ms TX and 1.85 s of channel instead of 977 ms and 3.67 s. A 6-member room uses 663 ms / 1.85 s instead of 2.93 s / 11.0 s.
- **Latency is traded for simultaneity.** In Mode A the first blind moves about 1.0 s later than with a unicast, and the last blind moves earlier (2-member room: 1.77 s for both, against 0.82 s / 2.66 s). In Mode B the group path is **slower** than unicast, on average and in the worst case (2-member room: 2.50 s mean against about 1.9 s for the last unicast). Most of that is removable (P5, P6).
- **The start skew is not limited by radio or clock.** Stamp, T0 and crystal together contribute about 1-2 ms. The node software path adds about 10-20 ms (tick quantisation plus UART logging). The motor's 1000 ms PWM soft-start (30 % to 100 %, `MotorCtrl.h:39-41`) then adds tens to hundreds of ms before the blind visibly moves. Below about 20 ms, electrical-edge precision buys nothing visible.
- **Four timing defects waste airtime or break the start, and three of them are cheap to fix before hardware:**
  - **P1:** the ack stagger is quantised to the 100 Hz tick, and the slot (45 ms) is about the size of the real ack.
  - **P2:** `epoch_s` is the decision time, but the node checks it at receipt, so planning and queueing latency use up the 5 s tolerance.
  - **P4:** the burst start estimate ignores listen-window deferrals and placed frames. A late burst silently breaks the common start.
  - **F10** (last copy not staggered) is still open in the code.

## 1. The constants and what they give (arithmetic)

PHY (**code**, `LoraTiming.h:43-64`): SF7, BW 500 kHz, CR 4/8, CRC on, explicit header.
- Symbol time: T_sym = 2^7 / 500 kHz = 256 µs.
- Preamble to T0: downlink (12 symbols) (12·4+17)/4 · 256 = 4160 µs; uplink (8 symbols) 3136 µs.
- Symbol count: n_sym(PL) = 8 + ceil((8·PL − 28 + 28 + 16) / 28) · 8.

| frame | bytes on air | n_sym | air time | source |
|---|---|---|---|---|
| room cover op with start, stamped | 51 (vector `group_cover_start`, `MacWireVectors.h:66,125-127`) | 8+16·8 = 136 | 4.160 + 136·0.256 = **38.98 ms** | code |
| unicast cover op (same body without start/epoch, sealed) | 35 (vector `group_cover_op`, CTR keeps length) | 8+11·8 = 96 | 4.160 + 24.58 = **28.74 ms** | code/est. |
| GroupKeyInstall, stamped | ≈ 61 (12 hdr + 6 stamp + ≈35 body + 8 tag) | 152 | **43.07 ms** | est. |
| group ack, Mode A member (MacAck + PhaseReport + key_id u32 ≈ 5 B varint) | ≈ 45-54 | 120-136 | 33.9-38.0 ms (uplink) | est. |
| group ack, member with a live grid (PhaseReport `errUs`/`spreadUs`/`ppmEstimate` are `int32`; a negative int32 is a 10-byte varint) | ≈ 60-75 | 152-184 | 42.0-50.2 ms | est. |

Mode A burst (**code**, `LoraTiming.h:93-94`, `lora_tracker.h:611-621`):
- 17 copies at 88 ms stride. Span = 16·88 + 38.98 = **1446.98 ms** for the room frame (1436.74 ms for the unicast).
- TX on-time: 17 · 38.98 = **662.7 ms** room, 17 · 28.74 = **488.5 ms** unicast.
- The hub holds RX for `responseWindowMs` = 400 ms after every answered frame. Channel occupancy per burst is therefore 1847 ms (room) and 1837 ms (unicast).

Mode A node (**code**, CLAUDE.md, `lora_tracker.h:610-620`):
- 3 windows of 29.44 ms per 1.5 s round, at 500 ms spacing.
- 500 mod 88 = 60 ms, so the three windows sit at phases φ, φ+60 and φ+32 (mod 88). Three 29.44 ms windows cover the 88 ms copy cycle, so exactly one of three consecutive windows catches a copy.
- The copy a node first hears is therefore roughly uniform over the burst: mean catch ≈ 0.72 s after the burst starts.

Mode B (**code**, `TimedGrid.h`): 32 slots of 46.875 ms in a 1500 ms round. One 29.44 ms window per round, so RX duty = 29.44/1500 = 1.96 %. Mode A duty = 3·29.44/1500 = 5.89 %.

Group constants (**code**):
- Node `GroupStart.h:28-38`: `kMaxHoldUs` 5 s, `kLateToleranceUs` 1.5 s, `kEpochToleranceS` 5 s, `kMotorLeadUs` 130 ms.
- Node `GroupStagger.h:22-24`: 40 ms reply margin, 45 ms slot, 7 slots.
- Hub `GroupKeyBook.h:49-56`: `listenWindowMs(n)` = 40 + n·45 + 40 + 20. That is 190 ms for 2 members and 370 ms for 6.
- Hub `GroupCoordinator.h:98`: `kFallbackGraceUs` 1 s.
- Node `MotorPolicy.h:557-558`: publish stagger 700 ms × rank.

## 2. Node radio on-time per room command

### 2.1 Mode A member
- **The copy:** the radio task (`LoraInterface.cpp:960-995`) opens windows and transmits from one loop. After a member catches a copy and queues its ack, the loop blocks in `transmitOneQueuedFrame` until burst end + 40 ms + rank·45 ms (`LoraInterface.cpp:756-785`). So it catches one copy, at most two, and skips the remaining windows of the burst. This is identical to a unicast.
- **The frame itself:** a window that catches a copy stays on from window open to RxDone instead of 29.44 ms. With the preamble start uniform in the window, the extra time is about 13 ms + air − 29.44 ms. That is +22.5 ms for the room frame and +12.3 ms for a unicast. **Group delta: +10.2 ms RX per command.**
- **The ack:** +key_id (5-6 B) costs at most one 8-symbol block, so **+2 ms TX**. The stagger wait is a `vTaskDelay`, so the CPU light-sleeps and the radio is off.
- **The hold** (up to 1.95 s in Mode A) uses one `esp_timer` one-shot (`CmdDispatcher.cpp:470-491`) and no PM lock. The node keeps its normal interactive windows. **Extra RX: 0.**
- **Foreign bursts no longer overheard:** with N unicasts, each member also catches about one copy of each of the N−1 room-mates' bursts (+12.3 ms each, plus a CPU wake to decode and drop it). With one burst that cost disappears. **Saving: (N−1) · 12.3 ms RX.**
- **Net per command:** +10.2 − 12.3·(N−1) ms RX, i.e. −2 ms (N=2) to −51 ms (N=6), plus +2 ms TX.
  - Energy, with SX127x RX ≈ 11 mA and TX ≈ 90-120 mA (est., datasheet): well below 0.1 µAh per command.
  - At 10 room commands a day that is below 0.4 mAh/year, against 28.8 mAh/day (10.5 Ah/year) for interactive idle. RX idle alone is 5.89 % · 86 400 s · 11 mA ≈ 15.6 mAh/day.

### 2.2 Mode B member (placed copy)
- One placed copy in its own window: 38.98 instead of 28.74 ms, so **+10.2 ms RX**. The ack is aimed at mark + 60 ms (`NodeLinkTiming.h:87`) as today.
- The longer frame moves RxDone from T0 + 24.6 ms to T0 + 34.8 ms. Turnaround budget for the aimed ack: 60 − 34.8 − 3.14 (uplink preamble) − 0.32 (CAD) ≈ 21.7 ms, against 9.3/10.2 ms measured MAC-1+MAC-2 turnaround (p50/p99). Margin is still about 2×, down from about 3×. Watch `ul_aim_misses` in step 6.
- No extra windows: **Mode B's 1.96 % duty and the 1/3-of-Mode-A goal are unaffected.**
- **Constraint for later designs:** any "room slot" that ADDS a window per round raises a member to 3.92 % RX duty, which is 2/3 of Mode A, and breaks the goal. A room slot must replace the private slot, not add to it (see P11).

### 2.3 Key install
- Once per LOGIN (`lora_client_session.cpp:1044-1048`) and on every wake beacon whose `groupKeyId` differs (`lora_client.cpp:1472-1481`).
- Policy `kGroupKeyPolicy` (`DeliveryPolicy.h:269`): acked, Shape::Auto, 3 retries × 5 s.
- Per install, on the node: one caught copy (+≈26 ms RX over an empty window) plus one ack (≈34 ms TX). That is ≈ 4.4 mAs ≈ 1.2 µAh.
- **Interactive member:** about one install per day (the morning wake after the nightly SLEEP). About 0.45 mAh/year: negligible.
- **Auto-mode member:** see P3. Every deep sleep drops the key (RAM only), every wake beacon reports 0, and the hub installs again 1.5 s later.
  - The received install refreshes the auto-sleep quiet window ("every downlink refreshes this window", `AppController.cpp:345`, 17 s floor `AutoModePolicy.h:61`). Each wake therefore lasts about 2-3 s longer.
  - Bound: about 12 wakes/day (233 s/day awake ÷ ≈ 20 s per wake, `power-analysis.md` section 6). Cost per wake = 2.5 s × (1.5..30 mA) + 34 ms × 120 mA ≈ 7.9..79 mAs.
  - That is **0.026-0.26 mAh/day, i.e. 10-96 mAh/year per auto-mode member**. Relative to auto mode's 2.4-6.7 mAh/day (20-200 µA sleep) it is 0.4-11 %.
  - Hub cost: 1.85 s of channel and 732 ms TX per wake per member. All of it is for a key the node loses again at its next sleep and that the group path never uses while the node is asleep (`GroupPlan.h` classify: Asleep).

### 2.4 Fallback and retries (node side)
The group frame itself is never retried (one burst or one placed copy). Members that do not ack get one unicast fallback with up to 4 retries (`lora_client_group.cpp:64-82`, FailKeep).
- A **spurious** fallback, to a member that ran the command but whose ack was lost, costs the node one more caught copy (≈12 ms RX) and one ack (≈34 ms TX), about 1.2 µAh. Energy is negligible. The cost is on the hub (section 3.3).

## 3. Hub airtime, channel occupancy and collisions

### 3.1 One room command

| room | group | N unicasts (today's baseline) | saving |
|---|---|---|---|
| 2 × Mode A | 662.7 ms TX, 1847 ms channel | 2·488.5 = 977 ms TX, 2·1837 = 3673 ms channel | 314 ms TX (32 %), 1826 ms channel (50 %) |
| 6 × Mode A | 662.7 ms, 1847 ms | 2931 ms, 11 020 ms | 77 % TX, 83 % channel |
| n × Mode B (placed) | n · 38.98 ms TX, n · (39 + 400) ms channel | n · 28.74 ms, n · 429 ms | −10.2 ms TX per member (the group costs more) |
| 1 A + 1 B (mixed) | 662.7 + 39 = 702 ms TX, 1847 + 439 ms | 488.5 + 28.7 = 517 ms, 1837 + 429 ms | −185 ms TX; channel about equal |

- **Duty cycle:** a room command adds 0.66 s TX. If the 433 MHz SRD 10 % class applies, the budget is 360 s/h. Not binding.
- **Mixed rooms and all-B rooms cost slightly more airtime than unicast.** The start fields and `epoch_s` add 16 B, which is +10.2 ms per copy (+174 ms per burst). Shrinking those fields (for example `epoch_s` mod 2^16) could save about 4 B ≈ 4 ms per copy ≈ 70 ms per burst. Not worth a wire change.

### 3.2 Simultaneous room commands
The tracker serialises bursts (one radio), so two rooms never overlap on air. Room k's burst starts after room k−1's 1.85 s. The planner prices this through `burstStartUs = now + txDrainUs()` (`GroupHubHost.cpp:65-68`). Two problems follow.
- **P2 (epoch staleness):** room k's last copy is heard up to (k−1)·1.85 + 1.45 s after its `epoch_s` was taken. Room 3 is at 5.15 s, past `kEpochToleranceS` = 5 s. Every member with a valid wall clock (every interactive node: TimeSync on every beacon, `TimeSyncPolicy.h:34-38`) answers RefuseStale → ACK_ERROR → fallback. A "close the house" scene of 3+ rooms degrades to per-member unicast, about 2.6 s late plus N bursts.
- **P4 (start estimate):** `drain_us` (`tx_scheduler.h:76-83`) ignores two things.
  - Listen windows: another node's pending single-shot ack, which can push an unplaced burst out to `deferred_start` (`tx_scheduler.h:187-203`, up to the 3 s ceiling in `project-state.md` section 2).
  - Placed frames still waiting (`placed_busy_until_us_`).

  A burst that actually starts δ later than planned keeps the stamped start (honest per-copy stamps, `lora_tracker.cpp:1034-1050`). Once δ exceeds the planned margin (`listenWindowMs` + 130 ms = 320-500 ms), members that hear a late copy compute a start in the past. Within 1.5 s (`kLateToleranceUs`) they run on receipt. **Members then start at whatever copy they heard, up to 1.45 s apart, all acked OK, and nothing reports it.** Beyond 1.5 s they refuse, and the fallback fires. The fallback deadline (`GroupCoordinator.cpp:212-230`) is also computed from the planned burst end, so with δ > 1 s it can fire before the real acks arrive.

### 3.3 Effect on other nodes' ARQ
- A room command holds the channel 1.85 s instead of N · 1.84 s, so other nodes' cover-op ladders wait less.
- A spurious fallback to a Mode A member costs another 1.84 s of channel (0.49 s TX), up to 5 bursts (9.2 s) if the member is really unreachable (node 1's weak link). The latter is no worse than today's unicast to node 1, but no better either.

### 3.4 Key install traffic
- **Normal:** 1 burst per member per LOGIN or morning wake: 732 ms TX, 1.85 s channel (Mode A), or 43 ms + 400 ms (Mode B).
- **Node with a weak link** (open item 0, node 1: uplinks heard, downlinks not):
  - Every 15-min check-in beacon reports key 0, so a fresh 4-attempt ladder starts.
  - Each ladder costs 4 · 732 ms = 2.93 s TX and 4 · 1.85 = 7.4 s of channel.
  - That is about 96 ladders a day: **281 s TX/day, 0.8 % channel occupancy**, for a member that cannot use the key.

## 4. Start synchronisation (inter-blind skew of the motor start)

Error budget, member to member (each term the difference between two members):

| source | size | basis |
|---|---|---|
| Hub stamp per copy | ≤ 0.1 ms | Stamp = the copy's T0 on the hub grid, and `firePacket` busy-waits to it (`lora_tracker.cpp:1034-1050`; hub tick 1000 Hz, `sdkconfig.loradevices:1298`). The unmeasured PA ramp is common to all copies. |
| Node T0 recovery (DIO0 ISR stamp, light-sleep wake latency) | ≈ 0.5-1 ms | prior review F2 |
| Node clock over the hold (≤ 1.95 s Mode A, ≤ 4.5 s Mode B) | 1.95 s · 20 ppm = 39 µs idle. A member whose motor is running: ≤ 4.5 s · 2450 ppm = 11 ms without re-anchor; with the 1 Hz re-anchor about 3-5 ms (section 14 residual) | concept section 14 |
| Hold release (`esp_timer` in light sleep, `take` slack 2 ms, `MacReceiver.cpp:1112`) | ≤ 1-2 ms | code |
| Task hops and logging before the edge: "RX Command queue processing" (`CmdDispatcher.cpp:558`) and "Call: Motor up" (`MotorCtrl.cpp:1100`) | 0-10 ms, about 3.5 ms per line at 115200 baud, more when another task is logging | code + prior F3 |
| Supply settle `vTaskDelay(pdMS_TO_TICKS(100))` at 100 Hz (`MotorCtrl.cpp:1110/1174`, `CONFIG_FREERTOS_HZ=100`) | 90-100 ms per node, so ±10 ms between nodes (σ ≈ 4 ms) | code |
| **Electrical drive edge, total** | **about 10-20 ms** | |
| PWM soft start 30 % → 100 % over 1000 ms (`MotorCtrl.h:39-41`, `MotorCtrl.cpp:1141-1143`): breakaway at a load-, direction- and battery-dependent duty | **tens to hundreds of ms** (est.) | code |
| Reversing member (1 s stop fade) | +≈1.1 s (accepted D16) | code |

Consequences:
- **`kMotorLeadUs` = 130 ms is about 25 ms generous.** The real release-to-edge time is 90-100 ms settle plus ≈ 1-10 ms of hops and logs ≈ 93-110 ms. The edge therefore lands about 20-37 ms *before* `start_at` on every member. That is common-mode, so it does not hurt the skew, and it still falls after the reply window (release = burst air end + `listenWindowMs`, `GroupPlan.h:151`). Trimming to ≈ 105 ms would save 25 ms of latency. Not worth a change before the "Drive edge" log line has been read on hardware.
- **`kMaxHoldUs` = 5 s** is only a security bound. Mode A needs ≤ 1.95 s; Mode B is capped by TooSpread at 4.5 s. Fine.
- **`kLateToleranceUs` = 1.5 s** is generous enough to hide P4: a late member starts out of step without any report. If P4 is fixed it can stay. Otherwise report "started late by X ms" in the ack (or a counter) so a desynchronised start is visible.
- **Visible simultaneity is limited by the soft start, not by the radio.** If the user's "start together" target is visual, measure breakaway per blind on hardware (motor-current onset after the drive edge, from the current-sense data the node already samples). For room moves, consider a shorter fixed ramp or the existing hard start (`kHardStartDurationMs`, `MotorPolicy.h:669`). Do not spend effort below about 20 ms on the radio side.
- **Mode A ack-stagger anchor:** every member computes `burst_end` from its own copy's T0 and the fixed 88 ms stride (`Mac0Access.h:946-986`). The hub paces at 88 ms exactly (1000 Hz tick), so members agree on the anchor to about 1 ms.

## 5. Latency, command to drive edge

Idle channel, drain = 0. The drive edge is about 25 ms before the planned start (section 4).

| room | group today | unicast today | notes |
|---|---|---|---|
| 2 × A | 1446.98 + 190 + 130 = **1767 ms** for both | member 1: 0.72 + 0.1 = 0.82 s; member 2: 1.84 + 0.82 = 2.66 s | first blind about +0.95 s later, last 0.9 s earlier |
| 6 × A | 1446.98 + 370 + 130 = **1947 ms** | last: 5 · 1.84 + 0.82 = 10.0 s | |
| 2 × B (rank order, 400 ms reply window) | mean **2.50 s**, p95 3.53, max 3.99 s (Monte Carlo, 40 000 trials, random distinct slots and random command phase) | last ≈ 0.75 + 0.44 + 0.75 ≈ 1.9 s mean, on receipt | the group is slower than unicast |
| 3 × B | mean 3.69, max 5.9 s | | |
| 4 × B | mean 4.88 s, **TooSpread 32 %** | | then `issue()` sends N ordinary ops |
| 6 × B | **TooSpread 98 %** | | |
| 1 A + 1 B | burst end + 400 + next mark U(0, 1.5) + 39 + 400 + 130 → mean ≈ **3.17 s**, max ≈ 3.92 s | 0.82 s / ≈ 2.6 s | |

Where it can shrink (details in section 8):
- **Mode B ordering (P5):** `GroupCoordinator.cpp:110-121` places members in rank order. Greedy earliest-mark-first gives mean 2.32 s (n=2), 3.15 s (n=3), 3.94 s (n=4, TooSpread 15 %).
- **Mode B reply window (P6):** each placed copy reserves the full 400 ms (`GroupHubHost.cpp:16`, `GroupCoordinator.cpp:120`). A placeable member's ack is aimed at mark + 60 ms and ends at about mark + 100 ms. With a 150 ms window:

  | order, 150 ms window | n=2 | n=3 | n=4 | n=6 |
  |---|---|---|---|---|
  | rank order, mean | 2.01 s | 2.96 s | 3.90 s | 5.78 s |
  | earliest first, mean | **1.69 s** | **2.24 s** | 2.72 s | 3.54 s |
  | earliest first, TooSpread | | | 0.8 % | 7.7 % |

  With both changes a Mode B room becomes faster than a Mode A room.
- **Mixed rooms (P7):** align the burst so that one copy lands on the single Mode B member's mark. Copy k's T0 = t_b + 88k can be put on any mark by delaying t_b by at most 88 ms + 4 ms. The B member then hears a burst copy in its own window and acks in the burst's stagger. Start ≈ 0.09 + 1.77 = **≈ 1.86 s instead of 3.17 s mean**, and the 439 ms placed copy and reply hold go away. This is production's likely shape while node 1 stays in Mode A.
- **Mode A:** nothing large is available. The burst cannot be cut short: acks only come after it, the node's window phase is unknown, and the tracker has no early abort. Small items:
  - `listenWindowMs` counts n slots where n−1 are used (last slot starts at 40 + (n−1)·45). **−45 ms on every Mode A room command** (P9).
  - Lead trim −25 ms (section 4).
  - Both are within the 400 ms the tracker holds anyway.
- **Fallback latency for a missed member:**
  - Fallback = ack due + 1 s grace + up to one 500 ms `group_tick` period (`lora_client.cpp:648`), so about 2.6-3.1 s after the burst start and about 0.9-1.4 s after the room moved.
  - The member then needs its own unicast catch (mean 0.72 s in Mode A). **It moves about 1.6-2.1 s after its room-mates.**
  - Shortening the grace to about 400 ms after P1/F10 are fixed saves about 0.6 s (P8).

## 6. Motor and CPU

- **Hold:** one `esp_timer` (`CmdDispatcher.cpp:470-491`), no PM lock, `GroupHold` under a short mutex, no logging in the fire. The MCU light-sleeps while holding. The one-shot re-arms only if it fires more than 2 ms early, so normally there is one wake per command. Deep sleep is deferred while holding (`CmdDispatcher.cpp:1319`), at most 5 s. No waste found.
- **Ack stagger wait** (`LoraInterface.cpp:776-784`): `vTaskDelay` lets the CPU sleep, but it costs precision (P1). The fix (spin the last ≈ 12 ms, as the aim path already does at `:829-848`) keeps the CPU awake ≤ 12 ms per ack: about 0.4 mAs at 30 mA. Negligible.
- **In-move publish stagger** (F11, `MotorPolicy.h:557-567`): it shifts the first in-move publish and sends none extra; it even saves one publish on short moves for rank > 0. Fine.
- **End-of-move uplinks are not staggered (P10).** At the IDLE transition every member sends its position (`MotorCtrl.cpp:909`) and then a battery reading (`MotorCtrl.cpp:763` → `frtosTasks.cpp:876`). Both are fire-and-forget.
  - Members started within about 20 ms. With identical travel time and start position (same-size windows, open↔close), these four or more uplinks leave within tens of ms of each other.
  - In Mode A they are separated only by the random 29..290 ms backoff in 10 buckets of 29 ms (`LoraInterface.cpp:864`).
  - With a ≈ 40 ms uplink, two members collide when their buckets are equal or adjacent: P = (10 + 2·9)/100 = 28 % per frame pair. CAD only sees preambles.
  - The lost frame is the one that carries the final position and the learned-duration telemetry. HA's room average then stays wrong until the next publish.
  - Unicast starts were about 1.8 s apart, so the room feature *creates* this coincidence.
  - Mode B members aim at their own marks and do not collide.
- **Hub CPU:** one extra probe assemble per command, a per-copy CMAC (as for unicast), and `group_tick` registered once per listener at 500 ms (`lora_client.cpp:648`). The last means N idempotent calls per period. Negligible, but a single hub-wide interval would also make the fallback timing deterministic.

## 7. Key install and rotation

- **Install frame:** ≈ 61 B, so 43.07 ms per copy. Mode A burst: 732 ms TX, 1.85 s of channel. Mode B: 43 ms + 400 ms.
- **Rotation is not implemented.** `GroupKeyBook::rotate` (`GroupKeyBook.h:163`) has no production caller, so D11's daily rotation is missing (a security gap, flagged for the security review).
- **It can be free in airtime.** Every deep sleep already destroys the node's copy of the key, and the morning wake beacon already triggers an install (`lora_client.cpp:1479-1480`). If the hub calls `rotate()` while all members of the room are asleep (after the last nightly SLEEP ack, before the first wake), the rotation costs **zero extra frames** and zero extra node energy. A rotation while members are awake costs one install per member: 1.85 s of channel (Mode A) and ≈ 1.2 µAh per node. Also negligible, but the asleep timing is both free and simpler.
- **Auto-mode members (P3):** do not install on a wake beacon from a node in automatic mode (the beacon's `mode` is at hand in `handle_beacon_`, `lora_client.cpp:1590-1599`). Install when it reports interactive (MODE_CHANGED) or at LOGIN.
- **Weak-link members:** after a failed ladder (`on_fail`, `lora_client.cpp:1529-1532`), do not start a fresh ladder on every 15-min beacon. Back off, for example one ladder per hour, or one on the next room command addressed to the room.

## 8. Findings, ranked (value first; risk in brackets)

**P1. The ack stagger is quantised to the 100 Hz tick, and the slot is about the size of the ack. [low risk, node only; value: avoids spurious fallbacks]**
- **Cause:** `LoraInterface.cpp:780-783` waits `pdMS_TO_TICKS((not_before − now)/1000)` with `CONFIG_FREERTOS_HZ=100` (BlindsESP `sdkconfig:2072`). The conversion truncates to a 10 ms multiple, and `vTaskDelay(n)` returns after (n−1, n] ticks. So every slotted ack leaves **0-20 ms early**.
- **Slot size:** `kSlotUs` = 45 ms (`GroupStagger.h:23`) against an ack of about 34-38 ms (Mode A member) or 42-50 ms (a member with a live grid that rides the burst; PhaseReport `int32` negatives are 10-byte varints, `blinds.proto:435-449`). The hub's own `kAckAirMs` = 40 (`GroupKeyBook.h:51`) and the concept's "about 36 ms" are both unmeasured.
- **Overlap estimate:** adjacent ranks overlap when 45 + (e1 − e0) < ack, with e ~ U(−20, 0). That is 10 % for a 34 ms ack, 21 % for 38 ms, 36 % for 42 ms, before UART-log variance (about 6 INFO lines between the slot and the TX: `:781, :788, :804, :713, :734-735, :885`).
- **What follows an overlap:** a collision, or CAD busy then a random 29-290 ms retry that can leave the 400 ms window. Either way the result is a spurious fallback: 1.84 s of channel, 0.49 s TX, and the member's ack log goes confusing.
- **Fix:**
  - (a) Wait to the slot like the uplink aim does: `vTaskDelay` the bulk, spin the last ≈ 12 ms (`LoraInterface.cpp:829-848` pattern).
  - (b) Move or quiet the INFO logs between the slot and CAD.
  - (c) Widen `kSlotUs` to 55-60 ms. 6 members still fit the existing 400 ms window: 40 + 5·60 + 40 = 380 ms. This needs `listenWindowMs` to use n−1 (P9).
  - Optionally (d): drop the PhaseReport from *burst-slotted* group acks. That shortens them to about 28-31 B ≈ 24-26 ms. Keep it on placed acks, which feed the single-shot belief.
- **Saving:** most of the 10-36 % of member-commands that would otherwise end in a spurious fallback.

**F10 (open from the step-2 review, still in code). [low risk, node only]**
- `ackNotBeforeUs` returns 0 when `burst_end <= now` (`GroupStagger.h:32`). A member that heard the last copy (probability ≈ 1/17 per member-command in Mode A) therefore acks unstaggered with the random backoff. The concept (section 15, "F10") lists the fix as part of the design, but it is not built.
- **Fix:** decide by `burst_cnt > 1` and use `max(slot, now)`.

**P2. `epoch_s` is the decision time but is judged at receipt. [low risk, both ends; value: multi-room scenes and Mode B rooms stop degrading to unicast]**
- **Where:** the hub writes `epoch_s` once at decision (`GroupCoordinator.cpp:53-58, 85`). The node compares it with its own clock at receipt (`MacReceiver.cpp:1060-1067`, `GroupStart.h:86-92`, ±5 s, plus ±1 s of integer-second quantisation).
- **How the slack is used up:**
  - Queue: room k of a scene is heard up to (k−1)·1.85 + 1.45 s late.
  - Mode B placement: the last placed copy of a 3-member Mode B room is up to 5.4 s after decision (TooSpread allows start − first ≤ 4.5 s, and first ≤ now + 1.5 s).
  - Either way RefuseStale → ACK_ERROR → fallback: about 2.6 s late, plus one unicast per member.
- **Fix:** have the hub write the wall-clock second of the *planned start* (epoch at decision + (start_at − now)). Have the node compare `epoch_s` with its own epoch + (start_local − now). The freshness then measures only clock offset, whatever the queue or placement. No wire format change.
- **Saving:** in a 3-room scene, room 3: 2 fallback bursts (3.7 s of channel) and about 2.6 s of latency per member.

**P3. A room key installed on every auto-mode wake. [low risk, hub only]**
- Section 2.3: 10-96 mAh/year per auto-mode member, plus 1.85 s of channel per wake. The installed key is lost unused at the next deep sleep.
- **Fix:** in `note_beacon_group_key_` (`lora_client.cpp:1472-1481`), skip the install when the beacon reports automatic mode. Install on MODE_CHANGED to interactive.
- **Related:** back off the ladder for a member that failed it (node 1, section 3.4: up to 281 s TX/day).

**P4. The burst start estimate ignores listen-window deferrals and placed frames. [medium risk, hub]**
- **Where:** `burstStartUs = now + txDrainUs()` (`GroupHubHost.cpp:65-68`) with `drain_us` (`tx_scheduler.h:76-83`) does not include `after_listen_locked_` or `placed_busy_until_us_`. The tracker uses `deferred_start` (`:187-203`).
- **Effect:** a later actual start beyond 320-500 ms silently desynchronises the room (section 3.2). Beyond 1.5 s, members refuse and the fallback fires early.
- **Fix:**
  - (a) Price the burst with the scheduler's own `deferred_start(now, burst_span + 400 ms)` and the placed floor.
  - (b) Queue the room burst as a *placed* burst at that instant (`earliest_us`), so planned = actual. A placed burst released late keeps its geometry; the stamps stay honest.
  - (c) Before hardware at minimum: log planned vs actual first-copy fire for room bursts (`tx_late_placed_`-style counter) so step 6 can see it.

**P5. Mode B placed copies go in rank order, not by next mark. [low risk, hub, pure function]**
- `GroupCoordinator.cpp:110-121`. Greedy earliest-first saves 190 ms mean (n=2), 540 ms (n=3), 940 ms (n=4), and halves TooSpread at n=4 (32 % → 15 %).
- Ranks are only for the ack stagger, so the placement order does not have to follow them.

**P6. Each placed group copy reserves the full 400 ms reply window. [medium risk, hub]**
- **Why it is oversized:** a placeable member (single-shot ladder trusted) aims its ack at mark + 60 ms, ≈ 40 ms long, so it is done by mark + ≈ 100 ms.
- **Change:** use about 150 ms after the copy for placed group copies (`GroupHubHost.cpp:16, :78`, `nextClearT0`'s `expects_reply` span).
- **Saving with P5:** 2.50 → 1.69 s mean for 2 members, 3.69 → 2.24 s for 3. TooSpread at 6 members falls from 98 % to 8 %, so 4-6-member Mode B rooms become group-capable at all.
- **Risk:** an un-aimed ack (aim declined, random 29-290 ms backoff) can then meet the next member's copy. Keep 400 ms for a member whose recent `ul_aim_misses` rose.
- **Pool limit:** with 6 placed copies the TX pool (`kPoolSize` = 5, `lora_tracker.h:243-247`) refuses the sixth. A refused member is `queued = false`, so **no fallback is ever sent for it** (`GroupCoordinator.cpp:225-226`) and that member never gets the command. Fix that before enabling large Mode B rooms: treat "not queued" like "not acked", or let `issue()` send it the ordinary op.

**P7. Mixed room: align the burst to the Mode B member's mark. [medium risk, hub]**
- **What:** the tracker supports placed bursts (`kGridSyncPolicy`, `lora_tracker.cpp:916-964`). Choose t_b so that some copy k has T0 = the B member's mark (shift ≤ 92 ms), and classify that member as Burst.
- **Saving:** 3.17 → ≈ 1.86 s mean, plus 39 ms TX and 400 ms of channel saved.
- **Limits:** only one B member per burst can be hit for certain. A second has about a 27 % chance (guard ±14 ms against an 88 ms lattice), so place the others as today.
- **Precondition:** the Mode B node must treat a group copy in its mark window as an ordinary group frame (it does: no timing input is taken from group frames). Its ack then stagger-slots after the burst like a Mode A member's.

**P8. Fallback grace 1 s plus 500 ms tick granularity. [low risk, hub]**
- **Where:** `kFallbackGraceUs` (`GroupCoordinator.h:98`); the per-listener `group_tick` (`lora_client.cpp:648`).
- **Change:** after P1/F10 make ack timing tight, reduce the grace to about 400 ms and tick from one hub-wide 100 ms interval.
- **Saving:** a missed member moves ≈ 0.6-0.85 s sooner. A spurious fallback costs only a FailKeep burst, and the same-`cmd_id` rule prevents double execution.
- **Also:** when a late group ack arrives (`onAck`) after the fallback was queued but before it went on air, cancel it (the same calls as `group_purge_cover_op`). That saves one burst per late ack.

**P9. `listenWindowMs` counts one slot too many. [trivial, hub]**
- 40 + n·45 + 40 + 20 (`GroupKeyBook.h:53-56`), but the last rank's slot starts at 40 + (n−1)·45.
- Using n−1 shortens every Mode A room's start by 45 ms (1767 → 1722 ms for 2 members) and makes room for a wider slot (P1c).

**P10. End-of-move position and battery uplinks of synchronised members collide. [low-medium risk, node]**
- Section 6: about 28 % per frame pair in Mode A, for identical blinds.
- **Fix:** remember the room rank at `noteGroupMoveStart` and delay the IDLE publish and the motor-end battery send by rank × ≈ 150 ms (≥ 3 uplink airtimes). Alternatively, apply the 700 ms stagger to them too.

**P11. Later: one shared Mode B slot per room. [high risk, MAC design]**
- **What:** members share their private slot instead of each having one, so the RX duty stays 1.96 %. One placed copy (39 ms) reaches the whole room; acks go at mark + 60 + rank·45 ms.
- **Saving:** latency ≈ next room mark (mean 0.75 s) + 0.04 + listen + 0.13 ≈ 1.1-1.3 s. Airtime: N·439 ms → 39 + ≈ 400 ms.
- **Cost:** a unicast to one member wakes all of them (+≈ 12 ms RX per foreign unicast). It needs grid slot assignment and per-rank uplink offsets, which is why the concept defers it. Never add a window per round (section 2.2).

Not recommended:
- Shrinking the start/epoch fields (≈ 70 ms TX per burst; wire change).
- Making STOP held for a synchronised stop (spread ≤ 1.45 s in Mode A, ≈ 1.7 % of an 87 s travel; STOP should stay immediate).
- Mode A copy reduction (window phase unknown).
- Overlapping the motor lead with other ranks' ack slots (≤ 70 ms gain, makes the supply-switch rule rank-dependent).

## 9. What to change before hardware, and what after

**Before the step-6 hardware run** (each small, host-testable, mutation-checkable):
1. **P1 (a)+(b)**, the slot timing: spin to the slot instant and keep logs off the slot-to-CAD path. Without it, step 6.4's "staggered acks 45 ms apart" will be noisy and spurious fallbacks will muddy step 6.6.
2. **F10**: stagger decided by `burst_cnt > 1`, `max(slot, now)`.
3. **P2**, epoch of the start instead of the decision. Otherwise a Mode B or queued command shows up as RefuseStale (verdict 5) and looks like a clock bug.
4. **P9** (n−1 slots), and P1 (c) if the measured ack exceeds about 40 ms.
5. **P4 (c)**, the planned-vs-actual burst start counter/log line (instrumentation only).
6. **P3**: no install on auto-mode wake beacons, and back-off after a failed ladder. This matters if either production node runs auto mode, and node 1's weak link will exercise the ladder.

**Measure on hardware** (add to section 16 step 6):
- The real group ack length in bytes, per member type.
- Ack arrival offsets at the hub after burst end, per rank.
- The count of `did not confirm the group frame` per 100 room commands, which separates spurious fallbacks from real misses.
- RefuseStale and RefuseTooLate counts.
- Drive-edge offsets against the hub's `start in` (validates the 130 ms lead: expect the edge 20-37 ms early).
- Motor-current onset after the drive edge per blind (the visible start).
- Loss of the end-of-move position uplink with both blinds moving together.
- Install frames per member per day.
- Planned vs actual burst first-copy instant.

**After the first hardware results:**
1. **P5**, earliest-first placement (low risk; do it as soon as Mode B rooms are exercised).
2. **P10**, the end-of-move uplink stagger, if the loss is confirmed.
3. **P8**, shorter grace, hub-wide tick, and cancelling a queued fallback on a late ack.
4. **P4 (a)/(b)**, real burst pricing or a placed room burst.
5. **P6**, a short reply window for aimed placed copies, together with the pool-refusal fix for large rooms.
6. **P7**, burst aligned to the Mode B member in mixed rooms.
7. **Rotation:** implement D11's daily rotation while members are asleep (zero airtime).
8. **P11**, a shared room slot, only with a full MAC design pass.
9. The motor soft-start for room moves, if the user's simultaneity target is visual.
