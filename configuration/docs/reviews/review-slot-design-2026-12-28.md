# Review: slot design for timed mode (`docs/slot-design.md`), 2026-12-28

Read-only review of the proposal against the code on branch `stop-immediate` (hub `0223433`, node `48a8ce3`, fw 1.1.89) and against ESP-IDF 6.0.0 in `C:\Development\esp\v6_0\v6.0\esp-idf`. Nothing was built, run or flashed. **[V]** means verified in code or in a recorded measurement, with a file:line. **[E]** means an estimate or an inference. Paths: `hub:` = `local_components/`, `node:` = BlindsESP `main/`, `idf:` = `esp-idf/components/`.

The direction is right: one schedule owned by the hub, every frame in a reserved place, measurement first. But the proposal's arithmetic uses the wrong downlink preamble. It ignores the hub's 15 ms deaf time before each transmit, and it does not say what happens to bursts. It also misses an established cause of today's uplink error, and it treats the motor clock problem as unexplained when the mechanism can be read in IDF. Each of these changes the design or the order of work.

## Findings, by severity

| id | severity | finding |
|---|---|---|
| S1 | high | Block arithmetic is wrong. The downlink preamble is 4.16 ms, and the hub stops listening 15 ms before each fire, so a 136 B uplink is lost to the next block's downlink. |
| S2 | high | A known cause of the uplink error is in the code: an aimed uplink runs CAD, then a 2.6 ms RSSI listen, logging and the FIFO fill, and the aim lead counts only the CAD (0.32 ms). The uplink is late by several ms by construction. |
| S3 | high | The motor-time error has a mechanism in IDF: the ESP32 esp_timer (LAC) is corrected at every DFS switch across the 40 MHz / PLL boundary, using a table of hand-tuned NOP delays. The crystal is not involved. The fix is one PM lock. |
| S4 | high | Bursts (login, fallback, Mode A nodes, demote sweep) cannot keep to rule 2. A 17-copy burst covers 31 of 32 slots, and the hub hears nothing while it sends. The proposal does not say what happens to them. |
| S5 | high | The "1533 in slot / 369 out / 644 over 5 ms" statistic does not measure aim accuracy. The hub logs only the first miss after a run of hits, and unaimed uplinks (retries, group acks, prompt acks, the 290 ms aim cap) are mixed in. |
| S6 | medium | The measurement plan cannot separate its own budget rows. Every radio observation is a sum of two ends' errors. A 2 h run gives about 20 beacon samples, too few for a 99.9 % claim. |
| S7 | medium | The 1 ms requirement is not defined well enough to test (against which clock, at which point of the frame). It is also not what collision-freedom needs (2-3 ms is enough), and below about 3 ms it buys little power. |
| S8 | medium | The uplink length has no upper bound in the design. A 4-slot block fits uplinks of at most about 117 B with today's prepare lead. Today's MAC ACK is about 64 B (PR7). |
| S9 | medium | Ordering: the hub's MAC-1 is a forward ratchet (`ForwardRatchet`). An uplink sealed and then held for its instant can be overtaken and dropped. |
| S10 | medium | Rule 3 (STOP waits for every reserved uplink) costs up to about 94 ms per copy even when the slot stays empty. The room path sends N immediate copies where one group frame would do. |
| S11 | low | Factual errors in sections 2 and 4 (table below). |
| S12 | low | Order of work: move "remove known biases" (S2, S3) ahead of the full measurement build. Several items are already done and should be removed from the list. |

---

## S1. Block arithmetic with the real constants

The real constants: `kDownlinkPreambleToT0Us = 4160` (12-symbol downlink preamble) and `kUplinkPreambleToT0Us = 3136` [V node:include/LoraTiming.h:63-64,211-212]. The node window is `[T0 − 18.24, T0 + 11.20]` ms (`kArmLeadUs = 18240`, `kWindowUs = 29440`) [V node:include/TimedGrid.h:69-72,254-256]. The "−3.1 ms" in proposal section 3.1 is the uplink figure; `implementation-plan.md` section 2.1 still shows the old 8-symbol downlink and is stale on this point.

The hub is deaf from PREPARE to TxDone. `preparePacket()` idles the radio (`trace_('P')`, "the radio leaves RX here, 15 ms (kPrepareLeadUs) before its copy fires") [V hub:lora_tracker/lora_tracker.cpp:1509-1521; `kPrepareLeadUs = 15000` hub:lora_client/TxQueue.h:60].

Times relative to the node's mark (block start), using `symbolCount()`:

| event | ms |
|---|---|
| downlink air start | −4.16 |
| node window | −18.24 … +11.20 |
| 60 B command RxDone | +38.9 (152 sym) |
| 152 B ScheduleConfig RxDone | +92.2 (360 sym), which overlaps this block's own uplink start (90.6) |
| 255 B (FIFO max) downlink RxDone | +153.6: still inside the block, so **no downlink ever spills into another node's block** |
| uplink CAD start (T0 at 93.75) | +90.29 (3.136 + 0.32 before T0) |
| 136 B uplink end (328 sym) | +177.7 (the proposal's figure is right) |
| next block: hub leaves RX (PREPARE) | **+168.3** (= 187.5 − 4.16 − 15) |
| next block: downlink air start | +183.34 (proposal: 184.4) |
| next block: node window opens | +169.3 |

So the "6.7 ms gap" is 5.6 ms on air, and **−9.4 ms at the hub's receiver**. A 136 B uplink is lost whenever the next block has a downlink. With today's 15 ms lead and a 1 ms guard, the largest uplink that fits is t0→RxDone ≤ 73.6 ms, which is **L ≤ 117 B** [E, from `symbolCount`].

Remedies, any one of them:
- Shorten the prepare lead. The FIFO fill of 152 B at 9 MHz SPI is about 0.15 ms of bus time. The 15 ms covers scheduling jitter, which S3-style fixes on the hub remove.
- Put the RX and TX FIFO bases apart, so the hub can prefill while it still receives. This needs frames ≤ 128 B each way.
- Cap uplinks per block (S8).

Other arithmetic checks:
- **Same-round ack ("up to about 130 bytes").** The frame must be built and sealed before the CAD start, and today's path also runs the 2.6 ms RSSI listen after the CAD (S2). With the measured turnaround of 10.17 ms p99 (Mode A, MAC-1+2, a MAC ping rather than a cover handler) [V CLAUDE.md hardware numbers], the limit is about **124 B** with no margin [E]. A cover command handler (motor start, PM lock, any NVS write) is slower and was never measured. Use a fixed, conservative rule that both ends compute the same way (for example ≤ 100 B: same round, otherwise the next round). The node must then take the next round's instant if it misses, never the random backoff. Today `aimUplink` declines any mark more than 290 ms away (`maxUplinkAimWaitUs`) and falls back to the backoff [V node:include/LoraInterface.h:541-544, LoraInterface.cpp:1110-1154].
- **One downlink opportunity per node per round.** The node opens one window at its mark. Slot 1 of a block is airtime, not a second chance to receive. Say so. A second window in the node's own block would now fit, because the "second window impossible" proof assumes 32 tiled windows [V TimedGrid.h:234-258], but it costs power.
- **Beacon and wrap.** The existing rule says one slot must be clear after the beacon (`beaconClearSlots() == 1`) [V TimedGrid.h:210-223,259]. After slot 31 that slot is slot 0 of the next round, which is block 0's downlink. Block 0's window opens at T0_31 + 28.6 ms, while the beacon is on air until T0_31 + 30.7 ms. The beacon's TxDone overlaps block 0's PREPARE (T0_31 + 27.7). Today node 1 is already at slot 0, so this is not new. The proposal must still either keep slot 0 free on beacon rounds or argue why RxContinuous makes the rule moot.
- **Capacity.** The hub today assigns `grid_slot = login_slot × 2 mod 32` for up to 16 listeners [V hub:lora_client/lora_client.cpp:56, lora_client.h:918]. Blocks of 4 give 7 nodes, and an 8th would wrap onto block 0. The design needs a hard refusal, not a wrap.

## S2. A known, structural cause of uplink lateness

The aim lead is `kUplinkPreambleToT0Us + kCadUs + 0 + 0` = 3.456 ms [V node:include/CmdDispatcher.h:480-484]. What actually runs between the aimed CAD start and the `RegOpMode = TX` write [V node:LoraInterface.cpp:1110-1206, 426-460, 876-890]:
1. `beginCad`, then the CAD (0.32 ms), the CadDone ISR, an IRQ task hop, `lora_cad_queue_`, and a TX task wake-up.
2. `sampleRssi()`: `lora_receive`, 1000 µs settle, 8 × 200 µs samples, `lora_idle`. That is **about 2.6 ms**, on by default (CAD+RSSI) [V node:include/ChannelSense.h:15-19; project-state 7b].
3. `ESP_LOGI("CAD done, channel free, sending...")` (not slotted) and `ESP_LOGI("Lora IDLE...")` in `sendPacketBytes` (production log level INFO, UART 115200) [V sdkconfig:2248,1675].
4. About 8 SPI transactions plus the FIFO burst, each a `spi_device_transmit` (interrupt-driven, so a task block and wake each time) [V components/lora/lora.cpp:118-160, 507-565]. The CPU runs at 40 MHz under DFS with `-Og` [V sdkconfig:777,1614; SystemCtrl.cpp:392-396].

So every aimed uplink is late by at least about 3 ms (RSSI plus the ISR/task hops) plus a variable 1-3 ms (SPI, logging once the 128 B UART FIFO is full, DFS ramp) [E for the variable part]. That alone accounts for "many in-slot uplinks > 5 ms off". `implementation-plan.md` section 4.3 had already decided "CAD is dropped in Mode B: the slot *is* the arbitration". The code kept CAD and added RSSI after it.

**Fix (the prepare/fire split of section 2.4, applied to the node TX).** Seal and prefill the FIFO before the instant. If a channel check stays, run it at a fixed lead and count its whole duration in the lead. Then do one register write at the instant, with no logging between the instant and the write, and stamp `esp_timer` at the write (as the hub does with `last_fire_us_`). Without this, the 1 ms target is out of reach on the uplink.

## S3. Why motor operation affects node timing (owner's question)

**The 32.768 kHz crystal is not the problem.** The error is in `esp_timer`, which the node uses for all awake time and for every one-shot.

**What is measured [V]:**
- esp_timer against the crystal: **+9 ppm with frequency pinned at 240 MHz and sleep off**, +60 ppm under the production profile (DFS 40-240 MHz plus light sleep) [V node:include/SleepClockCorrection.h:12-13].
- During moves (motor holds only `ESP_PM_NO_LIGHT_SLEEP`, `MotorCtrl.cpp:333,750`; DFS still active): **+2448/+2456 ppm** over 22-24 s, +1512 ppm on a 5 s move (memory note 2026-12-03; NodeClock.h:49-53 "observed 0.07-0.25 % fast").
- Main-crystal error cannot be thousands of ppm. The only variable between the +9 and the +2450 conditions is frequency scaling with the CPU awake.

**The mechanism, read in IDF 6.0 [V for the code, E that it is the dominant term]:** on the ESP32 the esp_timer is the LAC timer, clocked from APB and divided by a prescaler (`idf:esp_timer/src/esp_timer_impl_lac.c:241,280`). APB is 40 MHz when the CPU runs from XTAL at 40 MHz, and 80 MHz on the PLL. At every switch across that boundary, `rtc_clk_cpu_freq_to_xtal` / `rtc_clk_cpu_freq_to_pll_mhz` rewrite the LAC prescaler. They time that write against the clock-source change with **a hand-tuned table of NOP delays** (`dfs_lact_compensate_table`, 40→240: −372 cycles) [V idf:esp_hw_support/port/esp32/rtc_clk.c:373-386, 407-458]. Any residual between the prescaler write and the real APB edge is counted at the wrong rate, once per switch, and it accumulates.

With `min_freq_mhz = 40` and auto light sleep blocked by the motor lock, the PM switches 40↔240 MHz at every idle entry and exit and at ISR entry: the motor task's 300 ms loop, ADC reads, esp_timer callbacks, the 1 s re-anchor itself, and radio IRQs. That is hundreds to thousands of switches per second. At a fraction of a microsecond each this gives ms per second [E]. In light sleep the LAC is not counting (IDF advances it from the RTC), which is why the production figure is only +60 ppm: there the error accrues only in the short awake stretches.

**Other candidates ruled out [E]:**
- Motor supply noise on the 40 MHz crystal: a few ppm at most, not 2450.
- ISR load and flash operations: they delay callbacks (jitter) but do not change the hardware count. They act on the count only through the DFS switches they trigger.
- The 32 kHz crystal: the re-anchor uses it as the reference and shows esp_timer running fast against it.

**Why about 5 ms remains after the 1 s re-anchor [V by arithmetic]:** the re-anchor fixes node *time* (`nowUs()`). But the window and uplink one-shots are `esp_timer_start_once` durations, plain differences of two `nowUs()` values (NodeClock.h:14-15), and they elapse in esp_timer ticks. At +2450 ppm a 1.5 s wait ends 3.7 ms early, and the 1 s re-anchor adds steps of up to 2.8 ms. That makes the observed ~5 ms.

**Simplest fix reaching < 1 ms while the motor runs [E, to be proven]:** hold an `ESP_PM_APB_FREQ_MAX` lock (or `ESP_PM_CPU_FREQ_MAX`) for exactly as long as `motorLock` is held. APB then stays at 80 MHz. Switches between PLL frequencies (80/160/240) do not touch the LAC prescaler: the compensation branch runs only from ≤ 40 MHz (rtc_clk.c:431-436). esp_timer should return to the +9 ppm of the pinned profile, which is 13.5 µs per 1.5 s. The 1 s re-anchor can stay as a safety net.
- **Power cost:** the CPU idles at 80 MHz instead of 40 during moves, roughly +5-10 mA [E, ESP32 datasheet class figures]. A 25 s move four times a day adds about 0.3-0.7 mAh/day against a motor drawing hundreds of mA. That is negligible.
- **The same lock, held from about 1 ms before an arm or fire to the window close,** removes the DFS error and the 40 MHz slowness from every timing-critical stretch outside moves as well, for a few ms per round.

**How to prove it, using existing logs only:**
1. Do a move with the APB lock. NodeClock's `awake resync: ... (esp_timer %+d ppm)` line (NodeClock.cpp:160-163) should drop from +2450 to about +9.
2. Do a move under the measuring profile (pinned 240). It should read the same, which is a control.
3. Optionally, `CONFIG_PM_PROFILING` (`esp_pm_dump_locks`) gives the switch counts, so ppm per switch can be fitted.

If (1) does not drop, the explanation above is wrong and the next suspect is the PM's own `on_freq_update`/CCOMPARE path.

## S4. Bursts and the unsynchronised traffic

Section 3.3 covers the node side only. On the hub, a 17-copy burst (`kBurstCopyStrideUs = 88000`) denies 31 of 32 slots (`implementation-plan.md` 4.5, measured in `mixed_mode_test.cpp`). The hub is deaf for the whole 1.45 s plus each copy's 15 ms prepare. Bursts are still used for LOGIN and REGISTER placement, the boot demote sweep, Mode A nodes and the single-shot fallback ("an unacked single shot is retried as a burst"). Rule 2 ("never during a reserved uplink") cannot hold for any of them.

The design must say one of the following:
- (a) a burst round belongs to the burst and every timed node's uplink is deferred, which is the 4.5 conclusion and needs a hub-to-node "quiet" signal or acceptance of lost uplinks;
- (b) bursts are reshaped into the free halves of blocks, which destroys the incommensurate sweep behind Mode A's 96 % (`implementation-plan.md` 4.5 table: 3 copies in 300 ms give 17.7 %);
- (c) synced nodes never need bursts, and bursts exist only when no node is timed.

Without one of these, "no collisions between own devices" is not reached. Two existing mechanisms are a base to build on rather than "does not exist":
- the TxScheduler channel calendar plus listen windows (`reserve_placed`, `reserve_listen`, 8 windows; bursts respect them) [V hub:lora_tracker/tx_scheduler.h:64-283];
- the 400 ms post-burst response window.

## S5. The quoted statistics

`note_uplink_placement` logs a miss with `ESP_LOGW` **only when `in_slot_acks != 0`**, so only the first miss of a run appears. Hits are `ESP_LOGD` [V hub:lora_client/lora_client_timing.cpp:719-739]. So "369 out of slot" undercounts.

The sample also mixes uplinks that were never aimed:
- retries (aim only on `retry_count == 0`);
- slotted group acks (50 ms stagger);
- `ackPromptUs` (now + 40 ms) acks after a placed STOP;
- spontaneous uplinks more than 290 ms from the mark, which go out after the random backoff [V node:LoraInterface.cpp:1110-1114; GroupStagger.h:91-94].

An unaimed uplink that falls inside ±14.08 ms is more than 5 ms off with probability 9.08/14.08 = 64 %. The observed 42 % (644/1533) is what a mix of aimed and unaimed uplinks gives. The figure says nothing about aim accuracy. Replace it with a per-uplink "aimed" flag (see S6).

Also, `in_slot_acks` no longer gates single shot ("It no longer gates single-shot") [V hub:lora_client/TimedModePolicy.h:288-291]. Promotion now follows the node's own phase report. So "a miss resets the hub's confidence in the node" is only true for a diagnostic counter.

## S6. What the measurement capability can and cannot observe

- **Node RX:** `e_dl = T0_rxdone − T0_predicted` = hub fire error + d_tx_ramp + node clock error + node ISR/wake latency. In production DIO0 almost always wakes the node from light sleep (the GPIO wake is armed, LoraInterface.cpp:204-215). So the stamp includes the light-sleep exit latency [E, a few hundred µs, unmeasured], and the proposal's "node receive" row cannot be told apart from "hub transmit".
- **Hub RX:** `e_ul` = node TX error − node clock error + hub ISR latency. The hub's DIO0 ISR is not flagged `ESP_INTR_FLAG_IRAM` (`gpio_install_isr_service(0)`), so a flash write in ESPHome (preferences, OTA) delays it [V hub:lora_tracker/lora.cpp:993-1006]. The hub's send task runs at **priority 1 on core 1, the same priority as ESPHome's loopTask** [V hub:lora_tracker/lora_tracker.cpp:107-113]. Its fire is a busy wait followed by an interrupt-driven `spi_device_transmit`, so round-robin can cost up to one 1 ms tick [E].
- **Circular:** each end checks its own stamps against its own plan. Planned against actual software instants is observable (`last_fire_us_`, the trace 'T', `tx_mark_late_` already exist on the hub, lora_tracker.cpp:1316-1319). On-air instants are not.
- **Separable by radio alone:** the sum `e_dl + e_ul` over a ping-pong cancels the clock offset and gives the total bias of the four path terms. The difference gives twice the offset only if the paths are symmetric. A window-edge search is not circular: the hub shifts a placed downlink by known steps until the node stops hearing it, which locates the window in hub time. That is the deleted HW-2 sweep (D4/D7), worth restoring as a bench stream.
- **Needs an external reference:** per-contributor rows (hub TX 0.2, node RX 0.2, node TX 0.2) need GPIO toggles at the fire write, at the arm write and in the DIO0 ISR on both boards, captured by one logic analyser. Alternatively an SDR at 433.3 MHz timestamps every frame's air start on one clock, which gives the hub's fire-to-air delay and every node's TX error. The SDR is the only option for node 1 (no serial, no probe).
- **Sample count:** Mode B windows are mostly empty, and samples exist only for received frames. In 2 h that is about 20 beacons plus a few commands. A claim of "99.9 % below 1 ms" needs about 3000 clean samples per condition (zero exceedances in 3000 gives a 95 % upper bound of 0.1 %). So the instrument needs a traffic generator (one short frame per round each way, as ModeTest did, 598 windows in 15 min) running on the normal path. Call it that rather than "not a mode".
- **Known unexplained effect to fold in:** Mode B phase error p99 varies 926-5445 µs run to run, "bimodal by frame length 49/50, per-length offset" [V project-state.md:69]. 49 B and 50 B have the same symbol count (128), so a length-dependent offset points at a payload-length convention or a software path, not the PHY [E]. Look at this first. It may be most of today's downlink error.

## S7. The requirement itself

Define the reference: the hub's grid is the master. Then define, in hub time:
- tx error = on-air T0 of the frame − scheduled T0;
- rx error = (node window centre − expected T0), which equals the node's T0 prediction error.

State the statistic (p99.9 of |error| over ≥ 3000 samples per condition: idle, moving, after more than 300 s of light sleep, just before a beacon), and that it is measured with the external reference of S6.

What the number buys:
- **Collision-freedom** only needs the errors to fit the gaps (S1). ±2-3 ms is enough once the deaf time is fixed.
- **Power:** the window is W = T_detect + 2G. Going from G = 14.08 to G = 3 ms cuts the receive duty from 1.96 % to 0.49 %. Going on to G = 1 ms saves only about another 0.25 % of the round, about 0.03 mA at SX1278 RX current [E]. That is small against the ~0.77 mA average.

Keep 1 ms as the goal. But derive the window guard from the measured distribution (the GridSync field `symtimeout` exists but the node ignores it: `p.sym_timeout` is stored and the window uses the constant `kWindowUs` [V node:MacManagement.cpp:300, include/TimedGrid.h:47]). Do not make the schedule depend on 1 ms.

Hardest contributors, in order [E]:
1. esp_timer under DFS (S3; fix: PM lock).
2. The node TX path between the instant and the fire (S2; fix: prepare/fire).
3. Light-sleep wake latency in the RX stamp (constant part: calibrate; variable part: measure. If it is large, hold `ESP_PM_NO_LIGHT_SLEEP` only from the expected preamble to RxDone, which costs CPU-awake current for 40-90 ms per received frame only, not per window).
4. Temperature drift of the 32 kHz crystal. Tuning fork: −0.034 ppm/°C², so 13.6 ppm at 5 °C or 45 °C, and about 1.4 ppm/°C slope at 45 °C. A blind in a sunny window can move several ppm within one 349.5 s beacon interval. That is 1 ppm = 0.35 ms per interval, so the 0.4 ms clock budget needs rate tracking from the hub's frames, or more frequent resyncs while the temperature changes. The boot and 60 s calibration (`NodeClock.cpp:30-35,224-231`) does not follow temperature. The measured −140 ppm static offset of node 2's 32 kHz crystal is large for a crystal and suggests a load-capacitance mismatch. It is calibrated out but should be checked on node 1.
5. Hub fire jitter (priority 1 next to loopTask; fix: raise the send task's priority for the fire and use a polling SPI write).

## S8. Uplink length must be bounded

No cap exists (`MAX_PKT_LENGTH` 255). A block of 4 fits about 117 B with today's prepare lead (S1), or about 140 B if the lead shrinks to about 2 ms. Telemetry and session reports need a cap or splitting. Group acks are about 64 B (PR7), so a same-round ack after a long command is not possible either.

## S9. Ordering under delay

The node accepts downlinks out of order (`SlidingWindow`, 64-bit bitmap). **The hub accepts uplinks only forward** (`ForwardRatchet`: `id in (rx, rx + window]`) [V node:include/Sequencer.h:22-30,49-59,77]. Holding a sealed uplink up to 1.5 s for its instant while a later one (an ack) overtakes it means the hub drops the older one. This was hit once already (project-state 7b, "the hub drops a lower FCNT"). Rule: one uplink per instant, chosen at prepare time, **sealed at prepare time** (MAC-2 is about 2.9 ms, which fits a fixed lead). Nothing sealed waits past an instant.

## S10. STOP latency under the rules

- **Moving node:** fw 1.1.89 keeps the radio in receive while the motor runs, so an immediate copy is heard at any time except during the node's own uplink. A stopped node hears only its window, which does not matter for STOP.
- **Rule 3 as written** waits for *every* node's reserved uplink, which covers about half of each block, whether or not the slot is used. That costs up to about 94 ms per copy.
  - Only the target's (or the room members') own uplinks make the target deaf.
  - Another node's uplink makes the hub deaf (the uplink is lost and retried) and can collide at the target.
  - A cheaper rule: the hub listens continuously, so it can release a reservation once no preamble has been seen by uplink T0 plus about 2 ms. It can read the modem-status signal-detected bit over SPI.
- **Single blind:** 30 ms lead (`kImmediateLeadUs`) + ≤ 94 ms + about 45 ms air + node processing + the 0.4-0.5 s fade gives about 0.7 s [E]. If the immediate copy is lost, the placed copy comes at the node's next mark, ≤ 1.5 s later, which gives about 2.2 s and breaks the 2 s goal. PR1 (STOP waits behind a sysop) also breaks it and is not touched by this design.
- **Room of N:** `planImmediate_` queues **one immediate copy per placed member**, back to back [V hub:lora_client/GroupCoordinator.cpp:191-204]. Under rule 3 these spread over N free half-blocks, about N × 94 ms, and PR9 shows the TX pool overflows from 5 members. One immediate group frame reaches every moving member. Use one copy.
- **Room acks on each member's own uplink instant** (replacing `GroupStagger`) moves them up to 1.5 s later. That breaks the hub's group listen window and the fallback grace, which assume acks within about 400 ms (`listenWindowUs`, `kMaxListenUs`) [V node:include/GroupStagger.h:33-43]. The proposal must change the hub's fallback timing with it. HW 2026-12-18 shows what happens otherwise: every STOP judged by its third copy.

## S11. Fact check of sections 2 and 4

| statement | verdict |
|---|---|
| Round 1.5 s, 32 slots × 46.875 ms; downlinks on the node's mark | correct (TimedGrid.h:31-37,253) |
| Uplink at mark + 60 ms (`ulOffsetUs`) | correct (hub NodeLinkTiming.h:87; timing.cpp:109). Also restated in `SingleShotAckWait.h:76` and used by the LOGIN placement: all must change together |
| Node waits at most 290 ms, so about 1 in 5 | correct for spontaneous uplinks (LoraInterface.h:541-544; 290/1500 = 19 %). Acks always reach it. Retries and slotted acks are never aimed |
| "It waits while holding the radio" | correct (`takeRadio_` before the aim, LoraInterface.cpp:1090-1128) |
| Hub check ±14.08 ms; a miss resets the hub's confidence | half right: it resets `in_slot_acks`, a diagnostic that no longer gates single shot (TimedModePolicy.h:288-291) |
| Room ack stagger 50 ms per member | correct (GroupStagger.h:25). There are also `ackPromptUs` (+40 ms) and `ackAtStartUs` |
| Beacons slot 31, every 349.5 s | correct (TimedGrid.h:272,277) |
| "Hub keeps quiet while a node transmits: does not exist" | wrong in part: listen windows and the channel calendar exist for expected replies, and bursts respect them (tx_scheduler.h:144-283). There is no reservation for spontaneous uplinks |
| NodeClock 30.5 µs, re-anchored each light sleep and every 1 s while the motor runs, rate compensation in the grid | correct (NodeClock.cpp:99-121; GridState.h:403-418 `stretchUs`) |
| 1533 / 369 / 644 | numbers not re-checked; their meaning is wrong (S5) |
| −3.1 ms downlink air start; 184.4 ms; 6.7 ms gap | wrong: −4.16 ms, 183.34 ms, 5.6 ms on air, −9.4 ms at the hub (S1) |
| +8..+10 ppm raw, −1 ppm residual, node 2, one temperature | correct (memory, ModeTest 2026-09-19) |
| `kUplinkCadDispatchUs`, `kUplinkTxRampUs` are 0 and unmeasured | correct (CmdDispatcher.h:480-481). The unmodelled 2.6 ms RSSI listen is the bigger term (S2) |
| Grid adopted 10-14 s after boot was 8 ms off (2026-09-14) | correct (NodeClock.h:42-46) |
| 100 Hz tick: "sleep short, then busy-wait" as a source to remove | already done on the aimed path (`kUplinkSpinUs`, LoraInterface.cpp:1118-1137) |
| Logging about 3.5 ms per line | correct only once the 128 B UART FIFO is full. Two lines remain on the aimed path (S2) |
| Motor: about 2450 ppm, about 5 ms after the fix | correct; mechanism in S3 |

Everything here is possible without an NVS change. `GridSync` already carries `slotIndex`, `ulOffsetUs`, `symTimeout` and `beaconSlotIndex`, so **no wire change** is needed for the schedule [V MacManagement.cpp:291-305]. Node changes are still needed: the always-aim rule, using `symTimeout`, and the prepare/fire TX path.

## S12. Order of work, and what could be simpler

1. **Remove the known biases first:** S3's APB lock during moves; S2's prepare/fire uplink (drop the RSSI and logs from the aimed path, or count them in the lead); the hub fire priority. Each is small and measurable with existing counters.
2. **Measure,** with the traffic generator, the external reference and the window-edge sweep (S6). Look at the 49/50 B bimodality.
3. **Fix the block geometry** (S1 deaf lead, S8 cap) and the burst policy (S4) on paper, with host tests (proto_sim has the air-channel model).
4. Node: always aim, seal at prepare (S9). Hub: reservations on the existing calendar. Room acks, with the fallback timing changed in the same step.
5. Verify STOP (single and room, random times, motor running).
6. Narrow the window via `symTimeout`, and measure the power.

Simpler options:
- Keep stride 2 (16 nodes) and put each node's uplink at mark + 1 slot instead of 4-slot blocks. With ≤ 117 B uplinks and a shortened prepare lead this fits [E, check with the S1 table]. It halves the capacity loss.
- One immediate STOP group copy instead of N.
- Release unused uplink reservations on "no preamble seen" rather than waiting them out.

## Not verified

- No hardware, logs or captures were examined beyond the committed notes. The 1533/369/644 figures were not recounted.
- The light-sleep wake latency and the per-switch LAC error size are estimates. The DFS mechanism is read from IDF code and supported by the +9 / +60 / +2450 ppm contrast, but it is not measured.
- The size of the largest real uplink, and the cover-command handler turnaround.
- Whether a receiver opened mid-frame (block 0 after the beacon, the next window during a long uplink) loses anything in RxContinuous.
- ESP32 current at 80 versus 40 MHz on this board.
