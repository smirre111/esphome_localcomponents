# Slot design for timed mode: proposal

**Status:** proposal, 2026-12-28. Reviewed (`reviews/review-slot-design-2026-12-28.md`); the findings are
NOT yet worked in, apart from the corrected air-time figures in section 3.1. No code written, nothing flashed.
**Builds on:** `implementation-plan.md` sections 2 and 4 (T0 reference, the 32-slot round, `ulOffsetUs`).

## 1. Summary

In timed mode, **every transmission has a reserved time, in both directions**: commands,
acks, status reports, room commands and beacons. The hub owns the schedule. One rule replaces
the special cases for each kind of message.

**This stands or falls with timing accuracy. The requirement is better than 1 ms**, for every
transmit start and receive opening against the common grid. Hub and node must both hit their
windows. A reservation that a node misses is worse than none, because the hub relies on it.

The accuracy has to be measured before anything relies on it, so a measurement capability
(section 5) comes first.

## 2. What exists today

| Piece | State |
|---|---|
| Round of 1.5 s with 32 slots of 46.875 ms | Exists. Hub downlinks are placed on the node's mark `T0`. |
| Node uplink instant, `mark + 60 ms` (`ulOffsetUs`) | Exists, but the node waits at most 290 ms for it, so a frame ready at a random time reaches it about 1 time in 5. It waits while holding the radio. |
| Hub check of the uplink instant, ±14.08 ms | Exists. A miss resets the hub's confidence in the node. |
| Room ack stagger, 50 ms per member (`GroupStagger.h`) | Exists, separate from the grid. |
| Beacons (slot 31, every 349.5 s) | Exists. |
| Hub keeps quiet while a node transmits | Does not exist. |
| Node clock from the 32.768 kHz crystal (`NodeClock`) | Exists: 30.5 µs resolution, re-anchored after each light sleep and once a second while the motor runs, with rate compensation in the grid. |

Observed: the saved hub logs hold 1533 uplinks in slot and 369 out of slot (mixed firmware
versions, so not a rate). Of those in slot, 644 were more than 5 ms off. **Today's accuracy
is far from 1 ms, and the cause has not been established.**

On 2026-12-28 two STOPs took about 2 s, probably because node 2 was sending a status report
when the immediate copy arrived.

## 3. The schedule

### 3.1 One block per node

Each node gets 4 consecutive slots (187.5 ms).

| Slots in the block | Use | Times relative to the node's mark |
|---|---|---|
| 0 and 1 | Hub to node | air start −4.16 ms (12-symbol preamble), `T0` at 0 |
| 2 and 3 | Node to hub | `T0` at 93.75 ms (`ulOffsetUs` = 2 slots) |

- The longest uplink seen (136 bytes) ends at about 177.7 ms. The next block's preamble
  starts at 183.3 ms: a 5.6 ms gap on air. **The hub also stops listening to prepare its next
  transmission, so this layout does not work as it stands** (review finding 1).
- Blocks 0 to 6 are nodes (slots 0 to 27). Block 7 holds the beacon (slot 31).
- Today node 1 uses slot 0 and node 2 slot 2, so node 2 moves to slot 4.

### 3.2 Rules

1. A synchronised node transmits only at its own uplink instant.
2. The hub transmits to a node only in that node's hub-to-node slots, and never during a
   reserved uplink.
3. **One exception:** a STOP is also sent at once, unless it would overlap a reserved uplink;
   then it waits until that uplink ends (about 40 ms for a status report, 100 ms worst case).
4. A busy channel means: try again one round later. No random delay.

| Message | Where it goes |
|---|---|
| Command | The node's hub-to-node slot. |
| Ack to a command | The uplink instant of the same round if the command is short enough (up to about 130 bytes), else of the next round. |
| Status report, telemetry | The next uplink instant. |
| Room command | A placed copy in each member's hub-to-node slot. |
| Room acks | Each member's own uplink instant. This would replace the 50 ms stagger. |
| Beacon | The beacon slot. |
| Message longer than two slots (for example a 152-byte schedule, 95 ms) | The hub also reserves the slots it spills into. |

### 3.3 Outside the schedule

A node without trusted phase (login, wake-up check-in, fallback burst mode) cannot use slots.
It keeps the channel check and random backoff. The hub cannot reserve time for it, so these
can still collide with scheduled traffic; retries cover that.

## 4. Timing accuracy

### 4.1 Requirement

The error of every transmit start and receive opening, against the common grid, is **below
1 ms for 99.9 % of events**: motor idle, motor running, after hours of light sleep, and just
before the next re-sync.

Today's receive window tolerates ±14.08 ms. Keep it until the 1 ms is measured. It can then
be narrowed, which is also the way to lower timed mode's receive power.

### 4.2 Proposed budget

These are targets to measure against, not known capabilities.

| Contributor | Budget | What is known |
|---|---|---|
| Hub transmit start | 0.2 ms | No figure. |
| Node clock between re-syncs | 0.4 ms | Raw drift +8 to +10 ppm, compensated about −1 ppm (node 2, one temperature). 1 ppm over 349.5 s is 0.35 ms; 10 ppm uncompensated is 3.5 ms. |
| Node receive timestamp (includes wake from light sleep) | 0.2 ms | No figure for the wake delay. |
| Node transmit start | 0.2 ms | `kUplinkCadDispatchUs` and `kUplinkTxRampUs` are 0 and marked unmeasured. |

### 4.3 Means

- **Crystal:** node time is tied to the 32.768 kHz crystal, not to the main oscillator.
- **Re-sync:** the regular beacons, and every other frame received from the hub, correct phase
  and rate. The rate estimate must reach 1 ppm; if it cannot, re-sync more often.
- **Settling after boot:** `NodeClock::settled()` must hold before a node uses slots (a grid
  adopted 10 to 14 s after boot was 8 ms off, measured 2026-09-14).
- **Known error sources to remove:** the 100 Hz scheduler tick (10 ms; sleep short, then
  busy-wait), serial logging on the timing path (about 3.5 ms per line), variable-length work
  between the wait and the transmit start (encryption, allocation, flash).
- **Motor running:** see 4.4. It must be solved.

### 4.4 Why a motor move disturbs the node's clock

The motor does not affect the 32.768 kHz crystal. It changes **which clock the software
reads**, and how that clock is treated.

| Node state | What keeps time |
|---|---|
| Idle | The chip light-sleeps. After every sleep, node time is reset from the crystal, so errors cannot accumulate. |
| Motor running | Light sleep is blocked (`motorLock`, `ESP_PM_NO_LIGHT_SLEEP`). Node time follows `esp_timer`, a hardware timer fed by the APB bus clock. |

**Likely cause (read from the code, not yet proven):** the lock blocks sleep but not frequency
scaling. The CPU keeps switching between 40 and 240 MHz, which changes the APB clock between
40 and 80 MHz. At each switch ESP-IDF rewrites the timer's divider in software, slightly
before or after the clock itself changes, and compensates with a fixed, hand-calibrated delay
(`rtc_clk.c`, `dfs_lact_compensate_table`). Each switch leaves a small error, and they add up.

What supports it:

- Drift during moves was about 2450 ppm (2.45 ms per second), far beyond any crystal.
- With sleep off and the frequency pinned at 240 MHz, `esp_timer` was only +9 ppm off.

The fix of 2026-12-04 resets node time from the crystal once a second. That limits the error
but does not remove its source; timers still run on the disturbed clock (about 5 ms remained).

**Proposed fix:** while the motor runs, also hold an `ESP_PM_APB_FREQ_MAX` lock, so the APB
clock stays at 80 MHz and the timer is never rewritten. Extra power should be negligible next
to a motor drawing about 0.6 A.

**What ESP-IDF itself does** (checked in the 6.0 sources, 2026-12-28):

- Its documentation says `esp_timer` accounts for frequency changes. On the ESP32 that is the
  software divider rewrite above. Espressif issue 9297 reports a clock running fast under
  frequency scaling and cured by the same APB lock. It has been open since 2022 with no reply
  from Espressif; it has no figures and does not name `esp_timer`.
- With an external 32 kHz crystal, IDF corrects light-sleep time using the **nominal** 32768 Hz,
  not a measured period (`sleep_modes.c`, `sleep_low_power_clock_calibration`). That is why the
  node has its own `NodeClock`.
- IDF synchronises nothing to the hub. That part is entirely ours.

**Built 2026-12-28, on node 2 only (fw 1.1.90), not committed** (node branch `timing-fixes`): the APB lock
(`MotorPowerLocks.h`), and an aimed uplink that loads the radio, logs nothing and fires at the
end of a fixed 5 ms check budget.

**Measured on node 2, 2026-12-28** (six moves of about 12 s):

- Clock during moves: **0 to +2 ppm**, largest one-second correction 30 us. Today's moves on
  1.1.89 showed +2668 to +3664 ppm and 3.2 to 4.0 ms. The likely cause above is confirmed by
  the cure.
- Aimed uplinks seen in slot by the hub: 13 during the moves, -0.2 to +2.1 ms, 5 of them
  within 1 ms, mostly late. A small sample; the 1 ms target is not met.
- Uplinks 0.2 to 0.7 s out of slot remain. They are presumably the unaimed ones (290 ms wait
  limit), which this change does not touch.

**Proof before relying on it:** compare moves with and without that lock, using the
corrections the once-a-second reset already sums up. Short errors from switching while the
node is idle and awake (for example during reception) must be measured too.

### 4.6 Measuring each end's transmit error (built 2026-12-28; node 2 fw 1.1.91 and hub)

The radio raises TxDone on DIO0 when the last symbol is out, so `TxDone - air time` is the real
start on air. Each end now files two numbers per transmit (`TxAccuracy.h`):

- **software late:** TX register write minus the planned instant;
- **radio start:** first symbol on air minus the TX register write (includes interrupt latency).

Node: one `TXACC` log line per aimed uplink, with light sleep held off from the aim to TxDone.
Hub: totals once a minute (`tx accuracy (totals)`), all downlinks.

Also changed, to reduce the error itself:

- node: the DIO0 mapping is written before the wait, so only the TX write follows the instant;
- hub: the send task is raised above the main loop, which shares its core, until the TX write.

**What this does not measure:** the receive timestamp on either end. It follows from the hub's
uplink placement error once both transmit errors are known:
`placement error = hub TX + node RX + node TX + hub RX + node clock`.

**First hardware run** (node 2, six moves, about 2 minutes):

| Term | Result |
|---|---|
| Node software late (8 uplinks) | 0.27 to 1.82 ms, median 1.6 ms: the 5 ms send budget was too short |
| Node radio start (8) | 357 to 436 us, median 398 us |
| Hub software late (about 500 downlinks) | about 30 us on average, apart from one frame 416 ms late |
| Hub radio start (about 500) | mean 436 us, 196 to 1320 us |
| Hub placement error of node 2's uplinks | median 4.0 ms late (1.5 ms in the run on 1.1.90) |

**Open: about 1.4 to 3.7 ms is not explained.** It is the placement error less the two node terms,
from the four uplinks that can be paired. It contains the hub's radio start, both receive
timestamps and the node's clock error. Why the placement error grew since the last run is not
known either; the hub change and a different node grid after reboot are both possible.

**Then:** node send budget 8 ms (was 5) and 400 us radio start in the aim lead (fw 1.1.92). An ack
is now aimed only if it asks more than 11.5 ms before the instant (was 8.1).

**Comparison runs, 2026-12-28** (node 2 fw 1.1.92, twelve moves each):

| Run | Hub build | Hub placement error of node 2 (in slot) |
|---|---|---|
| A | new | -1.2 to +0.3 ms (5 aimed), falling about 9 ppm; three at +11 to +12 ms, not aimed as far as the log shows |
| B | previous | -0.8 to +0.15 ms (12), falling about 9 ppm |
| A2 | new | +2.16 to +2.19 ms during the moves (4) |

- Node software late: 1 to 7 us in all three runs. Radio start: median about 0.38 to 0.40 ms.
- A and A2 are the same hub build with different offsets, so the offset is not set by the build.
- **Drift:** the node learns its crystal rate from beacons only (one per 350 s), in part each
  time: +4.7, +9.2, +9.9 ppm, reached about 30 minutes after a restart. Uncorrected, 9 ppm is
  3.1 ms per beacon interval.
- **Aim stops after a beacon** that changes the rate: the phase samples are discarded (54 to 2
  in run B) and the node needs 8 again before it aims.
- **Still unexplained:** an offset of up to about 2 ms that differs between runs. In A2 the node
  reported its own receive phase error as about +0.25 ms while its uplinks landed 2.2 ms late.
- A2: the hub logged no `RE-ESTABLISHED` line for node 2; its commands went as single shots and
  were acknowledged.

### 4.7 Learning the rate after a restart (node fw 1.1.93, on node 2 since 2026-12-28)

- **Rate from stamped frames** (`RateFit.h`): a least-squares line through (hub instant declared,
  node time measured minus it), one point per frame. Used once it has 8 points over 60 s and a
  standard error of 1.5 ppm or less; restarted on every GridSync and after 30 minutes. It does
  not depend on the node's own grid. Beacons then learn only against each other.
- **Phase samples are kept** when the rate changes: they are restated against the moved grid,
  and dropped only if that puts one outside the guard.

**Found 2026-12-28: the receive timestamp is about 2.4 ms late when the frame ends while the node
is in light sleep.** It is not the frame length (32 and 35 byte frames agree to about 0.1 ms, and
the air-time formula is the standard one). Mode test on node 2, fw 1.1.92:

| Run | Phase error p50 |
|---|---|
| Sleep on, 198 marks | +0.15 ms |
| Sleep off, the first 126 marks | -2.20 ms (range -2.60 to -1.77) |

- The beacon that seemed to disagree with data frames was simply received while the motor kept
  the node awake: all five logged beacons fit (three awake and disagreeing, two idle and agreeing).
- A rate learned across the two states is wrong: +18.9 ppm was learned right after the sleep-off
  run, against about 10 ppm true. The stamped-frame fit above has the same weakness.
- The late stamp shifts the node's grid, so its uplinks land about that much late at the hub.
  It accounts for the "unexplained offset" of the comparison runs.
- The asleep jitter is small (p99 about 0.66 ms in the sleep-on run), so subtracting a constant
  from stamps that woke the node should work.

**Wake correction (`WakeStamp.h`, fw 1.1.93).** A DIO0 stamp taken within 1 ms of a light-sleep
exit is moved back by 2.35 ms. Mode test on node 2, no motor moves:

| Run | n | Phase error p50 | p99 | Range |
|---|---|---|---|---|
| Sleep on | 198 | -0.11 ms | 0.77 ms | -0.57 to +1.50 ms |
| Sleep off (900 s) | 598 | +0.00 ms | 0.47 ms | about -1.0 to +1.16 ms |
| Sleep on again | | -0.11 ms | 0.24 ms | -0.71 to +0.30 ms |

- Sleep on and off now differ by about 0.1 ms (before: 2.35 ms).
- 21 of 22 logged stamps came at most 520 us after a wake; one came at 1845 us and was left
  uncorrected. The 1 ms limit and the 2.35 ms constant are measured on node 2 only.
- The rate was learned 145 s after a restart (+11.8 ppm from 39 frames, then +10.4 ppm from 43).
- A later idle beacon, 0.52 ms off the mark, moved the rate to +8.5 ppm. That is one interval
  of 349 s, so 0.5 ms of error read as 1.5 ppm.
- **Beacon tracking loop (`TrackLoop.h`, fw 1.1.94, on node 2 since 2026-12-28).** A
  Two modes. *Acquisition*, until a rate has been measured (or while the anchor comes from an
  unsettled clock), takes each beacon whole, as before. *Tracking* is a PI loop: a
  settled node moves its anchor by half a beacon's error (proportional) and its rate, which is
  the integrator, by an eighth. The error is
  taken whole when no rate has been measured yet, when the anchor came from an unsettled clock,
  or when it is over 2 ms. In the host simulation a lasting 3 ppm step is within 100 us and
  0.2 ppm after 16 beacons (about 93 minutes), and +/-0.5 ms of alternating jitter moves the
  rate by less than 0.6 ppm. The gains are a choice, not yet checked on hardware.
- **Open:** the node log of the mode test shows no beacon line, although the hub queued beacons.
  An idle capture afterwards showed one.
- The < 1 ms requirement is not fully met: the worst sleep-on mark was 1.5 ms.

**Tracking on hardware** (node 2, idle, 75 minutes, `logs/20261228_194205_beacons194`): 12 of 13
queued beacons logged, all in tracking. Error at the mark -0.21 to +0.43 ms; rate +8.07 ppm at the
first, +8.65 to +8.75 ppm over the last six. The first seven errors were all positive while the
rate crept up (about 40 minutes), then they straddled zero. The hub saw node 2's uplinks in slot at
-0.57, -0.38, -0.35, +0.04 and -0.04 ms; one 181 ms out during the warm-up. Acquisition itself was
not seen: the first beacon fell in the mode test, which logs nothing.

**With moves** (12 moves on node 2, 0.6/1.0, `logs/20261228_211332_moves194`): no command failed.
The hub saw 24 uplinks in slot: 22 at -156 to -59 us, then +296 and +326 us after the beacon at
21:17:40. One uplink per move was 0.23 to 0.47 s out of slot (the reply right after the command).
Node radio start 236 to 419 us, software late 1 to 3 us. That beacon read +910 us at the node,
although the hub had been seeing node 2 within 0.16 ms; the loop moved the anchor by half. Why it
read so far off is not known (a late hub transmission of the unstamped beacon would do it).

**Hub beacon log (on the hub since 2026-12-28, `60ae320`).** After each beacon the hub logs
`beacon round N on air +X us after its mark (TX write +Y us, radio start Z us)`, or the write
lateness alone when no TxDone timed it. To compare with the node's `us off our beacon mark`.

**Hub beacon log on hardware** (flashed OTA, `logs/20261228_220908_beaconair`, 8 beacons): on air
+0.32 to +0.58 ms after the mark, TX write 1 to 10 us, the rest radio start. No late beacon, so
beacon timing did not cause the node readings of this run: -1.21 ms at the first beacon after the
hub restart, -0.19 to +0.63 ms after it. The first one cost 0.48 ppm of rate, won back over about
six beacons.

**Where that -1.21 ms came from** (looked into 2026-12-29, logs only). The node's anchor was about
1.25 ms late from the GridSync on (mode test a minute later: p50 -1.25 ms, 37 frames), and nothing
moved it until the beacon. An earlier note here spoke of a 2.4 ms shift: wrong. The -1.07 ms
uplink it rested on was a deferred reply, not sent on a slot.
- The anchor comes from the one GridSync frame. Single frames scatter: against the true anchor
  the burst frames that followed were off by -0.6 to +3.3 ms (one by -2.2 ms, below). Which end
  causes that is not known; the hub logs no per-frame transmit time except for beacons.
- The first beacon after a GridSync is in tracking and also teaches the rate, so an anchor error
  is partly read as rate error (here -0.48 ppm).
- Wake correction: 90 of 96 corrected stamps ran 460 to 520 us after the wake; five ran at 109 to
  351 us. The one of those with a phase sample (351 us) read -3.46 ms, which without the 2.35 ms
  correction is -1.11 ms, in line with the anchor. Probably those edges are not delayed ones. One
  sample, and why they differ is not understood.

Changes made on the PC on 2026-12-29 (suites 2061 and 34 pass, both firmwares build, nothing flashed):
the wake correction applies only to stamps 440 to 560 us after a wake; with a measured rate, the first
beacon after a new time sync corrects the offset whole, leaves the rate alone and moves the earlier
phase samples with the anchor (acquisition is unchanged); the hub logs, per stamped burst, how far from
their stamps the copies went on air ("stamped frame fcnt ..."). Time source audit: RxDone and TxDone are
stamped on both ends in the DIO0 interrupt from esp_timer (node: plus the crystal offset), and transmit
instants are busy-waited on the same clock. Tick counts stored in frame buffers are never used in a
calculation. The hub's poll fallback for a frame without an edge is esp_timer too but only good to half
the poll gap; unplaced burst copies are paced by 1 ms ticks, each stamped with its real fire instant.

On hardware 2026-12-29 (node 2 fw 1.1.95, logs/20261229_102838_stamped, logs/hub_stamped.log, 75 min, no
moves): 101 stamped bursts, first copy on air p50 +0.55 ms, p90 +0.60 ms after its stamp; 5 bursts had a
copy above 1.2 ms (up to 3.5 ms), some with a late TX write (1.0 to 3.3 ms), some with the write on time
and a late TxDone. Beacons went on air +0.22 to +0.56 ms. Node 2 read them -0.51, -1.57, -2.15, +1.28,
+1.58, +1.22, +1.13, +0.94, +0.67, +0.64, +0.73, +0.43 ms: the rate from stamped frames was about
13.5 ppm (inferred: the fit logs nothing; 8 points over 128 s, mostly in two clusters) against about
9 to 10, and the tracking loop then counted the half of the offset it had left uncorrected as rate error,
overshooting to 6.8 ppm. The new wake range and first-beacon-after-time-sync path were not exercised
beyond normal stamps (43 corrected, 1 at 87 ms).

Changes after that run, on the PC only (suites 2067 and 34 pass, both firmwares build): the beacon rate is
computed from the error minus what the previous beacon left uncorrected; the stamped-frame rate fit needs
300 s of span (was 60 s); the hub logs where the time went on a transmit more than 1 ms late ("late
transmit ...": ready, TX write, write done, TxDone polled and by interrupt).

**Still to check:** uplink placement as the hub sees it over a longer run with moves (this run
gave only two in-slot samples, +0.13 and +0.90 ms).

### 4.5 When the requirement is not met

A node whose phase is not trusted stops using slots. A hub that sees an uplink outside its
slot drops that node's reservation until it is in slot again.

## 5. Measurement capability for timed mode

**Purpose:** show where each millisecond goes, on the real system, and keep proving it later.

It is **not a separate radio mode**. It is instrumentation on normal timed mode with a switch
for reporting, so what is measured is what runs.

| Point | Recorded |
|---|---|
| Hub transmit | planned start, actual start |
| Node receive | planned window opening, actual opening, `T0` error of the received frame |
| Node transmit | planned instant, actual start |
| Hub receive | `T0` error of the uplink against the reservation |
| Node clock | rate estimate, correction applied at each re-sync, light sleeps in between |
| Missing | windows with no frame, uplinks not heard, slots missed |

Requirements:

- Production power profile, light sleep on. Measuring with sleep off measures another clock.
- Nothing printed on the timing path. Values are stored and reported afterwards.
- The node reports count, mean, maximum and a histogram in a normal uplink, so node 1, which
  has no serial port, is measured too.
- The instrument must resolve 0.1 ms. The timestamps have their own delays, so check them once
  against an independent reference (for example a logic analyser on node 2 and the hub).
- Prove it responds: inject a known offset (for example +2 ms) and see it in the result.
- Count missing samples. A run with few samples is a failed run, not a good one.
- Runs of at least 2 hours, with motor moves, sleep, and both nodes.

The existing drift test, ModeTest and residual statistics should be checked for reuse, and
replaced by this where it covers them.

## 6. What this does not fix

- A weak link or outside interference.
- Anything before synchronisation.
- Status reports can arrive up to 1.5 s later than today.

## 7. Order of work

1. **Measurement capability** (section 5), no behaviour change. Result: an error table per
   contributor, and the causes of the errors above 5 ms.
2. **Reach 1 ms.** Fix contributors one at a time and re-measure. Stop and revisit the
   requirement or the design if a contributor cannot be brought into budget.
3. **Node: always use the uplink instant**, without holding the radio while waiting.
4. **Hub: scheduler with reservations**, new slot allocation, room acks on the node blocks.
5. **Verify** with STOPs at random times during moves, single and room: every halt under 2 s.
6. Narrow the receive window and measure the power saved.

Host tests can cover the arithmetic and the reservation logic. They cannot show that the
timing is met.

## 8. Open questions

- Is 4 slots per node, 7 nodes, enough for the planned installation?
- Are periodic status reports during a move needed at all?
- How should a node report that it keeps missing its slot, so it shows in Home Assistant?

**Task priorities (2026-12-29, after the late-transmit log).** Hub: the send task runs at 19 from `firePacket` to the TX write and the receive task at 20, both above lwIP (18, unpinned). Outside that window the send task stays at 1, because it busy-waits for TxDone. While a copy is prepared or on the air the receive task does not ask for `radio_mutex_` (`tx_holds_radio_`): the mutex inherits priority, so waiting would raise the spinning send task to 20. For the same reason the priority is given back as a constant, not as `uxTaskPriorityGet()` returned it. Node: an aimed uplink runs at 8 from the wait to the TX write. ESPHome's loop task is fixed to core 1, so the radio tasks stay there; core 0 has WiFi (23) and esp_timer (22).
Still open from the review: polling SPI transfers for register access, waiting for TxDone on DIO0 instead of busy-polling, and calibrating out the radio start delay.

**Result on hardware (75 min, idle, node 2).** Late transmits fell from 16 (hub `eaeb005`) to 4 (hub `8e4389c`); those with a late TX write fell from 12 to 0. All 4 left had the write on time and the transfer slow. Node beacon errors: first after restart +3399 us, then -116 to -700 us; the run before (fw 1.1.96) had -252 to +464 us.

**With polling SPI (hub `d1f9a7b`, 75 min, idle).** No late transmit; all 101 stamped bursts had every copy on air 200 to 899 us after its stamp (median first copy 448 us). Node beacon errors -371 to +441 us, the first after restart included (+77 us). Not yet measured: blind moves, heavy traffic, node 1.

**Radio start allowance (2026-12-29, hub `d7079d5`, flashed).** A frame with an instant is now written `kRadioStartUs` = 440 us before it, so it goes on air about on the instant (expected: -240 to +160 us, from the measured 200 to 600 us radio start). A late-released burst takes its base from copy 0's time on air. The node has no allowance of its own for the hub's radio start, so nothing is counted twice. The hub's "TX write" figures now read about -440 us.
**With the allowance (75 min, idle, node 2).** 97 stamped bursts: copies on air -247 to +503 us around their stamps (median first copy -145 us, was +448), no late transmit, no TX timeout. Node beacons after the first: -346 to +244 us (was -371 to +441). The first beacon after the hub restart read -2705 us: the node's anchor from that restart's GridSync was about 2.9 ms off (all phase samples before the beacon agree), while the hub log shows the GridSync burst on time. The first beacon corrected it. Cause not established; earlier restarts gave +1.6 ms (run 2) and about 0 (run 3).

**Open timing items.** (1) After its own restart the node has no clock rate until a fit or the first beacon (3.4 ms at the first beacon, run 2); keeping the rate needs new persistent storage on the node. (2) The reply right after a command is sent at once, not on a slot. (3) Some DIO0 stamps after light sleep fall outside the corrected range; needs a hardware capture. (4) A frame read by the 20 ms poll has a receive time good only to half the poll gap. (5) Timing during blind moves, under load and on node 1 is unmeasured. (6) The anchor a node takes from the GridSync after a hub restart can be a few ms off until the first beacon (-2.9 ms in the last run); cause unknown. With node fw 1.1.98 (`14d9575`, logs `20261229_212907_awake`) one hub restart gave a good anchor (-12 us); node time was within 0.33 ms of the crystal at every sample on the idle node, yet 4 of 14 phase samples read +1.0 to +2.2 ms with the hub copies on time, which points at the node receive stamp. Over the day, samples stamped with the node long awake read about 0.6 to 1.2 ms higher than those with a wake-corrected stamp (few samples). Receive stamp analysis over 76 samples from 10 recordings, each against the wake-corrected samples within 60 s: wake-corrected stamps spread from -1.6 to +3.5 ms (10 of 60 more than 1 ms off), so the wake delay is not the constant 2350 us the correction assumes; stamps taken long after a wake (12) read +0.3 to +1.3 ms, median +0.7, so the constant also looks about 0.7 ms too large. Proposed next: hold the node out of light sleep across a receive window and compare (not built). Built as `CONFIG_BLINDS_DIAG_AWAKE_RX` (not committed) and run on node 2 for 30 min with three hub restarts (`logs/20261229_222256_diagawake`): 33 samples, none woke the node, 0 of 30 more than 1 ms off their neighbours (-0.44 to +0.74 ms), one raw error above 1 ms (1.16 ms, before the first beacon). Wake-up timing is confirmed as the cause of the large stamp errors. Node time was 0.1 to 0.57 ms ahead of the crystal at these samples (up to 0.33 ms idle without the option). Node 2 is back on 1.1.98.

**Receive stamps: fix and benchmark (node fw 1.1.99, on node 2; committed later in node `33ab6a6`).** (a) A beacon window holds the node out of light sleep, so beacon arrival times are never taken across a wake-up. It covers only windows aimed at a beacon; other frames keep the 2350 us wake correction. (b) Benchmark build `CONFIG_BLINDS_DIAG_ULP_STAMP` (default off): while a receive is open the ULP watches DIO0 and counts its own loop from the edge; each received frame logs how long before the interrupt handler the edge was (`UlpStampMath.h`). It changes no timing decision. It keeps RTC peripherals and the 8 MHz clock powered in sleep, so the wake-up delay it measures is that of this configuration, and it reserves 1 KB of RTC memory, which moves the stored motor position.

**First run (2026-12-30, benchmark build on node 2, 30 min, two hub restarts).** All four beacons arrived with the node awake, so the beacon hold works; their errors were +3407 (acquisition), -999 (first tracking), +27 and +58 us (first after a time sync). The co-processor gave no reading for any of 56 frames that woke the node, and for 14 of 21 others; the seven readings were 104 to 129 us from edge to handler. It appears to stop when the node enters light sleep. The benchmark build now tries three start variants at boot and logs which one runs through a light sleep (built, not flashed). Node 2 is back on the normal 1.1.99. A serial flash is a power-on: the node then drives the blind up to its end stop as a position reference.

**Boot test of the benchmark build (2026-12-30, node 2).** Only "ULP timer left on" keeps the program running through light sleep (99 %; the two variants with the timer off: 0 %). In the first 20 s, five frames that woke the node read 1284 to 1754 us from DIO0 edge to handler, against the 2350 us the normal build subtracts; two of them (86 and 578 us after the wake) are outside the corrected range. This is the benchmark build's sleep configuration and a very small sample. Node 2 is on the normal 1.1.99 again.

**30 min benchmark (2026-12-30, node 2, three hub restarts, `logs/20261230_083335_ulpbench2`).** 83 of 88 frames had a co-processor reading. 62 delayed by a wake-up: median 1640 us from edge to handler, p10 1597, p90 3050, max 5126 (normal build subtracts a fixed 2350). Phase samples against their neighbours within 60 s (26): normal stamp -1.94 to +3.24 ms, 10 over 1 ms; co-processor stamp -0.56 to +0.38 ms, none over 1 ms. The time-sync frames were themselves stamped -0.69, +2.29 and -0.71 ms off after the three restarts. Recomputed offline with co-processor times for both the sync frame and the sample, the 16 samples within 10 s of a restart's sync lie between -0.22 and +0.46 ms. Beacons about 300 s after a sync then still read -1.5 to -1.9 ms: a clock rate error (about 5 ppm) is the next item; that it comes from the badly stamped anchor the rate was learned from is a guess. Offline recomputation; benchmark sleep configuration; power not measured. Node 2 is back on the normal 1.1.99.

**Arrival time from the co-processor (option `CONFIG_BLINDS_ULP_ARRIVAL_STAMP`, default off; node `33ab6a6`, fw 1.2.0).** A received frame's time is the handler's time less the co-processor's reading; without a reading, with more than one edge, or with a reading over 10 ms it stays the fixed wake correction. At boot the node checks once that the program runs through a light sleep and leaves the option inactive if not. Transmit-done times are unchanged.

**30 min with the co-processor time in use (2026-12-30, node 2, idle, three hub restarts, `logs/20261230_094014_ulparr`).** 91 of 94 frames had a reading; no crash. With a clock rate learned (the two restarts after the first beacon, 18 samples up to 171 s after the sync) every sample was within -0.18 to +0.20 ms, and the two beacons about 300 s after their sync read +71 and +62 us. Before the first beacon the node has no rate (+10090 ppb was then learned): errors grew to +1.6 ms in 200 s (4 samples over 1 ms) and the first beacon read +3.1 ms. Against neighbours: -0.21 to +0.35 ms. Node 2 is back on the normal 1.1.99; power cost still unmeasured.

**Send-task priority and deep sleep (2026-12-30; hub part flashed, node part `c30dd59` not).** (a) Hub: the send task runs above the main loop from its wake-up for a placed frame, and while a copy with an instant is prepared; it returns to the low priority after the TX write and when nothing is due. Before, it was raised only at the fire instant; 27 of 692 bursts of that day had a copy 1.0 to 5.7 ms late, in runs during which leftover log clients were also streaming from the hub. With the new hub build and one log reader (30 min, three restarts, `logs/hubprio_20261230_105739`): 277 timed bursts, no late transmit, copies -255 to +555 us around their stamps. How much of that is the priority and how much the removed log readers was not separated. (b) Node, co-processor builds: the 8 MHz clock is released before deep sleep and the program stopped.

**Open idea.** With the clock accurate to 0.2 ms once its rate is learned, the receive window (29.4 ms, 14 ms guard) could narrow to about 7 ms. It has to start wide until the rate is learned, and the hub has to send on time first.

**30 min undisturbed run with the co-processor option (2026-12-30, node 2 on `c30dd59`, hub `C:\hsr50`, `logs/20261230_114953_ulprun`).** No crash or reboot; 15 of 16 frames had a reading. Hub: 45 timed bursts, none late, beacons -103 to +100 us on their marks. Node beacons: +2384 (acquisition), then -613, -858, -1090, -757 us, one over 1 ms: the first rate estimate (11279 ppb, from 211 s) was high and the tracking loop brought it to 10552 ppb over the four beacons. Only four phase samples, all before the first beacon (154 to 1074 us). Node 2 stays on the option build.

**Three-beacon acquisition (2026-12-30, node tree fw 1.2.1, host-tested, not flashed, uncommitted).** A replay of the run above: with the hub's logged lateness removed, the four beacon intervals agree within 7 us (node rate 9.52 ppm); the first rate, 11.28 ppm, came from one time sync frame about 0.28 ms off. The stamped-frame fit had not run (93 s of frames, it needs 300 s). Now the second and third beacon take the rate from the slope to the first beacon and are believed whole (`trackloop::BeaconAcquisition`); tracking starts with the fourth. Replayed errors at beacons 2 to 5: -613, -15, -186, +111 us. Suites: hub 2087/2087 against the node tree, node 35/35.

**Hardware run of the three-beacon acquisition (2026-12-30, node 2 fw 1.2.1 with the co-processor option, hub `C:\hsr50`, `logs/20261230_125544_acq121/`, 30 min).** Beacons 1 to 5: +737, +480, -226 us (acquisition), +369, -51 us (tracking), all under 1 ms; rate 8282 (time sync frame), 9656, 9333, 9464, 9380 ppb. The hub's own lateness on those beacons was -89, +24, -52, +333, +139 us. Phase samples (12, all before the first beacon): -192 to +557 us. No crash or reboot; 29 of 29 frames had a reading.

**Traffic run with three hub restarts (2026-12-30, node 2 fw 1.2.1, `logs/20261230_161451_traffic121`, 45 min).** Node 2 did not reboot and was already tracking (up 3.4 h). Seven beacons -272 to +288 us, rate 9195 to 9309 ppb, kept across the restarts. 26 frame samples after the restarts: -659 to +105 us, none over 1 ms. Node 2 had its grid back 33 to 42 s after each restart. Hub: `on-mark late` 22 (3.5 to 4.2 ms) during node 1's Mode B warm-up after the third restart, and `placed late` 2 to 6 per restart, up to 1.7 s; neither investigated.

**Late frames in that run, from the log and the code (nothing changed yet).** `on-mark late`: the five-argument `nextClearT0ForSlotUs` searches from `now`, but a mark needs the 4.16 ms preamble plus the 10 ms stamp lead (15 ms `kPrepareLeadUs`) before its T0; a mark chosen closer than that leaves late. A timer stream keeps its phase to the grid, so it repeats for the whole run (22 marks, 3.5 to 4.2 ms). `placed late`: an unplaced burst goes out ahead of a placed frame that falls due during it. Traced once (16:37:47): two warm-up marks still queued behind the ModeTest STOP burst, 1.67 s. The other cases were not traced.

**Fix for the on-mark late frames (host-tested, not flashed, uncommitted).** The five-argument `nextClearT0ForSlotUs` now searches from `now` plus `kPrepareLeadUs` and the preamble, so a mark nearer than about 19 ms is left for the next round. Hub suite 2088/2088.

**Bursts wait for timed frames; STOP goes first (hub `a1095ce`, flashed 2026-12-30).** An unplaced burst now waits for the placed frames queued before it that fall due while it would be on air (`txqueue::Queue`, the node's vendored copy changed with it). Only earlier frames count, so a mark stream cannot starve a burst. A STOP (single blind or room) has priority Immediate: it never waits, goes ahead of held bursts and is not deferred past listen windows. Still open: a STOP behind a burst already on the air (review F2). Node tree fw 1.2.2: the co-processor arrival stamp is on by default (Kconfig and `sdkconfig`).

**30 min after flashing `a1095ce` (`logs/20261230_212557_late122`, one restart).** `placed late` stayed at the 2 from the first seconds after boot (0.42 s; the old build showed the same 2 at each restart and then rose to 3 to 6). `on-mark late` 0, but the old build also had none after two of its three restarts. Node 2 beacons -409, +388, +112, +76, -32 us. No STOP was sent.

**A STOP goes into a running burst (hub `c4accd0`, host-tested and built, not flashed; review F2).** `TxPolicy::urgent`, set only on STOP copies. A single urgent copy is sent in a gap between two burst copies if it can be off the air 10 ms before the next one; the burst keeps its instants. It also ends the 400 ms listen after a burst. Limits: a STOP that is itself a burst (a node off the grid) still waits; so does a copy too long for the gap; the node's reply to a STOP sent in a gap can collide with the next copy, in which case the STOP is retried.

**Correction (2026-12-31).** As flashed, that gap insertion almost never fired: with real air times a 45 B STOP did not fit behind a 44 B copy. Now a gap copy is unstamped (39 B) and sent at once, ends 5 ms before the next copy, and that copy keeps its instant on a 3 ms stamp lead. It fits behind burst copies up to 71 B (air times, host-tested; the 3 ms prepare is an estimate, not measured). Built, not flashed.
