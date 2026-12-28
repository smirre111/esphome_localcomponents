# RF link review: optimisation potential (2026-12-28)

Read-only review of a frozen copy of `main` (hub and node). Nothing was edited, built, flashed or contacted. One source outside the frozen copy was read: the serial log `logs/20261227_175631_stop188_motor/node.log` (fw 1.1.88, node 2, motors running).

Labels: **[M]** measured (in that log or an earlier document), **[C]** computed from code and datasheet formulas, **[A]** assumed or estimated.

Not re-reported: the group-command findings P1-P11 (`group-wire-review-c-performance.md`), the node 1 weak link and the TX-pin fix (`project-state.md` 7b), TimeSync and login airtime (`power-rf-review-2026-09-27.md`), and the missing immediate copy for a single-blind STOP (being built).

## Summary

The modulation and power settings are sound. The largest gains are not in the radio parameters but in what the node does with its receiver.

| id | finding | gain | effort | risk |
|---|---|---|---|---|
| RF1 | The listen held open while moving blocks transmit and leaves deaf gaps | no lost uplink per move; STOP latency holds | S-M | medium |
| RF2 | The RSSI noise floor can collapse to -120 dBm and hold frames falsely | up to about 0.6 s per affected send | XS | low |
| RF3 | An empty Mode B window prints a 230-character warning | about 0.2-0.3 mA [A] | XS | low |
| RF4 | "Mode B = one third of Mode A" is not reachable from the radio alone | correct target; about 0.09 mA from a narrower window | S | medium |
| RF5 | The centre frequency puts the channel edge exactly on the band edge | regulatory margin; possibly a quieter channel | S | high (OTA) |
| RF6 | STOP redundancy: one short burst instead of three mechanisms | fewer special paths | M | medium |
| RF7 | The aimed uplink does not allow for the RSSI window | about 3 ms earlier | XS | low |

## Findings

### RF1. Listen-while-moving fights the transmit path, and is not continuous

**Evidence**
- The option only extends a window that is already open (`node/main/LoraInterface.cpp:326`). `motorMoving()` is read in three places only (`:326`, `:670`, `:692`).
- The open window holds `rx_tx_semaphore_`. A frame queued during the move waits 3000 ms (`LoraInterface.cpp:1040`), then logs `rx_tx_semaphore stuck (lost IRQ?) ... abandoning TX`, idles the radio and drops the frame (`:1218`).
- **[M]** The log has 9 drive edges and 9 such errors, each about 4 s after its drive edge (lines 37/98, 273/334, 515/576, ... 1767/1828). This is every move in the session, not a lost interrupt.
- After any RxDone or TxDone the radio sleeps (`LoraInterface.cpp:473`, `frtosTasks.cpp:405`). It listens again only at the next armed window. The same is true between the drive edge and the first window.

**Consequences**
- One uplink per move is lost **[M]**. Which frame it is was not established; from its timing, about 1 s after the drive edge, probably the "moving" status **[A]**.
- **[C]** Deaf gaps of up to about 0.5 s (Mode A) or 1.5 s (Mode B) at motor start, after the abandonment, and after each frame sent or received during a move. A single immediate STOP copy sent into a gap is lost.
- **[A]** The three slow STOPs of 40 (1.5-1.9 s, fw 1.1.78, `project-state.md` 7b) would fit such a gap. This is not proven.

**Proposal.** Make it one rule instead of a window extension: *while the motor moves, the radio's resting state is RxContinuous, not sleep.* Apply it at motor start, after RxDone and after TxDone. The transmit path takes the radio from a resting listen at once (close, send, resume) and does not wait on the semaphore. This removes the special cases in `keepWindowOpen`, `stuckLimitUs` and `noteRxWindowSkipped`.

**Cost [C/A].** About 12 mA for a 25 s move is 0.08 mAh, negligible beside the motor.

**Confirm.** A node 2 serial log of 10 moves: no `stuck` line, and the status uplink reaches the hub. Then 100 dry-run STOPs at random offsets from 0 to 5 s after the start; record the maximum command-to-halt.

### RF2. The RSSI noise floor is set by a single sample

**Evidence**
- `node/main/include/ChannelSense.h:66-69`: any window minimum below the floor becomes the floor at once; recovery is +1 dB per measured send.
- **[M]** In the log the floor (`thr` - 10) starts at -120 and climbs one step at a time, while the quiet channel reads -102 to -107. 7 of 45 checks reported busy, several of them on noise alone (for example `max -102 thr -110 above 8/8`).

**Effect [C].** A false "busy" holds the frame up to twice. Each hold is a random 29-290 ms (`LoraInterface.cpp`, CAD-busy branch), or one slot round for a group ack, which can push it past the fallback time. Recovery from -120 needs about 10 sends, which is hours on an idle node.

**Proposal.** Take the second or third lowest sample instead of the minimum, or clamp the floor at about -112 dBm (thermal floor at BW 500 kHz is about -111 dBm **[C]**). One line plus a host test.

**Confirm.** The `CADRSSI` lines after a boot: `thr` within a few dB of floor + 10 from the first send.

### RF3. Every empty Mode B window logs a long warning

**Evidence**
- `node/main/frtosTasks.cpp:517-529`: five SPI register reads and an `ESP_LOGW` for each empty marked window. It is at warning level, so lowering the log level does not remove it.
- **[M]** The log shows one such line every 1.46-1.6 s.
- The console is UART at 115200 baud. Production log level is INFO (the clamp to WARN applies only during a measurement, `BenchTools.cpp:240-242`).

**Cost.** About 230 characters are about 20 ms of UART per 1.5 s round **[C]**. With the CPU held awake at about 20 mA **[A]** that is 0.27 mA, similar to the whole Mode B receive current (RF4). An empty window is the normal case in Mode B; Mode A does not print it.

**Proposal.** Move the line to DEBUG, or print a count once a minute next to the `duty:` line. The miss is already counted by `noteMarkMissed`. Also recheck the older finding that per-frame INFO logging dominated Mode B awake time.

**Confirm.** Light-sleep percentage in `duty:` over 10 idle minutes in Mode B, before and after; then a meter.

### RF4. The Mode B power goal against the measured floor

**Arithmetic.** Receive duty is 3 x 29.44 / 1500 = 5.89 % (Mode A) and 1.96 % (Mode B) **[C]**. At about 11.5 mA receive current **[A]** the radio averages 0.68 and 0.23 mA. Interactive Mode A was measured at about 1.2 mA total **[M, `power-analysis.md` section 3]**. So the non-radio floor is about 0.5 mA, and Mode B is at best about 0.73 mA, roughly 0.6 of Mode A, not 0.33.

**What the radio can still give.** The guard is +/-14.08 ms (`TimedGrid.h:46,66`), while recorded phase error p99 is 0.9-5.4 ms **[M, `project-state.md` section 6 note]**. A guard of about 8 ms (68 symbols, 17.4 ms window) gives 1.16 % duty and saves about 0.09 mA (about 2 mAh/day) **[C/A]**.

This needs a Mode B width separate from Mode A's, because Mode A needs 3 x window to cover the 88 ms copy stride. That is one more parameter, not a new mode.

**Recommendation.** Do RF3 first. Restate the goal as the measured total current of each mode. Narrow the window only if the meter shows the radio term still matters.

**Confirm.** Average current with a meter in Mode A and Mode B, idle, 30 minutes each. For a narrower window: a Mode B soak of 2000 windows with zero loss, including a beacon gap and a warm and cold day.

### RF5. 433.300 MHz leaves no margin at the lower band edge

**Evidence.** `LoraTiming.h:43`: 433.05 MHz + 250 kHz, with BW 500 kHz. The occupied channel is nominally 433.050-433.550 MHz **[C]**. Crystal error (+/-10 ppm is +/-4.3 kHz **[A]**) and the LoRa skirt put energy below 433.05.

**Proposal.** Move the centre inward, at least to 433.40 MHz. Choose it from an RSSI survey across 433.05-434.79 MHz taken at node 1, whose noise floor is -91 dBm against node 2's -102 **[M]**. If that 11 dB is in-channel interference, a quieter channel recovers it. 433.92 MHz itself is often busy with remotes and sensors **[A]**, so measure first.

**Risk.** It is one constant, but both ends must change together, and node 1 is OTA-only with no rollback bootloader. A failed switch strands it. Do this only after node 1 has had its serial flash. Do not add channel hopping or a fallback channel.

**Confirm.** Survey before; afterwards node floor, hub RSSI and SNR, and CRC error counts for a week. An SDR shows the real band edge.

### RF6. STOP redundancy as one ordinary burst

**Evidence.** A room STOP has three mechanisms: immediate copies (`hub/.../GroupCoordinator.cpp:133-146`), a train on the members' marks, and `kStopCopies` = 3 repeats one round apart (`:269` onwards, `GroupCoordinator.h:123-129`).

**Proposal (after RF1).** A node known to be moving is a continuous listener, so send it a short ordinary burst, 3 copies at the usual 88 ms stride. The node already dedups copies and holds its ack until the burst ends. The policy then depends only on the listening state:

| listening state | send |
|---|---|
| continuous (moving) | burst of 3 |
| grid (Mode B) | on the mark |
| free-running (Mode A) | burst of 17 |

This serves single and room STOP alike. It costs 87 ms of airtime for a 35-byte frame **[C]**. Keep the mark copy only as the case where the hub's belief "moving" is wrong.

**Risk.** It relies on the hub knowing the node moves. Until RF1 is fixed, the status uplink that would tell it can be the frame that is lost.

**Confirm.** The RF1 series with 1 and with 3 copies; compare misses.

### RF7. The uplink aim omits the RSSI sample

`node/main/include/CmdDispatcher.h:482` leads the aim by preamble + CAD (0.32 ms). With the default CAD+RSSI mode, `sampleRssi` adds at least 2.6 ms between CAD and send (`ChannelSense.h:19-20`: 1000 us settle + 8 x 200 us) **[C]**. Aimed uplinks are late by that, inside the 14 ms guard. Add it to the lead when the mode uses RSSI. It matters more if RF4 narrows the guard. Confirm with the hub's uplink offset histogram.

## Checked, no change recommended

**Link budget.** Thermal floor -111 dBm and SF7/BW500 sensitivity about -118 dBm **[C]**. Assuming a reciprocal path, node 1 hears the hub at about -76 dBm against a -91 floor: SNR +15 dB, about 22 dB above the demodulation limit **[A]**. Node 2 has more than 40 dB.

| parameter | verdict |
|---|---|
| SF7 | Keep. SF8 buys about 3 dB for about 1.8x airtime; no margin problem asks for it. |
| BW 500 kHz | Keep. BW 250 doubles airtime. |
| CR 4/8 | Keep. 4/5 would cut a 35 B frame from 28.7 to 20.3 ms and a 60 B frame from 43.1 to 29.2 ms **[C]** (Mode A burst 489 to 345 ms), but airtime limits neither latency, duty cycle nor battery here, and node 1 is noisy. Both ends compute T0 from the fixed rate. |
| Preamble 12 down, 8 up | Keep; 12 was chosen from a measurement. |
| Explicit header, CRC on, LDRO off | Correct. |
| Sync word 0x12 | Common default. Changing it needs both ends for little gain. |
| 500 kHz errata registers 0x36/0x3A | Written correctly for the low band (`lora_setSignalBandwidth`). |
| LNA/AGC | AGC on, fixed gain only on the bench. The `REG_LNA \| 0x03` boost bits are high-band only and do nothing at 433 MHz. |
| Frequency offset, AFC | Not needed: about +/-9 kHz worst case **[A]** against a tolerance of about +/-125 kHz at BW 500. Add no FEI code. |
| TX power | Keep 10 dBm on both ends. No adaptive power or per-node power (a special path for two nodes). |
| Hub listen-before-talk | Not needed at this traffic level. |
| Retry ladders | Reasonable. Early burst abort on ack is not available because the node defers its ack to the burst end by design. |

**Regulatory [C/A].** For 433.05-434.79 MHz, CEPT allows 10 mW ERP below 10 % duty, or 1 mW ERP without a duty limit under a spectral density cap for channels wider than 250 kHz ([ERC 70-03 / CEPT documents](https://docdb.cept.org/download/4435); found by search, the table itself was not read, so verify against the current edition and the national rules).
- 10 dBm conducted is within 10 mW ERP if antenna gain is at most 2.15 dBi.
- The hub may use 360 s of airtime per hour: about 730 Mode A bursts. Real use is far below; there is no duty accounting and none is needed now. Nodes are far below.

**Not verified.** Both drivers write RegOpMode without bit 3 (`LowFrequencyModeOn`), for example `components/lora/lora.cpp:637`. My understanding is that it only selects a register page and the band follows the frequency **[A]**. A bench A/B of packet RSSI with the bit set would settle it; no change is proposed without that.

## Fit with "few modes, no special paths"

- RF1 turns a window-extension exception into one resting-state rule.
- RF6 replaces three STOP mechanisms with the burst that already exists, with a length set by the listening state.
- RF2, RF3 and RF7 are fixes inside existing paths.
- Nothing here proposes a new mode.

## Suggested order

RF1, RF2, RF3 (node only, one OTA), then measure current, then decide RF4. RF6 together with the STOP change in progress. RF5 last, after node 1 has a rollback bootloader.
