# Protocol concept review: modes, 1:1 and 1:many, prior art and better alternatives (2026-12-31)

Read-only architecture review. Nothing was built, flashed, sent or committed. No connection was made to the hub or to any node.

**Sources read.** `docs/project-state.md`, `docs/slot-design.md`, `docs/implementation-plan.md` sections 1-4, `docs/subnet-groupcast-concept.md` sections 18-20, `docs/power-analysis.md`, and the reviews `review-stop-and-modeb-2026-12-31`, `review-timing-2026-12-30`, `review-protocol-2026-12-28`, `review-rf-link-2026-12-28`, `review-slot-design-2026-12-28`, `review-general-2026-12-28` and `group-wire-review-b-prior-art`. Code: node `LoraTiming.h`, `RxMovePolicy.h`, `LoraInterface.cpp` (window end), `Kconfig`; hub `lora_tracker.cpp` (radio set-up), `lora_client_delivery.cpp` (`send_stop_now_`, `admitControl`), `GroupCoordinator.h`, `loradevices.yml` (`tx_power`). One hardware log: `logs/20261231_090620_tally/hub.log`, used to measure hub air time.

**Tags.** **[V]** verified in code or a log, with the place. **[C]** calculated here from `LoraTiming.h` or the stated inputs. **[A]** assumption or datasheet-class figure. **[H]** hypothesis that needs a measurement. **[mem]** prior-art fact from memory, not re-checked against the source.

**Not repeated here.** The findings of the earlier reviews are cited by id (F1-F8 of today's review, PR1-PR11, RF1-RF7, S1-S12, GN1-GN11, R1-R7). This review asks what the concept should be. It does not re-list defects.

---

## 0. Verdict in eight lines

1. **The 2 s room STOP is met today only when the channel is otherwise idle.** Measured: 0.46-0.73 s typical, one 1.91 s and one 2.09 s. Worst case is about 2.0-2.4 s whenever another node's 17-copy burst is on the air. The gap insertion `c4accd0` almost never fits (F1). A STOP is also queued behind any sysop in flight (PR1, still open [V `DeliveryPolicy.h:350`]). STOPs cluster when things move, which is exactly when bursts are on the air. So the worst case is the relevant case.
2. **The key fact the concept does not yet use:** a STOP only matters to a node whose motor runs (or that holds a group start), and that node already listens continuously (`RxMovePolicy.h` [V]). So STOP delivery does not need Mode A bursts or Mode B marks. It needs the channel at once. **Recommendation 1:** STOP is a short urgent burst that takes the radio from anything else at the next copy boundary. For a room it is one group frame. Bound: about 0.5-0.7 s whatever the traffic or the room size [C].
3. **Regulation (EU 433.05-434.79 MHz, 10 mW e.r.p., < 10 % duty cycle):** power is inside the limit if the antenna gain is at most 2.15 dBi. Duty cycle is inside the limit: 1.4 % measured over a restart-heavy half hour. But the hub has no budget guard. **The channel placement is out of bounds in practice:** a 500 kHz signal centred on 433.300 MHz puts its lower edge exactly on 433.050 MHz, and any negative crystal error or spectral skirt falls outside the band. Move the centre inward.
4. **Mode A's 17-copy burst is a "fragmented beam"** in Z-Wave terms; classic Z-Wave uses a continuous long preamble instead. A long-preamble frame (0.5 s of preamble) carries the same air time but holds the channel 2.7 times shorter (0.54 s against 1.45 s plus a 0.4 s hold). The node can ack at once, and the node's receive duty can fall from 5.9 % to about 0.5 %. It is not transparent to deployed nodes (§4.4), so it needs a node change and a bench test first.
5. **Power: the light-sleeping ESP32, not the radio, dominates every awake mode** [C/A]: about 0.8 mA floor against 0.68 mA (Mode A radio) and 0.23 mA (Mode B radio). Mode B buys at best about 30 % over Mode A, not the 67 % in the goal (also RF4). A long-preamble Mode A would reach about Mode B's power with no clock agreement. **Measure at the battery before investing further in Mode B timing.**
6. **1:1 operations are sound but layered.** ARQ, acked config, sessions and the FCNT/cmd_id split are good. The complexity is in recovery: four LOGIN recovery strategies (PR8), the REGISTER detour (PR3), ModeTest as the production warm-up (GN3) and the Mode B probe. Most of these exist because a Mode B node is hard to reach when its phase is unknown. A long preamble of one round (1.5 s) reaches any node whatever its phase.
7. **1:many is better than the prior art on confirmation and start sync** (earlier review b). It scales badly in two places: room STOP sends one immediate copy per member (TX pool overflow from 5 members, PR9), and a Mode B room of 4 or more is refused (TooSpread, R1).
8. **Fewest modes:** keep three radio disciplines and drop everything else that behaves like a mode. The three: *sniff* (idle, Mode A/B), *listen* (while actuating), *sleep* (Mode C). Whether "sniff" needs two variants (A and B) is the one open strategic question. §6 names the measurement that decides it.

---

## 1. Goals and constraints as found

| # | Goal or constraint | Source | State |
|---|---|---|---|
| G1 | **STOP halts every blind of a room within 2 s, 3 s tolerated** | project-state 7b | met on an idle channel (measured); not met with a burst on the air (§3.2) |
| G2 | Battery life: Mode B at about 1/3 of Mode A power; interactive about 100 days on an assumed 3000 mAh pack | memory "Mode B Power Goal", power-analysis.md | only 1.2 mA for Mode A was ever measured (Aug, old firmware; where it was measured, battery or 3.3 V rail, is not recorded) |
| G3 | Determinism: every frame at a known time; slot accuracy < 1 ms | slot-design §1, §4.1 | idle node 2: met (beacons ±0.3 ms). During moves, under load and on node 1: not measured |
| G4 | Security: authenticated commands, replay protection, per-room group key | mac-wire-format, concept | mechanism good; **fleet key `K_root` is the public development literal (H5)**, so anyone who reads the public repo and is in range can command the blinds |
| G5 | Range and weak link: node 1 has no serial, is OTA-only, has no rollback bootloader, noise floor -91 dBm | project-state 7, 7b | link fixed by the TX-pin change (+17 dB); node 1 still needs resends on 3 of 4 single STOPs (cause unknown) |
| G6 | Few special modes or paths | owner (this request), PR5, GN7 | many paths exist (§5) |
| G7 | Node and hub change together; node 1 is flashed before the hub; NVS layout fixed | CLAUDE.md | constrains migration (§4) |
| G8 | Common start of a room's blinds | concept D1 | built: `start_at` relative to each copy's STAMP |

### 1.1 Radio parameters and EU rules

**Parameters [V `LoraTiming.h:43-64`; hub `lora_tracker.cpp:169-176`; `loradevices.yml:127`; node `lora.h:95`]:**
- 433.300 MHz, SF7, BW 500 kHz, CR 4/8, explicit header, CRC on.
- Preamble 12 symbols down, 8 up. Sync word 0x12.
- TX power 10 dBm on both ends (hub on PA_BOOST).

The hub driver's `lora_init` writes 17 dBm and 433.0 MHz first. `setup()` overwrites both at once, so this is harmless.

**The applicable entry [found by search; the legal annex itself was not opened: verify against EU decision 2019/1345 (as amended), ERC/REC 70-03 Annex 1 and the national frequency plan]:**
- 433.050-434.790 MHz, non-specific SRD: **10 mW e.r.p., duty cycle < 10 %** (measured per hour), no channel-spacing condition.
- The alternative entry in the same band: 1 mW e.r.p. with -13 dBm/10 kHz for bandwidths over 250 kHz, no duty-cycle limit.
- The 434.040-434.790 MHz entry at up to 100 % duty applies only to channels of 25 kHz or less, so it does not cover this link.

([CEPT docdb 1698](https://docdb.cept.org/download/1698), [EUR-Lex 2011/829](https://eur-lex.europa.eu/eli/dec_impl/2011/829), [Analog Devices SRD summary](https://www.analog.com/en/resources/technical-articles/where-to-go-for-regulations-concerning-shortrange-devices-srd.html), [EUR-Lex 2019/1345](https://eur-lex.europa.eu/eli/dec_impl/2019/1345/oj/eng))

| Item | Value | Verdict |
|---|---|---|
| Power | 10 dBm conducted | **Inside** 10 mW e.r.p. only if antenna gain minus cable loss is ≤ 2.15 dBi. The antennas are not documented: check them. SX127x output accuracy is about ±1 dB [A] |
| Bandwidth and band edge | 433.300 ± 0.250 MHz = 433.050-433.550 MHz [C] | **Out of bounds in practice.** LoRa chirps sweep the full 500 kHz, so the occupied bandwidth is about the BW. Its lower edge sits on the band edge with zero margin. A crystal error of -10 ppm (-4.3 kHz [A]) and the spectral skirt put emissions below 433.050 MHz. Move the centre so that 500 kHz plus margin fits: anywhere in about 433.35-434.49 MHz. Choose from an RSSI survey; avoid 433.775 MHz, where LoRa APRS is common in Europe [mem], and avoid 433.92 MHz remotes if the survey shows them. Same as RF5, raised here from "margin" to "fix" |
| Hub duty cycle | measured **1.4 %** over 29.5 min with a restart, warm-ups and probes: 705 copies, 24.7 s of air [V `logs/20261231_090620_tally/hub.log`, `stamped frame` lines, air time from `LoraTiming.h`] | **Inside.** The cap is 360 s/h, which is about 610-690 Mode A bursts of 40-61 B. A 32-node hub restart is about 190 s in the first hour (5 %) [C, §3.6]. **But there is no accounting:** a retry storm against dead nodes has no ceiling. Add a sliding-hour budget on the hub that refuses background bursts above about 8 % and never refuses STOP |
| Node duty cycle | uplinks of 20-45 ms, a few hundred a day | far inside |
| LBT | node: CAD+RSSI; hub: none | not required under the 10 % entry |

---

## 2. The current concept, reduced to its parts

| Part | Mechanism | Node RX discipline |
|---|---|---|
| **Mode A** (burst/windowed) | Hub sends 17 copies 88 ms apart (1.45 s). The node opens 3 × 29.44 ms windows per 1.5 s and acks after the burst end | 5.9 % RX duty (6.6 % measured) |
| **Mode B** (timed) | Hub grid of 32 slots × 46.875 ms in a 1.5 s round. One placed copy on the node's mark; uplink at mark + 60 ms; beacon slot 31 every 349.5 s. Promotion through the supervisor's ModeTest warm-up | 1.96 % RX duty |
| **Mode C** (auto) | Deep sleep. Class A windows after the node's own uplink | about 0 % RX duty except wakes |
| **Listen while moving** | The radio's resting state is receive while the motor runs, capped at 40 s (`RxMovePolicy.h` [V], unconditional on node HEAD; node 1 on 1.1.89 has the older window-extension variant) | 100 % for about 25 s per move |
| **1:1** | Control slot ARQ (4 retries, 3 s), acked ClientConfig, CoverConfig and ScheduleConfig, LOGIN/REGISTER sessions, cmd_id distinct from FCNT | — |
| **1:many** | Per-room random key, one group frame (a burst for Mode A members, placed copies for Mode B members), rank-staggered acks, unicast fallback with the same cmd_id | — |
| **STOP** | Unicast: an immediate unanswered copy at now + 30 ms (Mode B nodes only), then the tracked STOP placed or as a burst. Room: one immediate copy per placed member, a train on the marks, repeats at +1 and +2 rounds, fallback | — |

### 2.1 Air times used below [C, `LoraTiming.h`, downlink 12-symbol preamble]

| Frame | Downlink air | Notes |
|---|---|---|
| 21 B (MAC mgmt) | 20.5 ms | — |
| 40 B | 30.8 ms | — |
| 45 B (cover STOP, beacon) | 34.9 ms | — |
| 61 B (GridSync) | 43.1 ms | — |
| 95 B | 63.6 ms | — |
| 152 B (ScheduleConfig) | 96.3 ms | — |
| Uplink 25 B ack | 21.6 ms | 8-symbol preamble |

- 17-copy burst of 45 B: 1442.9 ms elapsed and 593 ms of air. The hub then holds 400 ms: **1.85 s of channel per Mode A command**.
- 3-copy mini-burst of 45 B: 211 ms elapsed, 105 ms of air.
- Long-preamble frame of 45 B with a 500 ms preamble (1953 symbols): about 535 ms of air and elapsed time. With a 1.5 s preamble: about 1.535 s.

---

## 3. Assessment with numbers

### 3.1 STOP latency components

These are the parts of command-to-halt.

| Term | Value | Source |
|---|---|---|
| HA → ESPHome → hub decision | tens of ms | [A], unmeasured |
| Immediate lead | 30 ms | `kImmediateLeadUs` [V] |
| Air, 45 B | 34.9 ms | [C] |
| Node receive → motor command | about 10-80 ms | MAC turnaround 7-10 ms [V CLAUDE.md], plus queue hops [A] |
| Fade to halt | 300 ms (user STOP, WP1); 1000 ms if a move ends on its own | [V concept §20] |
| **Measured total, idle channel** | room 0.46-0.73 s; single 0.88-1.04 s; outliers 1.91 s and 2.09 s | [V project-state 7b] |

### 3.2 STOP to one blind, worst case by situation [C unless noted]

| Situation | Mode A node (moving) | Mode B node (moving) | Meets 2 s? |
|---|---|---|---|
| Idle channel | STOP is itself a burst; copy 0 at once → ~0.5-0.7 s | immediate copy → ~0.5-0.7 s [V measured] | yes |
| Immediate copy lost (node sending its own status, collision, node 1 weak link) | next copy 88 ms later → +0.09 s | next chance is the placed tracked STOP at the next mark, ≤ 1.5 s + guard → **~2.0-2.2 s** | A yes; **B marginal** |
| **Another node's burst on the air** | the STOP burst waits for its end (≤ 1.45 s) and the hold (F4) → **~2.0-2.4 s** | gap insertion fits only for ≤ 40 B placed copies (F1), else the same → **~2.0-2.4 s** | **no** |
| Placed frame or beacon just started | ≤ 43 ms extra | ≤ 43 ms extra | yes |
| Sysop in flight with a lost ack (PR1) | queued behind it, 3-15 s | same | **no** |
| Node holding a room start (not moving) | — | STOP at its next mark ≤ 1.5 s. The blind has not started, so G1 holds if the STOP lands before `start_at` | yes (edge: start in < 1.5 s and the STOP copy lost) |
| Auto-mode node moving on its own schedule | **not verified.** The hub treats auto nodes as Class A; whether a STOP is sent at once as a burst was not traced | — | **unknown, check** |

**How often "a burst on the air" happens.** In the tally log, bursts plus holds occupied 27 × 1.85 s / 1770 s = **2.8 %** of the time [V/C]. In a "close everything" scene of N Mode A commands, the channel is busy for N × 1.85 s: 15 s at N = 8 and 59 s at N = 32. A STOP is most likely in exactly that window. So the "2.8 %" understates the conditional probability.

### 3.3 STOP to a room of N (all moving, Mode B, `immediate_stop` on)

Today:
- N immediate copies back to back, about 35 ms of air plus the 15 ms prepare each, so about N × 50 ms.
- Then the train on the members' marks and two repeat rounds.
- Pool of 8: from 5 members the train copies are refused (PR9).

| N | Last member's immediate copy | Halt bound (idle channel) | Remark |
|---|---|---|---|
| 2 | +0.08 s | ~0.6-0.8 s | measured 0.54-0.73 s |
| 8 | +0.38 s | ~0.9-1.1 s | pool exhausted: the answered copy may be refused → unicast fallbacks seconds later |
| 16 / 32 | +0.8 / +1.6 s | 1.2 / 2.0 s | pool and TooSpread make it unworkable |

One group frame would reach all N in 35 ms, independent of N. The members already hold the room key.

### 3.4 Other 1:1 and 1:many latency (command to start or ack) [C]

| Operation | Mode A | Mode B | Notes |
|---|---|---|---|
| Single cover move, idle | node catches a copy within ≤ 0.5 s; ack after burst end, about 1.5-1.9 s | ≤ 1.5 s to the mark; ack at mark + 60 ms | — |
| Room move, N = 2 | ~2.0 s | ~2.1 s (0.8-4.1 s measured, concept §18) | — |
| Room move, N = 6 | ~2.0 s | refused (TooSpread), so popcorn unicasts of about 1.9 s each | earlier review b, R1 |
| Scene of N individual commands, N = 8 / 16 / 32 | 15 / 30 / 59 s | ~1.5 / 3 / 4.5 s (≤ 10 nodes per round) | implementation-plan §4.3 |
| LOGIN after a hub restart | burst | phase unknown: sweep of 4 placed bursts, ~20 s; measured restarts median 9-14 s, max 60 s | PR8 |

### 3.5 Node power per mode [C/A]

Inputs:
- SX1278 RX about 11.5 mA [A].
- ESP32 light sleep 0.8 mA (datasheet [A], also used in implementation-plan).
- Interactive 18 h a day.

| Discipline | RX duty | Radio mean | + light-sleep floor | mAh per interactive day | Notes |
|---|---|---|---|---|---|
| Mode A, 3 windows / 1.5 s | 5.9 % | 0.68 mA | ~1.5 mA | ~27 | measured 1.2 mA total (Aug, old fw; measuring point unknown) |
| Mode B, idle | 1.96 % | 0.23 mA | ~1.05 mA | ~19 | unmeasured. The 230-character warning per empty window (RF3) and INFO logging (GN5) add CPU time |
| Mode B, guard narrowed to ±3 ms | 0.49 % | 0.06 mA | ~0.87 mA | ~16 | S7/RF4; needs the < 1 ms timing on all nodes |
| **Long-preamble sniff, 470 ms period, 2.5 ms sniff** | 0.53 % | 0.06 mA + overhearing (~3.2 mAs per foreign frame, 0.1 mAh/day at 100 frames/day) | ~0.9 mA | ~16-17 | **no clock agreement needed**; 2 wakes/s against Mode B's 0.67 wakes/s. The per-wake ESP32 cost is unmeasured and decides the difference |
| Listen while moving | 100 % for ~25 s | 0.08 mAh per move | — | +0.3 at 4 moves | negligible |
| Mode C | wakes only | — | deep-sleep current unmeasured | 2.4-26 | power-analysis §3 range |

**Reading.**
- The ESP32 light-sleep floor of about 14 mAh a day is the largest single term in every awake mode.
- Mode B against Mode A is about 0.7 times, not 0.33 times (RF4 reached the same figure).
- The power value of the whole Mode B timing stack (grid, beacons, tracking loop, rate fit, ULP stamp, supervisor, warm-up) is at most about 8-10 mAh a day per node. A long-preamble sniff could reach nearly the same without any of it [H until measured].
- A step change (months to years) needs deep sleep while interactive. That needs a radio that sniffs on its own: SX126x `SetRxDutyCycle` wakes the MCU on a preamble, at about 4.2-4.6 mA RX ([Semtech SX1262](https://www.semtech.com/products/wireless-rf/lora-connect/sx1262), [Semtech forum](https://forum.lora-developers.semtech.com/t/sx1262-rxtimeout-when-in-setrxdutycycle/1206)). That is a hardware change and out of scope here. It is noted so that nobody over-optimises the SX127x path.

### 3.6 Scaling from 2 to 32 nodes [C]

| Aspect | 2 | 8 | 16 | 32 | Limit |
|---|---|---|---|---|---|
| Mode B slots (stride 2: `login_slot × 2 mod 32`) | ok | ok | full | **impossible** (stride 1 gives 31) | `lora_client.cpp:56` [V per S1] |
| Slot-design 4-slot blocks | ok | **7 max** | no | no | slot-design §3.1 |
| Scene, Mode A unicast | 3.7 s | 15 s | 30 s | 59 s | burst + hold serialisation |
| Scene, Mode B | 1.5 s | 1.5 s | 3 s | 4.5 s | — |
| Scene with rooms of 4, Mode A group frames | 2 s | 4 s | 8 s | 15 s | — |
| Room STOP today (N members) | ok | pool overflow | no | no | PR9 |
| Room STOP as one group mini-burst | 0.2 s | 0.2 s | 0.2 s | 0.2 s on air; acks N × 50 ms after (1.6 s at 32), which do not delay the halt | — |
| Hub restart, air in the first hour | ~12 s | ~48 s | ~95 s | **~190 s (5 % duty)** | per node: LOGIN sweep ~2.3 s + GridSync + config + warm-up ~2.6 s |
| Uplink ALOHA load (15 min check-ins, ~30 ms) | ~0 | ~0 | 0.05 % | 0.1 % | correlated uplinks at move end (P10) matter more than the average |

---

## 4. Comparison with existing solutions

| System | How a sleepy actuator is reached | Group / 1:many | What to take | What this design already does better |
|---|---|---|---|---|
| **LoRaWAN Class A/B/C** ([Semtech 1.0.4 B/C](https://lora-developers.semtech.com/documentation/tech-papers-and-guides/lorawan-1.0.4-class-b-and-c-for-end-devices/lorawan-1.0.4-class-b-and-c)) | A: only after an uplink. B: beacon every 128 s plus ping slots (period 1-128 s) [mem]. C: always listening (mains) | multicast in Class B/C, unconfirmed; shared group ping slot | Mode B = Class B with a 1.5 s ping period and a 349.5 s beacon. Listen while moving = a temporary Class C. **Class B multicast's shared group slot** is the canonical 1:many answer (R7) | confirmed group delivery, start sync without GPS time, 8-byte tag |
| **Preamble sampling / wake-on-radio** (B-MAC long preamble, X-MAC strobes, ContikiMAC repeated full frames with early stop, WiseMAC phase-learned short preamble) [mem] | receiver samples the channel every P; sender covers P with a long preamble or repeated frames | broadcast = full-length strobe | **Mode A's burst is ContikiMAC-like** (repeated full frames) but without the early stop on ack. **Mode B is WiseMAC-like** (learned phase, short wake-up) but with a 29 ms window where WiseMAC would use a short sample plus a slightly longer preamble | per-copy STAMP lets every copy carry exact timing |
| **SX127x CAD** ([Semtech CAD note](https://semtech.com/uploads/technology/LoRa/cad-ensuring-lora-packets.pdf)) | 0.32 ms at SF7/BW500 [V `kCadUs`]; detects preamble chirps | — | a cheap sniff for long-preamble wake. Risk: lost CAD-done interrupts already seen on these nodes (memory "Lost CAD-done") and false detections reported on the SX126x family ([Semtech forum](https://forum.lora-developers.semtech.com/t/llcc68-cad-randomly-wake-up-issue/242)) | — |
| **Z-Wave FLiRS** ([Silicon Labs latency report](https://docs.silabs.com/z-wave/7.24.3/z-wave-performance-report/network-latency), [overview](https://docs.silabs.com/z-wave/7.24.3/z-wave-performance-report/overview)) | node sniffs every 250 ms or 1000 ms. Classic Z-Wave sends a **continuous beam** (extended preamble), so latency ≥ the wake interval and the channel is fully occupied. Z-Wave LR uses a **fragmented beam** (about 110 ms fragments) so others can talk between fragments | multicast + singlecast follow-ups | the beam is the established answer for battery blinds and locks. The fragment-versus-continuous trade-off is exactly Mode A burst versus long preamble. Fragments allow interleaving (STOP); a continuous beam is shorter overall and can still be aborted by the sender | targeted follow-ups, rank acks, common start |
| **Zigbee / Thread / Matter sleepy end devices** [mem] | parent buffers; the child polls (seconds); Thread CSL = synchronised sampling (like Mode B) | groupcast without acks | CSL shows that the synchronised-sampling form needs only a small window when the clock is good (this is S7/RF4) | acks, common start, per-room key |
| **TSCH / 802.15.4e** [mem] | slotframes, ASN as network time, dedicated and shared cells, channel hopping | shared broadcast cells | the "one schedule owns every frame" idea of slot-design. TSCH needs a 10 ms slot and µs sync, so it is heavier than the need here | — |
| **BLE periodic advertising with responses (PAwR, BT 5.4)** [mem] | the advertiser sends in subevents at a fixed period; each device listens to its subevent and answers in a response slot | one advertiser to thousands, slotted responses | conceptually identical to Mode B plus slotted acks (slot-design). It confirms the design direction; ESL shelf labels use it at scale | — |
| **Somfy RTS** ([Somfy](https://www.somfysystems.com/en-us/discover-somfy/power-technology/radio-technology-somfy)) | one-way, mains motors always listening | a group = one remote channel learned by several motors | "start on receipt" when everyone hears one transmission | security, confirmation, battery |
| **io-homecontrol** [mem] | two-way 868 MHz, AES; battery actuators sniff (preamble sampling); controllers mostly sequence per-actuator commands | per-actuator sequence in practice | confirms preamble sampling is the industry choice for battery blind motors | common start, group frame |
| **LoRa mesh stacks** (Meshtastic, LoRa APRS digipeating) [mem] | flooding with random rebroadcast delays; nodes mostly listen continuously | flood | nothing for actuators: latency of seconds and RX always on. One room of blinds needs no mesh | — |

**Bottom line of the comparison.**
- **Confirmation and start sync:** the design is ahead of the field (earlier review b).
- **Wake-up:** it is on par with the field in form (bursts = fragmented beam; Mode B = WiseMAC/CSL/PAwR). It is behind the field in one respect: the industry pairs a short *sniff* with a long *beam*, while here the node opens a 29 ms *window* in both modes. A window of that width is the cost of not making the sender cover the uncertainty.
- **Urgent traffic:** none of the standards treats STOP specially. A blind STOP is a local requirement, and the clean answer is preemption plus continuous listening while actuating, which this design has half built.

---

## 5. Better alternatives using what exists

Each alternative lists latency, power, air, what changes, migration, risk and effort. Effort: S < 1 day, M = days, L = a week or more.

### A1. STOP = urgent preemption + "a node with a pending or running actuation listens" (recommended, first)

**Rule (one, for unicast and room alike).**
1. A STOP is sent at once as a **mini-burst of 3 copies at 88 ms**. A unicast STOP is the sealed unicast frame. A room STOP is **one group frame**, the room key already being installed.
2. **It takes the radio from anything else.**
   - A running burst loses **one copy slot**: the STOP replaces copy k and later copies keep their instants. Every copy carries its own STAMP, and a Mode A member catches 16 of 17 copies as well as 17 [H, small catch loss: verify in the air-channel model].
   - Alternatively, abort the burst at the copy boundary and restart it afterwards.
   - A placed frame is delayed at most one frame (≤ 43 ms).
   - A long-preamble frame (A3) is aborted mid-preamble.
   - A sysop in flight does not block it (PR1): the STOP is started, and the sysop is re-queued.
3. **The node listens continuously from the receipt of a held move until its start, and while the motor runs.** The first half is new: today a member holding a room start up to 5 s listens only on its mark. Cost: ≤ 5 s × 11.5 mA, rarely.
4. The tracked STOP (acked, retried, placed or burst) stays only as **confirmation and the fallback** for a node the hub believes is not listening. With A1, the immediate per-member copies, the `kStopCopies` repeat rounds, the train for STOP, gap fitting (`c4accd0`, F1/F4/F6) and the `immediate_stop` switch become unnecessary.

**Latency [C].**
- Worst case: next copy boundary ≤ 88 ms + 30 ms lead + 35 ms air + node ≤ 80 ms + fade 300 ms = **≤ 0.53 s**.
- With one copy lost: + 88 ms.
- Room of any size: the same.
- Measured today on an idle channel: 0.46-0.73 s. So A1 makes that figure the worst case, not the best.

**Air.** 105 ms per STOP. A displaced burst loses one copy or is repeated (1.45 s), which is rare.

**Changes.**
- Hub: `TxQueue`/tracker preemption at the copy boundary (the abort at a copy boundary already exists for same-node supersession, `lora_tracker.cpp:1296` [V per today's review]); a group mini-burst in `GroupCoordinator` replacing `planImmediate_`; PR1 (a STOP starts at once); F2's `tx_gen`.
- Node: listen while holding a start (`GroupStart` + `RxMovePolicy`, a few lines).
- Acks: rank-staggered after the third copy (R2's `start_at` anchor works).

**Migration.**
- The hub part works with node 1 on 1.1.89: it listens while moving (WP5 variant) and accepts group frames and repeated copies.
- The listen-while-holding part needs the next node 1 OTA. Until then, the placed fallback covers it.

**Risk.** Low to medium. The node must not be transmitting: a status uplink during a move makes it deaf for 20-45 ms. That is why 3 copies are used. Suppress move-time status uplinks except the end-of-move report (slot-design open question 2).

**Effort.** M (hub), S (node).

### A2. Regulatory hygiene (recommended, now and later)

- **Now, hub only, S:** a duty-cycle budget per sliding hour.
  - Count air per transmission (`downlinkTimeOnAirUs` × copies).
  - Above about 8 %, defer Background traffic (warm-ups, probes, demote sweeps, retries for nodes silent over an hour). Never STOP or a user command.
  - Log the hourly figure next to `tx accuracy (totals)`.
- **Later, both ends, M, high risk:** move the centre frequency inward after an RSSI survey (RF5).
  - **Node 1 constraint:** one shared constant, and a failed switch strands an OTA-only node without a rollback bootloader. Do it only after node 1's serial bootloader flash.
  - Or ship a node build that, after N minutes without hearing the hub on the new frequency, listens on the old one too. That is a temporary acquisition path, to delete one release later.
- **Check the antenna gains** of hub and nodes against 10 mW e.r.p.

### A3. Long preamble instead of the 17-copy burst for Mode A downlinks ("beam"); bench first

**Mechanism.**
- The hub sends one frame with a preamble that covers the receiver's sampling period P: about 1953 symbols for P = 0.5 s.
- The node keeps its 3-per-round sampling and needs only to detect a preamble. It then stays in receive until RxDone.
- BURST_CNT = 1, so the node acks at once.

**Effects [C].**

| Quantity | 17-copy burst (45 B) | Long preamble (45 B, P = 0.5 s) |
|---|---|---|
| Air | 593 ms | 535 ms (same) |
| Channel held | 1.45 s + 0.4 s hold = **1.85 s** | **~0.56 s** including the ack (3.3× less) |
| Command to ack | ~1.5-1.9 s | ~0.6 s |
| Node RX duty | 5.9 % (29.44 ms windows) | ~0.5 % if the window becomes a 2.5 ms sniff; overhearing ~3.2 mAs per foreign frame |
| Scene of 32 unicasts | 59 s | 18 s |
| Reaching a node of unknown phase (Mode B after a hub restart) | needs the 4-burst phase sweep (~20 s) | one frame with a 1.5 s preamble (1.54 s of air) reaches any phase |

**What it would remove later.**
- The LOGIN phase sweep and most of PR8's ladders, and the REGISTER placed/unplaced alternation.
- The per-copy restamp and retag on the H-1 path.
- Burst dedupe classes and BURST_IDX/BURST_CNT handling. Keep the wire fields.
- The 400 ms post-burst hold.

**Not transparent to deployed nodes [V `LoraInterface.cpp:407-454`, `LoraInterface.h:287`].**
- A window that sees a frame arriving extends itself at most `kMaxWindowEndExtensions` times. That is about 6 × 29.44 ms ≈ 176 ms, sized for the longest normal frame.
- A window that detects a 500 ms preamble early closes before the sync word.
- So node 1 on its current firmware would catch an LP frame only when its window falls in the last ~170 ms of the preamble [C, about 1 in 3 per window].
- It needs a node change (a preamble-aware extension, and possibly RegPreamble set high on receive), plus a capability bit in LOGIN or the PhaseReport, so that the hub uses LP only for capable nodes and keeps bursts for the rest.

**Bench questions [H].**
1. SX1278 lock and decode when RX starts mid-preamble, with RegPreamble at 12 and at the maximum.
2. Minimum sniff length for 99.9 % detection at node 1's SNR.
3. CAD as the sniff, and the lost CAD-done interrupt.
4. That T0 recovery is unaffected. It should be: `t0FromRxDoneUs` does not depend on the preamble. Only the hub's fire-to-T0 constant becomes per-frame.

**Risk.** Medium. Every foreign LP frame wakes every Mode A node for about 0.28 s on average. The sender cannot be interrupted by others, but it can abort its own transmission for a STOP (A1).

**Effort.** M (hub), M (node), plus the bench.

### A4. Mode B: finish cheaply, do not build the full reservation schedule

Mode B now meets < 1 ms on an idle node 2 (slot-design §4.7). What is left that is worth building:
- **R1/R2 of the earlier review** (room train, acks anchored on `start_at`), unless A1 already gives what rooms need. A1 covers STOP. Room *moves* in Mode B with 4 or more members still need R1.
- **Narrow the window through `symTimeout`** (S7/RF4), once node 1 is measured, and only if the meter shows the radio term matters.
- **Aimed uplinks always** (slot-design step 3) and the F1 ordering rule of review-timing (bursts respect placed reservations). With A3, bursts shrink to 0.56 s and the conflict shrinks with them.

Not worth it for 2-16 nodes:
- the 4-slot block reservation scheduler (slot-design §3): it caps the system at 7 nodes (§3.6);
- a per-room shared Mode B window (R7).

### A5. Merge Mode A and Mode B into one "sniff" discipline (strategic option, decide by measurement)

If A3 works and the meter shows long-preamble sniffing within about 10 % of Mode B's battery current, Mode B's remaining advantages are:
- (a) 15× less downlink air per command;
- (b) scene time (4.5 s against 18 s at 32 nodes);
- (c) slotted uplinks.

For a household of 2-16 blinds, (a) and (b) stay far below the duty limit and below user-visible thresholds, so they do not matter.

**What merging deletes** [V file names from project-state §3 and the reviews]:
- the grid, beacons and `TrackLoop`/`RateFit`/`WakeStamp`/ULP arrival stamping;
- the Mode B supervisor, the ModeTest warm-up (GN3), the probe, promotion and demotion;
- the demote sweep and GridSync/GridDemote handling;
- most of `NodeLinkTiming` and single-shot Rule 4.

That is thousands of lines and the largest source of recent defects.

**What stays:**
- STAMP-relative group start;
- rank acks;
- the Class A windows of Mode C.

**Downside.** The invested timing work is set aside. Keep the code on a branch and the grid wire fields reserved, so that it can come back if the fleet grows past about 16 nodes or scenes become common.

**Status.** Not recommended now. Recommended as **the question the next power measurement must answer**.

### A6. ContikiMAC-style early burst stop (alternative to A3; lower value)

The node acks in the gap after the copy it caught; the hub stops the burst on that ack. This needs:
- the node to answer without CAD/RSSI within about 38 ms (the gap between copy end and the next prepare: 88 - 35 - 15 [C]);
- the hub to listen between copies.

It would halve the average burst. It is tight against the 10 ms turnaround plus 21.6 ms ack air, and it does not help group bursts (their acks are anchored on the burst end). Prefer A3.

### A7. Remove and simplify (in the order the above make them unnecessary)

| Remove | Made unnecessary by | Prior id |
|---|---|---|
| Gap fitting (`sendUrgentInGap_`, `popInGap`), and F1/F4/F6 | A1 slot stealing | today F1, F4, F6 |
| Per-member immediate STOP copies, `kStopCopies` repeat rounds, the STOP train, the `immediate_stop` YAML switch | A1 group mini-burst | PR5, PR9, RF6, GN7 |
| ModeTest as the production warm-up and the bench in production | GN3 (ordinary placed MAC frames), or A5 | GN3, GN4, PR6 |
| Mode B probe | repeat the node's mode announcement on the next 1-2 uplinks, or A5 | today F2/F3 |
| LOGIN phase sweep, REGISTER alternation, `request_register` detour | A3's 1.5 s LP LOGIN; PR3; PR8 | PR3, PR8 |
| Second receive-window implementation, LNA option, channel-sense modes, CAD probe | done questions | GN7, PR6 |
| Daily group key rotation (not wired) | — | R4 |

---

## 6. Ranked recommendation and roadmap

| Rank | What | Why | Effort | Node 1 |
|---|---|---|---|---|
| 1 | **A1: STOP preemption + group mini-burst + PR1 + F2 `tx_gen`** (hub); listen while holding a start (node, next OTA) | the only change that makes the 2 s STOP hold under traffic and for any room size; removes three STOP mechanisms | M + S | hub part works with 1.1.89 |
| 2 | **A2 now: hub duty-cycle budget; check antenna gains** | compliance by construction, not by luck | S | none |
| 3 | **Measure power at the battery** (M1 below), with WARN logging (GN5) and RF3 applied | decides A3/A5 and whether more Mode B work pays | S (bench) | — |
| 4 | **A3 bench** (M2), then LP for capable nodes | 3× less channel blocking, at-once acks, reaches any phase; path to deleting the LOGIN ladders | M + M | capability bit, OTA |
| 5 | **A7 deletions** as each enabler lands | the owner's "few modes" goal | S each | — |
| 6 | **A4 Mode B finish-off** (R1 if Mode B rooms of 4 or more matter; `symTimeout` narrowing after measurement); do not build 4-slot blocks | — | M | OTA |
| 7 | **A5 decision**: merge A and B if M1 and M2 say the power gap is ≤ 10 % | removes the largest body of special code | L | OTA |
| 8 | **A2 later: frequency move** after node 1's serial bootloader flash | out-of-band emission risk at 433.05 MHz | S code, high rollout risk | serial first |
| — | **H5 key provisioning** stays the largest security gap: public repo plus public fleet key | — | M-L | — |

**Roadmap.**
1. Week 1: ranks 1 and 2, hub only; host tests with a rig whose `waitTxDone` advances by real air time and an 88 ms stride (today F1's test gap); hardware M3.
2. Week 2: M1 and M2 on the bench; the node OTA with listen-while-holding and the capability bit.
3. Then: A3 on the hub for capable nodes, and the A7 deletions.
4. Then the A5 decision.
5. The frequency move whenever node 1 gets its serial flash.

### Measurements needed to decide

| Id | Measurement | Decides |
|---|---|---|
| M1 | Battery-terminal current (note the voltage and regulator), 30 min each: Mode A idle, Mode B idle, a long-preamble sniff prototype, deep sleep; log level WARN. Also record where the Aug 1.2 mA was measured | A3/A5; the real Mode B gain; RF4 |
| M2 | SX1278 bench: LP frame of 500 ms and 1.5 s preamble against windows and sniffs started at random offsets; catch rate against RegPreamble setting, sniff length and SNR down to node 1's -91 dBm floor; CAD-done loss rate; T0 error of LP frames | A3 feasibility |
| M3 | 100 STOPs at random offsets 0-5 s into a move, **with another node's burst deliberately on the air** in half of them; single and room; node 2 serial plus a halt-time field reported by node 1 in its ack or telemetry (node 1 has no serial) | whether A1 meets 2 s in the worst case |
| M4 | SDR survey 433.05-434.79 MHz at node 1 and at the hub; occupied bandwidth and the emission below 433.05 MHz at the current setting | the new centre frequency; the regulatory verdict |
| M5 | Hub air per hour over a week (the new budget counter) | duty headroom at scale |
| M6 | Reconcile the fade figures (0.3 s against 0.5-1.8 s in different notes) on the real motor | the STOP budget |
| M7 | Trace a STOP to an auto-mode node during its scheduled move (code first, then one trial) | whether Mode C has a G1 gap |

---

## 7. What is verified, calculated or hypothesis

- **[V]**
  - Radio parameters and power.
  - Air-time constants.
  - Hub duty 1.4 % in one log.
  - The `kMaxWindowEndExtensions` window-extension bound (why LP is not transparent).
  - Unconditional listen-while-moving on node HEAD.
  - `admitControl` still queues a STOP behind a sysop.
  - The immediate STOP copy only for grid-aligned nodes (`send_stop_now_`).
  - Measured STOP and Mode B figures, cited from project-state and slot-design.
- **[C]**
  - All latency bounds in §3 and §5.
  - Power per mode (with the [A] inputs).
  - Scaling table.
  - LP and mini-burst air times.
- **[H]**
  - A copy stolen from a burst costs the burst's members little.
  - LP detection works when RX starts mid-preamble.
  - LP sniffing reaches about Mode B power.
  - The auto-mode STOP path.
  - Band-edge emissions measurable below 433.05 MHz.
- **Regulatory figures** come from search results and summaries; the legal annex was not read. Verify before relying on them.
