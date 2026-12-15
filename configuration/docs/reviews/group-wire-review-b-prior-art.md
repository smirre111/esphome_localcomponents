# Review (b): room group commands on `group-wire` compared with established solutions

Opus, read-only, 2026-12-15. Hub `group-wire` 63fa46d, node `group-wire` a7dcecc (fw 1.1.63). I read `docs/subnet-groupcast-concept.md` (sections 0-16), `docs/reviews/2026-12-group-step2-opus.md`, `docs/mac-wire-format.md` section 6, `docs/implementation-plan.md` sections 4.2-4.3, and the code that decides the behaviour: `GroupPlan.h`, `GroupCoordinator.cpp`, `GroupHubHost.cpp`, `lora_client_group.cpp`, `GroupKeyBook.h`, `lora_client.cpp` (slot assignment), and the node's `GroupStart.h`/`GroupStagger.h`/`GroupLink.h` constants. I did not run anything. The prior-art facts carry a source when I could check them on the web. Facts marked "(from the spec, not re-checked)" are from my knowledge of the standard; the web search did not reach the spec text, so check those before quoting them anywhere else.

## Verdict in five lines

1. **Mechanism: equal to or better than the prior art.** The design takes the right idea from each of the standards that solve this problem: a group key handed out under per-node protection (LoRaWAN TS005, Matter), a counter floor at key install (LoRaWAN `minMcFCount`, Z-Wave MPAN resync), a start time measured from each copy (Bluetooth Mesh `Delay`), and multicast followed by unicast to the members that did not confirm (Z-Wave S2 follow-ups, the Home Assistant Z-Wave multicast helper). It adds two things none of them has: **group acks scheduled by rank** and **one start instant shared across burst-receiving and slot-receiving members**. No mainstream home-automation stack offers blinds that start within about 10-50 ms of each other on battery nodes; this design can, once it is measured.
2. **The premise of D1 is partly wrong, and that is where the over-engineering sits.** "Per-node unicast cannot start simultaneously" is false once a common start time exists. Simultaneity comes from `start_at` plus the hold, not from the group key. The group key only buys **airtime and latency in Mode A** (one burst instead of N bursts). For the two-blind production room, that is about 2 s of latency against about 3.9 s. For a 6-blind room it is about 2 s against about 11 s. So the key pays for itself from about 3 members in Mode A, and **in Mode B it buys nothing**: the design sends N placed copies either way.
3. **The weakest part is Mode B.** A Mode B room of more than 2-3 members is refused (TooSpread). That is not inherent to the problem. It follows from two local choices: each placed copy reserves the generic 400 ms reply window, and members are placed in member-list order. Room members sit on **adjacent slots** (YAML declaration order, `lora_client.cpp:52`), so every next copy wraps to the next round, costing 1.5 s per member. LoRaWAN Class B multicast and Wi-Fi broadcast TWT solve this with one shared group window. A cheaper fix fits this design: a **placed train with acks deferred to after the train** (rec. R1).
4. **Some machinery buys little at today's threat level and is not finished.** Daily key rotation is specified (D11) but `GroupKeyBook::rotate()` has no production caller. Its value is close to zero while K_root is the public `"LoRaHome"` literal (H5): a passive listener who captures a LOGIN can derive the session keys and read `K_gmac` from the `GroupKeyInstall`. Drop rotation from the plan, or tie it to H5.
5. **Recommendation:** keep the design and go to hardware. Before or right after hardware, do R1 (Mode B train with deferred acks) and R2 (anchor every group ack on `start_at`). Simplify R4/R5. Do not adopt a per-room shared Mode B slot (R7) unless rooms larger than 6 or many-room scenes appear.

---

## 1. What the design is, reduced to its decisions

| choice | as built |
|---|---|
| Group authentication | Random per-room `K_gmac` (hub RNG at boot), delivered in a sealed acked `GroupKeyInstall` (PORT 0, SESSION). CMAC-8 over the whole frame, plaintext body, `AUTH = GROUP (4)`, `DST 0xFF`, `SUBNET = room`. Allow-list: only `DL_OPERATION`. |
| Freshness | Group FCNT per key with a sliding window. The floor arrives at install and again in every unicast fallback (`floor_fcnt`). `epoch_s` is checked ±5 s on nodes with a wall clock. Start bounds: `kMaxHold` 5 s, `kLateTolerance` one round. Daily rotation is specified but not wired. |
| Start time | `(start_round u24, start_offset_us)` in hub-grid coordinates. The node computes `start_local = T0(heard copy) + gridDelta(start_at, STAMP)`, holds the decoded op with no side effect, and releases it 130 ms before (supply settle). |
| Delivery | Mode A members: one 17-copy burst. Mode B members: one placed single copy each, in their own slot, serialised by a 400 ms reply window. Unkeyed members: the ordinary op. Asleep members: reported. |
| Acks | After a burst: `burst_end + 40 ms + rank·45 ms`, no random backoff on the first try. Placed copies are answered as unicast is today. |
| Fallback | 1 s after the last reply window: an ordinary unicast op with the same `cmd_id`, `FailKeep`, and `floor_fcnt` that shuts the group window. |
| Ordering | One hub-wide `cmd_id`, with separate session and group guards on the node (F4). |

Size: about 3,000 lines of hub production code plus tests (59 files, +5,807 lines in total) and about 1,700 node lines (39 files).

## 2. Prior art, system by system

### 2.1 LoRaWAN multicast (Class B / Class C, TS005 Remote Multicast Setup, TS003 Clock Sync, TS004 Fragmentation)

**What it does** (from the spec, not re-checked, except where sourced):
- Keys:
  - `McGroupSetupReq` carries `McAddr`, `McKey_encrypted`, `minMcFCount` and `maxMcFCount`.
  - `McKey` travels encrypted under `McKEKey`, which is derived from the device's root key. Its derivation via `McRootKey` is confirmed in [TS005-2.0.0](https://resources.lora-alliance.org/document/ts005-2-0-0-remote-multicast-setup).
  - The working keys are derived: `McAppSKey = AES(McKey, 0x01|McAddr|pad)` and `McNetSKey = AES(McKey, 0x02|McAddr|pad)`.
- Sessions: `McClassBSessionReq` and `McClassCSessionReq` open a time-bounded session at an absolute `SessionTime`, in GPS-epoch seconds.
- Time: clock agreement comes from TS003 (`AppTimeReq/Ans`).
- Class B ping slots: the multicast group uses its own ping slots, computed from the beacon time and the multicast address. All members open the same slot, and the group shares SF, channel and periodicity ([Class B multicast scalability, TU Delft](https://repository.tudelft.nl/record/uuid:17c6f7e9-d814-4b66-8c17-29ded87fe6c0); [Semtech 1.0.4 Class B/C](https://lora-developers.semtech.com/documentation/tech-papers-and-guides/lorawan-1.0.4-class-b-and-c-for-end-devices/lorawan-1.0.4-class-b-and-c)).
- No acks: multicast downlinks are unconfirmed only, and reliability comes from repetition or application-level checks (FUOTA bitmaps). The base spec does not define remote group setup; members just "share the same multicast address and associated keys" ([TU Delft summary of LoRaWAN 1.0.3](https://repository.tudelft.nl/file/File_e893392e-70e6-4f19-94e8-5fa979e1e3c1)).
- Payload: encrypted under `McAppSKey`, with a 4-byte MIC.

**What LoRaWAN does better:**
- **A shared group receive window in Class B.** One transmission reaches every member, so the cost does not grow with the member count. This design pays N placed copies plus N reply windows, and that is exactly what causes TooSpread.
- **Key separation by derivation** (`McKey` → `McAppSKey`/`McNetSKey`). Adding encryption later then needs no second install.
- **Key lifetime bounded by `maxMcFCount`/session timeout** instead of a calendar rotation.

**What this design does better:**
- **Confirmed group delivery** (rank-staggered acks) and **per-member recovery** (unicast fallback with the same `cmd_id`). LoRaWAN multicast has neither.
- **No absolute clock needed.** LoRaWAN group timing needs GPS time (gateway) and TS003 on the device. Here the start is relative to each heard copy's stamp, so a Mode A node with no grid and no wall clock still starts on time.
- **An 8-byte tag instead of 4 bytes.**
- **The same frame serves sleep-windowed (Mode A) and slotted (Mode B) members in one command.** LoRaWAN needs separate Class B and Class C sessions.

**Worth adopting:**
1. Derive `K_gmac` from the installed key rather than using it directly, e.g. `K_gmac = CMAC-KDF(K_room, "GMAC"‖group‖key_id)` with the existing KDF. This costs one KDF at install and leaves `GROUP_SEALED` (D6) a pure node-side change later.
2. Treat a counter ceiling (`maxMcFCount`) as the lifetime bound, instead of daily rotation.
3. The **shared group window** idea, but only in the cheap form of R1 (a placed train) or, for large rooms, R7.

### 2.2 Zigbee groups / scenes; Thread and Matter group commands

**Zigbee:**
- A group command is an NWK broadcast filtered by the APS group table.
- It is protected only by the **network-wide key**: every joined device holds it and can decrypt and forge it ([Silicon Labs, Zigbee security concepts](https://docs.silabs.com/zigbee/8.2.3/zigbee-security/02-concepts)). APS link keys are pairwise, so they do not cover groups.
- No APS acks for groupcast.
- Simultaneity is "everyone hears the same broadcast at roughly the same time" (mesh rebroadcast jitter, tens to hundreds of ms). No start time.
- **Scenes** store per-device targets, so a group "recall scene" is tiny.

**Matter (Thread/Wi-Fi):**
- Group messages are IPv6 multicast, encrypted with operational group keys derived from administrator-provisioned **epoch keys**. Up to three epoch keys exist, each with a start time, which gives planned key rotation ([Matter GroupKeySet](https://matter-js.github.io/docs/interfaces/_project_chip_matter_js.cluster.GroupKeyManagement.GroupKeySet.html)).
- Groupcast is "by design not reliable because it uses no acknowledgment" ([Nordic, Matter group communication](https://nrfconnectdocs.nordicsemi.com/ncs/latest/nrf/protocols/matter/overview/group_communication.html)).
- The Window Covering cluster has no start-time parameter, and sleepy Thread devices get multicast only through parent buffering, so there is no common start there either.

**They do better:**
- Matter's **epoch-key rotation with announced start times** lets rotation happen without a gap.
- Zigbee **scenes** decouple the per-member target from the command. This would matter here only if the room command had to carry different positions per member; today it does not (one position for the room).

**This design does better:**
- **A per-room key instead of a network key (Zigbee).** An extracted blind compromises one room's covers, not the house.
- **Acks and fallback** (neither Zigbee nor Matter groupcast has them).
- **A deterministic common start** (neither has one).

**Worth adopting:** nothing structural. If rotation is ever needed (after H5), Matter's pattern of "install the next key ahead with an activation counter or round" beats a hard swap at a nightly window. Today a new key is simply re-installed at every LOGIN, which is already cheaper than either.

### 2.3 Z-Wave multicast, S2 multicast, FLiRS wake-up

**What it does:**
- A multicast frame carries a node bitmask and is unacknowledged.
- With S2, the controller sends a multicast frame encrypted with an MPAN (Multicast Pre-Agreed Nonce) state per group, "followed by singlecast follow-up frames" ([Silicon Labs zaf_transport_multicast](https://docs.silabs.com/z-wave/7.21.3/zwave-api/zaf-transport-multicast); [Z-Wave security whitepaper](https://cn.silabs.com/documents/public/white-papers/INS13474-Z-Wave-Security-Whitepaper.pdf)).
- The follow-up re-synchronises a member's MPAN.
- Battery blinds are typically FLiRS: they are woken by a 250 ms or 1 s beam aimed at **one** node. The 2021 Transport-Encapsulation revision allowed FLiRS nodes in S2 multicast groups ([Z-Wave Alliance spec](https://sdomembers.z-wavealliance.org/document/dl/652)).
- The practical state is instructive. A 2026 Home Assistant helper exists **because** grouped Z-Wave shades started about 1 s apart under per-device commands. It sends one multicast, then "after the travel time … checks each device's actual value and resends the normal command to any that missed it". S2 devices gain nothing from it and are sent one-by-one ([HA community: Z-Wave Multicast Group helper](https://community.home-assistant.io/t/z-wave-multicast-group-a-helper-that-makes-grouped-z-wave-devices-start-at-the-same-time/1031793)).

**Z-Wave does better:**
- **The follow-up doubles as the counter and nonce resync.** This design's `floor_fcnt` in the fallback is the same idea and arrived at independently. That is good: it is the established answer.

**This design does better:**
- **Follow-ups only to members that did not ack.** Z-Wave S2 follows up to every member, and the HA helper verifies by reading state back.
- **It works for battery (wake-windowed) nodes in one transmission.** In Z-Wave a beam is per node, so a FLiRS room is still popcorn.
- **An explicit common start**, where Z-Wave relies on near-simultaneous reception.

**Worth adopting:** the HA helper's rule "retry the multicast once, then fall back" is cheaper than this design's fixed rule. See R5.

### 2.4 Somfy RTS and io-homecontrol (blind-specific)

**RTS:**
- One-way, with a rolling code per remote channel.
- A group is one remote channel that several motors have learned. "Single channel remotes can operate one individual product or one group" ([Somfy radio technology](https://www.somfysystems.com/en-us/discover-somfy/power-technology/radio-technology-somfy)). Integrators "assign multiple shutters the same ID" ([openHAB forum](https://community.openhab.org/t/howto-openhab2-rfxcom-and-somfy-rts-rollershutters/19138/24)).
- So RTS **is** the "shared group identity + shared counter window" model, with weak (obfuscation-grade) authentication, no ack and no start time.
- Simultaneity is "start on receipt" of one long repeated frame by mains motors that always listen.

**io-homecontrol (from the spec, not re-checked):**
- Two-way, AES-128, with a system key shared by the installation and per-command challenge-response.
- Group or scenario execution from a controller is in practice a sequence of per-actuator commands.

**They do better:**
- **Simplicity.** RTS reaches "a room moves together" with one frame and no state on the controller beyond a counter. This design reaches the same user-visible result with about 4,700 lines.
- The comparison is still fair to this design: RTS motors are mains-powered, always listen, and are insecure.

**This design does better:** everything about security and confirmation. It also starts together on battery nodes with sparse RX windows.

**Worth adopting:** the RTS lesson is "start on receipt is good enough when every member hears the **same** transmission". In this design that holds for an all-Mode-A room: every member hears copies of the same burst, and the burst lasts 1.45 s. Start on receipt would therefore spread starts across the whole burst (one member may hear copy 0, another copy 16). So the start time is needed here, and D1's simultaneity requirement justifies it. RTS gives no simplification to adopt.

### 2.5 Bluetooth Mesh: group addresses, the Delay field, response randomisation, the Scheduler

**What it does:**
- Group addresses with a shared AppKey; a 24-bit SEQ per source plus the IV index and a replay list.
- Generic Set messages carry a **TID** for retransmission dedup, a **Transition Time**, and a **Delay** in 5 ms steps up to 1275 ms ([Silicon Labs generic server](https://docs.silabs.com/btmesh/latest/bluetooth-mesh-api/sl-btmesh-generic-server); [Nordic gen_onoff](https://developer.nordicsemi.com/nRF_Connect_SDK/doc/2.1.4/nrf/libraries/bluetooth_services/mesh/gen_onoff.html)). The Delay exists so a message sent several times is executed at a defined instant. My reading of the Mesh Model spec is that a retransmitted copy carries a reduced Delay; I did not re-check that in the spec text.
- Responses to group-addressed messages wait a random 20-500 ms (Mesh Profile 3.7.4.1). Nordic's stack does not even implement it and uses a flat 20 ms ([Nordic DevZone](https://devzone.nordicsemi.com/f/nordic-q-a/82056/random-delay-for-bluetooth-mesh-access-messages)).
- The Scheduler and Time models run actions at absolute TAI times on devices with a synchronised clock.

**Comparison:**
- `start_at − STAMP` **is** a per-copy Delay. This design re-derived Bluetooth Mesh's synchronised-execution pattern, with µs resolution and a 5 s range instead of 5 ms and 1.275 s. That is a good sign: it is a proven pattern.
- **Better here:** rank-scheduled acks (deterministic, collision-free up to 7 members) are better than Mesh's random 20-500 ms window. With 6 random repliers in 500 ms and about 36 ms ack airtime, the chance of at least one collision is about 1 − Π(1 − 2·36·k/500) ≈ 80 %.
- **Better in Mesh:** a tiny encoding (one byte), and one concept for every model.

**Worth adopting:** the Mesh Scheduler idea for **Mode C rooms** (see 2.8). Nothing to change in the wire.

### 2.6 802.15.4 TSCH / CSL and Wi-Fi TWT

- TSCH has shared broadcast cells and the ASN as network time. The (round, offset) grid here is the same idea.
- 802.11ax **broadcast TWT** lets the AP announce one service period that a group of stations wakes for ([arXiv 2302.11512](https://arxiv.org/pdf/2302.11512); [arXiv 1806.05908](https://arxiv.org/pdf/1806.05908)).
- **This is the canonical answer to "Mode B members each have their own window"**: give the group a shared window.
- Cost on this system: a second 29.44 ms RX window per period per node. Every round, that doubles the Mode B RX duty (1.96 % → 3.9 %), which is about 2/3 of Mode A's 5.9 % and breaks the "Mode B ≈ 1/3 of Mode A" power goal. Every 4 rounds, it adds about 0.5 % duty but up to 6 s of latency, which is worse than today.
- **Verdict:** right in principle, wrong trade for 2-6 blinds. R1 gets most of the benefit for free.

### 2.7 The simpler alternatives the brief asks about

Numbers below are from `mac-wire-format.md` §6 and `implementation-plan.md` §4.2-4.3, with code constants:
- A group frame is about 54 B, about 39 ms on air (SF7/BW500/CR4/8, 12-symbol preamble).
- A burst is 16·88 + 39 ≈ 1.45 s of elapsed time and 17·39 ≈ 0.66 s of air.
- The tracker's reply window is 400 ms; the motor lead is 130 ms.
- Slots are 46.875 ms apart, and room members get adjacent slots (`grid_slot_ = login_slot_`, declaration order).

"Latency" means decision → common start.

| alternative | Mode A, N=2 | Mode A, N=6 | Mode B, N=2 | Mode B, N=6 | air (A, N=6) | node RX-on | sync between blinds | complexity vs. built |
|---|---|---|---|---|---|---|---|---|
| **Built design** | ~2.0 s | ~2.0 s | ~2.1 s | **refused** → popcorn unicast (≈1.9 s per member) | 0.66 s + acks | unchanged; hold ~2 s awake | clock < 1 ms; motor path ~10-30 ms (to measure) | — |
| **A. N sealed unicasts + shared `start_at`** (no group key) | ~3.9 s | ~11.2 s (needs `kMaxHold` ≈ 12 s) | same as built | same as built (same TooSpread) | 4.0 s | unchanged | same | about −40 %: no K_gmac, install, AUTH 4, GroupLink, floor, second cmd_id guard (F4 never arises), key_id in acks |
| **B. One unicast + node relay** (a master blind relays to its room) | 1.85 s + relay | relay grows with N | slot + relay | slot + relay | 0.66 s + relay air | **master must listen for the room: large battery cost** | master-relative only | new node TX role, timing, security; worse on every axis |
| **C. Single burst, per-node payload slots / MAC vector** (option B of concept §3) | ~2.0 s | ~2.0 s | n/a (Mode B still needs placement) | n/a | ~0.66 s + N·10 B per copy | unchanged | same | N tags per copy retag on the H-1 path (8-13 ms peak today ×N): **rejected correctly** |
| **D. Per-room shared Mode B slot** (LoRaWAN Class B multicast / bTWT) | — | — | ~0.6-1.0 s | ~0.6-1.0 s | — | +1.96 % duty if every round | same | new grid object, second node window, promotion and demotion rules |
| **E. Built + R1 (placed train, deferred acks)** | ~2.0 s | ~2.0 s | ~0.8 s | ~1.0-1.2 s | — | unchanged | same | small: a hub placement rule and one node ack rule |

Reading the table:
- Alternative A would have been the cheapest design that meets D1 for 2-3 blinds, and it is what the concept's §1 implicitly ruled out by mistake.
- For a 6-blind Mode A room, the group key is clearly worth it: about 5× lower latency and 6× less air.
- Given that it is built and tested, removing it would be a mistake. But it should be stated plainly: **the group key is an airtime and latency optimisation for Mode A, and synchronisation does not depend on it.**

### 2.8 Mode C (deep-sleeping auto nodes)

**Prior art:**
- LoRaWAN Class A cannot multicast at all.
- Bluetooth Mesh and Zigbee/Matter solve "the room closes at sunset together" with **node-local schedules** on synchronised clocks (BT Mesh Scheduler/Time).

**This system:** nodes already have `ScheduleConfig` and a TimeSync wall clock. A room in Mode C is served by the group path only as "Asleep / not reached". That is correct, but the concept never says how a sleeping room moves together. The answer is identical per-member schedule entries; their spread is the wall-clock spread between nodes.

**Worth adopting:** state it in the concept (R6) and measure the wall-clock spread once. No new code is needed unless the spread is seconds.

## 3. The key design choices, judged

| choice | prior-art reference | judgement |
|---|---|---|
| **Random per-room K_gmac installed by the hub** | LoRaWAN McKey (random, sent under per-device KEK), Matter epoch keys (admin-provisioned) | **Right.** Deriving from K_root would be public (H5). Deriving from per-node keys cannot produce a shared key. One gap: today the install is only as confidential as the session, and the session derives from public K_root, so a passive listener of a LOGIN gets K_gmac. Not a regression (D2), but the per-room key adds no protection beyond "same as unicast" until H5 is fixed. **Small improvement:** treat the installed value as a room root and KDF the MAC key from it (LoRaWAN McAppSKey/McNetSKey separation) so `GROUP_SEALED` needs no wire change. |
| **Plaintext body + CMAC-8** | every standard encrypts group payloads (LoRaWAN, Zigbee, Matter, BT Mesh, Z-Wave S2); MIC widths 4 B (LoRaWAN, Zigbee default), 4/8 B (BT Mesh), 16 B (Matter) | **Acceptable, and the argument in §2 holds** (the blind visibly moves; length, timing and ack leak the rest). The tag is stronger than LoRaWAN's or Zigbee's. One correction to the reasoning: encryption would **not** cost per copy. The body is the same in every copy (the STAMP is in the header), so CTR runs once per command. The real reason to skip it is simplicity (D6), and that is a fine reason. |
| **Counter floor + daily rotation** | LoRaWAN `minMcFCount`/`maxMcFCount`; Z-Wave MPAN resync in follow-ups; Matter epoch rotation | **Floor: right and standard.** Its presence in the install and in the fallback mirrors LoRaWAN and Z-Wave exactly. **Daily rotation: over-specified and not wired** (`GroupKeyBook::rotate()` has no production caller). With K_root public it adds nothing, and the key already changes at every hub boot and is re-installed at every LOGIN. Replace D11's rotation with "rotate on counter ceiling or membership change; revisit with H5". |
| **Start as (round, offset) on the hub grid vs absolute time** | BT Mesh per-copy Delay (relative); LoRaWAN SessionTime (absolute GPS + TS003) | **Better than absolute time** for this system: no clock agreement, works on gridless Mode A nodes, and the error budget is T0 recovery (~1 ms) plus node ppm over ≤ 5 s (< 0.1 ms idle, ~10 ms worst during a motor move). It matches BT Mesh's design. The µs resolution goes beyond what the motor path can use, but it is harmless (a few varint bytes). |
| **Hold-until-start, 130 ms motor lead** | BT Mesh Delay + Transition; no blind standard has it | **Right concept; the lead adds no sync value.** Every member has the same 100 ms supply settle, so starting the supply at the start instant would shift every blind by the same 100 ms and leave the **spread** unchanged. The lead only makes the drive edge coincide with `start_at`, which nobody observes. Keep it (it is cheap), but measure the spread, not the lead. The real jitter sources are the 100 Hz tick on `vTaskDelay(100)` (±10 ms), logging, and reversal (D16: ~1 s). Human perception of a soft-started (1 s LEDC ramp) blind is coarse: a 30-50 ms spread is invisible. |
| **Ack stagger by rank** | BT Mesh: random 20-500 ms; LoRaWAN, Matter and Zigbee groups: no acks | **Better than prior art.** One weakness: two ack rules (burst: `burst_end`-anchored stagger; placed: answer as unicast). That split is what forces the 400 ms reservation per placed copy (see R1/R2). |
| **Unicast fallback with `floor_fcnt`, same `cmd_id`, FailKeep** | Z-Wave S2 singlecast follow-up; HA Z-Wave helper (verify then resend) | **Better than prior art** (targeted, idempotent by `cmd_id`, and it closes the replay window). The **fixed 1 s grace** is arbitrary. Acks can only arrive inside the reply window, so the grace protects nothing, and with FailKeep a needless fallback is harmless (re-ack, no move). Cut it to about 0-200 ms (R5). That saves the late member 1 s, and the late member is the user-visible defect. |
| **Mode A burst + Mode B placed copies** | LoRaWAN: separate Class B / Class C sessions per group | **Right**: a Mode B node's single 29 ms window catches a random burst copy (88 ms stride) with probability ≈ 1/3, so it must be placed. **Inferior in the serialisation**: see TooSpread below. |
| **Known limit: Mode B room > 2-3 refused (TooSpread)** | LoRaWAN Class B multicast, broadcast TWT: one shared window | **The design's clearest inferiority.** Cause (from the code): `GroupCoordinator::command` places copies in member-list order and sets `not_before = t0 + air + 400 ms` after each. Members sit on adjacent slots (46.9 ms apart), so every next mark lies in the next round: start ≈ (N−1)·1.5 s + 0.57 s, which exceeds 4.5 s at N = 4. Fix: R1. |
| **Known limit: fixed 1 s fallback wait** | HA helper waits travel time (it has no acks) | See the fallback row: shorten it; do not lengthen it to travel time. |

## 4. Where the design is over-engineered, and where it is not

**Over-engineered relative to the production room (2 blinds):**
- A hub-wide coordinator, a key book, a separate admission path, two cmd_id guards, key-id ack matching and a floor, about 4,700 lines in total. Alternative A (sealed unicasts with `start_at`) would have delivered the same user-visible synchronisation for N = 2 with about 2 s more latency and none of the key machinery. This is sunk cost, not a reason to remove anything now.
- Daily rotation (specified, not wired; little value before H5).
- `epoch_s` plus the round check plus `kLateTolerance` plus the floor stack up four freshness mechanisms. Each closes a different hole (F7 needs `epoch_s` for gridless nodes), so keep them. Do not add more.

**Not over-engineered:**
- The per-copy stamp-relative start (it is the minimal correct design, and BT Mesh is the precedent).
- Rank acks.
- Targeted fallback with the floor.
- The allow-list before admission, and "group frames are never timing inputs". The latter is a property no standard bothers to state, and it is right for a shared-key design.

**Inferior to prior art:** the per-member placement in Mode B (LoRaWAN and bTWT reach all members with one transmission). Everything else is equal or better.

## 5. Best realistic improvements, with cost and benefit

### R1. Mode B "placed train" with deferred acks (highest value)

**Change:**
- Place the Mode B members' copies back to back in **phase order** (earliest next mark first, not member-list order).
- Do **not** reserve a reply window after each copy.
- Every member answers in the common post-train stagger (R2).
- On air, a copy (~39 ms incl. preamble, from T0 − 4.2 ms to T0 + 35 ms) fits between adjacent slots' preambles with about 7.7 ms to spare. The per-copy restamp and retag (peak 8-13 ms on H-1) does not fit in that gap, so use slot pitch 2 (94 ms) for room members, or prepare copy k+1 before copy k fires (§2.4 prepare/fire).
- Assign room members' `grid_slot_` at pitch 2 from YAML order (codegen only).

**Benefit:**
- Mode B rooms of up to 6 are no longer refused.
- Latency drops from ~2.1 s (N = 2) or refused (N ≥ 4) to about 0.6 + N·0.094 + 0.37 + 0.13 ≈ **0.8-1.2 s**.
- Same air, same node RX duty.

**Cost:** hub `nextClearT0` ordering plus a smaller reservation (`GroupCoordinator.cpp`), a slot-assignment rule (`lora_client.cpp:52`, codegen), and the node ack rule of R2.

**Risk:** the hub must hold RX across the train's end plus the stagger, which is the same listen window as after a burst.

### R2. Anchor every group ack on the authenticated `start_at`

**Change:** `ack_i = start_local − kMotorLead − listenWindow(size) + 40 ms + rank·45 ms`, for burst and placed members alike. This replaces the `burst_cnt > 1` / `burst_end` rule (F10).

**Benefit:**
- One rule for Mode A, Mode B and mixed rooms.
- It is computed from authenticated bytes only (the same principle as section 15).
- It removes the last dependence on burst geometry.
- R1 needs it.

**Cost:** a small node policy change (`GroupStagger.h`) plus a hub-side mirror and tests.

### R3. Say plainly in the concept that sync comes from `start_at`, not from the key

**Change:** rewrite D1's premise to "the key is the Mode A airtime/latency optimisation". Keep alternative A as the documented fallback; it is already what `issue()` does when the group path refuses.

**Benefit:** future reviewers stop re-litigating the question (CLAUDE.md's "conclusions get re-discovered").

**Cost:** documentation only.

### R4. Replace daily rotation with ceiling- and membership-driven rotation; derive the MAC key from the installed root

**Change:**
- Remove the unwired daily rotation from D11.
- Rotate on FCNT ceiling or membership change, and revisit with H5.
- Optionally KDF `K_gmac` from the installed root (LoRaWAN-style separation) so `GROUP_SEALED` is a node-side change later.

**Benefit:** less code that does not run, and a clean path to encryption.

**Cost:** small. The KDF change touches both repos' vectors, so do it only if `GROUP_SEALED` is likely.

### R5. Shorten the fallback grace to about 0-200 ms; optionally retry the group frame once first

**Change:**
- Shorten the grace (an ack cannot arrive after the reply window).
- For a single lost ack, the Z-Wave HA helper's "retry the multicast once" costs a second burst (1.85 s), while the unicast costs the same burst addressed to one node. The fallback is therefore at least as good; keep it.

**Benefit:** a late member starts about 1 s earlier.

**Cost:** one constant and its tests.

### R6. Mode C rooms: document "identical schedules" as the synchronisation mechanism

**Change:** add this to the concept and measure the inter-node wall-clock spread once.

**Benefit:** it closes the one operating mode the concept does not mention.

**Cost:** documentation plus one measurement.

### R7 (only if rooms grow beyond 6 or room scenes become common). Per-room shared Mode B window, LoRaWAN Class B multicast style

**Change:** the room's members open one shared window every R rounds at a room slot; one copy reaches all.

**Benefit:** O(1) transmissions per room command.

**Cost:**
- +1.96 %/R RX duty.
- Up to R·1.5 s of latency.
- A new grid concept with promotion and demotion rules.

**Verdict:** not worth it for 2-6 blinds once R1 exists.

### Rejected: node relay (alternative B) and per-node payload slots in one burst (alternative C)

- **B** costs battery on the relay, adds a hop of latency and needs new trust rules.
- **C** multiplies the per-copy retag on the already tight H-1 path.

The concept was right to reject both.

## 6. Summary table

| aspect | best prior art | this design | verdict |
|---|---|---|---|
| Group key provisioning | LoRaWAN McKey under KEK; Matter epoch keys | random per room, sealed install | equal (security bounded by H5, as for unicast) |
| Key separation and derivation | LoRaWAN McAppSKey/McNetSKey | raw key used directly | slightly inferior (R4, optional) |
| Confidentiality | all encrypt | plaintext + CMAC-8 | acceptable trade; tag stronger than LoRaWAN/Zigbee |
| Counter floor | LoRaWAN minMcFCount, Z-Wave MPAN resync | floor in install and fallback | equal (same idea) |
| Key rotation | Matter epoch keys with start time | at hub boot; daily specified but unwired | over-specified (R4) |
| Common start | BT Mesh Delay (relative), LoRaWAN SessionTime (absolute) | stamp-relative (round, offset) | **better** than absolute; equal to BT Mesh |
| Start determinism | none in blind standards | hold + 130 ms lead, drive-edge log | better; the lead adds no spread benefit, measure the spread |
| Group acks | none (LoRaWAN, Matter, Zigbee) / random 20-500 ms (BT Mesh) | rank TDMA after the burst | **better** |
| Recovery | Z-Wave S2 follow-ups to all; HA helper verify-and-resend | targeted unicast, same cmd_id, floor, FailKeep | **better**; 1 s grace arbitrary (R5) |
| Slotted (Class B-like) members | one shared multicast ping slot / bTWT | one placed copy per member, 400 ms each, list order | **inferior**: TooSpread at N ≥ 4 (R1) |
| Sleep-windowed (Class A/C-like) members | LoRaWAN cannot; Z-Wave FLiRS beam per node | one 17-copy burst for all | **better** |
| Deep-sleep members (Mode C) | local schedules (BT Mesh Scheduler) | not reached (by design) | equal if documented (R6) |
| Complexity for 2 blinds | RTS: one frame | ~4,700 lines | over-engineered for N = 2, justified for N = 6 in Mode A |

## 7. Recommendations ranked by value

1. **R1 + R2: a Mode B placed train with acks deferred and anchored on `start_at`.** This removes the only real inferiority (TooSpread) and cuts Mode B room latency to about 1 s, with no extra air or RX duty. Do it before hardware if cheap; otherwise right after the step 6 measurements, using the hardware numbers for the copy gap.
2. **Measure the start spread first** (step 6.3/6.4: drive-edge logs on both nodes). Every other trade-off (lead, hold bounds, whether the µs offset matters) depends on it. Prior art suggests ≤ 50 ms is invisible on soft-started blinds.
3. **R5: cut the fallback grace from 1 s to about 0-200 ms.** One constant: the late member starts about 1 s earlier.
4. **R3: correct D1's premise in the concept** (the key buys Mode A airtime and latency, not synchronisation). Documentation only.
5. **R4: drop daily rotation from D11** (unwired, no value before H5). Optionally derive the MAC key from the installed root for a future `GROUP_SEALED`.
6. **R6: document identical schedules as the Mode C room mechanism**, and measure the wall-clock spread once.
7. **R7 (per-room shared Mode B window): not now.** Revisit only for rooms of more than 6 or for scenes over several rooms.

## Sources

- LoRa Alliance, [TS005-2.0.0 Remote Multicast Setup](https://resources.lora-alliance.org/document/ts005-2-0-0-remote-multicast-setup); [Remote Multicast Setup v1.0.0](https://lora-alliance.org/resource_hub/lorawan-remote-multicast-setup-specification-v1-0-0/)
- Semtech, [LoRaWAN 1.0.4 Class B and C](https://lora-developers.semtech.com/documentation/tech-papers-and-guides/lorawan-1.0.4-class-b-and-c-for-end-devices/lorawan-1.0.4-class-b-and-c); [FUOTA guide](https://lora-developers.semtech.com/library/tech-papers-and-guides/firmware-updates-over-the-air/)
- TU Delft, [LoRaWAN Class B Multicast Scalability](https://repository.tudelft.nl/record/uuid:17c6f7e9-d814-4b66-8c17-29ded87fe6c0) and [full text](https://repository.tudelft.nl/file/File_e893392e-70e6-4f19-94e8-5fa979e1e3c1)
- Nordic, [Matter group communication](https://nrfconnectdocs.nordicsemi.com/ncs/latest/nrf/protocols/matter/overview/group_communication.html); matter.js, [GroupKeySet (Matter Core 11.2.5.4)](https://matter-js.github.io/docs/interfaces/_project_chip_matter_js.cluster.GroupKeyManagement.GroupKeySet.html)
- Silicon Labs, [Zigbee security concepts](https://docs.silabs.com/zigbee/8.2.3/zigbee-security/02-concepts); [AN1233 Zigbee security](https://www.silabs.com/documents/public/application-notes/an1233-zigbee-security.pdf)
- Silicon Labs, [zaf_transport_multicast](https://docs.silabs.com/z-wave/7.21.3/zwave-api/zaf-transport-multicast); [Z-Wave security whitepaper INS13474](https://cn.silabs.com/documents/public/white-papers/INS13474-Z-Wave-Security-Whitepaper.pdf); Z-Wave Alliance, [Transport-Encapsulation CC spec](https://sdomembers.z-wavealliance.org/document/dl/652)
- Home Assistant community, [Z-Wave Multicast Group helper](https://community.home-assistant.io/t/z-wave-multicast-group-a-helper-that-makes-grouped-z-wave-devices-start-at-the-same-time/1031793)
- Somfy, [Radio technology (RTS channels and groups)](https://www.somfysystems.com/en-us/discover-somfy/power-technology/radio-technology-somfy); openHAB, [RFXCOM and Somfy RTS](https://community.openhab.org/t/howto-openhab2-rfxcom-and-somfy-rts-rollershutters/19138/24)
- Silicon Labs, [BT Mesh generic server (Delay, 5 ms, ≤ 1275 ms)](https://docs.silabs.com/btmesh/latest/bluetooth-mesh-api/sl-btmesh-generic-server); Nordic, [Generic OnOff models](https://developer.nordicsemi.com/nRF_Connect_SDK/doc/2.1.4/nrf/libraries/bluetooth_services/mesh/gen_onoff.html); Nordic DevZone, [random response delay 20-500 ms for group messages](https://devzone.nordicsemi.com/f/nordic-q-a/82056/random-delay-for-bluetooth-mesh-access-messages)
- [Target Wake Time in IEEE 802.11ax (arXiv 2302.11512)](https://arxiv.org/pdf/2302.11512); [802.11ax survey (arXiv 1806.05908)](https://arxiv.org/pdf/1806.05908)
