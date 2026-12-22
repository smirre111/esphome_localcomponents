# Concept: room groups (subnet addressing) and authenticated-only commands

Status: **v2, decisions taken; step 0 confirmed and fixed, step 1 done** (2026-12-04, section 14). Concept of 2026-11-26. Written against hub `6554c28` / node `266805e` (fw 1.1.61). Builds on `docs/mac-wire-format.md` (v1). v2 folds in the Opus review of v1 (section 12). Nothing here changes the NVS layout or `kRestoreStateVersion`.

## 0. Decisions (user, 2026-11-26)

| # | decision |
|---|---|
| D1 | Build the real protocol (not only HA fan-out). Reason: rooms of **up to 6 windows that must start moving simultaneously**; per-node unicast cannot do that. |
| D2 | The public `"LoRaHome"` K_root (H5) is out of scope here. The design must not weaken it and must benefit automatically when per-node secrets arrive. |
| D3 | One shared key **per room**, node-side allow-list of accepted cases. |
| D4 | No house-wide group by default (opt-in later). |
| D5 | Unicast cover ops stay sealed (`SESSION`). |
| D6 | No `GROUP_SEALED` for now (the AUTH value is reserved, not implemented). |
| D7 | Hub-wide `GroupCoordinator` (not a `DeliveryService` channel). |
| D8 | One hub-wide monotonic `cmd_id` for all Control commands + a node ordering rule. |
| D9 | Acks staggered inside the post-burst response window. |
| D10 | Node reports its held `key_id` at wake; the hub re-installs the key with a counter floor. |
| D11 | Jam-and-replay: counter floor on every unicast fallback + stamped-group-frame freshness window in Mode B + daily key rotation. |
| D12 | Fallback after the move time or `FailKeep`; verify the "deaf while the motor runs" cause first (step 0). |
| D13 | Feature branches off `main` in both repos; no flash/OTA/push without explicit approval per action. |
| D14 (2026-12-12) | **A blind belongs to exactly one room** (no overlapping groups; the node holds one group key). The YAML syntax of section 9 is approved. |

## 1. Goal and the actual problem

One command ("open", "close", "go to 40 %") that makes every blind of a room **start at the same moment** (rooms of up to 6 windows). The wire has the address space: `DST` (0xFF broadcast), `SUBNET` (u8, today the node's `subnet_address` from the hub YAML). The node does not filter on SUBNET today (`MacReceiver::admitAddress_` accepts `dst == own || dst == 0xFF`).

The blocker is **key topology, not encryption cost**: `AUTH = SESSION` uses per-node, per-session K_enc/K_mac and a CTR block containing the node address; the spec says "there is no sealed broadcast" and the node drops a sealed frame whose `dst` is not its own before verifying (`MacReceiver::openSessionFrame_`).

## 2. Do cover commands need confidentiality? (answer: no)

A blind command needs authenticity, integrity and freshness. Confidentiality of "open to 0.6" is worth almost nothing: address, burst pattern, length, timing and the ack are visible even under CTR, the blind visibly moves, and the payload is a 9-byte position.

Keep `AUTH = SESSION` for ScheduleConfig, ClientConfig/CoverConfig, sysop/OTA, telemetry. Group actuation uses `GROUP` (authenticated, plaintext body). Per-case AUTH policy lives in `PortMap` (section 5).

## 3. Authenticating a group frame

| option | verdict |
|---|---|
| **A. Group key**, CMAC-8 under a per-room key, same machinery and distribution pattern as the **fleet key** (`mintFleetKey`, delivered in a sealed message, authenticates the plaintext GridBeacon) | **chosen** |
| B. MAC vector (one tag per member under its K_mac) | rejected: every burst copy is re-tagged, so cost x N per copy on a path whose H-1 tag write already peaks at 8-13 ms; depends on all members' live sessions; with 6 members 6 tags |
| C. Asymmetric signature | rejected: 64 B tag (+56 B, about 33 ms airtime) and a signature per burst copy |
| D. TESLA | rejected: needs tight time sync |

Accepted cost of A: a physically extracted node yields its room's key, so it can forge **cover operations to that room** and nothing else. The boundary is the allow-list (section 5), enforced at frame-open time.

Key selection is explicit (`SUBNET` + AUTH value + `key_id` in the MAC input prefix), not by trial verification (the IRK analogy: BLE's IRK hides a changing private address; here addresses are cleartext). Trial verification stays a drop-in if the room structure is ever to be hidden.

## 4. Simultaneous start (new in v2; SUPERSEDED by section 15, which answers review F2/F3/F7/F8/F10)

Delivering a frame to 6 nodes at different instants (a Mode B round places them across 1.5 s; Mode A nodes each hear a different burst copy) does not make blinds start together. The group cover body therefore carries a **common start time** and nodes hold the command until then.

- Hub picks one hub-time instant `T_start` per group command: after the last member is expected to have heard it, plus the ack window.
- **Mode B members** (grid active): the body carries `start_round` (u24 grid round, `roundDelta24` compare, same width as the stamp). The node starts at that round's boundary on its own grid estimate.
- **Mode A members** (no grid): the node derives the burst end from `BURST_IDX/BURST_CNT` and the 88 ms stride (`burst_end = rx_end + (cnt-1-idx) x 88 ms`) and starts at `burst_end + start_delay` (a constant, e.g. 400 ms = the post-burst response window, so the ack stagger finishes before the motor starts). The hub chooses the burst's start so that burst end + delay = `T_start`.
- Mixed rooms: the Mode A burst occupies the channel (31 of 32 slots in its round), so the hub orders it: burst first, Mode B placements in the following rounds, `T_start` after the last. Expect `T_start` up to about 3-4 s after the command in a mixed room.
- Nodes that miss the frame are served by the unicast fallback and start late (accepted; reported per member).
- Target accuracy to be measured on hardware (suggest <= 50 ms spread); the node's own clock is the limit.

Latency cost: up to the burst length plus delay (about 2 s in Mode A) before anything moves. This is the price of simultaneity; a "fast, not simultaneous" mode (start on receipt) can be a per-group YAML option.

## 5. Wire changes (additive; old nodes drop what they do not know)

- **FLAGS**: AUTH widens from bits 5-6 to 5-7. Values 0-3 are unchanged on the air (unicast traffic stays byte-identical, golden vectors unchanged). New: `4 GROUP` (plaintext body, tag under K_gmac). `5 GROUP_SEALED` is reserved, not implemented (D6). Old nodes already drop a frame with bit 7 set (`macwire::decode`), but count it as "not a v1 frame"; update `unit_mac_wire_test`. The hub's uplink path must refuse AUTH 4/5.
- **Addressing**: group frame = `DST 0xFF`, `SUBNET` = group id. A node accepts only for subnets it holds a key for.
- **Tag**: `CMAC(K_gmac, "BW1" || dir || key_id u32 || frame[0..L-8))[0:8]`. `K_gmac` is a **random key minted by the hub** (not derived from K_root, which is public), distributed in the install message.
- **FCNT** = the group counter of that key (hub RAM). Bit-31 rule as in the spec; at exhaustion mint a new key.
- **Key space everywhere** (the review's blocker): every node admission stage that is keyed on the session FCNT gets a key-space dimension (`session` or `group key_id`): freshness check, window commit, `last_error_fcnt_`, AckCache entry, duplicate re-ack, and the plaintext gate (`FrameAdmission.h`), which today refuses any non-encrypted frame once a session exists. `was_encrypted` becomes `authenticated` + `auth_kind`.
- **Ack discriminator** (blocker): `MacAck` gains `key_id`/`group_id` (0 = per-node). The hub routes an ack carrying it to the `GroupCoordinator` and never to a per-node slot's id match, so a group ack and an unrelated per-node ack with the same small number cannot be confused. `ackReqExpected(cmd, authenticated)` and `ackError_` are specified for GROUP: a group cover op has ACK_REQ, a refused group op answers nothing.
- **Allow-list** (`PortMap`, new column "AUTH levels accepted"): `SESSION` by default; **only `DL_OPERATION` additionally accepts `GROUP`** (stop is a value inside `LoraCoverOperation`, not a case; TimeSync is excluded: it carries per-node MAC facts `inslotuplinks`/`sleepok` and the wall clock). It is checked right after `envelopeView`, next to the existing FLEET port check, **before** admission. A refused group frame has no side effects.
- **Group frames are never timing inputs**: no phase sample, no mark hit, no anchor re-solve (a key holder must not be able to nudge room-mates' anchors).
- **Body**: `HubAppPdu`/`LoraCoverOperation` gains `start_round` (optional) and uses the hub-wide `cmd_id`. New `HubMacPdu` case `GroupKeyInstall { group_id, key_id, K_gmac[16], fcnt_floor, rank, size }` (PORT 0, SESSION, acked). An old node answers it `ACK_ERROR` ("no case"), which doubles as a capability probe.
- **ON_MARK** for group placements: set when the copy is placed on that member's mark (defined per placement, as for unicast).

## 6. Key lifecycle

1. The hub mints `K_gmac` and a non-zero `key_id` per room at boot (hardware RNG); imports it once into a PSA key slot (never per-copy import; `fleetTagV1` imports per call, which is fine for one beacon, not for 17 copies). A new `FrameSeal` binding kind for groups is needed (`retagFrameV1` refuses a copy whose `dst` is not the seal's peer today). The hub key store is a `std::map`.
2. Install after the sealed GridSync, one acked `GroupKeyInstall` per room membership; not an onboarding-gate item.
3. **Counter floor**: the install carries the hub's **current** group FCNT. The node initialises its window there, so re-installing the same key never reopens replay of captured frames.
4. **Deep sleep / reboot**: the node's `net_key_` pattern is plain RAM and is lost on every sleep; a wake resumes the session without a LOGIN, so the hub does not learn the key is gone. The node reports its held group `key_id` (0 = none) in the wake beacon / check-in; the hub re-installs on mismatch (D10). Asleep members are not served by the group path.
5. Rotation: at hub boot, on membership change, and daily at the nightly SLEEP window (D11).
6. The node needs one volatile key for its single room (D14); check the mbedTLS slot limit.

## 7. Delivery: `GroupCoordinator` (hub-wide, like `ModeBSupervisor`)

`DeliveryService` is per node (its host is one node's session, latency and relogin); TX supersession is one key per frame. A group command therefore cannot be a channel there. The coordinator:
- owns the room's member list, the completion set, the placement plan and the fallback;
- fans out to member listeners for Mode B placement (their `NodeLinkTiming` belief);
- registers supersession so a queued group frame and any member's unicast cover op supersede each other (no out-of-order execution, no two quick room commands both on air);
- is one new class behind a small host interface, with its own policy header and host tests; `layer_lint` baseline reviewed.

Member paths: Mode A = **one** 17-copy burst for all Mode A members; Mode B = the same frame placed in each member's slot; asleep or without key = no fast path (the hub ignores cover ops for a sleeping node today; the coordinator reports them "not reached" and does not queue).

**Acks (D9).** Nodes reply after the burst end (the node already defers every reply to burst end + 40 ms), at `burst_end + 40 ms + rank x 45 ms`; the ack frame (about 36 ms on air) fits about 7 ranks in the 400 ms response window. Placed single copies reply as today. A burst has no early abort on the hub (all copies go out), so the coordinator does not end bursts early. The hub's RX during and after the burst is a send-task/core boundary: reuse the existing listen-window mechanism.

**cmd_id (D8).** One hub-wide monotonic counter for all Control commands (the supersession table already compares with `>=`). New node rule: a cover op with `cmd_id` below the last executed cover `cmd_id` (within one hub boot) is acked and **not** executed. This is a node behaviour change and gets its own test.

**Fallback (D12).** Members not acked after the ladder get a unicast cover op with the same `cmd_id` (a node that already executed re-acks without moving). The fallback starts only after the expected move time or uses `FailKeep`, because a node that executed but lost its ack may be deaf while its motor runs and `FailRelogin` would tear its session down. Every fallback op carries a group-window floor (D11).

## 8. Replay and freshness (D11)

- Group counter + window per key, floor in every install and fallback; (key, counter) never reused because a new key restarts the counter and the key is RAM-only.
- Jam-and-replay is **worse** than for unicast (an unacked unicast ends in a relogin that kills captured frames; a jammed group member keeps its window until the key rotates). Mitigations: the floor above; in Mode B, accept a group frame only if its authenticated `start_round`/stamp is within a few rounds of the node's grid; daily rotation.
- Group counter and session counter are **different key spaces** end to end (section 5), including the AckCache and the hub's ack matching.

## 9. Application layer

- Hub YAML (approved 2026-12-12, D14): groups are declared explicitly, not inferred from `subnet_address`:
  ```yaml
  lora_group:
    - id: room_wohnzimmer
      subnet_address: 2        # the group's address on the air (SUBNET)
      members: [rol_1, rol_2]  # lora_client ids; order = ack rank
      start: simultaneous      # or: immediate
  cover:
    - platform: loracover
      type: group
      lora_group_id: room_wohnzimmer
      name: "Rollladen Wohnzimmer"
  ```
  Checks at config time: 2..6 members per group; group address 1..254 and unique per group; a blind is in at most one group (D14); `lora_client.subnet_address` becomes optional and, if given, must equal its group's address. Group cover: position = average of members (HA has no "mixed" state), commands go to the coordinator. Per-blind entities stay the source of truth for individual state. Schedules stay per node. Larger scopes ("whole floor") are not groups: Home Assistant combines rooms, which start one after another, not together.
- Report per member: reached / acked / fell back / late (coordinator diagnostics, same style as `SessionDiag`).

## 10. Optional follow-ups

`SESSION_MAC` for unicast; several rooms per node; house-wide group (opt-in); broadcast TimeSync as its own design (epoch only, MAC facts skipped); `GROUP_SEALED`.

## 11. Plan (each step green in both host suites; feature branch in both repos)

0. **Verify the "node deaf while the motor runs" cause** (open item F2 in `docs/reviews/review-rollout3-anomaly-2026-11-02.md`: Mode B windows closed empty with light sleep off, 2 % node clock drift lead). Decides the fallback timing and whether `start_round` accuracy is achievable during other nodes' moves. **Result (2026-11-26, from code and `logs/20261102_160319_review_rollout3b/node.log`; hypothesis, not yet confirmed by a direct phase measurement):** the node is probably not deaf, its **window clock drifts while the motor runs**. `MotorCtrl::onOperationBoundary` holds `ESP_PM_NO_LIGHT_SLEEP` for the whole move (16:12:36 to 16:14:04, 87 s). `NodeClock` re-anchors node time to the 32 kHz crystal only in the light-sleep exit hook, so during a move node time is plain `esp_timer` plus a frozen offset. At the first sleep exit after the move the offset jumped by -65 ms (16:14:32, "+1741 ppm last 59 s"); the same happened on the next move (-147 ms over ~59 s, "+2500 ppm", 16:30:39). That is `esp_timer` running 0.07-0.25 % fast against the crystal: 1-4 ms of window error per 1.5 s round, enough to leave a 29 ms window after roughly 10-25 s. The failed 16:13 operation lay 24-53 s into a move; this fits. Separately, the node's log timestamps (RTOS tick) advance 1530 ms per 1500 ms round during a move, a 2 % tick error that does not affect the hardware-timer windows but misleads log reading. Consequences for this design: (a) fix `NodeClock` to re-anchor periodically (about every round) while the PM lock is held, a small change independent of groups and valuable for single-node commands too; (b) `start_round` accuracy needs that fix; (c) the fallback rule stays ("after the move time or `FailKeep`") because a moving node really is unreachable until re-anchored.
1. **Shared headers** (node source, hub vendors): `MacWire.h` AUTH to 3 bits; `MacWireVectors.h` group vectors (exact bytes and tags); stubs for `GroupKeyInstall`, `MacAck.key_id`, `start_round`; `unit_mac_wire_test` update. Host only.
2. **Node receive path**: key-space refactor of admission (`was_encrypted` -> `authenticated`+kind, per-key Sequencer/AckCache/`last_error_fcnt_`), allow-list before admission, no timing from group frames, group key table + install handler, ack stagger, start-time hold, `cmd_id` ordering rule. Tests incl. mutation checks.
3. **Hub send path**: group key store, `FrameSeal` group kind, per-copy retag, `HubWire` route, install and re-install on wake report, uplink refuses AUTH 4/5, `mirror_tables_test`.
4. **`GroupCoordinator`**: completion set, placement plan, supersession, fallback with shared `cmd_id`. proto_sim e2e/seam with 3-6 virtual nodes (A, B, asleep, stale key, motor-deaf), plus the test gaps from the review: group/session FCNT collision in AckCache and ack matching, replay after re-install, members hearing different copies, `cmd_id` inversion, allow-list before admission, key loss on deep sleep then re-install, old node answering `ACK_ERROR` to the install, fallback while deaf.
5. **App**: YAML schema, `group_cover`, diagnostics.
6. **Hardware** (approval per action): node 1 OTA, node 2 serial, hub last (old nodes drop group frames, so any order is safe). Check: install after login, group open/close both nodes in Mode A and B, wrong-key fallback, start spread, MIC_FAIL unchanged, section 6 numbers of `project-state.md` unchanged (unicast bytes identical). Production has two Wohnzimmer nodes; the 6-window case is proven in proto_sim only.

## 12. Review 2026-11-26 (Opus, read-only) and how v2 answers it

Blockers: B1 single counter space in node admission (section 5 key space); B2 ack cannot name its counter space (`MacAck.key_id`); B3 re-install reopens replay (counter floor). Major: M1 ack stagger vs real timing (post-burst window); M2 not a `DeliveryService` channel (coordinator); M3 `cmd_id` collisions/order (hub-wide id + node rule); M4 allow-list too late and timing inputs (before admission, no timing); M5 TimeSync not allowed, stop is not a case; M6 keys lost on deep sleep (wake report); M7 benefit only in Mode A (answered by D1: simultaneous start); M8 jam-and-replay worse than unicast (floor, freshness window, rotation); M9 fallback vs motor deafness (D12); M10 house-wide key (D4). Minor: KDF must not derive from public K_root (random key); CTR block separation is irrelevant (GROUP_SEALED deferred); signature airtime +33 ms; hub sealer needs a group kind; asleep members are not queued; no "pending unicast" state exists; HA has no "mixed" state; mixed A+B rooms slip a round; `Sequencer` with `Policy::SlidingWindow` (forward window 1024), not a class `SlidingWindow`; old-node FER accounting; test gaps listed in step 4.

## 13. Still to verify while building

1. Node clock accuracy for `start_round` and burst-end starts during motor operation: step 0 points at a missing re-anchor while light sleep is blocked; confirm with a direct phase measurement (node window start vs the hub's placed copy) before and after a periodic re-anchor.
2. Whether the node can hold a command until a start time without starving other tasks, and what a node does if a second command arrives while held.
3. Hub RX behaviour during the 17-copy burst and the post-burst window for up to 6 acks.
4. mbedTLS/PSA key slot headroom on the node.
5. Stack/heap budgets: hub send task ~1350/4096 B free; no heap, virtual calls or logging in verify/seal/retag, none under the key lock.

## 14. Progress

**Step 0, confirmed and fixed (2026-12-03/04).** Node commit `9e8da03` (fw 1.1.62, on node `main`, not pushed): while the motor lock is held, node time is re-anchored to the crystal once a second. Measured on node 2: `esp_timer` ran +1512 ppm over a 5.2 s move and +2448 / +2456 ppm over 22.7 s / 24.2 s moves, so 7.9 / 55.6 / 59.5 ms of error that the old firmware would have carried; largest single step 2.8 ms. A cover stop sent mid-move was acked. Residual: windows armed during a move still open about 5 ms off (within the 14 ms guard), presumably because the one-shot durations are still `esp_timer` durations. This residual bounds `start_round` accuracy during a move; measure it in step 6. Node 1 does not run the fix yet.

**Step 1, done (branch `group-wire` in both repos, host-tested only).** AUTH widened to FLAGS bits 5-7 with `Auth::Group = 4`; values 0-3 unchanged on the air; 5-7 dropped. The node drops GROUP frames until step 2. New shared vector `group_cover_op`. The hub's uplink parser would have read a GROUP-flagged uplink as plaintext application traffic; it now refuses it (mutation-checked test). The stubs for `GroupKeyInstall`, `MacAck.key_id` and `start_round` listed under step 1 are not added yet; they come with step 2, where they get their first reader. Results against a clean snapshot of the node commit: node 28/28, hub 1823/1823.

**Step 2, first part (branch `group-wire`, host-tested, node firmware builds).**
- Proto: `GroupKeyInstall` (`HubMacPdu` 25, PORT 0, accepted only sealed under the session, acked; `key_id` 0 withdraws) and `MacAck.key_id`. `start_round` is not added yet.
- Node: `GroupLink.h` holds one group (key, replay window with floor, ack cache); the key and tag live in `LinkSecurity::GroupKey`. A group frame needs DST broadcast, SUBNET = held group, port App and a valid tag; then the allow-list (`portmap::groupAllowed`: cover operation only), the group window, and execution. It needs a non-zero `cmd_id`, shares the last-executed `cmd_id` with unicast, and gives no timing input, no uplink retarget and no "session proven". The key is dropped on a LOGIN from a rebooted hub, and is RAM only.
- **Departure from section 5:** instead of adding a key-space dimension to every unicast admission stage, group frames take their own path (`MacReceiver::receiveGroup_`) with their own counters. The unicast pipeline is unchanged. Blocker B1 is met by separation.
- Hub: only what keeps the tables in step (route and frame type for `GroupKeyInstall`) and one guard: an ack carrying a `key_id` never retires a per-node command. The hub sends no group frames yet.
- Results (working trees): node 28/28, hub 1837/1837. Mutation checks: 7 of 8 killed; removing the "install must be sealed" check survives because the plaintext gate already refuses such a frame first.
**Step 2, command order (D8).**
- Node: `frameadmit::cmdIdAlreadyHandled(cmd_id, last_executed)` (`FrameAdmission.h`): a Control command with `cmd_id` at or below the last one EXECUTED is acked and not run, on the unicast path and on the group path (before, only equality was caught). A refused command does not move the guard.
- Hub: `CmdIdSource.h`: every Control command draws its `cmd_id` (the slot's `generation`) from one hub-wide counter, so ids order commands across nodes. Per node it still only grows, which is what the supersede table needs. The counter restarts at a hub restart; the node forgets its last id on a LOGIN with `hub_rebooted` (already so).
- Risk, accepted: a node that misses that LOGIN would ack and not run every command until the hub's counter passes its old id. Before this change the same miss only dropped one command that happened to repeat the old number. The log line `not newer than the last executed` makes it visible.
- Results (working trees): hub 1841/1841, node 28/28; three new node-side tests (group after group, unicast after group, group after unicast) and one hub test (ids across two nodes). Mutations killed: `<=` back to `==` (3 tests), per-node `generation++` back (1 test).
**Step 2, ack stagger (D9).**
- `GroupLink.h` `groupstagger::ackNotBeforeUs(burst_end, now, rank)`: after a Mode A burst a member's ack may go out at burst end + 40 ms + min(rank, 7) x 45 ms; with no burst in progress there is no stagger (placed single copies answer as today). `MacReceiver::holdGroupReply_` sets `Mac0Access::reply_not_before_us_` before every group ack (ack, error, re-acks); `LoraInterface::transmitOneQueuedFrame` waits for it right after the existing burst-end deferral (at most 400 ms). The instant is absolute and never cleared, so it is frame-agnostic: another reply queued just ahead of the ack waits for it too, which is harmless.
- Tests: ack waits for rank 1's slot after a burst, none without a burst, rank cap and no-burst cases of the function. Mutations killed: hold removed, rank ignored, burst check removed. Node firmware builds. Hub 1844/1844, node 28/28. **Not measured:** that the hub really hears 2-6 staggered acks in its post-burst window (open item 3 of section 13).
**Step 2, review fixes, item 1 (Opus review `docs/reviews/2026-12-group-step2-opus.md`, F1, F4, F6).**
- **F4 (blocker, security): two `cmd_id` guards.** One guard let a room-key holder send a group frame with `cmd_id` 0xFFFFFFFF and make the node ack-and-ignore every later unicast cover op and sysop until a LOGIN. Now `last_cmd_id_` (session) is advanced only by session-sealed commands and `last_group_cmd_id_` only by group frames. A group frame is stale if not newer than either; a unicast cover op is stale if not newer than the session guard or equal to the group guard (its own fallback); a unicast sysop looks at the session guard only (`FrameAdmission.h`). A forged id can only hold back later GROUP frames, which the hub's fallback covers. **Given up:** an older unicast heard after a newer group command now runs; the coordinator (step 4) must supersede a member's pending unicast when it issues a group command.
- **F1 (blocker): the stagger was undone by the random backoff.** A reply that has just waited for its slot (`groupstagger::replyIsSlotted`, `GroupStagger.h`: hold instant within 500 ms) skips the uplink aim and the random 29..290 ms backoff on its first attempt; CAD still runs and a retry backs off at random. `LoraInterface.cpp` itself is not host-tested; the decision function is. The hub must listen for `40 + size x 45 + airtime + margin` after a group burst (step 3).
- **F6: ack key id.** A queued group ack now carries the key id it was queued under (`tx_command_t.aux`, `RxHost::setGroupStatus`); `TelemetryBuilder::ack_` sends nothing if that key is no longer the held one, instead of naming the new key with an old-key FCNT.
- The risk recorded under 'command order' above (a node missing the `hub_rebooted` LOGIN) is moot, and the opposite holds (review F5): `login_acked` is cleared before every `send_login`, so EVERY relogin says `hub_rebooted` and drops the node's group key and ids. The hub must re-install the group key on every session confirm (step 3).
- Results (working trees): hub 1847/1847, node 28/28, node firmware builds. New tests: forged id cannot shut out the session (cover op and sysop), older unicast not held back by a group command, ack queued under one key not sent under another, slotted-reply window. Mutations killed: group sets the session guard, unicast gated by the group guard (cover and sysop), ack key read at build time, slotted never.
- **Still open from the review:** F2/F3/F8 (redesign of the common start time: anchor on the authenticated fire stamp, motor start path, hold rules, bounds), F5, F7 (freshness for Mode A members), F9 (cmd_id drawn at decision time), F10 (last copy not staggered), F11 (telemetry collisions), nits.

**Step 3, first part: the room key reaches the node (item 2a, review F5).**
- `GroupKeyBook.h` (hub-wide, RAM only): `declare(group_id, members)` checks 1..254 unique, 2..6 members, a blind in one room (D14); mints a random `K_gmac` and non-zero `key_id` per room; `install(node)` gives key, counter floor (last FCNT issued), rank (index in the member list) and size; `nextFcnt`, `rotate` (new key, counter from zero). The YAML (step 5) will call `declare`; until then only tests do.
- New delivery channel `CH_GROUP` with `kGroupKeyPolicy` (acked, placed, REBUILT on each resend so a retry carries the current key, 3 retries x 5 s, give up only logs). `LORAListener::send_group_install_` builds `GroupKeyInstall` from the book.
- **When it is sent** (`GroupInstallPolicy.h`): after every login (1.8 s after the TimeSync; every LOGIN drops the node's key, F5) and when a wake beacon names another key id than the book's. A node that answers ACK_ERROR ("no such case", firmware without the room code) is not asked again until its firmware version changes.
- Node: `NodeWakeBeacon.groupKeyId` (41) reports the held key id (D10). Stubs regenerated in both repos.
- Tests (hub 1852/1852, node 28/28, node firmware builds): book rules and floor/rotation; install after login acked on its own channel; no install for a node in no room; beacon with a wrong/zero key installs, the right key does not; refusal stops asking until the firmware changes. Mutations killed: login hook removed, beacon mismatch ignored, refusal reset removed. One survives by design (the refused check exists in both the policy and the send). A test found a real bug: an install timer set before a refusal still fired afterwards.
- **Still open for item 2:** the hub's listening window after a group burst (40 + size x 45 ms + airtime + margin), F9 (draw `cmd_id` at decision time, coordinator supersedes member unicasts), F7 (`epoch_s` in the group body), F10 (stagger decided by burst membership). They belong with the group send path (step 3 second part) and the coordinator (step 4).

**Step 3, second part: sealing a group frame (item 2b, host-tested).**
- `LinkSecurity::installGroupKey/removeGroupKey/groupKeyId`: each room's `K_gmac` is imported ONCE into a PSA slot (a second call is a rotation and destroys the old slot), under its own `group_mutex_` (never `keys_mutex_`).
- `sealGroupFrameV1`: tags a whole AUTH = GROUP frame in place (MAC prefix id = the group key id). It refuses anything that is not AUTH = GROUP to the broadcast address (the session sealer never sees one and vice versa), a spent FCNT and FCNT 0, and a room with no key (`NoKey`).
- `FrameSeal` gained `group` (binding bit 61): `peer` = group id, `key_epoch` = key id. The per-copy retag (`retagGroup_`) is one stack buffer + one `psa_mac_compute`, no heap, no logging; it refuses a copy not addressed to the broadcast address or another room's SUBNET, and a rotated or removed key (`Stale`), so a frame sealed under the old key is never tagged under the new one.
- `hubwire::assembleGroupCover` builds the unsealed frame (header AUTH = GROUP, ACK_REQ, DST 0xFF, SUBNET = group, PORT App, body with `cmd_id`, tag room).
- **Conformance:** the hub's frame, seal, MAC-0 restamp and per-copy sealer reproduce the node's shared vector `group_cover_op` byte for byte (the same bytes the node accepts).
- **F1, hub side:** `groupbook::listenWindowMs(size)` = 40 + size x 45 + 40 (ack airtime) + 20 (slack) = 370 ms for 6 members; the tracker's response window (400 ms after a burst that expects replies) already covers it, pinned by a test, so no change to the tracker was needed.
- Tests: hub 1856/1856, node 28/28. Mutations killed (6): stale key still tagged, SUBNET not checked, DST not checked, MAC id 0, seal ignoring AUTH, binding group bit dropped.
- **Still open for step 3:** the transmit call (a hub-wide send of a sealed group frame with the right burst policy and the supersession of member unicasts), per-member ack matching by key id in the hub, F7 `epoch_s` in the body, and the hub ESPHome compile. These come with the coordinator (step 4) because the coordinator decides copies, placement and ordering.

- **Still open in step 2:** the common start time (`start_round` and the burst-end delay) -- to be redesigned per the review, not built as sketched in section 4.

## 15. Simultaneous start, redesign (proposal 2026-12-14, answers review F2, F3, F7, F8, F10; NOT built)

**Principle.** Every member computes the same start instant from the frame it actually heard, using only the authenticated bytes of that frame. No node grid, no burst geometry, no stride, no placement precision is needed, so Mode A, Mode B and mixed rooms use one rule.

**Wire (group `LoraCoverOperation` body, additive):**
- `start_at` = (round u24, offset_us u32) in HUB-grid coordinates, the same coordinates as the per-copy STAMP; `0` = start on receipt ("immediate" in YAML, and always for STOP).
- `epoch_s` u32 = the hub wall clock when the command was decided (F7).
- `floor_fcnt` u32 for the unicast fallback op = the group counter at issue; a node discards group frames at or below it (D11). Defined now so step 4 has the field.

**Node rule (inside `receiveGroup_`, from this frame's own header, never from `burstEndUs()`):**
1. `start_local = T0(this copy) + gridDelta(start_at, this copy's STAMP)`. T0 is the SFD end of the copy (`LoraTiming.h`); the STAMP is covered by the group tag.
2. `start_at - STAMP > kMaxHold` (5 s): refuse with a distinct ACK_ERROR, `cmd_id` guard NOT moved.
3. `now - start_local <= kLateTolerance` (one round): start immediately. Later than that: refuse (the hub's fallback takes over; a very stale frame is also the replay signal).
4. A node with a wall clock refuses `|epoch_s - own| > 5 s`; a node with a grid additionally uses the round check of section 8.
5. Accept = ack + `cmd_id` guard set at accept; the copies and the fallback are then acked and not run.

**Hub rule:** a copy that cannot be stamped (`grid_.started()` false) is never sent as a group frame. `start_at` is chosen after the last member's expected hearing: Mode A burst end plus the ack window (400 ms), or the last Mode B member's placed round plus one, whichever is later. Mixed rooms: burst first, B placements after, `start_at` after both; expect up to 3-4 s.

**Hold on the node (F8):** the whole decoded op is held with NO side effect at receipt (no `setTargetPosition`). One `esp_timer` (us) per node, deadline in `nodeclock` time, re-armed after a re-anchor. A newer command cancels the hold (unicast or group, cover op or STOP); a STOP is never held; a local button or an auto-mode schedule move cancels it; a higher `cmd_id` group frame replaces it, a lower one is acked and not run; a relogin keeps it; deep sleep and the SLEEP sysop wait for a held start (bounded by `kMaxHold`).

**Motor start (F3):** at `start_local - ~110 ms` the timer does the stop-if-reversing and the supply enable (the 100 ms supply settle becomes part of the lead); at `start_local` a pre-validated command goes straight to the motor task, which drives the GPIO edge before logging. "Start" is defined as the drive edge and measured on hardware. A member that must reverse (1 s stop fade) starts late; the hub does not compensate and reports it. Accepted limit, to be stated to the user: the spread is bounded by the motor path, expect tens of ms, not the clock.

**F10:** stagger is decided by `burst_cnt > 1` of the authenticated header and uses `max(slot instant, now)`.
**F11:** the first in-move telemetry publish is offset by `rank x 700 ms`.

**Build order (each host-tested, mutation-checked):** (a) proto fields and golden vector; (b) node accept/refuse rule as a pure policy header (`GroupStart.h`: steps 1-4 with a table test); (c) the hold object with its cancel rules; (d) motor start path; (e) hub side with the coordinator (step 4).

**Decisions needed from the user:**
- D15: `kMaxHold` 5 s and `kLateTolerance` one round acceptable?
- D16: a reversing member starting about 1 s late is accepted (no pre-stop on the whole room)?
- D17: the hub wall clock for `epoch_s` comes from the TimeSync source already in use; a node without a wall clock relies on the stamp/round check only?

**Section 15 progress (2026-12-14).** (a) done: LoraCoverOperation 4..7 (start_round, start_offset_us, epoch_s, loor_fcnt), golden vector group_cover_start (node 7c53d2a, hub d95f045). (b) done: GroupStart.h (groupstart::decide: StartNow / Hold / RefuseNoStamp / RefuseTooFar / RefuseTooLate / RefuseStale; STOP never held, epoch judged only on a node with a wall clock, zero epoch never fresh); 8 mutations killed; node 29/29, hub 1856/1856. Not wired into eceiveGroup_ yet: that comes with (c), the hold.

**Section 15 progress, (c) the hold (2026-12-14, host-tested, node firmware builds, NOT measured on hardware).** GroupHold.h (one held command, replace by higher cmd_id, cancel, take-once) and the wiring: MacReceiver::holdOrRefuseGroupStart_ decides from THIS frame's header and body (m0_.rxTicket().t0_us, stamp, epoch_s against the node wall clock when valid); a refusal answers ACK_ERROR and leaves the cmd_id guard alone; a hold is acked at accept, sets the group guard, and is armed on one esp_timer (CmdDispatcher::armGroupStart, fires MacReceiver::fireGroupHold, re-arms if early). The fire is quiet (no logging, one queue send): AppController::runHeldCover via AppHost::queueBlindOperation, validated at accept (position range). Cancel: CmdDispatcher::setBlindOperation (unicast, group run at once, schedule) and setMotorCommand (buttons; the rx path uses postMotorCommand_, so a released command cannot cancel its successor). checkQueuesIdle returns false while a hold is pending (covers the SLEEP sysop and the deep-sleep task). Tests: 11 new RoomGroup cases + 3 for GroupHold; hub 1867/1867, node 30/30; 11 mutations killed (two needed a stronger test). Open: the supply/reversal pre-lead and the drive-edge timing are step (d); the hub fills no start fields yet (step e); esp_timer stack headroom of the quiet fire to be measured on hardware; the wall-clock check needs the hub to send epoch_s (a node with a clock refuses frames without it).

**Section 15 progress, (d) the motor start (2026-12-14, host-tested, firmware builds, NOT measured).** Smallest change instead of a pre-powered motor task: the existing path already does supply on, 100 ms settle, then the GPIO drive edge, so the hold is released groupstart::kMotorLeadUs (130 ms = 100 ms settle + queue hops + log slop) BEFORE the common start (eleaseInstantUs); the one-shot and the hold deadline both use the release instant. MotorCtrl logs Drive edge up/down at node time <us> right after the GPIO write, in node-clock time, so the spread between members can be read from their logs against the hub's stamp. A member whose motor first has to stop the other way (1 s fade) starts late by that fade (D16, accepted). Open for hardware: whether 130 ms is the right lead (read the edge log line), esp_timer stack headroom of the quiet fire, and the spread across two nodes. Tests: 1 wiring case (one-shot armed for the release, nothing 20 ms before it, moved 20 ms after) + 1 unit case; hub 1868/1868, node 30/30; 3 mutants killed.

**Section 15 progress, (e) commit 1: GroupPlan.h (2026-12-14, host-tested only).** Decisions Q1-Q3 (user, 2026-12-14): Mode A members get one 17-copy burst; Mode B members get the same sealed frame as a single copy placed in each member's own slot (a burst is only designed for Mode A's three windows per round; one 29 ms window per round at a fixed phase is not guaranteed to catch a copy; members share no slot, so one transmission cannot reach them all, a shared room slot stays a later optimisation that needs the uplink side read first); a Mode B member the hub may not yet single-shot falls back to the burst; reachable members run and the rest are reported; the coordinator lives in lora_client. `GroupPlan.h` (pure): per member Burst / Placed / Unicast (awake with a session but without the current key: the ordinary op, not in step) / Asleep / NoSession; refusals NoGrid, NoneReachable, TooSpread (first copy to start beyond kMaxHold minus 0.5 s), BadRoom; `start_at` = the later of burst end + reply window + motor lead and each placed copy's end + reply window + motor lead (the supply must not switch during a reply). The hub mirrors the node's lead and hold; a test compiled against both pins them. 14 cases, 16 mutants killed (one needed a stronger test); hub 1882 incl. these. Next: the coordinator class (cmd_id and group counter at decision, start fields and epoch_s, assemble + seal + send, placed copies per member).

**Section 15 progress, (e) commit 2: GroupCoordinator (2026-12-15, host-tested only, nothing on the air yet).** `GroupCoordinator.h/.cpp` plus the `GroupHost` interface (the radio side: member states, grid stamp, timing, the three sends). One call, `command(group, cmd)`: looks the room up in the GroupKeyBook (new `room()`), asks the host for each member, classifies with GroupPlan, draws `cmd_id` from the hub-wide counter and the room's next group FCNT AT DECISION TIME (a refused command burns no FCNT; the wall clock is checked first, so a hub without time draws nothing and the caller falls back to unicast), builds a probe frame to price the airtime, places the Mode B copies one after another (each is answered, so the next mark is the first clear one after the previous copy's reply window, and after the burst's full tracker response window), fills `start_round/start_offset_us/epoch_s`, assembles and seals ONE group frame (installing the room key into the PSA slot when the slot does not hold the book's key id), and hands it to the host as one burst plus one placed copy per Mode B member plus the ordinary op for an unkeyed member. Supersession key = `0x100 + group`, generation = cmd_id. A STOP carries no start and is never refused for spread. Known limit: placed copies are serialised by their reply windows, so a Mode B room of more than two or three members is refused as TooSpread (5 s hold bound); the answer is to put the surplus into the burst, not built. 15 cases, 22 mutants killed (three needed stronger tests), hub 1897/1897. Next commit: the production host (listener accessors, tracker adapter) and the supersession/purge of member unicasts (F9); then ack matching and the fallback.

**Section 15 progress, (e) commit 3: the production host and F9 (2026-12-15, host-tested on real listeners and the shim tracker; NOT on the air).** `GroupHubHost` (the singleton `hub().command(room, cmd)` the room cover will call) implements `GroupHost` over the member listeners and the tracker; `lora_client_group.cpp` is the listener's side (`group_view`, `group_next_mark`, `group_send_placed`, `group_send_cover_op`, `group_purge_cover_op`, `by_address` over an inline registry that `set_parent` fills). A member's state is read where the unicast path reads it (sleep model, session, the room key id the node acked, grid alignment AND the single-shot ladder, so a Mode B node the hub may not yet single-shot rides the burst). A placed copy takes the member's own mark and spends it (`NodeLinkTiming::note_placed_t0`); a copy fires at `fireInstantUs(mark)`, not on the mark, and is not an ON_MARK sample (the node takes no timing from a group frame). F9: a member the group frame reaches (queued, Burst or Placed) gives way in its own Control channel: the cover op in flight stops its ladder and its queued frame is declared stale (`LORATracker::supersede(node, cmd_id)`, new), a cover op waiting behind a sysop is dropped, a sysop is never touched, a member whose group frame never left keeps its op. The reverse (a member's unicast against a queued group frame) needs no hub supersession: the node's cmd_id rule acks and does not run the older command per member, and one blind's op must not cancel the room's command for the others. A bug the test found: the coordinator looked a member's mark up BY SLOT, but two listeners can share a slot (both 0 in the test, and production before timed mode); the interface now takes the member's address. Placed marks are cleared against the member's own last placement. 17 cases (+2 shim hooks: `supersede`, `set_grid_anchor_for_test`), 28 mutants of the new code killed except one equivalent (the `grid_aligned_` clause is implied by the single-shot ladder, kept as defence); hub 1914/1914, node 30/30. Not verified: the ESPHome compile of the new files, and everything on the air. Next: ack matching by key id and the unicast fallback with the counter floor (commit 4), the telemetry stagger (F11), then the YAML group and the cover entity.

**Section 15 progress, (e) commit 4: completion and the unicast fallback (2026-12-15, host-tested; NOT on the air).** `GroupCoordinator` keeps one record per room (a newer room command replaces it, so the old fallback is never sent): which members were queued a group frame, who acked. `GroupHubHost::note_ack` is what the listener's uplink handler calls for an ack that names a group key (the warning for "no group command pending" is now only for an ack that matches nothing); the match is by (key id, group FCNT) AND a member that was sent the frame, and an ACK_ERROR counts as heard-but-not-run. `tick` (every listener's 500 ms interval, idempotent) sends the fallback for every expected member that has not acked, once the last expected reply window (burst end + listen window, or each placed copy's mark + air + reply window) plus `kFallbackGraceUs` (1 s) is over. The fallback is the ordinary cover op under the ROOM command's own `cmd_id` (a node that ran the group frame acks and does not move: `unicastCmdIdAlreadyHandled`), carrying `floor_fcnt` = the group counter at issue, and with `FailKeep` (D12's second branch: a node that ran the command and lost its ack is deaf while its motor runs, so giving up must not tear the session down). It is not sent when the node has a cover op of its own in flight or waiting (that is newer and must not be replaced; the node's cmd_id rule would refuse the older id anyway). Record kept 60 s for a late ack. Plumbing: `ControlCmd` gained `forced_cmd_id`, `floor_fcnt`, `keep_session`. Decision to review: the fixed 1 s grace after the last reply window, not the blind's travel time; with FailKeep a fallback to a node that is moving only costs a spent ladder. Known gaps: the node does not yet act on `floor_fcnt` (D11 node side), and no test reads `floor_fcnt` back out of the sealed unicast frame (the field is set in `ctl_cmd_` and packed in `encode_ctl_`; the mutant that drops the packing survives). Also unverified in test: the `group_tick` interval registration (the rig does not run `setup()`). 33 new cases; mutants of the new code all killed except these two and one equivalent (record expiry without `fallback_done`); hub 1938/1938, node 30/30. Next: telemetry stagger (F11), YAML `lora_group` and the room cover entity, the ESPHome compile, then hardware.

**Section 15 progress, step 5: YAML and the room cover (2026-12-15; config-validated and compiled in ESPHome 2026.2.1, NOT on the air).** `lora_group:` (new component `local_components/lora_group/`: `subnet_address` 1..253, `members` 2..6 `lora_client` ids in ack order) declares the room with `GroupKeyBook` at setup (random key per room). Checks at config time (`check_groups`): room addresses unique, a member listed once and in one room only (D14), a member's own `subnet_address` equal to its room's. `lora_client.subnet_address` is now optional for a member (the room's is used) and required otherwise. The room cover is `platform: loracover, type: group, lora_group_id:` (no `type:` is still a blind; `cv.typed_schema`); its class lives in `lora_group/` so it is compiled only when a room exists. It is an application child of every member client, shows the AVERAGE of the members' last reported positions (`GroupPositions.h`, host-tested; a member that has not reported takes no part), and sends open/close/stop/position through `GroupHubHost::issue`, which is `command()` plus the fallback: when the room command cannot go as a group frame (no wall clock, no grid, a Mode B room too spread out, counter spent, no key, ...) each member gets the ordinary cover op, so the room still moves, only not at the same instant. `invert_position` of the room cover must equal its members' covers' (checked). `loradevices.yml` now declares the living-room room (subnet 2, `rol_1`, `rol_2`) and its cover; the blinds' own entities are unchanged. `tools/group_yaml_check.py` runs ten positive/negative YAML cases through `esphome config` (all pass). Dropped from the concept's sketch: the `start: simultaneous|immediate` option (the room always starts together; a user who wants an immediate start uses the blinds' own entities). Verified: hub 1950 tests (new: 5 `GroupPositions`, 4 `issue()`; all new mutants killed), node 30/30, `esphome compile loradevices.yml` clean (flash 63.2%). Also done: F11 (node commit e6d9816, hub-sim tests 851ebd4): a room command's move staggers the first in-move publish by `rank x 700 ms` (`motorpolicy::staggeredPublishBaseTick`; `MacReceiver` calls `noteGroupMoveStart(rank)` at the run-now and held-release points). Left for hardware (step 6): everything on the air, and `esp_timer` stack headroom with the new code.

## 16. Where the implementation stands before hardware (2026-12-15) and the hardware plan

**Built and host-verified** (hub branch `group-wire`, node branch `group-wire`; nothing pushed, nothing flashed): the wire and node receive path (steps 1-2), the hub send path (3), `GroupPlan` / `GroupCoordinator` / `GroupHubHost` with F9, ack matching and the unicast fallback (step 4, commits 1-4), F11, D11's counter floor on the node, the YAML `lora_group`, the room cover and the ordinary-op fallback (step 5), and seam tests in which the real hub's room frames meet the real node (key install adopted and acked, command held, run at its start, ack matched by (key, FCNT); the fallback's floor shuts the group window). Hub suite 1956, node suite 30/30, `esphome compile loradevices.yml` clean, node firmware builds (1.1.63).

**Known limits, deliberately left:**
- ~~A Mode B room of more than 2-3 members is refused as TooSpread.~~ Superseded by section 17: a command with a start now goes out as a placed train (up to 6 members). A mixed room's burst is still not aligned to the Mode B members' marks (review P7).
- The fallback waits a fixed 1 s after the last reply window, not the blind's travel time (a fallback to a node that is moving costs a spent FailKeep ladder and nothing else).
- The per-member report is a log line per command (`lora_group` tag), not an entity. `SessionDiag`-style entities are a follow-up.
- D17 is weaker than this section first said: a node without a synced clock has NO freshness check at all (the stamp only anchors the start; it proves nothing about age). The counter window and the cmd_id guard are what bound a replay there. The `epoch_s` window of a node that has a clock is now one-sided and widened by the hold (section 17, I-4).
- D11's daily key rotation is NOT built: `GroupKeyBook::rotate()` has no production caller. A key lives for the hub's uptime. Before it is built, a unicast `floor_fcnt` must carry the key id (today a floor issued under an old key would raise the counter of the new key).

**Step 6, hardware. Every flash/OTA needs the user's approval per action; order node 1 OTA, node 2 serial, hub last** (a node that does not know the group frames drops them, so any order is safe; the hub falls back to the ordinary op for a member without the key, which is also the behaviour while only some nodes are updated).
1. Build node fw 1.1.64 (`idf.py build`), copy to `https_hosted/` only when the OTA is approved; hub `esphome compile loradevices.yml` from a short path (`C:\hsrN`).
2. After the hub boots: both nodes log `Group key ... installed: group 2, rank 0/1 of 2`, the hub `Room key acknowledged`. If a node reports `groupKeyId 0` after a login the install ladder retries (3 x 5 s, then waits for the next beacon).
3. Room cover open/close in Mode A (nodes awake, interactive): expect `room 2 cmd N ...: burst 2` and both blinds start within one motor lead of each other. Measure: start spread between the two drive edges (node log `Drive edge`), the `Group command ... held` lines, the 130 ms lead.
4. Same in Mode B (both nodes promoted): expect `placed 2` (two copies, one per mark) and `start in` below 5 s; read the staggered acks (rank 0 first, 45 ms apart) on the hub.
5. Unplug-style failure checks: a node asleep (SLEEP issued) is reported `not reached` and the room still moves for the other; stop the room mid-move (STOP is never held and never refused for spread).
6. Fallback: block one node's ack (distance or the sleeping model) and expect `did not confirm the group frame - unicast fallback sent (same cmd_id)` ~1 s after the reply windows, and the node, if it had run the command, acking without moving again.
7. Regression: MIC_FAIL stays 0, Mode A turnaround 9.3/10.2 ms (unicast bytes identical), `esp_timer` stack minimum above 1700 B (the room code runs on the loop task, not the esp_timer task; check anyway), the F11 stagger (rank x 700 ms) visible in the position uplinks during a room move.
8. Record the numbers in `docs/project-state.md` section 6 and move this section's limits into section 7.

## 17. Review 2026-12-15 (three Opus reviews) and what was done about it

Reports: `docs/reviews/group-wire-review-a-general.md`, `-b-prior-art.md`, `-c-performance.md`. Each fix below is test-first and mutation-checked; hub suite 1971, node suite 30/30, node fw 1.1.64.

**Fixed (node):**
- I-1: a group frame whose `cmd_id` is *below* a guard (overtaken, or a forged high id was accepted earlier) is answered ACK_ERROR, so the hub sends the unicast fallback; an *equal* id (a re-pack) stays ACK_OK. A forged 0xFFFFFFFF still holds back later group frames, but visibly.
- I-4: the epoch window is one-sided and widened by the longest hold (accept `own - 10 s <= epoch_s <= own + 5 s`), so a placed copy that fires after the designed hold is not refused as stale.
- I-5: no re-acks on the group path (the hub never retries a group counter, so a re-ack could only collide).
- I-6 (F10): a member that hears only the last copy of a burst still waits for its rank slot.
- I-7: if the hold timer cannot be created or armed, the held command runs at once and never re-arms (it used to recurse until the stack was gone).
- N-1: a command older than the one already held is refused and does not pull the cmd_id guard back.
- P1: the ack slot is met to the microsecond (sleep to within two ticks, spin the rest); a tick early was a quarter of a slot.

**Fixed (hub):**
- I-2: a group frame the pool or queue refused is sent as the ordinary op to that member at once (same cmd_id), instead of being lost with a log line.
- I-3: a login resets the hub's belief that the node holds the room key; until the install is acked the member is classified Unicast.
- I-9: the room key is minted on first use, not at setup (before WiFi, `esp_random()` is only pseudo-random).
- P3: no room key install on an auto-mode member's wake (it loses the key at every sleep and the install lengthens the wake by 2-3 s), and a failed install is not retried at every beacon (15 min back-off).

**Built (design change, prior-art #1, performance P5/P6): the placed train.** A room command with a start goes out as a train: the Mode B copies go back to back, earliest mark first, with no reply window between them and none after the burst of a mixed room; every member then answers in its rank's slot of ONE window of `listenWindowMs(room size)` that ends `kMotorLeadUs` before the start. The node derives that instant from the authenticated start alone (`groupstagger::ackAtStartUs`), so the rule is the same for a burst member and a placed member, and for a burst-only room it equals the old "burst end + 40 ms + rank x 45 ms". Only the last copy of a train asks the tracker for a response window. A STOP has no start and keeps a window after every copy. Two copies need an air time plus the window guard (about 60 ms) between them and neighbouring grid slots are 46.9 ms apart, so room members are given every OTHER grid slot (`kGridSlotStride = 2`: slot = declaration order x 2, wrapping at the 17th client). Effect: a 6-member Mode B room is one train of about 1 s instead of refused; a 2-member room starts about 1.2 s earlier.

**Consequences to know before the hardware step:**
- Node grid slots change (0,1 become 0,2) when the hub boots; every node gets its new slot with the GridSync it receives after the hub's first LOGIN, as it does after any hub restart. The two-node production setup is unaffected otherwise.
- The simulated tracker does not model the response window or the scheduler, so the train's on-air behaviour (copy spacing, the hub going back to receive in time, the staggered acks landing in the window) is verified only against recorders. Hardware step 4 must confirm it; the hub now logs `ack OK from node N ... ms before the planned start` (expect about 370..130 ms for a room of 6, 235..130 ms for 3).

**Not done, by decision (after the first measurements):** P4 (the burst start estimate leaves out listen-window deferrals: log the planned against the actual burst start from the tracker first), P7 (align a mixed room's burst to the Mode B member's mark), P8 (shorter fallback grace, cancel a queued fallback on a late ack), P10 (stagger the end-of-move uplinks by rank), key rotation (I-8, see section 16), and the per-room shared Mode B window (P11, needs a full MAC design pass). The prior-art review's other points: D1's premise is partly wrong (blinds start together because of the start time and the hold, not the key; the key saves airtime in Mode A, about 2.0 s against 3.9 s for 2 blinds and 2.0 s against 11.2 s for 6), and the 130 ms lead does not narrow the spread between blinds (every member has the same supply settle time; it only shifts all of them equally), so measure the drive-edge spread itself first.

## 18. First hardware session (2026-12-16): what the air showed

Rollout: node 1 OTA (user's WSL `s_server`, see `docs/rollout-runbook.md` 2a), node 2 serial, hub OTA from `C:\hsr22`; fw 1.1.64, then 1.1.65 and 1.1.66 after the two defects below. Room 2 = node 17 (rank 0) + node 18 (rank 1), production hub, both nodes interactive.

**Worked on the air:** room key install on both nodes after login (`Room key acknowledged`); a room command is accepted by the nodes, held to the start and the blind moves (node 2 serial: `Sending group ACK`, `Holding reply ~56 ms`, ack `Packet sent` 80 ms after receipt, `Drive edge` right after, hub `ack OK ... 141 ms before the planned start`); the unicast fallback of an already-run command is acked and NOT run again (`Command 3 already handled (session 0, group 3)`) so the blind moved once.

**Defects found and fixed (each with a test that fails without the fix):**
1. fw 1.1.64: in Mode B the radio task sleeps until its next window tick, so a queued group ack waited up to a round (node 2: sent 1.8 s after receipt, after the hub's fallback). Queuing a reply with a hold now wakes the task (`MacUplink::enqueue_`, fw 1.1.65).
2. fw 1.1.65: the send task capped the wait for the ack slot at 400 ms; with a start 4 s out the ack left ~3.5 s early, outside the hub's window. The wait now covers kMaxHold, 5 s (`groupstagger::replyHoldMs`, fw 1.1.66).

**Open / observed, not fixed:**
- Node 1 (weak link, uplink -80..-85 dBm; the known open item 0) did not confirm in the last Mode B run (start in 827 ms) and the fallback delivered. Node 1 has no serial, so whether it missed the placed copy or its ack is unknown. Repeat with a node 1 serial capture.
- `start in` varied 0.8 s .. 4.1 s for a Mode B room (the hub waits for the members' marks); the long case works but the member is held up to 4 s; P7/P11 would shorten it.
- Mode A (burst) ack of rank 0 landed ~100-150 ms later than `start - lead - window + 40 ms` predicts (hub log 100..141 ms before the start, window end is 130 ms): the hub's start estimate (P4) probably leaves out a deferral; log planned against actual burst start first.
- A room command issued while the hub's Mode B supervisor is warming a node up misses that node (it switched receive discipline); the fallback covers it. The supervisor's "retry in 30 s" for the aborted warm-up had not restarted 4 min later.
- Not yet measured: Mode A drive-edge spread between the two blinds, `esp_timer` stack minima, MIC_FAIL count over a longer run, STOP and SLEEP-member cases (plan section 16 steps 5-7).

## 19. STOP acceptance (2026-12-18/19): a deterministic, slotted STOP

**Problem.** STOP acks took 1.0-5.4 s (second blind structurally > 2 s): a STOP had no ack anchor, so a node answered as an ordinary uplink aimed at its next mark (~1.4 s later, outside the hub's response window), and the planner serialised the members' first copies behind each other's reply windows. A TX pool of 4 also ran dry on the six placed copies (`No free buffers`).

**Built.**
- Hub: pool of 8 (`loratx::kPoolSize`), 12 reservations; a STOP is a train (first copies back to back on each member's next mark, only the last expects the reply); repeats at +1 round and +2 rounds, round-major, ending at the first refused buffer; one log line per placed copy (`placed copy cmd N for node M at +X ms (answered|repeat)`).
- Wire: a STOP carries an instant (`start_round/start_offset_us`) = where the room's ack window begins (last copy end + listen window + `kMotorLeadUs`). The hub reports no start for a STOP (`start_at_us` 0).
- Node (fw 1.1.72): the instant only selects the ack slot (`ackAtStartUs`, rank slot of ONE window; a copy heard after the window answers `ackPromptUs` = now + 40 ms). It never holds, refuses or delays a STOP.
- Node (fw 1.1.73): a STOP is exempt from the epoch check; the epoch window for moves is +-60 s both sides (offsets of 8-14 s are seen after a boot).

**Measured on the air (dry-run, 10 STOPs mid-move, both nodes in Mode B, fw 1.1.72 + hub 8dbfbdd):** all 20 blind-stops acked, 0.39-1.91 s after the command (node 17 0.39-1.60 s, node 18 0.75-1.91 s); first copies 0.04-1.46 s after the command, the second member 90 ms behind the first; 6 placed copies per STOP, no pool refusals. Not covered: a node that does not ack (unicast fallback path), a live-motor STOP.

**Slot assignment.** Rank = the member's position in the room list, installed with the room key (RAM only); ack time = window start + 40 ms + rank x 50 ms; no other per-node offset, no random backoff for a held reply (CAD still runs). 50 ms because at 45 ms rank 1's CAD hit rank 0's ack tail.

**Still open.** (a) Cascade: an unacked single shot flips a node back to bursts (`single shot unacked`), and a fallback to a Mode B member should go on its mark; no concrete failing case was reproduced in this session, so nothing was changed. (b) TimeSync latency compensation (epoch stamped at enqueue, not at air time; the +-60 s window makes it non-urgent). (c) "Node reset" log wording (cosmetic). (d) node 1 weak link / antenna.


## 20. STOP latency (2026-12-20..22): what the halt time really is, and WP1-WP6

**Ack time is not halt time.** The hub listens for acks only after the whole STOP train, so a hub-side "ack seen" of 1-3.7 s says nothing about when the blind stopped. The halt is: command to first copy on the air + ~50 ms air + node halt. Measured with node 2's serial (`STOP queued at node time ...` and `Motor halted at node time ...`, both on the node clock that rides the hub clock to ~0.05 s) against the hub log. Pair by index, NOT by the esp tick (that drifts 0.14 s per 21 s cycle).

**Changes (node fw 1.1.74 -> 1.1.78, hub 24a5753 -> 6cfabbb/5908a72):**
- WP0 (1.1.76): `STOP queued at node time` and `Motor halted at node time (stop N ms, fade asked M ms)` log lines.
- WP1 (1.1.77): a user STOP halts on a 300 ms fade (`MotorPolicy.h stopFadeMs`); the timer and reversals keep 1000 ms. STOP-to-halt 1.8 s -> 0.4 s.
- WP2/WP3/WP7: a sysop cmd_id no longer shuts out a cover op; a room command purges every framed member's older cover op first; the target-mode flag is cleared by a plain open/close.
- WP5 (1.1.78, optional, node `CONFIG_BLINDS_RX_WHILE_MOVING`, default n; the flashed image has it on): while the motor drives the receive window is not closed at its 29 ms end (re-armed; ends on a frame, on motor stop, or after 40 s). A STOP then needs no mark.
- WP6 (optional, hub `lora_group` `immediate_stop`, default false; on in loradevices.yml): a room STOP also goes out at once, one unanswered copy per placed member, ahead of the train (the train starts after them). Only useful with WP5.

**Result (40 STOPs, node 2 serial, 2026-12-22):** command-to-halt median 0.55 s; 37/40 in 0.46-0.61 s; 3 at 1.5/1.6/1.9 s (halt-after-queue 1.5-1.8 s, i.e. the 1000 ms fade: probably a move ending on its own as the STOP arrived, not confirmed); none >= 2 s. Before: first copy 0.3-1.5 s + halt 0.4-1.8 s, one of ten cycles at 2.5 s. Node 1 has no serial: its halt time is unverified. A hub-side halt metric needs the node log; the ack cannot give it.

**Acks (open, 2026-12-22 analysis).** 5 of 40 STOPs got no ack from one member and fell back to the unicast STOP after ~4.8 s; the blinds had halted. Two different things:
- Node 17 silent (2 cycles, cmd 31 and 59): node 18 acked in its slot, node 17 never. In two other cycles node 17 acked only on a repeat copy (2.5-2.7 s), i.e. node 1 misses first copies on its weak link (uplink -74 dBm). Most likely it did not hear the STOP or its ack was lost; no node 1 serial to tell.
- Node 18 silent (3 cycles, cmd 33, 35, 57): node 17's ack reached the hub 50-80 ms before node 2's ack went on the air (node 2: ack sent on time, 0 CAD retries, TX done); node 2's frame is not seen at all, while its next two uplinks (position, battery, 2 s later) were received. Strong node 2 (-42 dBm) behind weak node 17 (-74 dBm), 26 ms after the end of the first frame (acks are 21-24 ms on the air at SF7/BW500, slots 50 ms apart).
Ruled out: slot overlap (airtime 21-24 ms vs 50 ms slot), hub TX in the window (none until >= 1.3 s later), `RX CRC error` (none logged), WiFi/main-loop stalls (no roam or long-operation lines), node 2 late or CAD-retried (0 retries), TX pool. Suspect, NOT proven: the hub's second frame in quick succession is lost in the reader (`checkReception` polls every ~10 ms, `lora_receive_packet` reads the FIFO in continuous RX; the 2026-12-16/17 fix covered a 12-27 ms spacing, this is the same mechanism at ~26 ms) or by AGC after a weak frame. Next step to separate them: log the modem's valid-header and packet counters (RegRxHeaderCntValue 0x14/0x15, RegRxPacketCntValue 0x16/0x17) per poll: header counter advancing without a delivered frame = lost in handling, no advance = never detected.

**Ack investigation result (2026-12-22, hub 9a462f7 with modem-counter logging, nodes in dry-run, 40 STOPs, no motor moved).**
- Node side, the main cause: the node's CAD-done interrupt is sometimes lost. The ack TX then waits the full 2 s CAD timeout (`CAD queue timeout, releasing semaphore and retrying`) and goes out 2.2-2.4 s after the STOP, after the hub's response window, during its repeat copies. 10 of 40 acks in the dry-run series (and 2 of 10 in the live 1.1.77 series), but 0 of 60 live STOPs with fw 1.1.78 / WP5 on. It correlates with a missing `Holding reply` line (24 of 40 dry-run STOPs had no hold: the ack goes out at once). Not root-caused: why CAD-done is lost when the ack starts right after an RX; why WP5 avoids it is unknown.
- Hub side: `RX CRC error` 6x and `RX header without packet` 8x in 40 STOPs, at the ack times (cmd 17, 25, 63, 69, 81): two acks overlapping or one corrupted. `RX LOST IN HANDLING` 2x, both 0.1 s after the command with a main-loop poll gap of 160-240 ms (the hub builds the room command): an uplink lost while the loop is busy, not an ack.
- Fallbacks in that series: 2 of 40 (cmd 33: node 2's ack at +0.08 s after the copy, heard by the hub as no counted header at all; cmd 35: node 1 silent, node 2 acked 2.6 s late).
- Open: lost CAD-done on the node (fix candidate: do not take the CAD path for a slotted ack that is already past its slot, or re-arm CAD with a short timeout, 100 ms, instead of 2 s); the hub's missing header count in cmd 33.

**Costs / cautions.** WP5 holds the radio mutex for the whole move: an uplink the node tries to send during a move waits for the receive window and can end as `rx_tx_semaphore stuck ... abandoning TX` after 3 s (seen once at a STOP). Move-time telemetry is the price; WP5 stays optional.
