# Review A (general): room group commands, branch `group-wire`

Opus, read-only, 2026-12-15. Hub `group-wire` 63fa46d (merge-base 6554c28). Node `group-wire` a7dcecc (fw 1.1.63, merge-base 9e8da03).

Method:
- Read the concept (sections 0-16), the earlier review `2026-12-group-step2-opus.md`, and both `git diff main...group-wire`.
- Followed each path into the unchanged code it calls (tracker supersession, AckCache, MacUplink, TelemetryBuilder, Buttons, MotorCtrl).
- Ran `tools/layer_lint.py`: 19 metrics, none above baseline.
- No suite was run and nothing was built or flashed.
- Line numbers refer to the commits above.

## Verdict

None of the findings is a blocker for a supervised two-node bench test (section 16, step 6). Two kinds of finding need attention:
- **Real failure modes on the air** that are cheap to fix:
  - I-2: a room command is lost silently when the burst is not queued.
  - I-3: the hub keeps a stale "key installed" belief after every relogin.
  - I-5: group duplicates are re-acked and collide with other members' acks.
  - I-6 (F10, still open): a member that hears only the last copy is not staggered.
- **A design margin that will show up in step 4 (Mode B):** I-4, the 5 s epoch tolerance is used up by the planned hold.

I-1 is a security hole: one forged group `cmd_id` stops group commands silently, because the node answers it ACK_OK. It is inside the accepted blast radius (one room), but it defeats the mitigation the code comments claim. Fix it before production, not necessarily before the bench test.

---

## IMPORTANT

### I-1. A forged high group `cmd_id` blocks the room silently: the node answers ACK_OK, so the hub never falls back
**Evidence.** In `MacReceiver.cpp:1018-1024`, `receiveGroup_` answers a group frame whose `cmd_id` is not newer than `max(last_session, last_group)` with `sendGroupAck_` (ACK_OK) and does not run it. The hub counts an OK ack as done:
- `GroupCoordinator.cpp:236-256`: `onAck` sets `acked = true`.
- `tick` (`:274`) skips acked members, so no fallback is sent.

**Scenario.** A room-key holder (an extracted node, the threat model of section 3) sends one authentic group frame with `cmd_id = 0xFFFFFFFF`. From then on, every room member:
- acks every legitimate room command OK;
- runs none of them;
- reports nothing at the hub.

This lasts until the member's next `hub_rebooted` LOGIN or deep sleep, which is up to a day for a nightly-sleep node. The F4 note in `FrameAdmission.h` and in section 14 says a forged id "can only hold back later GROUP frames, which the hub's fallback covers". That fallback never fires, because the ack is OK.

**Fix.** Split the two "not run" cases:
- `cmd_id` equal to a guard: the same command already ran (a late copy after its fallback). Keep ACK_OK.
- `cmd_id` below a guard: overtaken. Answer ACK_ERROR, or better a distinct status (this also closes F9's "acked-not-run looks like executed"). The hub then sends the unicast fallback. The fallback runs, because the unicast check compares against the session guard and `== last_group` only.
- Optionally also refuse a group `cmd_id > last_session + 2^20` as implausible (the earlier review's F4 suggestion).

**Test.** Forge a max group id, then send a legitimate group frame and expect ACK_ERROR on the node. In a hub-sim test, expect the fallback.

### I-2. A group frame that is not queued is lost silently
**Evidence.**
- `GroupHubHost.cpp:98`: `sendBurst` returns `tracker->send(...)`, which is false when the pool is full or the handoff queue is full.
- `GroupCoordinator.cpp:187-190`: the burst members get `queued = false`, and `:226` sets `expected = framed && queued`, so `tick` sends them no fallback.
- `GroupHubHost.cpp:137`: `issue()` returns early on `Status::Sent` and does not fall back.
- `GroupHubHost.cpp:201`: the only trace is a log line.
- The same holds for a `sendPlaced` that returns false.
- The room cover keeps its optimistic state, because the status is Sent.

**Scenario.** A room command issued while the TX pool is busy (a hub restart onboarding storm, several bursts queued) never reaches any burst member, and nothing retries it.

**Fix.** In `GroupHubHost::command` (or `issue`), send the ordinary op (`group_send_cover_op`) at once to every Burst/Placed member whose frame was not queued. Alternatively, mark them `expected` with an immediate `fallback_at_us`.

**Test.** Make the shim tracker refuse `send` and expect unicast ops.

### I-3. After every relogin the hub still believes the node holds the room key
**Evidence.**
- `group_key_installed_` is written in only two places: by a wake beacon (`lora_client.cpp:1477`) and by the install ack (`on_delivered`).
- Every LOGIN says `hub_rebooted` (F5), and the node then clears its key (`MacReceiver.cpp:1233`).
- On session confirm the hub only schedules a re-install 1.8 s later (`lora_client_session.cpp:1048`) and does not reset its belief.
- If the install ladder fails (`kGroupKeyPolicy`: 3 x 5 s, FailKeep, which only logs), the stale belief lasts until the next wake beacon. For an awake Mode A/B node that can be hours.

**Scenario.** Node 1 (weak link) gets FailRelogin and its install times out. Every room command then:
- classifies node 1 as Burst/Placed;
- is dropped silently on the node (no key, `ESP_LOGD`);
- reaches node 1 only through the unicast fallback, at least 1 s after the reply windows, so never at the same time as the room.

Nothing in the log says why.

**Fix.** Set `group_key_installed_ = 0` when a session is confirmed (where `schedule_group_install_(1800)` is called) and on `on_fail`. Such a member then classifies as `Unicast` until the node acks the install.

**Test.** Confirm a session for a node whose belief is the book key id, and expect `group_view().key_installed == 0`.

### I-4. The ±5 s epoch tolerance is used up by the designed hold. Late-placed copies are refused on clocked nodes.
**Evidence.**
- `epoch_s` is the hub wall clock at DECISION time (`GroupCoordinator.cpp:53-58`, 85).
- The node compares it with its own clock when it receives the copy (`GroupStart.h:85-91`, `MacReceiver.cpp:1060-1067`).
- `GroupPlan` allows up to `kMaxHold - 0.5 s = 4.5 s` between the first copy and the start. A placed copy can be fired up to that long after the burst start, and the burst start itself may already be `txDrainUs()` in the future.
- The node's wall clock is seeded by TimeSync with `tv_usec = 0` from a truncated hub second, and arrives after a 1.4 s burst (`AppController.cpp:747-750`). The node therefore runs 0..~2 s behind the hub, plus drift (±20 ppm is about 2 s/day between TimeSyncs).
- Both sides truncate to whole seconds.

The node computes `diff = epoch_s - own ≈ -(fire delay) + lag ± 1 s`. A second placed copy (section 16, step 4) or a burst queued behind another frame can reach -5 s. The node then answers `RefuseStale`: ACK_ERROR and the unicast fallback, so the room is not simultaneous.

Production nodes do have a valid wall clock, so this check is live.

**Fix.** Make the window one-sided and add the planned delay: accept `own - (kMaxHoldUs/1e6 + kEpochToleranceS) <= epoch_s <= own + kEpochToleranceS`. Alternatively, let the hub state `epoch_s` of `start_at` and compare it with `own + (start_local - now)`. Add a table case to `unit_group_start_test` for a copy received 4.5 s after the decision on a clock that lags by 1 s.

### I-5. Group duplicates are re-acked, and the hub never retries a group frame
**Evidence.** `MacReceiver.cpp:1123-1142` (`handleGroupDuplicate_`) handles a duplicate group frame in one of two ways:
- **Refused FCNT:** re-sends ACK_ERROR on every following copy, up to `kMaxReAcks` (3). This is not time-gated (`takeErrorReAck`), so one refusing member sends 4 ACK_ERRORs into the same post-burst window as its room-mates' slotted acks. The node's TX queue is only 5 deep (`CmdDispatcher.cpp:111`, `xQueueSend(...,0)`), so other status uplinks can be dropped.
- **Acked FCNT:** `ackcache::classify` returns ReAck once `kBurstSpanUs` (~1.45 s) has passed. A Mode A member hears each Mode B member's placed copy with about 6 % probability per copy (3 x 29 ms windows per round). The placed copy comes after the burst and its reply window, so it classifies as ReAck. This ack is unslotted (`ackNotBeforeUs` returns 0, because the burst is over) and goes out at the same moment the placed member answers its own copy. They collide, the placed member's ack is lost, and the hub sends it a needless fallback.

The hub never re-sends a group FCNT as a retry: its retry is the unicast fallback. So a group re-ack can never answer "my ack was lost to a retry". It only adds collisions.

**Fix.** In `handleGroupDuplicate_`, answer nothing (no OK re-ack, no ERROR re-ack). If a re-ack is kept, send it only in the member's own rank slot of the same burst. Mutation-check it with a test: a Mode A member hears a placed copy 2 s after the burst and queues no uplink.

### I-6. F10 is still open: a member that hears only the last copy acks unstaggered
**Evidence.**
- `GroupStagger.h:32`: `if (burst_end_us <= now_us) return 0;` is unchanged.
- `MacReceiver.cpp:1165` (`holdGroupReply_`) still reads `m0_.burstEndUs()`, not the authenticated `burst_cnt` of this frame.
- Section 15 lists F10 as part of the design ("decided by `burst_cnt > 1` ... `max(slot instant, now)`"), but section 16 does not list it as built or as a known limit.

**Scenario.** On a long frame (the group cover op with start fields is about 40 B), copy 16 is processed after its own RxDone. The member answers at burst end + 40 ms, in rank 0's slot.

**Fix.** Pass the header into `holdGroupReply_`. Stagger whenever `burst_cnt > 1`, from `burst_end = rx_end + (cnt-1-idx) x stride`, taking `max(slot, now)`.

**Test.** Hear only idx = cnt-1 with rank 1, and expect a hold of at least 85 ms after burst end.

### I-7. If the group timer cannot be created, the node recurses without bound and overflows the RX task stack
**Evidence.** `CmdDispatcher.cpp:470-492`:
- When `esp_timer_create` fails, `armGroupStart` calls `receiver_.fireGroupHold()` (`:485`).
- The hold is not yet due, so `take()` returns false with `remaining_us > 0`, and `fireGroupHold` calls `host_.armGroupStart(...)` again (`MacReceiver.cpp:1108-1119`).
- `group_start_timer_` is still null, creation fails again, and the cycle repeats.

The comment's intent ("late beats lost: start now") is not met, because the due check refuses. `esp_timer_create` fails on heap exhaustion, which tends to persist.

**Fix.** On creation failure:
- take the hold with an unlimited slack and run it now, or cancel it;
- answer nothing further;
- never call back into `armGroupStart`.

Also check the return of `esp_timer_start_once` (`:491`). It can fail with `ESP_ERR_INVALID_STATE` when the RX task's stop/start interleaves with the timer task's own re-arm in `fireGroupHold`. Use one `esp_timer_restart`, or serialise both under the hold mutex.

### I-8. D11 daily or membership rotation is not implemented, and a floor is not bound to its key
**Evidence.**
- `GroupKeyBook::rotate` (`GroupKeyBook.h:163`) has no production caller (grep finds only tests). `nextFcnt` returning 0 (CounterSpent) has no rotation path either.
- Section 16's "known limits" do not mention this. D11 lists "daily key rotation" as one of three jam-and-replay mitigations.

**What this leaves.** A key lives for the whole hub uptime. A jammed group frame for a member whose fallback was also lost (FailKeep gives up quietly) stays replayable. For a clockless node (D17) the only defence is the cmd_id guard, and that guard is reset by every relogin while the key survives in the book. The hub re-installs with a floor equal to the last FCNT, which saves this case. The point stands as stated.

**Latent problem for when rotation arrives.** A unicast op's `floor_fcnt` names no key id (`MacReceiver.cpp:863-864` raises the floor of whatever key the node holds). A fallback issued under key A that arrives after a rotation to key B (counter restarted at 0) would raise B's floor to A's counter. That shuts the room's group path until B's counter passes it.

**Fix.**
- Either add rotation (nightly, at the SLEEP window, as D11 says) or record "no rotation" as a known limit in section 16.
- Before adding rotation, add the key id to the fallback (`floor_key_id`) and apply the floor only when it matches the held key.

### I-9. The room key is minted before the RF subsystem is up, so `esp_random()` is only pseudo-random
**Evidence.** `LoraGroup::setup` runs at `setup_priority::HARDWARE` (`lora_group.h:28`) and calls `declare` → `mint_` → `esp_random()` (`GroupKeyBook.h:198-212`). That is before WiFi (priority 250) starts. ESP-IDF documents that `esp_random()` without RF or `bootloader_random_enable()` should be treated as pseudo-random. The fleet key (`mac_mgmt.cpp:28-61`) is minted when the grid starts, later in boot.

**Impact.** Under D2 (public `K_root`) a passive listener can already read the install. Still, D2 also requires that the design "benefit automatically when per-node secrets arrive", and a weakly seeded K_gmac would not.

**Fix.** Mint lazily on the first install or command, or when the grid starts (as the fleet key is). Or wrap the mint in `bootloader_random_enable()/disable()`. Keep `declare` for membership only.

---

## NIT

- **N-1. Hold arm result ignored.**
  - `MacReceiver.cpp:1100` drops the result of `hold_.arm` (`Arm::Older`).
  - `Older` is reachable after a `hub_rebooted` LOGIN that resets the guards while a hold is pending ("a relogin keeps it"). The new hub's ids restart at 2, so a newer command is acked and the OLD held one runs at the NEW deadline.
  - Practically this needs a hub reboot plus a new room command within 5 s. Still, handle `Older` (refuse with ACK_ERROR), or cancel the hold on a `hub_rebooted` LOGIN.
- **N-2. Narrow inversion window at hold release.** `fireGroupHold` takes the hold, and only then is the queue send issued (`AppController::runHeldCover`). A unicast op processed on the RX task in between finds nothing to cancel, queues first, and is then overtaken by the older held op. The window is microseconds; it is documented here for completeness.
- **N-3. Suppressed group ack still burns an FCNT and logs an error.**
  - When `TelemetryBuilder::ack_` suppresses a group ack (`TelemetryBuilder.cpp:234`), it returns an empty `UplinkMsg`.
  - `serviceTxCommand` (`CmdDispatcher.cpp:162-163`) still calls `macDataRequest_`, which allocates a session TX FCNT and may persist it before `pack` fails with NoEncoding, then logs an error.
  - Let `build` report "nothing to send" and skip the request.
- **N-4. Rule letter: heap and key destruction under a key lock.**
  - `installGroupKey` inserts into `std::map` (heap) and calls `psa_destroy_key` while holding `group_mutex_` (`HubLinkSecurity.cpp:461`).
  - The send task's `retagGroup_` takes the same lock per copy. This breaks the letter of "no heap ... under the key lock". It happens once per room.
  - Pre-create the slot or allocate outside the lock (look up, unlock, allocate, lock, swap).
- **N-5. Misleading comment.** `lora_client_group.cpp:91` ("The node would only ack the older id and not run it, so this is hygiene") is false since F4. The node now RUNS an older unicast heard after a group command, so this purge is the ordering guarantee itself. Fix the comment so nobody removes the purge as "hygiene".
- **N-6. Forced fallback ids break the "only grows" assumption.**
  - `lora_client_delivery.cpp:246-248` says that per node the generation "still only grows", but a forced fallback id can be lower.
  - If the node completed a newer op or sysop under its key in the 1 s grace window, the tracker drops the fallback as stale at the front of the queue. The ladder spends 3 FailKeep attempts on a frame that never leaves, while the hub logs "unicast fallback sent".
  - The outcome is correct, because the newer op wins. The log line is wrong.
- **N-7. Duplicated constants.**
  - `GroupHubHost.cpp:16` hard-codes `kReplyWindowUs = 400'000` instead of reading the tracker's `responseWindowMs`.
  - `burstAirEndUs` uses `loratiming::kBurstCopies/kBurstCopyStrideUs`, while the tracker uses `txSlotsPerRound/txIntervalMs`.
  - A YAML change would make the plan wrong (the start would be planned too early; members then StartNow late).
- **N-8. Install refusal is permanent per firmware.** `on_abandon` (`lora_client.cpp:1535`) marks the node as refusing until its firmware changes. The node also answers ACK_ERROR for a failed PSA import or a bad rank/size, which can be transient or a configuration error. Distinguish "no such case" (an old node) from the other refusals, or let a login reset the flag.
- **N-9. Section 16 overstates D17.** It says nodes without a clock "rely on the stamp check alone".
  - The stamp check is relative (start minus stamp). Stamp and start travel together, so it gives no freshness (earlier F7).
  - The Mode B round check of section 8 / section 15 rule 4 is not built.
  - State it plainly: a clockless node's only freshness is the counter window plus the fallback floor.
- **N-10. Window can be overrun.** The forward window is 1024 (`Sequencer.h:56`). An awake member that keeps missing room frames (node 1's link) while the room counter advances more than 1024 times is out of the window for good. Its wake beacon reports the right key id, so no re-install happens. This is unlikely at about 10 commands a day. A re-install on "N consecutive fallbacks" would close it.
- **N-11. Leftovers from the earlier review:**
  - `reply_not_before_us_` is still a `volatile int64_t` with a torn cross-task read (`Mac0Access.h:111`).
  - `ESP_LOGW` per copy for a stale key (`MacReceiver.cpp:981`), 17 lines per burst.
  - `GroupKey::material_` keeps a plaintext copy of the key.
  - There is no `size <= 8` assertion at install.
- **N-12. Probe length can drift by a byte.** The airtime probe frame uses `start_round` = now's round. The real round can cross a varint boundary (one byte longer). The effect is negligible.
- **N-13. Layering.** `GroupCoordinator` calls `LinkSecurity::hub()` and `GroupKeyBook::hub()` directly instead of going through `GroupHost`. Layer lint accepts it, but it makes the coordinator tests depend on the process singletons (several tests have to `removeGroupKey` in TearDown).
- **N-14. YAML nits.**
  - Two room covers for one group are not refused.
  - A non-member `lora_client` may use a room's `subnet_address`. That is harmless today, because a node filters SUBNET only on group frames, but confusing.
  - The room cover registers with every member, so `LORAClientNode::parent_` ends up being the last member. It is unused, but surprising.
- **N-15. Node reboot during a hold loses an already-acked command.** This is accepted by design. Say so in section 16.

## Test quality

- **Strong:**
  - The seam tests (real hub frames meet the real node: install, hold and run, ack matched by (key, FCNT), the fallback floor shutting the window). They also close commit 4's "nothing reads `floor_fcnt` back" gap.
  - The `GroupPlan`/`GroupStart`/`GroupHold` tables, with mutation counts recorded.
- **Weak spots:**
  - The seam only checks that the hold runs after `start_at + 50 ms`. It never asserts the node's release deadline: `start_at - kMotorLeadUs` within a few µs for a copy with idx > 0 heard at its stamp T0. That is the core claim of section 15. Add it (the sim shares one clock, so it must be exact).
  - No test covers I-1 (forged id, then a legitimate frame, then fallback), I-2 (`send` refused), I-3 (relogin resets the belief), I-4 (epoch with a late placed copy and a lagging clock), I-5 (a duplicate after the burst span), I-6 (last copy only), I-7 (timer creation failure).
  - The `group_tick` registration (`start_sleep_status_`) is still untested, as section 15 notes. It sits on an unconditional path in `setup()` (no early return before line 107), so the risk is low. A one-line test that runs `setup()` on a rig listener and checks the interval exists would pin it.
  - The node-side `LoraInterface` stagger (the `slotted` skip of aim and backoff) is still tested only through the pure function.

## Checked and found sound

- **Wire.** AUTH is 3 bits, values 0-3 are byte-identical, and 5-7 are dropped. The hub's uplink parser refuses FLEET and GROUP. The vendored `MacWire.h` and `MacWireVectors.h` are identical to the node's below the vendor banner. `roundDelta24` masks both operands, so an unmasked u32 `start_round` from the hub is fine.
- **Group open order on the node.** Broadcast DST, then a held key, then SUBNET equal to the group, then port App, then the tag. After that: the allow-list (DL_OPERATION only) BEFORE the window commit, a session required, `cmd_id != 0`. No timing input, no retarget, no "session proven".
- **Install path.** Sealed-only, through the full `admitFrame` and acked. A same-key re-install only raises the floor. A new key resets the counters at the floor. Withdrawal works.
- **Floors.** A unicast `floor_fcnt` is honoured only from an admitted session frame and only raises the window. The install floor is the last FCNT issued.
- **Two cmd_id guards (F4)** for unicast and sysops. A forged group id cannot lock out the session path (I-1 is about the group path only).
- **Arithmetic.** Start math is all int64, and `rounds * 1.5e6` fits. Forged far or negative starts are refused (TooFar/TooLate). No u24 or u32 wrap issue was found beyond the pre-existing 291-day stamp horizon.
- **Hold.** No side effect at receipt; `setTargetPosition` runs only at release. Cancelled by unicast ops, group run-now, schedules (`setBlindOperation`) and buttons (`setMotorCommand`, which runs on the iot_button esp_timer task, not an ISR, so the std::mutex is safe). The rx path uses `postMotorCommand_`, so a released command does not cancel its successor. `checkQueuesIdle` defers deep sleep and SLEEP while a hold is pending. The STOP path never holds.
- **esp_timer callback.** One mutex, no logging, a field write, one `xQueueSend`: light on the about 1700 B of headroom.
- **Hub seal.**
  - `sealGroupFrameV1` allocates before taking the lock and runs on the loop task.
  - `retagGroup_` uses one stack buffer of the same size as the session path's `macUnderKeyLock_`, no heap, no logging. It refuses a wrong DST/SUBNET or a rotated key (Stale).
  - The binding bit 61 is distinct.
- **Ack routing.** An ack with `key_id != 0` goes only to the coordinator (matched by key, FCNT, and a member that was sent the frame). `acked_fcnt` has a single consumer (`HubWire.cpp:221`), so no MAC-level code mis-attributes a group FCNT.
- **F9 supersession.** `group_purge_cover_op` stops the in-flight ladder and calls `supersede(addr, G)`; the TxScheduler table is mutex-protected. Air order then guarantees that an older unicast heard by a member precedes the group frame. A newer per-blind op cancels the hold, and the room fallback is refused by the session guard afterwards.
- **Fallback.** It uses the same cmd_id. A member that ran or holds G acks it and does not run it (equal to the group guard). A member that refused G runs it. With FailKeep the session is never torn down. Replacing the pending record when a newer room command is issued prevents stale fallbacks.
- **NVS and restore state.** No NVS, RTC or `kRestoreStateVersion` change in either repo. `tx_command_t` grew by 4 bytes, and the queue is created with `sizeof(tx_command_t)`. `ControlCmd` brace-inits zero the new fields.
- **YAML.** 2..6 members, unique room addresses, a member in one room (D14), member subnet equal to the room's, `subnet_address` optional only for members, room cover invert equal to its members'. A room cover shows the average of reported positions; out-of-range values are ignored.
- **Layer lint** is clean against the baseline.

## Go / no-go for hardware

**GO for section 16, steps 1-3 (install, Mode A room open/close on two nodes) as built.** Every finding degrades to the unicast fallback or to a lost room command, never to a wrong motor move. Watch the hub log for "not queued" (I-2) and for room commands right after a relogin (I-3).

**Before step 4 (Mode B, two placed copies):**
- fix or widen the epoch window (I-4), or expect `RefuseStale` on the second member;
- make group duplicates silent (I-5), so ack collisions do not muddy the stagger measurement;
- fix F10 (I-6) before reading the "staggered acks" numbers.

**Before production:** fix I-1, I-2, I-3, I-7 and I-9, and decide I-8 (build rotation, or document its absence).
