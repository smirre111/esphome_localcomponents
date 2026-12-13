# Review: room groups, step 2 (group-wire) and the common-start-time design

Opus, read-only, 2026-12-12. Hub `group-wire` 7036376 (7d2518e, bed5be1, 1dd5120, 7036376); node `group-wire` b632291 (e628575, 0365f33, 57817f7, b632291) on 9e8da03. Code reading only: no suite was run, nothing was built or measured. Line numbers are for those commits.

## Verdict

1. **Do not build the start time as section 4 describes it.** "burst end + constant 400 ms" contradicts section 4's own mixed-room plan (Mode B placements come after the burst, so the Mode A members need a variable delay). It also rests on the 88 ms stride and on-time copies. Every copy already carries an authenticated, honest fire stamp in hub-grid coordinates. Derive the start from that instead: `start = T0(copy) + (T_start - stamp(copy))`. This works the same for Mode A and Mode B members (F2).
2. The 50 ms target is limited by the motor start path, not by the clock. The path has two queue hops, a 100 Hz tick, a `vTaskDelay(100)` for the supply, about 10 `ESP_LOGI` lines at 115200 baud and a 1 s stop fade when the motor reverses. `setTargetPosition` runs at receipt. The hold has to end in a deterministic start (F3).
3. **The ack stagger as committed does not work.** After the stagger wait, a Mode A member still takes the 29-290 ms random CAD backoff. That destroys the rank order and pushes higher ranks past the hub's 400 ms response window. The tests check only the stored instant (F1).
4. **Security blocker in the committed cmd_id rule.** A room-key holder can send `cmd_id = 0xFFFFFFFF` and silently lock that node out of every unicast cover op and every sysop (SLEEP, OTA, mode) until the next LOGIN. The node acks, so the hub never re-logins (F4). Fix it before any hardware step.
5. Fix F1 and F4 and redesign F2 and F3 first. The key lifecycle has a real gap: every LOGIN carries `hub_rebooted = true`, so every relogin drops the key, and D10's wake report never sees it (F5). Fix F5 and F6 before step 3.

## Findings (most severe first)

### F1. The stagger is undone by the random backoff and overruns the hub window. Blocker for D9.
`main/LoraInterface.cpp:771-782` waits for `reply_not_before_us_`. Then, on retry 0, `uplinkCadStartUs` declines for any node with no trusted grid, which covers every Mode A member (`Mac0Access.h:1147-1153`). The code then takes `vTaskDelay(slotDurationMs + slotDurationMs * (esp_random() % 10))` (`:855-860`). `slotDurationMs = 1500/(3*17) = 29` (`LoraInterface.h:490`), so 29..290 ms is added after the rank slot.
- **Scenario:** a room of 3 Mode A members, ranks 0-2. Their acks leave at 40 + 45·rank + U(29..290) ms after the burst. The order is random, and pairwise collisions are as likely as with no stagger.
- **Window:** rank 6 lands as late as 40+270+290+36 (air) ≈ 636 ms after the burst. The hub holds RX for `responseWindowMs = 400` (`lora_tracker.h:614`). Even rank 0 can reach about 366 ms plus CAD.
- **Gridded members:** a gridded member that heard a burst copy is instead re-aimed to its own uplink mark, which can be up to 290 ms away (`maxUplinkAimWaitUs`). That also leaves the window.
- **Fix:** a frame that waited for a stagger slot skips the random pre-CAD backoff and the aim on its first attempt (CAD stays as the backstop). Retries keep the backoff. Size the slot for CAD plus TX turnaround, not only air time. For group bursts, have the hub hold RX for `40 + size*45 + air + margin`.
- **Test:** the tests (`AnAckAfterABurstWaitsForItsRankSlot`, `GroupStagger.*`) assert only `getReplyNotBeforeUs()`, so they pass with this bug present. Add a test that drives `transmitOneQueuedFrame` (or a pure `replyPlan(…)` policy function) and asserts that the first CAD starts at the slot instant.

### F2. The start-time design (section 4) contradicts itself and depends on fragile inputs. Change it before building. Blocker for the design.
- **Contradiction:** section 4 says "burst first, Mode B placements in the following rounds, `T_start` after the last". It also says Mode A members start at `burst_end + start_delay` with a constant 400 ms, and that the hub chooses the burst start so that this equals `T_start`. Both cannot hold. In a mixed room the Mode A members would start rounds before the Mode B members have even heard the frame.
- **Late release:** the hub releases a placed burst late when it sits behind another frame. The burst keeps 88 ms geometry from the actual copy 0 (`lora_tracker.cpp:922-964`). Mode A members then start late by the lateness (up to a whole other burst, about 1.5 s), while Mode B members still start at `start_round`. The spread equals the lateness.
- **Unplaced bursts:** these are paced by `vTaskDelayUntil`, and the per-copy stamp, seal and pack work comes after the wake (`sendStampedCopy_`, H-1 tag writes peak at 8-13 ms). A member that infers the burst end from copy k carries copy k's jitter.
- **The stride is not on the wire.** The node hard-codes 88 ms (`LoraTiming.h:93`), while the hub uses `stride_ms` or `txIntervalMs` from the frame policy (`lora_tracker.cpp:882`). They agree today only because 1500/17 = 88.
- **Better and already available:** `stampCopy_` (`lora_tracker.cpp:1028-1050`) gives every copy its own T0 on the hub grid. The stamp is "honest even when late" and is covered by the group tag. Put `T_start` in the body as (round u24, offset µs) in hub-grid coordinates and compute `start_local = T0(heard copy) + gridDelta(T_start, stamp)`.
  - **No dependencies:** it needs no node grid (Mode A works), no stride, no burst geometry and no placement precision, and every member computes the same instant from any copy.
  - **Error budget:** T0 recovery (ISR to RxDone, about 1 ms) plus node clock over at most about 4 s: 10-20 ppm idle (under 0.1 ms), or up to 2500 ppm on `esp_timer` durations while that node's motor runs (at most about 10 ms; see section 14's residual of about 5 ms).
  - **Unstamped copies:** a copy that cannot be stamped (`grid_.started()` false on the hub) must not be sent as a group frame. Make that a coordinator rule.
- **Bounds (DoS):** refuse with a distinct ACK_ERROR, without moving the cmd_id guard, if `start_local - now > kMaxHold`. Suggest about 5 s, from the 3-4 s worst case in section 4. If `now - start_local ≤ kLateTolerance` (about 1 round), start immediately. If it is later than that, refuse: the hub's fallback takes over, and a very stale frame is a replay signal (see F7).
- **Implementation note:** compute the start from the group frame's own (authenticated) header inside `receiveGroup_`. Never read `m0_.burstEndUs()` later: `noteBurstSchedule_` runs for every shaped frame before authentication (`MacReceiver.cpp:805`), so any foreign frame overwrites it.

### F3. The motor start path cannot meet about 50 ms as built. Blocker for the target.
Today's path: RX task → `AppController::handleOperation` → `setTargetPosition` (immediately, `AppController.cpp:483`) → `xQueueSend(rxCmdQueueNew, 0)` → `processRxCommand` task → `setMotorCommand` → motor task `xQueueReceive` → `fsmNextState` → `motorUpFade`: `motorSetSupply(true)`, `vTaskDelay(100 ms)` at `CONFIG_FREERTOS_HZ=100` (90-100 ms), GPIO, then a 1000 ms LEDC ramp.
- **Jitter sources:**
  - Tick quantisation on each delay or hop: 10 ms.
  - About 10 `ESP_LOGI` lines on the path at log level 3 (INFO): "CMD POS", "Current/Target position", "Command OPEN", "CMD OP", "RX Command queue processing", "Command from queue", "Current position", "Call: Motor up", and others. At 115200 baud a 40-character line is about 3.5 ms (the code's own number, `LoraInterface.cpp:846-850`). Depending on UART backlog this is 0 to about 35 ms. The concurrent "Holding reply…" and RX logs on another task make it non-deterministic.
- **Reversal:** a member moving the other way runs `motorStop()` with `LEDC_FADE_WAIT_DONE` over `LEDC_STOP_FADE_TIME_MS = 1000` (`MotorCtrl.cpp:1242-1244`). It starts about 1.1 s after its room-mates.
- **Early target:** `setTargetPosition` at receipt changes a running move's target before `T_start`, for a held position op received during a move.
- **Required design:**
  - Hold the whole decoded op, with no side effect at receipt.
  - At `start_local - ~110 ms`, have an `esp_timer` (µs) do the stop-if-reversing and the supply enable.
  - At `start_local`, post a pre-validated command straight to the motor task, which drives the GPIO edge before logging anything. Better still, make the 100 ms supply settle part of the lead.
  - Define "start" as the drive edge and measure it on hardware (GPIO edge on a scope, or a log of `esp_timer` at the edge).

### F4. A forged group `cmd_id` locks out unicast cover ops and sysops. Blocker (security, D3 and section 3).
Any holder of the room key writes the cmd_id of a group frame. `receiveGroup_` executes it and sets `last_cmd_id_ = cmd_id` (`MacReceiver.cpp:1014-1016`). From then on `cmdIdAlreadyHandled` (`FrameAdmission.h:362-365`) refuses every unicast cover op **and every sysop** (`controlCmdId` covers DL_SYSOP, `MacWirePdu.h:259-266`) and answers ACK OK (`MacReceiver.cpp:858-863`).
- **Scenario:** an extracted node from room A sends one group frame with `cmd_id = 0xFFFFFFFF` and a valid FCNT. Every member of room A now ignores SLEEP, OTA, MODE_AUTO and all cover ops, while acking them. No ladder fails, so no FailRelogin ever resets the guard. The lockout lasts until some other event causes a LOGIN, such as nightly sleep, which is itself a SLEEP sysop that is now ignored.
- **Violates:** this breaks section 3's boundary ("forge cover operations to that room and nothing else") and D5 (unicast stays authoritative under SESSION).
- **Smallest safe fix (node only):**
  - Keep two guards: `last_session_cmd_id_` (set only by SESSION-sealed execution) and `last_group_cmd_id_` (set only by group execution).
  - Group path: refuse if `cmd_id <= max(session, group)`.
  - Unicast cover op: refuse if `cmd_id <= last_session` or `cmd_id == last_group`. The equality case is the fallback of the same command.
  - Sysops compare only against `last_session`.
  - Optionally refuse a group cmd_id above `last_session + 2^20` as implausible.
  - **What remains:** a forged group id can at worst block further group frames, which the unicast fallback covers and which stays inside the accepted blast radius.
  - **What is lost:** "an older unicast after a newer group command is not run". Restore it on the hub side: the coordinator supersedes and purges member unicasts when it submits a group command (F9).
  - Tests: a forged maximum group id followed by a unicast cover op and a SLEEP sysop, both of which must execute. Mutation-check it.

### F5. `hub_rebooted` is true on every LOGIN, so every relogin silently drops the group key. Should-fix before step 3.
`do_login_and_arm_retry` sets `login_acked = false` (`lora_client_session.cpp:281`) right before `send_login()`, which sends `hub_rebooted = !login_acked` (`:619`). `login_retry_step` only runs while not acked. `LORAListener::send_login()` has no callers. So FailRelogin, config_sync_relogin, the sleep fallback and the wake LOGIN all carry `hub_rebooted = true`, despite the comment at `:607-617`.
- **Node effect:** every relogin clears the key and resets `last_cmd_id_` (`MacReceiver.cpp:1131-1138`).
- **Scenario:** node 1 (weak link) has a cover op ladder fail and gets FailRelogin while awake. It no longer holds a key. D10's wake beacon report never fires because the node did not sleep. Every following group command misses it and goes to fallback until the next wake.
- **Fix (step 3):** re-install on every session confirm (`session_on_confirmed`), or have the node report its held `key_id` in the uplink that confirms the LOGIN, and re-install on mismatch.
- **Concept impact:** the "risk, accepted" note in section 14 (a node missing the hub_rebooted LOGIN) is moot. The hub cannot talk sealed without an accepted LOGIN, and every accepted LOGIN resets the guard. The real cost is key churn and airtime: one sealed acked install, about 1.85 s per burst, per relogin.
- **Pre-existing side effect:** every FailRelogin resets `last_cmd_id_`, so the re-sent op with the same cmd_id runs again. That is harmless for absolute positions, but it overrides a button press in between.

### F6. The group ack's `key_id` is read when the ack is built, not when it is queued. Should-fix.
`TelemetryBuilder::ack_` (`TelemetryBuilder.cpp:295-302`) fills `key_id` from `heldGroupKeyId()` on the TX task, while the FCNT was captured at queue time.
- **Scenario:** a group ack waits up to about 1.9 s (burst deferral plus stagger). A rotation `GroupKeyInstall` (new key, new counter space starting at its floor) is processed on the RX task in between. The ack then names the **new** key with an old-key FCNT. If the hub has a frame outstanding under the new key with that number, the coordinator counts the member as reached.
- **Gaps:** the withdrawal case is handled; the replacement case is not. The read is also an unsynchronised cross-task read of `GroupLink` (word-sized, but still a race).
- **Fix:** carry `key_id` in the queued tx command next to `arg` (the frame already carries per-frame data), and drop the ack if it differs from the held key at build time. Add a test: queue the ack, install a different key, build, and expect no ack.

### F7. Jam-and-replay against Mode A members has no freshness at all. Should-fix (D11 is only partly reachable).
A gridless member accepts any captured, unheard group frame (FCNT above its window) at any later time. The window holds until rotation or relogin.
- **Mitigation gaps:** D11's mitigations do not exist yet. `LoraCoverOperation` has no floor field for the fallback, and the Mode B freshness check needs a grid.
- **With F2's stamp design:** stamp and start travel together, so a replay looks fresh to a gridless node.
- **Fix:** add a coarse `epoch_s` (u32, the TimeSync wall clock) to the group body. A node with a wall clock refuses |epoch − own| > a few seconds. A node without one, or with a grid, uses the round check of section 8.
- **Also:** define the fallback floor field in the proto now (step 3 needs it).

### F8. A held command is lost or overridden by sleep, buttons and schedules. Should-fix (design for the hold).
- **Deep sleep:** `checkQueuesIdle()` (`CmdDispatcher.cpp:1242-`) looks only at the FreeRTOS queues. A held op lives outside them, so an awake auto/Mode C node that hears the burst can deep-sleep before `T_start`. It has already acked, and the move is silently lost.
- **SLEEP sysop:** same loss. Let sleep entry wait for a held start, which is bounded by `kMaxHold`.
- **Rules for the hold:**
  - A newer command cancels the hold: unicast or group, cover op or STOP.
  - A STOP is never held: a group STOP starts immediately.
  - A local button (`Buttons.cpp:80-148`, which calls `setMotorCommand` directly) and an auto-mode schedule move cancel the hold, because they are newer intent.
  - Set the cmd_id guard at accept, so copies and the fallback are acked and not run.
  - Decide what a relogin does to a held op (suggest: keep it, since it was authentic when accepted).
  - A second group frame during the hold with a higher cmd_id replaces the held one. A lower cmd_id is acked and not run.
- **Light sleep is fine** if the hold is an `esp_timer`. Compute the deadline in `nodeclock` time and re-arm after a NodeClock re-anchor, or accept the ≤5 ms residual noted in section 14.

### F9. Hub-side ordering: the cmd_id is drawn when the command begins, not when it is decided. Should-fix in step 4.
`ctl_begin_` draws `next_cmd_id()` when a queued Control command begins (`lora_client_delivery.cpp:245`), and that can be long after the user decided.
- **Scenario:** a member is busy with an OTA or SLEEP sysop. A unicast "close" is queued (decided at t0). A group "open" is decided at t1 and draws 200. The queued "close" begins at t2 and draws 201, so the node runs close last, against the user's last intent.
- **Fix:** the coordinator must purge or supersede queued and in-flight member unicast cover ops when it submits a group command (section 7 already asks for mutual supersession), and ids must be drawn at decision time.
- **Status:** "acked, not run" is indistinguishable from "executed" at the hub (both are ACK_OK). The coordinator and the HA state will report a superseded command as done. Add a MacAck status or a flag.

### F10. A member hearing only the last copy is not staggered. Should-fix.
`groupstagger::ackNotBeforeUs` returns 0 when `burst_end <= now` (`GroupLink.h:413-419`). For copy idx = cnt−1, `burst_end` is that copy's own RxDone, which has always passed by the time `receiveGroup_` runs. The same holds within processing time for copy cnt−2 on a long frame. Such members answer unstaggered.
- **Fix:** decide by burst membership (`burst_cnt > 1` from the authenticated header) and take `max(slot instant, now)`.
- **Related:** a placed single copy heard while another node's burst is on air reads that foreign burst's end, because `burstEndUs()` is not this frame's. That is harmless but untested.

### F11. Simultaneous start means lockstep telemetry collisions. Should-fix before step 6.
`motionTick` publishes when 5 s have passed since the last publish (`MotorCtrl.cpp:677-684`). At a move's first tick that is almost always true, so all members publish at about T+300 ms and then every 5 s in lockstep. Mode A members rely on CAD plus a 10-bucket random backoff, and SX127x CAD sees only preambles. With 6 members, about 85% of rounds have at least two members in the same 29 ms bucket.
- **Fix:** offset the first in-move publish by rank (for example `rank × 700 ms`), or seed `m_lastPositionPublishTick` per rank.

### F12. Nits
- **Torn read:** `reply_not_before_us_` is a `volatile int64_t`, written by the RX task and read by the send task (`Mac0Access.h:589-598`). A torn read only matters when the high word changes (every 71.6 min). The result is either up to 400 ms of extra wait or a skipped stagger. Use a critical section or `std::atomic<int64_t>`, or store it as a 32-bit offset from `burst_end`.
- **Never cleared:** because the instant is never cleared, any reply (including a unicast ack) queued inside the window waits as well. This is acceptable; document it.
- **RX deafness:** waits happen on the only radio task, so RX windows are not armed during the burst deferral plus stagger (≤ about 1.9 s). That is pre-existing, now extended by up to 400 ms. A Mode B member may miss its window and count a missed mark, but one miss is fine.
- **"Never timing inputs":** `noteBurstSchedule_` (drift-estimator ruler, `burst_end_us_`) runs for group frames before authentication (`MacReceiver.cpp:805`). This is pre-existing for every shaped frame and harmless. It contradicts section 5's "never timing inputs" only in letter, so state the exception in the concept.
- **Log spam:** a stale-key member logs `ESP_LOGW` for each of the 17 copies (`MacReceiver.cpp:117`). Rate-limit it or downgrade to DEBUG after the first.
- **Key copy:** `GroupKey::material_` keeps a plaintext copy of the key besides the PSA slot (for `matches`). It is acceptable under section 3's threat model. Comparing a hash would also do.
- **Rank cap:** `kMaxSlots = 7` caps the rank, so ranks 7 and up share a slot. That is fine under the YAML's limit of 6; assert `size ≤ 8` at install.

## Test quality
- **Stagger:** the tests check a stored value, not when the frame leaves (F1). There is no last-copy case (F10) and no case with ACK_REQ clear.
- **Key ids:** no test replaces the key between queueing and building an ack (F6). No test forges a large cmd_id, including its effect on sysops (F4).
- **"No timing input" is asserted nowhere.** After an authentic group frame, assert that `lastAddressedUs`, `missed_marks_`, phase sample counts, `uplinkAddress()/uplinkSubnet()` and `noteSessionProven` are unchanged. A future refactor that routes group frames through `admitFrame` would pass the current suite.
- **Missing cases:**
  - A group frame with the key held but no session.
  - Re-install of the same key under a different `group_id`.
  - The install `size`/`rank` bounds.
  - A group frame on port Mac0Mgmt that carries a valid tag (the port filter).
- **Ordering:** the tests cover cover-op ↔ cover-op only. No test fixes the intended sysop behaviour under the shared guard.
- **LOGIN:** `ALoginFromARebootedHubDropsTheGroupKey` does not check that a LOGIN without `hub_rebooted` keeps the key, and the hub never sends one (F5).

## Checked and found fine
- **AUTH widening:** values 0-3 are byte-identical, `decode` refuses 5-7, and the hub's uplink parser refuses FLEET and GROUP (`lora_client_session.cpp:1745-1748`).
- **Group open order:** broadcast DST, then a held key, then SUBNET equal to the group, then port App, all before any crypto. The tag is verified before any state change. The allow-list runs before the window commit, so a refused case consumes no counter (tested).
- **Counter space:** the group counter space is fully separate from the session's: its own Sequencer, AckCache and error FCNT (tested). The floor only ever rises when the same key is re-installed. A new key resets the window at the floor.
- **Install path:** `GroupKeyInstall` is accepted only sealed and unicast. It goes through the full `admitFrame` (session window, plaintext gate) and is acked; a bad length or rank answers ACK_ERROR.
- **Isolation from timing and session:** group frames skip mark hits, phase samples, grid requests, uplink retarget, "session proven" and `extendFireRound_`.
- **Hot-path rules:** `GroupKey::tagValid` has no heap, lock or log; it uses an RX-task-only scratch buffer and a pre-imported PSA key. The key is imported once per install, not per frame.
- **Hub ack routing:** an ack with `key_id ≠ 0` never retires a per-node command. A queued group ack is suppressed if the key was withdrawn before the build.
- **Watchdog and bounds:** waits feed the WDT and the stagger wait is capped at 400 ms.

## Could not verify
- Real start spread, the ISR T0 jitter, and whether the hub hears 2-6 acks inside 400 ms (section 13.3).
- Whether production builds really log at INFO on the motor path. The sdkconfig in the tree says level 3.
- The actual hub copy-fire error for placed group bursts (`tx_stamp_misses`).
- PSA slot headroom.
