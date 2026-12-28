# General review: code, architecture, reliability, power, maintainability (2026-12-28)

Scope: frozen copy of `main` (hub and node; node built with `CONFIG_BLINDS_RX_WHILE_MOVING=y`). Read-only; nothing built, run or flashed. RF link, protocol and cyclomatic complexity are covered elsewhere. Line numbers refer to the frozen copy. "Effort": S < half a day, M = days, L = more.

Not re-reported because already decided or open: secrets and tracked keys (D10), IDF example residue (D11), 3 s deep-sleep drain wait (architecture-review.md:161), single-blind immediate STOP, node 1, CI, H5 key.

## Ranked findings

| id | finding | gain | effort | risk |
|---|---|---|---|---|
| GN1 | The shipped STOP configuration and the motor code are not host-tested | reliability (STOP goal) | M | none (tests) |
| GN2 | Listen-while-moving is still an option, default off, and was once lost that way | determinism, one path | S | low |
| GN3 | Production Mode B depends on the bench ModeTest | less code, no degraded mode in production | L | medium |
| GN4 | Bench and diagnostic surface ships in production | size, safety, clarity | M | low |
| GN5 | Node logs at INFO over the UART in production | power, timing determinism | S | low |
| GN6 | The command path tasks are not watched by the task watchdog | reliability | S | low-medium |
| GN7 | Comparison and experiment switches | fewer special paths | S-M | low |
| GN8 | Motor debug toggles can change production motor behaviour | safety, latency | S | none |
| GN9 | ModeTest stop is reachable from two tasks without a lock | reliability | S | low |
| GN10 | Documentation and comment drift | maintainability | S | none |
| GN11 | Node is built with `-Og` | flash, awake time | S | low-medium |

### GN1. STOP-relevant production code is untested on the host
- No host target compiles `main/MotorCtrl.cpp` (1430 lines: drive edges, stop fade, endstop, backstop, position, the motor-moving flag at :1168/:1241/:1299). `hub/tests/proto_sim/CMakeLists.txt:878` and `node/test/CMakeLists.txt:348` use a `MotorCtrl.h` shim; only the pure `MotorPolicy.h` is tested.
- Neither suite defines `CONFIG_BLINDS_RX_WHILE_MOVING` (no hit in either CMake or the shims), so `LoraInterface.cpp:33-37` is compiled with `kRxWhileMoving=false`. Its branches at :326, :670 and :692 are never run as shipped. `unit_rx_move_policy_test` tests the pure header only. project-state.md 7b says the same.
- Do: define the option in `real_lora_interface` and add window-end and stuck-window tests with the motor flag set (S). Then compile `MotorCtrl.cpp` against GPIO/LEDC/timer shims and pin "STOP command to drive off" (M). This is the 2 s goal and today only hardware checks it.

### GN2. Make listen-while-moving unconditional
- `main/Kconfig` `BLINDS_RX_WHILE_MOVING` defaults to n. The only deployed value is y. fw 1.1.79 to 1.1.87 lost it because the tracked `sdkconfig` did not carry it (project-state.md 7b). The change now being built (immediate STOP to a moving node) assumes it.
- Do: delete the Kconfig symbol, the `#ifdef` and the `feature` argument of `rxmove::keepWindowOpen/stuckLimitUs`. Closes half of GN1 for free. Cost: receiver current during moves only, which is already what ships.

### GN3. Mode B bootstrap runs through the bench measurement mode
- `lora_client.cpp:2222` (`mbs_start_warmup_`, production) calls `start_mode_test(60, 1500, 2, 1, keep_profile=true, counter=false, crypto=false, echo=true)`.
- Node side, every warm-up therefore: switches MAC-1 and MAC-2 off for MAC control frames (`BenchTools.cpp` `setTestSublayers`), which also lets a plaintext MacPing past the gate (`MacReceiver.cpp:347-353`); lowers three log tags and later forces them to INFO whatever they were (`BenchTools.cpp:240-242`, `:593-595`); saves and restores mode and timed-RX state; keeps histograms; sends a ModeTestReport.
- Weight carried for it: node `BenchTools.cpp` 627 + `ModeTestPolicy.h` 536 lines, hub `lora_client_bench.cpp` 937 + `BenchStreams.h` 255 lines.
- Why it exists: an idle Mode A node does not catch enough frames to promote (`ModeBSupervisor.h:10-19`). What it needs is stamped frames on the marks, not a test mode.
- Do: make the warm-up an ordinary stream of placed, authenticated MAC frames (for example MacPing) that the node's normal phase-sample path consumes, and switch `timed RX` on from GridSync only. Then ModeTest, its report, the sublayer switches and MacConfig can leave production. Needs a node check that the normal path feeds the promotion trial exactly as ModeTest B does (not verified here), then a hardware run. Immediate, small step: pass `counter=true, crypto=true` if the echo cost allows (effect on promotion time not measured).

### GN4. Production ships the bench
- `loradevices.yml` (1495 lines): 82 of 141 `name:` lines match mode test, MAC ping, CAD probe, debug, channel sense or session dump. They are all Home Assistant entities next to the blind controls (`:347-520`, `:529-800`), plus CAD probe scripts (`:305-345`) that drive `start_cad_probe` (`lora_client_bench.cpp:540`).
- Node: `CadProbe`, `BenchDiag.h`, `DebugFlags.h`, channel-sense modes and ModeTest are compiled into every image and accepted from the hub (authenticated).
- A mistaken tap on "Mode Test", "Channel Sense RSSI only", "Debug Motor Dry-Run ON" or "Trace Capture Arm" changes how a production blind behaves. Dry run makes it ack commands and not move until reboot.
- Do: move these entities to a bench YAML package (the generator `tools/make_bench_yaml.py` already exists), so production has none. Then delete what has answered its question: CAD probe (script, hub API, node class counters), channel-sense runtime selection, idle-current burst, trace capture. Depends on GN3 for ModeTest.

### GN5. UART logging in production
- `sdkconfig`: `LOG_DEFAULT_LEVEL_INFO`, console UART 115200. `main.cpp:159` sets `"*"` to VERBOSE (capped to INFO), hidden inside `logClockSource()`.
- `docs/implementation-plan.md:2162-2168` measured about 25 lines per received frame (~170 ms of UART) and a SoC awake share of 8.6 % in Mode B with traffic, and asked to re-measure with a lower level. `BenchTools.cpp:232-239` found ~70 of 82 ms turnaround was logging, and the ModeTest quiets the tags so it measures something production does not run. `reviews/2026-12-group-step2-opus.md:39` found 0 to 35 ms of jitter on the STOP path.
- Node 1 has no serial, so nobody reads its log.
- Do: default level WARN for the deployed image (promote the few forensic lines: reset reason, session, motor stop to WARN or use a per-tag list), bench builds keep INFO. Remove the three restore-to-INFO lines and the `"*"` VERBOSE line with it, or a warm-up raises the level again. Gain per frame is the measured UART time; idle current effect not measured.

### GN6. Watchdog coverage
- `main.cpp:306-327` reconfigures the TWDT to 8 s, panic, idle tasks not monitored. Only `taskLoraRx` (`LoraInterface.cpp:1243`), the motor task (`MotorCtrl.cpp:816`) and the deep-sleep task (`frtosTasks.cpp:915`) subscribe. The DIO0/DIO1, dispatcher, TX and system-command tasks do not.
- A hang or deadlock in the RX-to-dispatcher path (the STOP path) leaves a node that keeps arming windows, never acts, and never resets. Node 1 had one unexplained silence that ended with a reset (2026-12-23); no link to this is shown.
- Do: one cheap liveness check instead of many subscriptions, e.g. `taskLoraRx` checks that a frame handed to the dispatcher was consumed within N s. Beware long legitimate blocks (OTA, Wi-Fi wait 120 s).
- Also `MotorCtrl.cpp:866-876` says the timeout is 30 s (sdkconfig value); it is 8 s, so the 5 s feed chunk has 3 s margin, not 25 s.

### GN7. Switches that exist for one comparison
- `CONFIG_BLINDS_RX_WINDOW_SINGLE`: a second receive-window implementation (`LoraInterface.cpp:484-540`, `TimedGrid.h:91`) for a 2026-09-15 comparison. Delete.
- `CONFIG_BLINDS_BENCH_LNA_GAIN` (`LoraInterface.cpp:133-141`): one experiment. Delete.
- `chansense::Mode` has three runtime values; production uses CAD+RSSI. Keep one.
- `immediate_stop` on `lora_group` (YAML, default false; `GroupCoordinator.cpp:137`) is set true in production. Once every node listens while moving (GN2), make it unconditional, together with the single-blind path being built, so STOP has one behaviour.
- `CONFIG_BLINDS_BENCH_NODE`: after GN3/GN4 it guards nothing needed.

### GN8. Motor debug toggles
- Idle-current burst is persisted and survives reboot (`DebugFlags.h:35-40`). When on, `MotorCtrl.cpp:1373-1381` blocks the motor task for 15 x 150 ms = 2.25 s after every move, so a following command waits and the node stays awake.
- Trace capture (one button, `loradevices.yml:434`) makes the next full move ignore the current-sense endstop with a 165 s timer and 170 s ceiling. `DebugFlags.h:121-125` says this is short of `kAbsMaxRunMs`; that is 120 s (`MotorPolicy.h:61`), so it is beyond it. Whether the motor's internal limit switch protects the mechanics was not checked. STOP still works.
- Do: remove both (GN4). If kept, fix the comment and keep the buttons out of production.

### GN9. ModeTest stop race
- `stopModeTest_` (`BenchTools.cpp:582-586`) is called from the `esp_timer` task (`modeTestExpiredCb_`, :621) and from the dispatcher (STOP mark). `mode_test_active_` is a plain `bool` with check-then-clear, and the function then writes grid mode, sublayers, power profile and log levels and builds an uplink. The hub runs one warm-up per bootstrap with the same duration on both sides, so both ends fire close together.
- Do: have the timer only post to the dispatcher queue (one owner). Falls away with GN3.

### GN10. Documentation drift
- `docs/project-state.md`, the "read this first" file: its own header says sections 2, 6 and 7 describe November. Section 7 item 0 (node 1) is closed in 7b, item 9 still says verification of fw 1.1.59 is pending, versions and test counts are two months old. Rewrite 2 and 7 to today and move the old text to history.
- `MotorCtrl.cpp:866-876` (30 s watchdog, GN6), `DebugFlags.h:121-125` (ceiling, GN8).
- `Kconfig` help of `BLINDS_RX_WHILE_MOVING` says "n, as every deployed node runs" (GN2).

### GN11. Optimisation level
- `sdkconfig`: `COMPILER_OPTIMIZATION_DEBUG=y`. A size or performance level would shorten awake time and shrink the 1.33 MB image (2 MB slots, so flash is not tight). Gain not measured; timing-sensitive code, so rerun the turnaround and Mode B campaign.

## Structural hot spots (size only)
`lora_client.cpp` 2338 + `lora_client.h` 1742 (inline bodies in the header) + 4 more TUs for one class; node `LoraInterface.cpp` 1816, `Mac0Access.h` 1601, `MotorCtrl.cpp` 1430, `CmdDispatcher.cpp` 1420. GN3/GN4/GN7 are the cheapest way to shrink them: delete before splitting.

## Suggested order
GN2 and GN1 (with the STOP change), GN5, GN8, GN4, GN3, then GN6/GN7/GN9/GN10/GN11.

## Not covered
Hub stack and heap were not re-measured. No build, test or hardware run was done.
