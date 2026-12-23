// ---------------------------------------------------------------------------
// END TO END — the real hub and the real node holding a conversation.
//
// seam_test.cpp asserts GEOMETRY: does the frame the hub places land inside the
// window the node armed. This file asserts the CONVERSATIONS that geometry
// exists to carry — login to a proven session, a command to its ack, a lost ack
// recovered, a superseded command, a schedule push confirmed.
//
// WHY IT DID NOT EXIST. Every end-to-end scenario before this drove hand-written
// mirrors (sim/hub_model.cpp, sim/node_model.cpp) which agree with each other by
// construction, so a defect present in both was invisible to all of them. And
// the node's uplink path could not be reached at all: processTxCommand — where
// every frame the node sends is built, stamped and packed — is a `for(;;)`
// blocking on portMAX_DELAY. Its body is now a function (serviceTxCommand), so
// the loop below drives the real one.
//
// NO HOME ASSISTANT, and no ESPHome entity. The hub is driven through exactly
// the API its automations call — send_cover_operation, send_schedule_config,
// send_login — and everything asserted is protocol state on one side or the
// other. Nothing here reads a sensor or publishes one.
//
// WHAT THIS HARNESS CANNOT REACH, stated so its green result is not read as
// more than it is. The hub side is the SHIM tracker, which emits from send()
// with no buffer pool and no transmit queue — so nothing here exercises frame
// PLACEMENT, the prepare/fire split, or the supersession that drops a frame at
// the front of the queue. Those need the real LORATracker and are tested
// against it in real_lora_tracker_test; what this file adds is the half that
// target cannot have, a real node at the other end.
//
// THE ONE RULE these tests are written to. Never assert one side's arithmetic
// against an expression copied from that same side. Ask the OTHER end what it
// saw. That is the mistake §11b's seam entry exists to record, and it is why
// `EXPECT_EQ(last_earliest_us, <the expression send_into_rx1_ evaluates>)`
// passed for months while the frame landed 3136 µs late.
// ---------------------------------------------------------------------------

#include "esphome/components/lora_client/lora_client.h"
#include "esphome/components/lora_tracker/lora_tracker.h"
#include "esphome/components/homeassistant/time/homeassistant_time.h"

#include "CmdDispatcher.h"
#include "CmdDispatcherTestPeer.h"   // review N19: private members via the peer
#include "MotorCtrl.h"
#include "SystemCtrl.h"
#include "LoraInterface.h"

#include "blinds.pb-c.h"
#include "TimedGrid.h"
#include "LoraTiming.h"
#include "GridState.h"
#include "PendingData.h"
#include "ModeTestPolicy.h"
#include "SessionForensics.h"   // the node's REGISTER / LOGIN report (beacon sess*)

#include "sim/wire_view.h"
#include "sim/sim_clock.h"
#include "sim/sim_radio.h"

#include <psa/crypto.h>
#include <gtest/gtest.h>

#include <vector>

using esphome::lora_tracker::LORATracker;
using esphome::lora_tracker::LORAClient;
using esphome::time::RealTimeClock;

extern "C" void proto_sim_timer_set_now_us(int64_t us);
extern "C" void proto_sim_set_factory_mac(const uint8_t mac[6]);

namespace {

constexpr uint8_t  kAddr   = 18;
constexpr uint8_t  kSubnet = 2;
constexpr uint64_t kMac    = 0x0011223344ULL;
constexpr uint8_t  kHub    = 1;

// Both ends, one clock, one air — plus a message loop between them.
struct E2E : public ::testing::Test {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;

    // Hub
    LORATracker   tracker;
    LORAClient    rol;
    RealTimeClock ha_time;

    // Node
    MotorCtrl     mot;
    SystemCtrl    sys;
    LoraInterface lif;
    portMUX_TYPE  motorMux{};
    portMUX_TYPE  buttonMux{};
    CmdDispatcherTestPeer disp{&mot, &sys, &lif, motorMux, buttonMux};

    // How many hub->node frames the loop has already handed over, so each pump
    // delivers only what is new.
    size_t delivered_{0};
    // Frames the loop was told to lose, by index in the radio transcript.
    std::vector<size_t> drop_downlink_;
    // Uplinks to swallow on their way to the hub, as a countdown.
    int drop_uplinks_{0};

    void SetUp() override {
        ASSERT_EQ(psa_crypto_init(), PSA_SUCCESS);
        esphome::shim_hooks::set_active_clock(&clock);
        esphome::shim_hooks::reset_nvs();
        esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
        proto_sim_timer_reset();
        proto_sim_timer_set_now_us(1'000'000);

        rol.set_name("rol");
        rol.set_short_address(kAddr);
        rol.set_subnet_address(kSubnet);
        rol.set_sleep_duration(21600);
        rol.set_address(kMac);
        ha_time.set_now(1787000000, /*valid=*/true);
        rol.set_time(&ha_time);
        tracker.register_client(&rol);

        // A provisioned, registered node: the state a fleet is in for all but
        // the first minute of its life. Bootstrap has its own tests.
        rol.registered_    = true;
        rol.config_synced_ = true;
        sys.setAddress(kAddr, kSubnet);
    }

    void TearDown() override {
        esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
        esphome::shim_hooks::set_active_clock(nullptr);
    }

    // --- the loop ---------------------------------------------------------

    // Hand every hub frame not yet delivered to the node, at the T0 the hub
    // actually aimed for. The node recovers T0 itself from RxDone, which is the
    // one conversion most likely to be wrong, so it is never skipped.
    int pumpDown() {
        const auto &f = radio.hub_to_node_frames();
        int n = 0;
        for (; delivered_ < f.size(); ++delivered_) {
            bool lost = false;
            for (size_t idx : drop_downlink_)
                if (idx == delivered_) lost = true;
            if (lost) continue;
            const auto &bytes = f[delivered_].bytes;
            const int64_t t0 = (tracker.last_earliest_us > 0)
                ? tracker.last_earliest_us + (int64_t) loratiming::kDownlinkPreambleToT0Us
                : esp_timer_get_time();
            const int64_t rxdone =
                t0 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) bytes.size());
            disp.onReceiveNew(const_cast<uint8_t *>(bytes.data()),
                              (int) bytes.size(), rxdone);
            ++n;
        }
        return n;
    }

    // Run the node's real transmit body until its queue is empty, then hand
    // whatever it produced to the hub.
    int pumpUp() {
        int built = 0;
        while (disp.runOneTxCommand()) ++built;
        int sent = 0;
        for (auto &frame : lif.drain_tx_queue()) {
            if (drop_uplinks_ > 0) { --drop_uplinks_; continue; }
            // The hub stamps where this node's uplink landed; a test that cares
            // about in-slot placement sets it itself before pumping.
            rol.set_response(frame.data(), frame.size());
            ++sent;
        }
        (void) built;
        return sent;
    }

    // Both directions until nothing moves. Bounded: a loop that will not settle
    // is a finding, not something to spin on.
    void settle(int max_rounds = 8) {
        for (int i = 0; i < max_rounds; ++i) {
            const int down = pumpDown();
            const int up   = pumpUp();
            if (down == 0 && up == 0) return;
        }
    }

    // A full session, the way it really happens: the hub challenges, the node
    // adopts the nonce and answers, the hub confirms.
    void bringUpSession() {
        rol.send_login();
        settle();
    }

    // What the node queued for its motor task — "did it actually act on the
    // command", asked of the node rather than inferred from the ack.
    std::vector<int> drainNodeOps() {
        std::vector<int> out;
        blinds_syscmd_base_t c;
        while (xQueueReceive(disp.rxCmdQueueNew, &c, 0) == pdTRUE)
            out.push_back((int) c);
        return out;
    }

    // BOTH clocks, and that is not a convenience.
    //
    // clock.tick() drives the ESPHome scheduler, which is what fires the hub's
    // retry timeout. esp_timer_get_time() is a separate settable clock, and it
    // is what the NODE reads — its AckCache discriminates a re-ack from a
    // burst duplicate purely on elapsed time. Advancing only the first makes
    // the hub retry while the node still believes no time has passed, so it
    // answers a legitimate retry as a burst duplicate and stays silent. The
    // first draft of this fixture did exactly that and two tests failed in a
    // way that looked like a product defect.
    void tick(uint32_t ms) {
        proto_sim_timer_set_now_us(esp_timer_get_time() + (int64_t) ms * 1000);
        clock.tick(ms);
    }
};

}  // namespace

// ---------------------------------------------------------------------------
// 1. The session
// ---------------------------------------------------------------------------

TEST_F(E2E, ALoginBecomesAProvenSessionOnBothSides) {
    // The handshake that everything else rests on, and the first time it has
    // run across real code in both directions. The hub's own tests stop at
    // "a LoginMsg was emitted"; the node's stop at "a nonce was stored".
    EXPECT_FALSE(disp.isSessionProven());

    bringUpSession();

    uint32_t nonce = 0;
    ASSERT_TRUE(disp.getSessionIdForTest(kHub, nonce))
        << "the node must hold the hub's base nonce";
    EXPECT_NE(nonce, 0u);

    EXPECT_TRUE(rol.login_acked())
        << "and the hub must have seen the node answer its challenge";
}

TEST_F(E2E, TheNodeAnswersTheChallengeWithARealUplink) {
    // Not "the queue has an entry" — an actual frame, built by the real
    // transmit body, parsed here as the hub would parse it.
    rol.send_login();
    ASSERT_GT(pumpDown(), 0) << "the challenge must reach the node";

    while (disp.runOneTxCommand()) { }
    auto frames = lif.drain_tx_queue();
    ASSERT_FALSE(frames.empty()) << "the node must transmit a reply";

    uint32_t src = 0, dst = 0;
    ASSERT_TRUE(proto_sim::wire::addresses(frames[0], &src, &dst))
        << "and it must be a parseable response message";
    EXPECT_EQ(src, (uint32_t) kAddr);
    EXPECT_EQ(dst, (uint32_t) kHub);
}

// ---------------------------------------------------------------------------
// 2. A command, and its ack
// ---------------------------------------------------------------------------

TEST_F(E2E, ACoverCommandIsExecutedAndAcknowledged) {
    // The round trip the product is. The hub sends OPEN, the node acts on it,
    // the node acks, and the hub stops waiting. Every link in that chain was
    // covered on one side only.
    bringUpSession();
    drainNodeOps();   // the login path queues its own status work

    rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                             COV_OPERATION__CMD_OPEN, 0.0f);
    ASSERT_TRUE(rol.awaitingAck()) << "precondition: the hub is tracking it";

    settle();

    const auto ops = drainNodeOps();
    ASSERT_FALSE(ops.empty())
        << "the node must have queued the operation for its motor";
    EXPECT_EQ(ops.front(), (int) BlindsOpCmd::SYSCMD_OPEN)
        << "and it must be the operation the hub actually sent";

    EXPECT_FALSE(rol.awaitingAck())
        << "the node's ack must have reached the hub and closed the command";
    EXPECT_FALSE(rol.commandFailed());
}

// Review P3 follow-up (node 7820192 + hub b53650f): a command the REAL node
// recognises but refuses (a target outside 0..1) is answered with MacAck
// ACK_ERROR, and the REAL hub fails it at once: nothing executed, no retry, no
// relogin.
TEST_F(E2E, ACommandTheNodeRefusesFailsAtOnceOnTheHub) {
    bringUpSession();
    drainNodeOps();
    ASSERT_TRUE(rol.session_confirmed()) << "precondition";

    rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, 1.5f);
    ASSERT_TRUE(rol.awaitingAck()) << "precondition: the hub is tracking it";
    const auto cmd = radio.hub_to_node_frames().back().bytes;   // the command just sent
    settle();

    EXPECT_TRUE(drainNodeOps().empty()) << "the node must not move to 150 %";
    EXPECT_FALSE(rol.awaitingAck()) << "the refusal closed the command";
    EXPECT_TRUE(rol.commandFailed()) << "and it is shown as failed, not delivered";
    const size_t before = radio.hub_to_node_frames().size();
    tick(20000);
    settle();
    size_t resent = 0;
    const auto &frames = radio.hub_to_node_frames();
    for (size_t i = before; i < frames.size(); ++i)
        if (frames[i].bytes == cmd) ++resent;
    EXPECT_EQ(resent, 0u) << "no retry of the refused command";
    EXPECT_TRUE(rol.session_confirmed()) << "no relogin over a refusal";
}

TEST_F(E2E, ACloseIsNotAnOpen) {
    // The cheapest possible way for the two ends to disagree, and one nothing
    // checked: an enum that survives the wire in the wrong direction would look
    // like a working link in every other test here.
    bringUpSession();
    drainNodeOps();

    rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                             COV_OPERATION__CMD_CLOSE, 0.0f);
    settle();

    const auto ops = drainNodeOps();
    ASSERT_FALSE(ops.empty());
    EXPECT_EQ(ops.front(), (int) BlindsOpCmd::SYSCMD_CLOSE);
}

TEST_F(E2E, APositionCommandCrossesTheWireAsThePositionAsked) {
    bringUpSession();
    rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, 0.42f);
    settle();

    EXPECT_NEAR(mot.target_position(), 0.42f, 0.01f)
        << "the node's motor target is the only honest witness that a float "
           "survived the protobuf round trip";
    EXPECT_FALSE(rol.awaitingAck());
}

// ---------------------------------------------------------------------------
// 3. Recovery
// ---------------------------------------------------------------------------

TEST_F(E2E, ALostAckIsRecoveredByTheRetryAndTheNodeDoesNotMoveTwice) {
    // B4's whole reason for existing, end to end. The hub retransmits the
    // BYTE-IDENTICAL frame (pack-once), so the node sees a duplicate msgid —
    // and must answer it again rather than drop it as a replay, WITHOUT
    // executing the command a second time. A blind that moves twice is the
    // failure this pair of mechanisms was built to prevent.
    bringUpSession();
    drainNodeOps();

    drop_uplinks_ = 1;   // the node's first ack never arrives
    rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                             COV_OPERATION__CMD_OPEN, 0.0f);
    settle();

    ASSERT_EQ(drainNodeOps().size(), (size_t) 1) << "executed once so far";
    EXPECT_TRUE(rol.awaitingAck()) << "the hub is still waiting, correctly";

    // The retry fires.
    tick(3000 + 50);   // kOpRetryIntervalMs
    settle();

    EXPECT_TRUE(drainNodeOps().empty())
        << "the duplicate must NOT be executed again — that is a blind that "
           "moves twice from one command";
    EXPECT_FALSE(rol.awaitingAck())
        << "but it must be re-acked, or the lost ack is unrecoverable and the "
           "hub tears down a session that was working";
    EXPECT_FALSE(rol.commandFailed());
}

TEST_F(E2E, ACommandLostOnAirIsRetriedUntilItLands) {
    // The other direction of loss. The downlink itself never arrives, so the
    // node has nothing to ack and the hub's retry ladder is what saves the
    // command.
    bringUpSession();
    drainNodeOps();

    drop_downlink_.push_back(radio.hub_to_node_frames().size());  // the next one
    rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                             COV_OPERATION__CMD_OPEN, 0.0f);
    settle();
    ASSERT_TRUE(drainNodeOps().empty()) << "precondition: it was lost";
    ASSERT_TRUE(rol.awaitingAck());

    tick(3000 + 50);
    settle();

    const auto ops = drainNodeOps();
    ASSERT_FALSE(ops.empty()) << "the retry must carry the command through";
    EXPECT_EQ(ops.front(), (int) BlindsOpCmd::SYSCMD_OPEN);
    EXPECT_FALSE(rol.awaitingAck());
}

// ---------------------------------------------------------------------------
// 4. The grid
// ---------------------------------------------------------------------------

TEST_F(E2E, ANodeOnTheGridStillAnswersCommands) {
    // Mode B end to end: the hub publishes a grid, the node adopts it and arms
    // one window per round, and an ordinary command still completes. The
    // geometry is seam_test's; what this adds is that the CONVERSATION survives
    // the mode change.
    bringUpSession();
    drainNodeOps();

    rol.enable_timed_mode(true);
    settle();
    ASSERT_TRUE(disp.gridState().active)
        << "the node must have adopted the grid from the hub's own frame";
    ASSERT_TRUE(disp.timedRxEnabledForTest());

    drainNodeOps();
    rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                             COV_OPERATION__CMD_CLOSE, 0.0f);
    settle();

    const auto ops = drainNodeOps();
    ASSERT_FALSE(ops.empty()) << "a command must still arrive in Mode B";
    EXPECT_EQ(ops.front(), (int) BlindsOpCmd::SYSCMD_CLOSE);
    EXPECT_FALSE(rol.awaitingAck());
}

TEST_F(E2E, WithdrawingTheGridPutsTheNodeBackInModeA) {
    // The safe direction, and it has to work from the hub's own withdrawal
    // frame rather than from a test hook: a node left on a dead anchor arms
    // windows at marks that no longer exist.
    bringUpSession();
    rol.enable_timed_mode(true);
    settle();
    ASSERT_TRUE(disp.gridState().active);

    rol.enable_timed_mode(false);
    settle();

    EXPECT_FALSE(disp.gridState().active)
        << "the withdrawal must reach the node and clear its anchor";
    EXPECT_TRUE(disp.hasNetKey())
        << "but NOT the fleet key: a node with no key believes unsigned beacons "
           "again, and the guard bounds one anchor nudge rather than a sequence";
}

TEST_F(E2E, AHubRestartsAndItsBroadcastDemoteReachesAKeyedNode) {
    // D-1, end to end. The hub sends this frame on a FRESH BOOT, holding no
    // session, so it goes out in the clear — and a node holding a session
    // resumed from NVS refuses plaintext everything else. As
    // GridSync{enable=false} it was dropped by exactly the nodes it was aimed
    // at; as its own fieldless type it is exempt from that gate.
    bringUpSession();
    rol.enable_timed_mode(true);
    settle();
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_TRUE(disp.hasNetKey());
    ASSERT_TRUE(disp.isSessionProven()) << "precondition: the gate is armed";

    // What the hub really emits on startup, through its own call.
    rol.broadcast_grid_demote();
    settle();

    EXPECT_FALSE(disp.gridState().active)
        << "the node must be back in Mode A — three windows per round, which is "
           "the only direction an unauthenticated frame may move it";
    EXPECT_TRUE(disp.hasNetKey())
        << "and its key must survive, or the demote is an escalation rather "
           "than a fallback";
}

// ---------------------------------------------------------------------------
// 5. The schedule
// ---------------------------------------------------------------------------

TEST_F(E2E, ASchedulePushIsAcknowledgedAndTheVersionAgrees) {
    // The largest frame on the link, and the only routine downlink the node
    // acks. The hub clears its retry on that ack and adopts the node's version
    // without waiting for a beacon, which is what makes "Schedule Pending"
    // mean anything.
    bringUpSession();

    rol.send_schedule_config();
    ASSERT_NE(rol.schedulePushFcnt(), 0u)
        << "precondition: the hub is tracking the push";

    settle();

    EXPECT_EQ(rol.schedulePushFcnt(), 0u)
        << "the node's ack must have cleared the outstanding push";
}

// ---------------------------------------------------------------------------
// 6. D-2: a lost reply into RX1, and why the hub does not retry into RX2
//
// The frame the hub aims at a Class A RX1 window is a TimeSync, and it does two
// jobs: it refreshes the node's clock, and — because it is encrypted — it is the
// node's proof that a resumed session actually works. If it is lost, the hub
// has no trigger to try RX2 with, because a TimeSync carries no ack.
//
// It does not need one. THE RECOVERY IS NODE-DRIVEN: armResumeFallback() starts
// a ladder of two re-beacons at ~4 s before escalating to a REGISTER at 12 s,
// and the hub answers EVERY beacon with a TimeSync. So the node re-ASKS rather
// than the hub guessing which window to re-aim at — strictly better
// information, and it is why a hub-side RX2 retry would be redundant.
//
// What makes that structural rather than lucky: sleepOk rides the TimeSync
// itself. A node that loses the reply never receives permission to sleep early,
// so it stays awake for the full quiet window — which is exactly the window the
// ladder needs. The failure keeps its own recovery alive.
// ---------------------------------------------------------------------------

TEST_F(E2E, ALostReplyLeavesTheSessionUnprovenSoTheLadderRuns) {
    // The precondition the whole argument rests on. A decrypted downlink is
    // what cancels the resume fallback (noteSessionProven); if the reply is
    // lost, the node must NOT believe its session is proven, because that
    // belief is what would stop it re-asking.
    bringUpSession();
    // NOT proven yet, and that is correct rather than incidental: a LoginMsg is
    // the one frame the hub sends in the clear, so the login exchange cannot
    // itself prove the session works. Only a DECRYPTED downlink can, which is
    // why the reply to the beacon carries that job.
    ASSERT_FALSE(disp.isSessionProven());

    // A fresh wake: the node beacons, the hub answers, and the answer is lost.
    disp.sendWakeBeacon(WAKE_REASON__WAKE_TIMER_CHECKIN);
    pumpUp();
    tick(800);
    const size_t answered = radio.hub_to_node_frames().size();
    ASSERT_GT(answered, 0u) << "the hub must have answered the beacon";
    delivered_ = answered;          // lost on air — D-2's scenario

    EXPECT_FALSE(disp.isSessionProven())
        << "a reply that never arrived cannot have proved anything, and it is "
           "that unproven state which arms the re-beacon ladder";
}

TEST_F(E2E, TheHubAnswersAReBeaconSoTheNodeRecoversByReAsking) {
    // D-2's recovery, end to end, and the reason no hub-side RX2 retry is
    // needed: the node re-ASKS and the hub answers again. The hub never has to
    // guess which window to re-aim at, which is better information than a
    // retry policy could have.
    bringUpSession();

    // Wake 1: answered, and the answer is lost.
    disp.sendWakeBeacon(WAKE_REASON__WAKE_TIMER_CHECKIN);
    pumpUp();
    tick(800);
    const size_t after_first = radio.hub_to_node_frames().size();
    ASSERT_GT(after_first, 0u);
    delivered_ = after_first;                 // dropped
    ASSERT_FALSE(disp.isSessionProven());

    // The ladder's re-beacon, ~4 s later. The hub answers EVERY beacon, so
    // this one gets its own reply.
    disp.sendWakeBeacon(WAKE_REASON__WAKE_TIMER_CHECKIN);
    pumpUp();
    tick(800);
    ASSERT_GT(radio.hub_to_node_frames().size(), after_first)
        << "the hub must answer the re-beacon too — that IS the retry";

    // This one lands.
    settle();
    EXPECT_TRUE(disp.isSessionProven())
        << "and the answer to the re-beacon is what recovers the session, "
           "before the 12 s REGISTER fallback ever escalates";
}

TEST_F(E2E, TheNodesBusyWindowCountReachesTheHubOnItsAck) {
    // U-2, end to end, with no mirror anywhere in it: the real node fills
    // PhaseReport.rxBusySkips, the real ack carries it, the real hub parses it.
    //
    // Why it needs carrying at all: a window the node never armed is invisible
    // to WMR by construction, because noteMarkArmed() is what opens a mark. So
    // a node whose radio is wedged at every mark reports a FLAWLESS
    // window-mark rate while hearing nothing — the one Mode B failure the KPIs
    // cannot see. LoraInterface had counted it since it was added and nothing
    // carried it off the node, so it was unseeable twice over.
    bringUpSession();
    drainNodeOps();

    // The login path already carries a PhaseReport, so the hub has heard from
    // this node and `valid` is true with a count of 0. That is the honest
    // reading, and my first draft of this test asserted the opposite: `valid`
    // cannot mean "this firmware has the field", because rxBusySkips is a
    // proto3 scalar and absent and 0 are the same bytes. It means a report has
    // arrived, so the sensor publishes NAN only for a node that has said
    // nothing at all.
    EXPECT_TRUE(rol.node_rx_busy_skips().valid)
        << "the login's own PhaseReport is a report";
    EXPECT_EQ(rol.node_rx_busy_skips().count, 0u) << "and a clean radio so far";

    lif.setRxBusySkipsForTest(7);

    rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                             COV_OPERATION__CMD_OPEN, 0.0f);
    settle();
    ASSERT_FALSE(rol.awaitingAck()) << "precondition: the ack did arrive";

    const auto skips = rol.node_rx_busy_skips();
    EXPECT_TRUE(skips.valid);
    EXPECT_EQ(skips.count, 7u) << "the count the node holds, as the hub sees it";

    // And it follows the node rather than latching, because the number is
    // cumulative and what an operator watches is whether it GROWS.
    lif.setRxBusySkipsForTest(9);
    rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                             COV_OPERATION__CMD_CLOSE, 0.0f);
    settle();
    EXPECT_EQ(rol.node_rx_busy_skips().count, 9u);
}

// ---------------------------------------------------------------------------
// Review "ota-hang" (node 1, 2026-10-31), end to end with the real node: the node
// soft-resets (F-5 resume: tx + 64, rx + 16 marked seen), its boot beacons are
// lost in another node's burst, and its next frame is a battery report. Before
// the fix the hub kept its downlink FCNT inside the node's restored margin and
// the node silently dropped every downlink.
namespace {
struct Rebooted {
    E2E &f;
    CmdDispatcherTestPeer node;
    size_t delivered;
    explicit Rebooted(E2E &fx)
        : f(fx), node{&fx.mot, &fx.sys, &fx.lif, fx.motorMux, fx.buttonMux},
          delivered(fx.radio.hub_to_node_frames().size()) {
        node.loadPersistentState();
    }
    // Build and hand the node's queued uplinks to the hub; `drop` of them first are lost.
    int up(int drop = 0) {
        while (node.runOneTxCommand()) { }
        int sent = 0;
        for (auto &frame : f.lif.drain_tx_queue()) {
            if (drop > 0) { --drop; continue; }
            f.rol.set_response(frame.data(), frame.size());
            ++sent;
        }
        return sent;
    }
    int down() {
        const auto &fr = f.radio.hub_to_node_frames();
        int n = 0;
        for (; delivered < fr.size(); ++delivered) {
            const auto &bytes = fr[delivered].bytes;
            const int64_t t0 = (f.tracker.last_earliest_us > 0)
                ? f.tracker.last_earliest_us + (int64_t) loratiming::kDownlinkPreambleToT0Us
                : esp_timer_get_time();
            const int64_t rxdone = t0 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) bytes.size());
            node.onReceiveNew(const_cast<uint8_t *>(bytes.data()), (int) bytes.size(), rxdone);
            ++n;
        }
        return n;
    }
    void settle() {
        for (int i = 0; i < 8; ++i)
            if (down() == 0 && up() == 0) return;
    }
};
}  // namespace

TEST_F(E2E, ANodeThatRestoredItsCountersWithoutABeaconStillHearsTheHub) {
    tick(100'000);
    bringUpSession();
    rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_OPEN, 0.0f);
    settle();
    ASSERT_FALSE(rol.awaitingAck()) << "precondition: a working session";
    drainNodeOps();
    disp.savePersistentState();   // what the node holds when it restarts
    tick(30'000);

    Rebooted r(*this);
    r.node.sendWakeBeacon(WAKE_REASON__WAKE_MODE_CHANGED);
    r.node.sendWakeBeacon(WAKE_REASON__WAKE_BOOT);
    ASSERT_EQ(r.up(/*drop=*/2), 0) << "both boot beacons lost (the hub was bursting)";
    r.node.sendBatteryVoltage();
    ASSERT_EQ(r.up(), 1) << "the battery report reaches the hub";

    rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_CLOSE, 0.0f);
    r.settle();
    blinds_syscmd_base_t c;
    bool closed = false;
    while (xQueueReceive(r.node.rxCmdQueueNew, &c, 0) == pdTRUE)
        closed |= (c == BlindsOpCmd::SYSCMD_CLOSE);
    EXPECT_TRUE(closed) << "the node must accept the hub's next downlink";
    EXPECT_FALSE(rol.awaitingAck()) << "and its ack must close the command";
}

TEST_F(E2E, ABootBeaconAfterTheJumpDoesNotAdvanceTheCounterTwice) {
    tick(100'000);
    bringUpSession();
    settle();
    disp.savePersistentState();
    tick(30'000);

    Rebooted r(*this);
    const uint32_t tx0 = rol.sequencer().txId();
    r.node.sendWakeBeacon(WAKE_REASON__WAKE_BOOT);   // this one is heard
    ASSERT_EQ(r.up(), 1);
    EXPECT_EQ(rol.sequencer().txId(), tx0 + 16)
        << "one advance for one boot: the FCNT jump and the reset beacon are the same event";
}

TEST_F(E2E, LostUplinksAloneDoNotAdvanceTheDownlinkCounter) {
    tick(100'000);
    bringUpSession();
    settle();
    const uint32_t tx0 = rol.sequencer().txId();
    for (int i = 0; i < 10; ++i) disp.sendBatteryVoltage();
    drop_uplinks_ = 9;
    pumpUp();
    EXPECT_EQ(rol.sequencer().txId(), tx0) << "a gap of 10 is lost frames, not a reboot";
}

TEST_F(E2E, AReflashedHubAndAProvisionedNodeConvergeOnASession) {
    // THE FIXTURE GAP THIS FILE HAD, and it is the reason the register/login
    // deadlock reached the bench (fixed in lora_client.cpp's send_login; the
    // flag-level statement is Seam.AProvisionedNodeAndAFreshlyBootedHubMustNot
    // LoopRegisterAgainstLogin).
    //
    // SetUp() asserts "a provisioned, registered node: the state a fleet is in
    // for all but the first minute of its life" and sets BOTH registered_ and
    // config_synced_ true. The first is fair. The second quietly assumes away
    // a steady-state case: config_synced_ is cleared on every HUB boot, so a
    // provisioned fleet node talking to a hub that has just rebooted or been
    // reflashed runs with config_synced_ == false. That is not bootstrap, and
    // the bootstrap tests do not cover it either — they register an
    // UNPROVISIONED node (needs_config = true), which takes the inline
    // plaintext-push branch and sets config_synced_ immediately.
    //
    // So the one combination nothing exercised was: provisioned node, unsynced
    // hub. Every deployed hub reflash produces it.
    //
    // What this asserts is CONVERGENCE, which is the property settle() cannot
    // assert for itself: it is bounded at 8 rounds and returns quietly when
    // nothing has settled, so a loop that never converges looks exactly like a
    // link that went idle.
    rol.config_synced_ = false;

    // The node registers, as it does after any reset. Give the hub the MAC the
    // node actually reports, or the register is ignored and the test passes or
    // fails for a reason unrelated to the loop.
    disp.sendRegister();
    while (disp.runOneTxCommand()) {}
    auto first = lif.drain_tx_queue();
    ASSERT_FALSE(first.empty());
    {
        uint64_t mac = 0;
        ASSERT_TRUE(proto_sim::wire::registerMac(first.back(), &mac));
        rol.set_address(mac);
    }
    rol.set_response(first.back().data(), first.back().size());

    // Now let both ends talk. Counting REGISTERs rather than rounds, because
    // the failure is not slowness — it is that each side keeps answering the
    // other forever, one REGISTER per cycle.
    int registers = 0;
    for (int round = 0; round < 12; ++round) {
        pumpDown();
        while (disp.runOneTxCommand()) {}
        for (auto &frame : lif.drain_tx_queue()) {
            if (proto_sim::wire::registerMac(frame))
                ++registers;
            rol.set_response(frame.data(), frame.size());
        }
        if (rol.config_synced_) break;
        // A confirmed session is finishing its ACKED config push (review
        // rollout-3 D1): let it, rather than restart the session under it.
        if (!rol.session_confirmed())
            rol.send_login();
    }

    EXPECT_LE(registers, 1)
        << "the node re-registered " << registers << " times. More than one is "
           "the deadlock: the hub deferred a provisioned node's config push, "
           "then asked it to re-register, which the node answers WITHOUT "
           "acking the login — so the session that the deferred push waits for "
           "can never confirm, and both ends do this forever";

    EXPECT_TRUE(rol.config_synced_)
        << "a hub that has pushed nothing this boot must end up synced; while "
           "config_synced_ stays false the node is asked to re-register on "
           "every single login";
}

// ---------------------------------------------------------------------------
// CAD probe test (node docs/cad-probe-test-plan.md): the hub asks for it at a TX power, the node
// probes every second mark, and the hub prints the node's counts without touching the link summary.
TEST_F(E2E, ACadProbeRunProbesEverySecondMarkAndItsReportBecomesATable) {
    bringUpSession();
    rol.enable_timed_mode(true);
    tick(2000);
    settle();
    ASSERT_TRUE(disp.gridState().active);

    rol.start_cad_probe(/*duration_s=*/300, /*tx_dbm=*/0);
    EXPECT_EQ(tracker.tx_override, 0);
    settle();
    ASSERT_TRUE(disp.modeTestActive());

    BenchDiagSink *const diag = static_cast<RadioMacPort &>(disp).benchDiag();
    EXPECT_FALSE(diag->cadProbeThisRound()) << "the first mark is received";
    EXPECT_TRUE(diag->cadProbeThisRound()) << "the second is probed";
    diag->noteCadProbe(1, 1, true, -70);
    diag->noteCadProbe(3, 0, false, -104);

    rol.stop_mode_test();
    settle();
    EXPECT_EQ(tracker.tx_override, -1) << "the configured power is back";
    const std::string &table = rol.cad_probe_table();
    EXPECT_NE(table.find("hub 0 dBm | payload early n 1 | CAD 1 (100%) | RSSI 1 (100%) | both 1"), std::string::npos) << table;
    EXPECT_NE(table.find("silence       n 1 | CAD 0 (0%)"), std::string::npos) << table;
    EXPECT_NE(table.find("hub 0 dBm | received: detected "), std::string::npos) << table;
    EXPECT_FALSE(rol.mode_test_summary().valid) << "a probe run is not a link measurement";

    // An ordinary test afterwards is an ordinary test.
    rol.start_mode_test(300, 1500, 2, 1, true, false, false, true);
    settle();
    ASSERT_TRUE(disp.modeTestActive());
    EXPECT_FALSE(diag->cadProbeThisRound());
    EXPECT_FALSE(diag->cadProbeThisRound());
    rol.stop_mode_test();
    settle();
    EXPECT_TRUE(rol.mode_test_summary().valid);

    // A block on a chosen pin: the pin is set for it, named in its table, and given back.
    rol.start_cad_probe(300, 8, /*pa=*/1);
    EXPECT_EQ(tracker.tx_override, 8);
    EXPECT_EQ(tracker.tx_override_boost, 1);
    settle();
    ASSERT_TRUE(disp.modeTestActive());
    diag->noteCadProbe(1, 1, true, -70);
    rol.stop_mode_test();
    settle();
    EXPECT_EQ(tracker.tx_override, -1);
    EXPECT_NE(rol.cad_probe_table().find("hub 8 dBm PA_BOOST | payload early n 1"), std::string::npos)
        << rol.cad_probe_table();
}

// ---------------------------------------------------------------------------
TEST_F(E2E, ARefusedArmReachesTheHubAsARefusal) {
    // MEASURED 2026-09-13: three Mode B presses on the bench were refused by
    // the node for "no adopted grid" — and the hub showed nothing at all. The
    // node logged REFUSED and returned, so `arm refusal`, the number the bench
    // procedure says to read FIRST, kept the previous run's 0, and a run that
    // never happened looked like a run whose report was lost. Visible only on
    // the serial console.
    bringUpSession();
    ASSERT_FALSE(disp.gridState().active)
        << "no Timed Mode, so no grid: Mode B must be refused";

    rol.start_mode_test(/*duration_s=*/300, /*grid_ms=*/1500, /*mode=*/2,
                        /*copies=*/1, /*keep_power_profile=*/true,
                        /*enable_counter=*/false, /*enable_crypto=*/false,
                        /*mac_echo=*/true);
    settle();
    rol.stop_mode_test();

    const auto &s = rol.mode_test_summary();
    ASSERT_TRUE(s.valid)
        << "a refused arm must still produce a report the hub receives — "
           "otherwise a refusal is indistinguishable from a lost report";
    EXPECT_EQ(s.arm_refusal, (uint32_t) modetest::ArmRefusal::NoGrid)
        << "and it must carry the node's actual reason";
    EXPECT_EQ(s.mode, 0u)
        << "mode 0: nothing ran. Reporting the previous run's mode alongside a "
           "refusal is the misreading 'read mode actually run first' prevents";
    EXPECT_EQ(s.windows_armed, 0u);
    EXPECT_EQ(s.elapsed_s, 0u);
}

// ---------------------------------------------------------------------------
TEST_F(E2E, ANodeThatLogsInWhileTimedModeIsOnGetsTheGrid) {
    // D1. MEASURED 2026-09-13: a node that rebooted lost its grid and never
    // got it back, because GridSync was sent only when the Timed Mode switch
    // was flipped. It heard every GridBeacon and dropped each one — a beacon
    // only re-anchors a grid the node already holds.
    //
    // Timed Mode was switched on while this node was not listening, and the
    // GridSync that toggle sent is LOST — the bench case exactly: node 2
    // rebooted long after the switch was flipped, so it never heard that frame
    // at all. The grid is running, the node is not on it, and the only way back
    // is the session it is about to establish.
    //
    // Losing the frame matters to what this test can see. Delivered, a
    // pre-session GridSync IS adopted — but it went out before any session key
    // existed, so it carries no fleet key, and a first draft that did not drop
    // it passed its grid assertion without the fix and caught only the key.
    rol.enable_timed_mode(true);
    ASSERT_FALSE(radio.hub_to_node_frames().empty());
    drop_downlink_.push_back(radio.hub_to_node_frames().size() - 1);
    settle();
    ASSERT_FALSE(disp.gridState().active)
        << "precondition: the node must not have the grid before its session";

    bringUpSession();
    tick(2000);          // past the deferred GridSync
    settle();

    EXPECT_TRUE(disp.gridState().active)
        << "a node that logs in while Timed Mode is on must adopt the grid from "
           "that session. Without it, a rebooted node stays refused for Mode B "
           "until someone toggles the switch";
    EXPECT_TRUE(disp.hasNetKey())
        << "and the fleet key, which only an encrypted GridSync carries";
}

// ---------------------------------------------------------------------------
// Two real nodes on one hub: the nightly SLEEP (2026-11-01 23:00). Node 1 was
// deaf (a lost reset beacon, review-ota-hang), so its SLEEP went unanswered and
// the hub burst its retry -- and node 2's ack of ITS SLEEP, sent in that burst,
// was lost: the hub cannot receive while it transmits. Both were recorded as
// "SLEEP UNCONFIRMED". The hub now sends the next node's SLEEP only after the
// previous one is acked or has definitively failed.
//
// This shim harness has no air time (a hub send is instantaneous), so it cannot
// lose an ack to a burst by itself; what it can check is the ORDER that makes
// the collision impossible, and that the healthy node's sleep is recorded.
// ---------------------------------------------------------------------------
namespace {

constexpr uint64_t kMac1 = 0x0011223317ULL;

struct SleepProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::ctl;
};
const SleepProbe &SP(const LORAClient &r) { return static_cast<const SleepProbe &>(r); }

struct TwoNodes : public ::testing::Test {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    LORATracker   tracker;
    LORAClient    rol_1;
    LORAClient    rol_2;
    RealTimeClock ha_time;

    MotorCtrl     mot1, mot2;
    SystemCtrl    sys1, sys2;
    LoraInterface lif1, lif2;
    portMUX_TYPE  mm1{}, bm1{}, mm2{}, bm2{};
    CmdDispatcherTestPeer node1{&mot1, &sys1, &lif1, mm1, bm1};
    CmdDispatcherTestPeer node2{&mot2, &sys2, &lif2, mm2, bm2};

    size_t delivered{0};
    bool   node1_deaf{false};

    void SetUp() override {
        ASSERT_EQ(psa_crypto_init(), PSA_SUCCESS);
        esphome::lora_tracker::LORAListener::reset_onboarding_gate_for_test();
        esphome::lora_tracker::LORAListener::reset_sleep_gate_for_test();
        esphome::shim_hooks::set_active_clock(&clock);
        esphome::shim_hooks::reset_nvs();
        esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
        proto_sim_timer_reset();
        proto_sim_timer_set_now_us(1'000'000);
        ha_time.set_now(1787000000, /*valid=*/true);
        struct { LORAClient *r; const char *name; uint8_t addr; uint64_t mac; } hubs[] = {
            {&rol_1, "rol_1", 17, kMac1}, {&rol_2, "rol_2", kAddr, kMac}};
        for (auto &h : hubs) {
            h.r->set_name(h.name);
            h.r->set_short_address(h.addr);
            h.r->set_subnet_address(kSubnet);
            h.r->set_sleep_duration(21600);
            h.r->set_address(h.mac);
            h.r->set_time(&ha_time);
            tracker.register_client(h.r);
            h.r->registered_    = true;
            h.r->config_synced_ = true;
        }
        sys1.setAddress(17, kSubnet);
        sys2.setAddress(kAddr, kSubnet);
    }
    void TearDown() override {
        esphome::lora_tracker::LORAListener::reset_onboarding_gate_for_test();
        esphome::lora_tracker::LORAListener::reset_sleep_gate_for_test();
        esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
        esphome::shim_hooks::set_active_clock(nullptr);
    }

    static void deliver(CmdDispatcherTestPeer &n, const std::vector<uint8_t> &bytes) {
        const int64_t rxdone = esp_timer_get_time() +
                               (int64_t) loratiming::t0ToRxDoneUs((uint32_t) bytes.size());
        n.onReceiveNew(const_cast<uint8_t *>(bytes.data()), (int) bytes.size(), rxdone);
    }
    int pump() {
        int moved = 0;
        const auto f = radio.hub_to_node_frames();
        for (; delivered < f.size(); ++delivered, ++moved) {
            if (!node1_deaf) deliver(node1, f[delivered].bytes);
            deliver(node2, f[delivered].bytes);
        }
        struct { CmdDispatcherTestPeer *n; LoraInterface *l; LORAClient *r; } ends[] = {
            {&node1, &lif1, &rol_1}, {&node2, &lif2, &rol_2}};
        for (auto &e : ends) {
            while (e.n->runOneTxCommand()) { }
            for (auto &frame : e.l->drain_tx_queue()) {
                e.r->set_response(frame.data(), frame.size());
                ++moved;
            }
        }
        return moved;
    }
    void settle() { for (int i = 0; i < 8 && pump() > 0; ++i) { } }
    void tick(uint32_t ms) {
        proto_sim_timer_set_now_us(esp_timer_get_time() + (int64_t) ms * 1000);
        clock.tick(ms);
    }
};

}  // namespace

TEST_F(TwoNodes, ADeafNodeDoesNotCostAHealthyNodeItsSleepAck) {
    tick(100'000);
    rol_1.send_login();
    rol_2.send_login();
    for (int i = 0; i < 20; ++i) { settle(); tick(1000); }
    ASSERT_TRUE(rol_1.session_confirmed() && rol_2.session_confirmed()) << "precondition";

    node1_deaf = true;   // node 1 drops every downlink from here on
    rol_1.enterSleep();
    rol_2.enterSleep();   // the 23:00 automation asks both at once

    // Until node 1's SLEEP is settled (it never will be acked), node 2's SLEEP
    // must not be on the air at all: its ack would be due while the hub bursts
    // node 1's retries.
    bool node1_settled = false;
    size_t node2_first_frame = SIZE_MAX, node1_settled_at = SIZE_MAX;
    for (int i = 0; i < 120 && !(node1_settled && rol_2.last_sleep_epoch_ != 0); ++i) {
        const size_t n_before = radio.hub_to_node_frames().size();
        settle();
        if (node2_first_frame == SIZE_MAX && SP(rol_2).ctl().first_fcnt != 0 &&
            rol_2.ctl_cmd().sysop == CLIENT_OPERATION__CMD_SLEEP)
            node2_first_frame = n_before;
        if (!node1_settled && rol_1.ctl_cmd().sleep_unconfirmed) {
            node1_settled = true;
            node1_settled_at = radio.hub_to_node_frames().size();
        }
        tick(1000);
    }
    ASSERT_TRUE(node1_settled) << "the deaf node's SLEEP must end UNCONFIRMED";
    ASSERT_NE(node2_first_frame, SIZE_MAX) << "node 2's SLEEP must eventually go out";
    EXPECT_GE(node2_first_frame, node1_settled_at)
        << "node 2's SLEEP must wait until node 1's has definitively failed";
    EXPECT_NE(rol_2.last_sleep_epoch_, 0u) << "the healthy node's ack must be heard and its sleep recorded";
    EXPECT_FALSE(rol_2.ctl_cmd().sleep_unconfirmed);
}

TEST_F(TwoNodes, AnAckedSleepLetsTheNextNodeGoAtOnce) {
    tick(100'000);
    rol_1.send_login();
    rol_2.send_login();
    for (int i = 0; i < 20; ++i) { settle(); tick(1000); }
    ASSERT_TRUE(rol_1.session_confirmed() && rol_2.session_confirmed()) << "precondition";

    rol_1.enterSleep();
    rol_2.enterSleep();
    EXPECT_TRUE(SP(rol_1).ctl().awaiting_ack);
    EXPECT_FALSE(SP(rol_2).ctl().awaiting_ack) << "the second node waits its turn";
    settle();
    ASSERT_NE(rol_1.last_sleep_epoch_, 0u) << "node 1 acked";
    tick(1000);   // the next poll of the sleep gate
    settle();
    EXPECT_NE(rol_2.last_sleep_epoch_, 0u) << "and node 2 followed within a poll";
}

TEST_F(TwoNodes, ASleepThatCannotGoOutYetDoesNotHoldTheOthersBack) {
    tick(100'000);
    rol_1.send_login();
    rol_2.send_login();
    for (int i = 0; i < 20; ++i) { settle(); tick(1000); }
    ASSERT_TRUE(rol_1.session_confirmed() && rol_2.session_confirmed()) << "precondition";

    rol_1.login_state_for_test().relogin_pending = true;   // node 1's session is being rebuilt
    rol_1.enterSleep();
    ASSERT_FALSE(SP(rol_1).ctl().awaiting_ack) << "precondition: node 1's SLEEP is deferred, not sent";
    rol_2.enterSleep();
    EXPECT_TRUE(SP(rol_2).ctl().awaiting_ack) << "node 2 need not wait for a SLEEP that is not on the air";
}

// ---------------------------------------------------------------------------
// Review rollout-3 D1: the encrypted ClientConfig/CoverConfig push is ACKED
// (Config setup channel, placed, retried); the hub records the node as in sync
// only on the acks, and a push that is never acked does not cost the session.
// ---------------------------------------------------------------------------
namespace {
// The node applies (and so acks) a ClientConfig only when it names ITS MAC.
struct NodeMacIs {
    explicit NodeMacIs(uint64_t m) {
        uint8_t mac[6];
        for (int i = 0; i < 6; ++i) mac[i] = (uint8_t) (m >> (40 - 8 * i));
        proto_sim_set_factory_mac(mac);
    }
    ~NodeMacIs() {
        const uint8_t def[6] = {0xE0, 0x8C, 0xFE, 0x5F, 0x9E, 0xC4};
        proto_sim_set_factory_mac(def);
    }
};
}  // namespace

TEST_F(E2E, AConfigPushIsSyncedOnlyWhenTheNodeAcknowledgesIt) {
    NodeMacIs same_node(kMac);
    rol.config_synced_ = false;           // a provisioned node, config changed in the hub
    rol.config_push_pending_ = true;      // what its REGISTER leaves for the session
    rol.pending_register_notice_ = true;
    bringUpSession();
    EXPECT_TRUE(rol.config_synced_) << "the node acked the encrypted ClientConfig";
    EXPECT_TRUE(rol.config_hash_acked_);
    EXPECT_FALSE(rol.config_push_pending_);
}

TEST_F(E2E, AConfigPushNeverAcknowledgedLeavesTheNodeUnsyncedButTheSessionAlone) {
    NodeMacIs same_node(kMac);
    rol.config_synced_ = false;
    rol.config_push_pending_ = true;
    rol.pending_register_notice_ = true;
    // The LOGIN goes through (and the node's session-opening reply); every
    // later downlink -- the config push and its retries among them -- is lost.
    const size_t first = radio.hub_to_node_frames().size();
    for (size_t i = 1; i < 128; ++i) drop_downlink_.push_back(first + i);
    rol.send_login();
    settle();
    ASSERT_TRUE(rol.session_confirmed()) << "precondition";
    for (int i = 0; i < 60; ++i) { settle(); tick(1000); }
    EXPECT_FALSE(rol.config_hash_acked_)
        << "never acked: the acknowledged hash does not move, so the next hub boot pushes again";
    EXPECT_TRUE(rol.session_confirmed()) << "a lost config push does not tear the session down";
    EXPECT_FALSE(rol.commandFailed());
}

// ---------------------------------------------------------------------------
// Session forensics, end to end: the node's own account of its REGISTER / LOGIN
// path (node SessionForensics.h) travels in the beacon it sends after the LOGIN
// and reaches the hub's listener (NodeWakeBeacon.sess*, hub SessionDiag.h).
// Real code on both sides and the real protobuf between them.
// ---------------------------------------------------------------------------

TEST_F(E2E, TheNodesOwnAccountOfARegisterAndItsLoginReachesTheHubInTheBeacon) {
    sessionforensics::tracker().reset();
    const uint8_t mac[6] = {0x00, 0x00, 0x11, 0x22, 0x33, 0x44};   // kMac
    proto_sim_set_factory_mac(mac);
    ASSERT_TRUE(rol.node_session_report().empty());

    // The node registers (as after a boot with no usable session)...
    disp.sendRegister();
    ASSERT_GT(pumpUp(), 0) << "the REGISTER must reach the hub";
    EXPECT_EQ(sessionforensics::tracker().report().registers_sent, 1u);

    // ...the hub answers with its LOGIN a few seconds later...
    proto_sim_timer_set_now_us(esp_timer_get_time() + 4'200'000);
    clock.tick(4200);
    settle();

    // ...and the node, with a session again, sends its beacon.
    uint32_t nonce = 0;
    ASSERT_TRUE(disp.getSessionIdForTest(kHub, nonce)) << "the node accepted the LOGIN";
    ASSERT_TRUE(rol.login_acked()) << "and the hub saw it answer";

    const sessiondiag::NodeReport &r = rol.node_session_report();
    EXPECT_EQ(r.registers_sent, 1u) << "the node's count, read by the hub from the beacon";
    EXPECT_GE(r.login_wait_ms, 4200u) << "REGISTER -> accepted LOGIN, on the node's clock";
    EXPECT_LT(r.login_wait_ms, 10'000u);
    EXPECT_GE(r.login_copy, 1u) << "a LOGIN was accepted";
    EXPECT_EQ(r.regseq_save_fails, 0u);
}

TEST_F(E2E, APlainLoginWithoutARegisterReportsNoWait) {
    sessionforensics::tracker().reset();
    bringUpSession();
    ASSERT_TRUE(rol.login_acked());
    const sessiondiag::NodeReport &r = rol.node_session_report();
    EXPECT_EQ(r.registers_sent, 0u);
    EXPECT_EQ(r.login_wait_ms, 0u) << "no REGISTER: nothing to time";
    EXPECT_GE(r.login_copy, 1u) << "but the LOGIN it accepted is reported";
}
