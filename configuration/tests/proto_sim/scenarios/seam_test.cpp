// ---------------------------------------------------------------------------
// THE SEAM — the real hub and the real node in one process.
//
// Nothing linked both before this file. real_lora_client_test drives the real
// LORAListener; real_cmd_dispatcher_test drives the real CmdDispatcher; the
// end-to-end scenarios drive hand-written mirrors (sim/hub_model.cpp,
// sim/node_model.cpp) that agree with each other by construction. So every
// question of the form "does the frame the hub actually sends arrive where the
// node is actually listening" had no home, and three separate defects lived
// there at once — a 3136 us placement error, a single copy aimed at a window
// that was never opened, and an anchor solved from a frame that did not occupy
// the slot it declared.
//
// Each of those was guarded by a passing test that restated ONE side's own
// arithmetic. `EXPECT_EQ(last_earliest_us, t0 + kRx1DelayUs)` is the expression
// send_into_rx1_() evaluates, so it agreed with the code while the frame landed
// 3136 us late at the node. A test can only catch that by asking the OTHER side
// where it is listening.
//
// The join between them is sim/air_channel.h, whose catch predicate is stated
// physically — a frame is caught if it starts after the window opens and
// completes detection before it closes — rather than as a restatement of the
// guard band. That is what makes the guard band checkable here instead of
// assumed.
// ---------------------------------------------------------------------------

#include "esphome/components/lora_client/lora_client.h"
#include "esphome/components/lora_tracker/lora_tracker.h"
#include "esphome/components/homeassistant/time/homeassistant_time.h"
#include "esphome/components/lora_client/GroupHubHost.h"

#include "CmdDispatcher.h"
#include "CmdDispatcherTestPeer.h"   // review N19: private members via the peer
#include "MotorCtrl.h"
#include "SystemCtrl.h"
#include "LoraInterface.h"

#include "blinds.pb-c.h"
#include "TimedGrid.h"
#include "MacWire.h"
#include "LoraTiming.h"
#include "ClassAWindows.h"
#include "GridState.h"
#include "PendingData.h"

#include "sim/crypto.h"
#include "sim/wire_view.h"
#include "sim/sim_clock.h"
#include "sim/sim_radio.h"
#include "sim/air_channel.h"

#include <psa/crypto.h>
#include <gtest/gtest.h>

using esphome::lora_tracker::LORATracker;
using esphome::lora_tracker::LORAClient;
using esphome::time::RealTimeClock;

// The node's esp_timer.h is included first (its shims come BEFORE on the
// include path) and does not declare the hub's two setters. Same symbols, same
// implementation — the seam target links the hub's esp_timer stub for both
// halves; see PROTO_SIM_EXTERNAL_ESP_TIMER in shims_node/esp_idf_stubs.c.
extern "C" void proto_sim_timer_set_now_us(int64_t us);

namespace {

constexpr uint8_t  kAddr   = 18;
constexpr uint8_t  kSubnet = 2;
constexpr uint64_t kMac    = 0x0011223344ULL;

// Both halves, one clock, one air.
struct Seam : public ::testing::Test {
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

    void SetUp() override {
        ASSERT_EQ(psa_crypto_init(), PSA_SUCCESS);
        esphome::shim_hooks::set_active_clock(&clock);
        esphome::shim_hooks::reset_nvs();
        esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
        proto_sim_timer_reset();

        rol.set_name("rol");
        rol.set_short_address(kAddr);
        rol.set_subnet_address(kSubnet);
        rol.set_sleep_duration(21600);
        rol.set_address(kMac);
        ha_time.set_now(1787000000, /*valid=*/true);
        rol.set_time(&ha_time);
        tracker.register_client(&rol);
        rol.registered_ = true;

        // The node answers to the address the hub is addressing.
        sys.setAddress(kAddr, kSubnet);
    }

    void TearDown() override {
        esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
        esphome::shim_hooks::set_active_clock(nullptr);
    }

    // The most recent hub->node frame the tracker emitted.
    std::vector<uint8_t> lastDownlink() const {
        const auto &f = radio.hub_to_node_frames();
        return f.empty() ? std::vector<uint8_t>{} : f.back().bytes;
    }

    // A real session (node N10, d3eb776: a node without one refuses a
    // plaintext cover op): the hub's LOGIN to the node, the node's
    // session-opening uplink back to the hub, as e2e_test's settle() does.
    void bringUpSession() {
        rol.config_synced_ = true;   // a bare LOGIN, not a re-register request
        const size_t from = radio.hub_to_node_frames().size();
        rol.send_login();
        const auto &f = radio.hub_to_node_frames();
        for (size_t i = from; i < f.size(); ++i)
            disp.onReceiveNew(const_cast<uint8_t *>(f[i].bytes.data()), (int) f[i].bytes.size(),
                              esp_timer_get_time());
        while (disp.runOneTxCommand()) {}
        for (auto &frame : lif.drain_tx_queue())
            rol.set_response(frame.data(), frame.size());
        ASSERT_TRUE(rol.session_confirmed()) << "bringUpSession: no session";
    }

    // Deliver a frame to the node as the radio would: the node is handed
    // RxDone, and recovers T0 itself. Handing it a T0 directly would skip the
    // one conversion most likely to be wrong.
    void deliverAtT0(const std::vector<uint8_t> &bytes, int64_t t0_us) {
        const int64_t rxdone =
            t0_us + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) bytes.size());
        disp.onReceiveNew(const_cast<uint8_t *>(bytes.data()),
                          (int) bytes.size(), rxdone);
    }
};

}  // namespace

// ---------------------------------------------------------------------------
TEST_F(Seam, AGridAlignedDownlinkArrivesInsideTheNodesWindow) {
    // The end-to-end statement B1a/B3 are actually for, and the one no test
    // could make: the hub places a frame on the grid, the node arms a window
    // from the grid it was given, and the frame is CAUGHT.
    //
    // Both halves are production arithmetic. The hub's mark comes from
    // nextClearT0ForSlotUs and its fire instant from fireInstantUs; the node's
    // window comes from nextArmInstantUs off the anchor it solved from a real
    // GridSync frame. Nothing here recomputes either side's expression.
    proto_sim_timer_set_now_us(1'000'000);
    bringUpSession();
    tracker.startGrid();
    rol.enable_timed_mode(true);
    ASSERT_TRUE(tracker.gridStarted());

    // The GridSync the hub really packed, delivered where the hub really put
    // it. Nothing here chooses the instant: send_grid_sync declares
    // txround = 0, txslot = grid_slot_, and the frame must OCCUPY that slot for
    // the declaration to be true.
    const auto gridsync = lastDownlink();
    ASSERT_FALSE(gridsync.empty()) << "enable_timed_mode must publish a GridSync";

    const int64_t gs_fire = tracker.last_earliest_us;
    ASSERT_GT(gs_fire, 0)
        << "the GridSync must be PLACED. Sent bare, it leaves whenever the "
           "queue drains and declares a slot it does not occupy";
    const int64_t gs_t0 = gs_fire + (int64_t) loratiming::kDownlinkPreambleToT0Us;
    EXPECT_EQ(tracker.nextT0ForSlotUs(rol.grid_slot(), gs_t0 - 1), gs_t0)
        << "copy 0 of the GridSync must land ON this node's mark, since that is "
           "what the frame claims and what the node will anchor to";
    EXPECT_NE(tracker.last_copies, 1)
        << "and it must still be a burst: a node being told about the grid is "
           "by definition not yet on it, so it is sweeping a free-running "
           "window and would miss a single copy most of the time";

    deliverAtT0(gridsync, gs_t0);
    // Adoption, not promotion. timedRxActive() additionally requires a
    // trustworthy phase built from a long baseline of addressed frames — that
    // is the policy question of whether the node should USE the grid. What is
    // under test here is the geometry: given a node that HAS the grid, does the
    // hub's frame land where the node's arm arithmetic points?
    ASSERT_TRUE(disp.gridState().active)
        << "the node must have adopted the grid from the hub's own frame";

    // Now a real addressed downlink, placed by the hub's real path. A cover
    // operation rather than raw bytes: the node commits a phase sample only for
    // a frame that parses and is addressed to it, and that sample is the
    // measuring instrument below.
    proto_sim_timer_set_now_us(gs_t0 + 1000);
    const size_t before = radio.hub_to_node_frames().size();
    rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                             COV_OPERATION__CMD_OPEN, 0.0f);
    ASSERT_GT(radio.hub_to_node_frames().size(), before)
        << "the hub must have emitted the command";

    const int64_t fire = tracker.last_earliest_us;
    ASSERT_GT(fire, 0) << "the downlink must have been placed, not sent bare";

    // What the node will see. earliest_us is the instant lora_tx() is called —
    // the first chirp — so the reference T0 the node recovers is
    // kPreambleToT0Us later. This is the one conversion the hub-side tests
    // could not check, because they asserted the hub's own expression.
    const auto     frame = lastDownlink();
    const int64_t  seen_t0 = fire + (int64_t) loratiming::kDownlinkPreambleToT0Us;

    // (1) The geometric statement: is it caught at all?
    const proto_sim::Transmission tx{
        seen_t0, (uint32_t) frame.size(), /*tx_id=*/1, /*seq=*/0};
    const int64_t arm = disp.nextArmInstantUs(seen_t0 - 1'000'000);
    ASSERT_GT(arm, 0) << "a node on a grid must have a window to arm";
    const proto_sim::RxWindow win{arm, timedgrid::kWindowUs};
    EXPECT_TRUE(proto_sim::caught(win, tx, timedgrid::kDetectUs))
        << "hub fired at " << fire << " (T0 " << seen_t0 << "), node window ["
        << win.open_us << ", " << win.close_us() << ")";

    // (2) The tight statement, and the one that matters. "Caught" has 14 ms of
    // slack on each side, so a systematic error of a few milliseconds passes it
    // while quietly eating the guard band — a 3136 us placement bug did exactly
    // that and survived review. The node's OWN phase machinery is the right
    // instrument: deliver the frame and read back what the node measured
    // against the mark it was expecting. This is phaseErrUs, the number the
    // field gate gives as +/-2 ms.
    const uint32_t n_before = disp.phaseStats().n;
    deliverAtT0(frame, seen_t0);
    ASSERT_GT(disp.phaseStats().n, n_before)
        << "the node must have committed a phase sample for this frame";

    EXPECT_EQ(disp.phaseStats().last_us, 0)
        << "the hub's placed frame must land ON the node's mark. A non-zero "
           "value here is a SYSTEMATIC offset between the two ends, spent out "
           "of the guard band before the link has done anything";
    EXPECT_EQ(disp.phaseStats().outside_guard, 0u);
}

// ---------------------------------------------------------------------------
TEST_F(Seam, ANodeToldAboutTheGridIsNotToldToStopListening) {
    // Measured 2026-09-14 on node 2: enabling timed mode published a GridSync
    // whose pending mask cleared this node's bit (nothing was queued for it at
    // that instant). The node promoted and then skipped every private window
    // for two beacon intervals (1611 s to ~2067 s) while the hub sent a ModeTest
    // mark every round. The real hub's frame, the real node's decision.
    proto_sim_timer_set_now_us(1'000'000);
    bringUpSession();   // node 7820192: the GridSync is accepted only sealed, in a session
    tracker.startGrid();
    rol.enable_timed_mode(true);
    ASSERT_TRUE(tracker.gridStarted());

    const auto gridsync = lastDownlink();
    ASSERT_FALSE(gridsync.empty());
    const int64_t gs_t0 = tracker.last_earliest_us + (int64_t) loratiming::kDownlinkPreambleToT0Us;
    deliverAtT0(gridsync, gs_t0);
    ASSERT_TRUE(disp.gridState().active);

    for (int r = 1; r <= 3; ++r)
        EXPECT_TRUE(disp.shouldArmNextWindow(gs_t0 + (int64_t) r * (int64_t) timedgrid::kRoundUs))
            << "round +" << r << ": a hub with nothing queued right now cannot promise "
               "silence for a beacon interval, so the node must keep its window";
}

TEST_F(Seam, AnUnplacedGridSyncDisplacesEveryMarkTheNodeWillEverArm) {
    // The mechanism behind the largest open defect in the plan (§11b, "found by
    // review and NOT fixed").
    //
    // send_grid_sync() declares `txround = 0, txslot = grid_slot_` and the node
    // solves its anchor from that declaration plus the T0 it MEASURED — so the
    // declaration is a promise about where the frame will be. Its own comment
    // says as much: "it must describe where the frame will ACTUALLY be
    // transmitted ... Declaring a position the frame does not occupy would
    // anchor every node wrong, so the grid is published only from an aligned
    // client."
    //
    // Nothing enforces that. send_grid_sync calls parent_->send() directly, not
    // send_aligned_, so the frame leaves whenever sendTask reaches it and as a
    // 17-copy burst whose copies are 88000 us apart — a stride that is not a
    // multiple of the 46875 us slot pitch, so the copies walk across slot
    // boundaries and the node adopts from whichever it decodes first.
    //
    // This test does not assert that the bug exists; it states the mechanism,
    // which stays true either way: the node's anchor follows ARRIVAL, so the
    // displacement of the GridSync becomes the standing error on every mark.
    // When send_grid_sync is placed, the displacement is zero and so is the
    // error — the assertions below are written in terms of `skew` for exactly
    // that reason.
    constexpr int64_t skew = 40'000;   // 40 ms of queue delay: well under one
                                       // round, and three times the guard band

    proto_sim_timer_set_now_us(1'000'000);
    bringUpSession();   // node 7820192: the GridSync is accepted only sealed, in a session
    tracker.startGrid();
    rol.enable_timed_mode(true);
    ASSERT_TRUE(tracker.gridStarted());

    const auto gridsync = lastDownlink();
    ASSERT_FALSE(gridsync.empty());
    const int64_t declared_mark =
        tracker.nextT0ForSlotUs(rol.grid_slot(), tracker.gridAnchorUs());

    // The frame arrives `skew` after the mark it claims to occupy.
    deliverAtT0(gridsync, declared_mark + skew);
    ASSERT_TRUE(disp.gridState().active);

    // A downlink the hub places on ITS grid, correctly.
    proto_sim_timer_set_now_us(declared_mark + skew + 1000);
    const size_t before = radio.hub_to_node_frames().size();
    rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                             COV_OPERATION__CMD_OPEN, 0.0f);
    ASSERT_GT(radio.hub_to_node_frames().size(), before);

    const int64_t fire    = tracker.last_earliest_us;
    const int64_t seen_t0 = fire + (int64_t) loratiming::kDownlinkPreambleToT0Us;
    const auto    frame   = lastDownlink();

    // The node measures the hub's correctly-placed frame against its own
    // displaced marks. The displacement is more than half a slot pitch, so the
    // frame is not even accepted as a phase sample (refused since 2026-09-15): the
    // node's anchor follows where the GridSync ARRIVED, and against that anchor a
    // correctly placed frame looks like a frame for some other mark.
    ASSERT_GT(skew, (int64_t) timedgrid::kSlotPitchUs / 2);
    const uint32_t n_before = disp.phaseStats().n;
    deliverAtT0(frame, seen_t0);
    EXPECT_EQ(disp.phaseStats().n, n_before)
        << "publishing the grid from an unplaced frame moves every future mark by "
           "the displacement, and the node cannot even measure it";

    // And the consequence, which is the point: past the guard band the frame is
    // not merely late, it is missed. The node arms a window the hub never
    // transmits into, on every round, while both ends believe they agree.
    ASSERT_GT(skew, (int64_t) timedgrid::kGuardUs);
    const proto_sim::Transmission tx{
        seen_t0, (uint32_t) frame.size(), /*tx_id=*/1, /*seq=*/0};
    const int64_t arm = disp.nextArmInstantUs(seen_t0 - 1'000'000);
    const proto_sim::RxWindow win{arm, timedgrid::kWindowUs};
    EXPECT_FALSE(proto_sim::caught(win, tx, timedgrid::kDetectUs))
        << "a displacement larger than the guard band must miss — if this "
           "starts passing, the guard band and the catch predicate disagree";
    EXPECT_FALSE(phase::phaseTrustworthy(disp.phaseStats(), timedgrid::kGuardUs))
        << "and the node's own promotion criterion must never be satisfied by it";
    EXPECT_FALSE(disp.timedRxActive());
}

// ---------------------------------------------------------------------------
TEST_F(Seam, TheHubsRealBeaconVerifiesOnTheRealNode) {
    // Section 4.4's authenticator, across the seam. Both the hub-side and the
    // node-side tests call framecrypto::buildBeaconMacInput, so neither can
    // catch the two ends disagreeing about the LAYOUT — they agree by
    // construction, which is the same shape of blind spot the placement tests
    // had. What only this test can say is that the tag the hub really put on
    // the air verifies against the key the node really adopted.
    //
    // Three separate things have to line up for that, and each has failed in
    // some form in this system already: the key has to reach the node at all
    // (it rides an ENCRYPTED GridSync, so a plaintext publish carries none),
    // the truncation convention has to match (the hub computes a full CMAC and
    // takes eight bytes; the node verifies with PSA_ALG_TRUNCATED_MAC), and the
    // beacon has to be delivered on a mark the node predicts.
    proto_sim_timer_set_now_us(1'000'000);
    tracker.startGrid();
    ASSERT_NE(tracker.netKeyId(), 0u) << "startGrid must mint a fleet key";

    // A real session, because the key is only carried on an encrypted GridSync
    // and only adopted from an authenticated one. send_login() mints the base
    // nonce and packs the real LoginMsg; the node adopts it from that frame.
    // config_synced_ suppresses the request_register flag. Without it the
    // node answers the challenge with a REGISTER instead of adopting the nonce,
    // which is correct behaviour for an unprovisioned node and not the path
    // under test here.
    rol.config_synced_ = true;
    rol.send_login();
    const auto login = lastDownlink();
    ASSERT_FALSE(login.empty()) << "send_login must have emitted a LoginMsg";
    disp.onReceiveNew(const_cast<uint8_t *>(login.data()), (int) login.size(),
                      esp_timer_get_time());
    uint32_t nonce = 0;
    ASSERT_TRUE(disp.getSessionIdForTest(1, nonce))
        << "the node must hold the hub's base nonce before anything is encrypted";
    // What the hub's own ack path would set once the node answers the challenge.
    // Through the hook, not by writing the flag: while the session is being
    // rebuilt the hub holds its GridSync back rather than publish one it cannot
    // yet encrypt, and confirming the session is what lets it go.
    rol.mark_session_confirmed_for_test();

    // Tier 3: session_confirmed_ alone no longer means the hub can encrypt —
    // it also needs K_enc/K_mac, derived only from the node's real
    // session-opening uplink (handle_encrypted_'s sessionnonce check). Drive
    // that uplink across the seam the same way BothSidesDeriveIdentical...
    // does, or the GridSync below packs with no session keys and the hub
    // drops it on the floor ("No session keys derived yet").
    while (disp.runOneTxCommand()) {}
    auto early_uplinks = lif.drain_tx_queue();
    ASSERT_FALSE(early_uplinks.empty())
        << "handleLogin's sendWakeBeacon() must have transmitted";
    rol.set_response(early_uplinks.front().data(), early_uplinks.front().size());
    ASSERT_EQ(rol.sessionGenerationForTest(), 1u)
        << "the session-opening uplink must have derived the hub's session keys";

    // Now the grid. Encrypted, so it carries the key.
    rol.enable_timed_mode(true);
    const auto gridsync = lastDownlink();
    ASSERT_FALSE(gridsync.empty());
    const int64_t gs_t0 =
        tracker.last_earliest_us + (int64_t) loratiming::kDownlinkPreambleToT0Us;
    deliverAtT0(gridsync, gs_t0);

    ASSERT_TRUE(disp.gridState().active);
    ASSERT_TRUE(disp.hasNetKey())
        << "an ENCRYPTED GridSync is what carries the fleet key; a plaintext "
           "one carries none, and the beacon's MAC would then be decorative";
    EXPECT_EQ(disp.netKeyId(), tracker.netKeyId())
        << "and it must be the key THIS hub minted, not merely some key";

    // The beacon. Built here rather than pulled off the air, because the SHIM
    // tracker has no serviceBeacon -- that path is covered against the real
    // tracker in real_lora_tracker_test, which verifies the FLEET tag of the
    // frame it queues. What only THIS test can add is the other half: a tag
    // produced by the hub-side convention (full CMAC over "BW1" || dir || key
    // id || frame, first eight bytes) checked by the node's real verify, which
    // asks PSA for a TRUNCATED MAC. Those are two different algorithm
    // identifiers over the same key, and nothing else in the suite puts them
    // on opposite sides of one assertion.
    const uint32_t round = 0;
    const uint32_t slot  = disp.gridState().params.beacon_slot;
    const uint32_t mask  = pending::allListening();

    GridBeacon gb = GRID_BEACON__INIT;
    gb.txround          = round;
    gb.txslot           = slot;
    gb.pendingmask      = mask;
    gb.pendingmaskvalid = true;
    gb.netkeyid         = tracker.netKeyId();
    HubMacPdu pdu = HUB_MAC_PDU__INIT;
    pdu.pdu_case   = HUB_MAC_PDU__PDU_GRIDBEACON;
    pdu.gridbeacon = &gb;
    std::vector<uint8_t> body(hub_mac_pdu__get_packed_size(&pdu));
    hub_mac_pdu__pack(&pdu, body.data());

    macwire::WireHdr hdr;
    hdr.flags     = macwire::withAuth(0, macwire::Auth::Fleet);
    hdr.dst       = macwire::kBroadcast;
    hdr.src       = 1;
    hdr.subnet    = macwire::kAnySubnet;
    hdr.fcnt      = 0;      // a broadcast belongs to no per-node sequence
    hdr.port      = macwire::kPortMac0Mgmt;
    hdr.burst_cnt = 1;
    std::vector<uint8_t> beacon = proto_sim::v1_plain_frame(hdr, body);   // tag room at the end
    proto_sim::v1_tag(tracker.netKey(), /*downlink=*/true, tracker.netKeyId(), beacon.data(),
                      beacon.size() - macwire::kTagBytes,
                      beacon.data() + beacon.size() - macwire::kTagBytes);

    // Delivered on the node's OWN predicted beacon mark, recovered from the
    // anchor the node solved rather than from the hub's — which is the whole
    // reason the anchor is solved locally instead of transferred.
    deliverAtT0(beacon, gridstate::beaconT0ForRound(disp.gridState(), round));

    EXPECT_TRUE(disp.pendingStateForTest().valid)
        << "the node adopts a bitmap ONLY from a beacon whose MAC verified, so "
           "this is the end-to-end statement: the hub's tag checked out against "
           "the key the node got over the encrypted channel";
    EXPECT_EQ(disp.pendingStateForTest().bits, mask);
}

// ---------------------------------------------------------------------------
TEST_F(Seam, BothSidesDeriveIdenticalSessionKeysFromARealLogin) {
    // Tier 3 (mac-separation-implementation-plan.md section 2(b)): K_enc/
    // K_mac are derived independently on each side from (K_root, session_id,
    // node_nonce, hub_addr, node_addr) — nothing carries the derived key
    // itself over the air. Both the hub-side and node-side unit tests call
    // framecrypto::buildSessionKeyKdfInput with inputs THEY chose, so neither
    // can catch the two sides disagreeing about what session_id/node_nonce
    // actually were on a REAL exchange. This is the one test that can: it
    // drives a real LOGIN and a real session-opening uplink across the seam,
    // then proves the two independently-derived K_enc keys are bit-identical
    // by comparing ciphertext, since the opaque PSA key ids can't be
    // compared directly.
    rol.config_synced_ = true;
    rol.send_login();
    const auto login = lastDownlink();
    ASSERT_FALSE(login.empty()) << "send_login must have emitted a LoginMsg";

    disp.onReceiveNew(const_cast<uint8_t *>(login.data()), (int) login.size(),
                      esp_timer_get_time());
    uint32_t hub_nonce = 0;
    ASSERT_TRUE(disp.getSessionIdForTest(1, hub_nonce))
        << "precondition: the node must have accepted the (MIC-verified) LOGIN";
    ASSERT_EQ(disp.sessionGenerationForTest(), 1u)
        << "accepting LOGIN must derive session keys, not just store the nonce";

    // Drain the node's TX queue so the wake beacon it queued (carrying
    // sessionNonce) actually reaches the air — not just "the queue has an
    // entry", an actual frame built by the real transmit body.
    while (disp.runOneTxCommand()) {}
    auto uplinks = lif.drain_tx_queue();
    ASSERT_FALSE(uplinks.empty()) << "handleLogin's sendWakeBeacon() must have transmitted";

    // The WAKE BEACON specifically (sent first, msgid 1) is the
    // session-opening uplink that carries sessionNonce — handleLogin sends
    // it before sendAvailable(), and pending_session_opening_ clears after
    // whichever uplink goes out first. Deliver it to the hub as the radio
    // would.
    rol.set_response(uplinks.front().data(), uplinks.front().size());
    ASSERT_EQ(rol.sessionGenerationForTest(), 1u)
        << "the session-opening uplink's sessionNonce must have reached "
           "handle_encrypted_ and derived the hub's own session keys";

    // The actual proof: encrypt the same block under each side's
    // independently-derived K_enc and compare.
    uint8_t iv[16] = {0};
    iv[0] = 0xAB; iv[15] = 0xCD;
    const uint8_t plain[16] = "SameKeyProofBlk";
    uint8_t node_ct[16] = {0}, hub_ct[16] = {0};
    ASSERT_TRUE(disp.ctrEncryptForTest(iv, plain, sizeof(plain), node_ct));
    ASSERT_TRUE(rol.ctrEncryptForTest(iv, plain, sizeof(plain), hub_ct));
    EXPECT_EQ(memcmp(node_ct, hub_ct, sizeof(node_ct)), 0)
        << "both sides must land on the bit-identical K_enc from the same "
           "(session_id, node_nonce, hub_addr, node_addr) — a mismatch here "
           "means the two sides would never be able to decrypt each other "
           "once Encrypt-then-CMAC replaces AES-GCM";
}

// ---------------------------------------------------------------------------
TEST_F(Seam, ASecondRealLoginInOneHubUptimeStillConfirms) {
    // Regression for a real bug this review caught: handle_encrypted_() used
    // to derive this listener's K_enc/K_mac only "if k_enc_key_id_ ==
    // PSA_KEY_ID_NULL" — so the FIRST session's keys, once installed, were
    // never replaced. A node's SECOND-ever login in one hub uptime (a
    // reflash, a REGISTER, a failed tracked-op giving up and re-logging in,
    // ...) left the hub silently decrypting with the wrong key forever,
    // because the real sessionNonce on the second session-opening uplink
    // was simply never looked at again. Drives TWO full real LOGIN + real
    // session-opening-uplink round trips and proves the hub's generation
    // (and keys) actually advance the second time, not just the first.
    rol.config_synced_ = true;

    auto drive_round = [&](uint32_t expected_generation) {
        rol.send_login();
        const auto login = lastDownlink();
        ASSERT_FALSE(login.empty()) << "send_login must have emitted a LoginMsg";
        disp.onReceiveNew(const_cast<uint8_t *>(login.data()), (int) login.size(),
                          esp_timer_get_time());

        while (disp.runOneTxCommand()) {}
        auto uplinks = lif.drain_tx_queue();
        ASSERT_FALSE(uplinks.empty()) << "handleLogin's sendWakeBeacon() must have transmitted";
        rol.set_response(uplinks.front().data(), uplinks.front().size());

        ASSERT_EQ(disp.sessionGenerationForTest(), expected_generation)
            << "the node's own generation must advance on round " << expected_generation;
        ASSERT_EQ(rol.sessionGenerationForTest(), expected_generation)
            << "the hub must install a NEW session's keys on round " << expected_generation
            << " — not keep the previous round's forever";

        uint8_t iv[16] = {0};
        iv[0] = 0xAB; iv[15] = (uint8_t) expected_generation;
        const uint8_t plain[16] = "SameKeyProofBlk";
        uint8_t node_ct[16] = {0}, hub_ct[16] = {0};
        ASSERT_TRUE(disp.ctrEncryptForTest(iv, plain, sizeof(plain), node_ct));
        ASSERT_TRUE(rol.ctrEncryptForTest(iv, plain, sizeof(plain), hub_ct));
        EXPECT_EQ(memcmp(node_ct, hub_ct, sizeof(node_ct)), 0)
            << "round " << expected_generation << ": both sides must land on the "
               "bit-identical K_enc";
    };

    drive_round(1);
    drive_round(2);
}

// ---------------------------------------------------------------------------
TEST_F(Seam, AFreshLoginClearsAStaleTrackedOpRetryBuffer) {
    // Invariant I3 (a), the finding sharper than the original "dest-keyed,
    // not per-frame" comment admitted: pack-once means a tracked op's
    // retry is the SAME stored ciphertext, byte for byte, resent later by
    // a timer. Across a re-login that ciphertext belongs to a session
    // whose keys are about to be destroyed — if the retry buffer survived,
    // the first frame sealed under the NEW session would re-approve this
    // STALE one too (one dest-keyed generation stamp covers both), and the
    // node would verify its CMAC (freshly retagged) but CTR-decrypt it
    // under the WRONG key, handing garbage to the response handlers. The
    // fix (clearSessionKeys_()) drops the buffer instead — the in-flight
    // command is simply lost, which the existing retry/give-up machinery
    // already treats as a user-visible failure.
    rol.config_synced_ = true;
    rol.send_login();
    const auto login = lastDownlink();
    disp.onReceiveNew(const_cast<uint8_t *>(login.data()), (int) login.size(),
                      esp_timer_get_time());
    while (disp.runOneTxCommand()) {}
    auto uplinks = lif.drain_tx_queue();
    ASSERT_FALSE(uplinks.empty());
    rol.set_response(uplinks.front().data(), uplinks.front().size());
    ASSERT_EQ(rol.sessionGenerationForTest(), 1u) << "precondition: session #1 confirmed";

    rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                             COV_OPERATION__CMD_OPEN, 0.0f);
    ASSERT_TRUE(rol.awaitingAck()) << "precondition: a tracked op is in flight";
    ASSERT_FALSE(rol.trackedOpFrameEmptyForTest())
        << "precondition: its sealed ciphertext is stored for a pack-once retry";

    // A genuinely new challenge — not a retry of the pending one (there is
    // none here), so it mints a fresh nonce and clears session #1's keys
    // AND, with this fix, its stale tracked-op buffer.
    rol.send_login();
    EXPECT_TRUE(rol.trackedOpFrameEmptyForTest())
        << "the stale retry buffer must not survive into session #2";
}

// ---------------------------------------------------------------------------
TEST_F(Seam, ATrackedOpIssuedMidReloginIsDeferredNotSentPlaintext) {
    // Security review finding 1: send_cover_operation()/send_tracked_sysop_()
    // used to pack with session_confirmed_ (false, mid-relogin) and send
    // immediately regardless — a plaintext frame the node (still holding
    // its OLD session) rejects outright, with every retry rejected the same
    // way until kOpMaxRetries tears the just-rebuilt session down again.
    rol.config_synced_ = true;
    rol.send_login();   // mints a fresh nonce: relogin_pending_ becomes true

    // Issued BEFORE the round trip below confirms the new session.
    rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                             COV_OPERATION__CMD_OPEN, 0.0f);
    EXPECT_FALSE(rol.awaitingAck())
        << "a cover op issued mid-relogin must be deferred, not begun — "
           "sending now would just be a plaintext frame the node rejects";
    EXPECT_TRUE(rol.trackedOpFrameEmptyForTest())
        << "nothing should be packed/stored until the session is confirmed";

    // Complete the round trip: node accepts the LOGIN, answers, hub installs
    // keys and confirms — which must now send the op it deferred above.
    const auto login = lastDownlink();
    ASSERT_FALSE(login.empty());
    disp.onReceiveNew(const_cast<uint8_t *>(login.data()), (int) login.size(),
                      esp_timer_get_time());
    while (disp.runOneTxCommand()) {}
    auto uplinks = lif.drain_tx_queue();
    ASSERT_FALSE(uplinks.empty());
    rol.set_response(uplinks.front().data(), uplinks.front().size());

    EXPECT_TRUE(rol.awaitingAck())
        << "confirm_session_() must send the deferred op once encryption is possible";
    EXPECT_FALSE(rol.trackedOpFrameEmptyForTest())
        << "the op is now packed (encrypted) and stored for its own retry cycle";
}

// ---------------------------------------------------------------------------
TEST_F(Seam, AProvisionedNodeAndAFreshlyBootedHubMustNotLoopRegisterAgainstLogin) {
    // THE DEADLOCK THAT COST THE FIRST BENCH SESSION ITS FIRST HOUR.
    //
    // Observed live: node 2 provisioned, hub freshly flashed, radio healthy at
    // RSSI -36 / SNR 5.75 — and the two ends traded REGISTER against LoginMsg
    // for eight minutes without ever establishing a session. Every measurement
    // in bench-runbook.md needs a session, so nothing could run at all.
    //
    // The cycle, with each step being correct in isolation:
    //
    //   handle_register_  the node reports itself PROVISIONED, so the config
    //                     push is DEFERRED to confirm_session_() — a provisioned
    //                     node refuses plaintext config, so this is right — and
    //                     config_synced_ stays false
    //   send_login        request_register = !config_synced_ = true
    //   the node          answers request_register with a plaintext REGISTER and,
    //                     BY DESIGN, does not store the nonce or ack the login:
    //                     it expects the next login to carry the flag clear
    //   handle_register_  provisioned again -> defer again -> still unsynced
    //
    // confirm_session_() is the only place that clears config_push_pending_ and
    // sets config_synced_, and it runs only on an encrypted uplink — which
    // request_register just told the node not to send. Neither end is wrong
    // about its own job; the hub is asking a provisioned node to re-register
    // while waiting for the session that re-registering tears down.
    //
    // This is a seam test because neither half can see it. The hub's own tests
    // assert that request_register follows config_synced_ (it does). The node's
    // own tests assert that request_register produces a REGISTER (it does).
    // Only the two together loop.
    proto_sim_timer_set_now_us(1'000'000);

    ASSERT_TRUE(disp.isProvisioned())
        << "the bench node holds an address, which is what makes the hub defer "
           "rather than push in the clear";
    ASSERT_FALSE(rol.config_synced_)
        << "a freshly booted or flashed hub has pushed nothing this boot — "
           "this is the state the deadlock needs, and a hub reflash creates it";

    // The node's real REGISTER, into the real hub.
    disp.sendRegister();
    // sendRegister() only sets the pending status; runOneTxCommand() is the
    // node's real transmit body, which is what actually builds the frame.
    while (disp.runOneTxCommand()) {}
    auto up = lif.drain_tx_queue();
    ASSERT_FALSE(up.empty()) << "the node must have transmitted a REGISTER";

    // The hub only accepts a REGISTER whose MAC matches the one it is
    // configured for, so take the MAC from the node's own frame rather than
    // assuming the fixture's. Getting this wrong makes the hub IGNORE the
    // register and the test then fails for a setup reason that looks like the
    // defect.
    {
        uint64_t mac = 0;
        ASSERT_TRUE(proto_sim::wire::registerMac(up.back(), &mac));
        rol.set_address(mac);
    }

    rol.set_response(up.back().data(), up.back().size());

    // The hub defers, as it should for a provisioned node.
    EXPECT_TRUE(rol.config_push_pending_)
        << "a provisioned node's config push must wait for encryption";
    EXPECT_FALSE(rol.config_synced_)
        << "and a push that has not happened must not be recorded as one that "
           "did — config_synced_ is set in confirm_session_(), not here";

    // The login that follows. THE FLAG IS THE WHOLE TEST.
    rol.send_login();
    const auto login = lastDownlink();
    ASSERT_FALSE(login.empty()) << "send_login must have emitted a LoginMsg";

    bool asked_to_reregister = true;
    ASSERT_TRUE(proto_sim::wire::loginRequestRegister(login, &asked_to_reregister))
        << "the LoginMsg goes out in the clear and must unpack";

    EXPECT_FALSE(asked_to_reregister)
        << "while a config push is pending, the hub must ask for a LOGIN and "
           "nothing else. request_register here is the deadlock: the node "
           "answers it with a REGISTER instead of the encrypted ack that "
           "confirm_session_() needs to send the pending push";

    // And the node's actual reaction, which is the half the hub cannot assert.
    lif.drain_tx_queue();   // ignore anything queued before this point
    deliverAtT0(login, esp_timer_get_time() + 100'000);
    while (disp.runOneTxCommand()) {}

    uint32_t nonce = 0;
    EXPECT_TRUE(disp.getSessionIdForTest(1, nonce))
        << "the node must ADOPT the hub's base nonce, which is what lets it "
           "encrypt the uplink that confirms the session. Answering with a "
           "REGISTER instead leaves it with no nonce and the link wedged";

    const auto after = lif.drain_tx_queue();
    bool sent_register = false;
    for (const auto &f : after) {
        // The node's REGISTER is a RESPONSE message, not an operation: it is
        // what set_response() on the hub consumes.
        if (proto_sim::wire::registerMac(f))
            sent_register = true;
    }
    EXPECT_FALSE(sent_register)
        << "a second REGISTER here IS the loop: it returns the hub to "
           "handle_register_, which defers again, and the two ends never "
           "converge";
}

// ---------------------------------------------------------------------------
// The LOGIN that answers a REGISTER from a Mode B node (rollout-4, 2026-11-03).
//
// After a hub flash that changes the config hash the hub asks every node to
// REGISTER, and answers each REGISTER with a LOGIN 4 s later. A node still in
// Mode B (a hub reboot does not demote it: its GridDemote is rate-limited to one
// per hour) listens only in one ~29 ms window per 1.5 s round, at its own mark.
// The LOGIN was an unplaced 17-copy burst, and its start was a fixed delay after
// the REGISTER -- itself sent at the node's mark + ulOffset -- so every LOGIN of
// a REGISTER cycle met the node's window at the same phase: node 1 missed 20 in a
// row (5 REGISTER cycles, 16:55:45..16:59:46) and needed ~6 min to log in.
//
// The REGISTER's receive stamp is the node's mark (+ ulOffset). The LOGIN goes
// out as the same burst, but with copy 0 placed on one of those marks: a Mode B
// node catches copy 0 in its window, a Mode A node (free-running window) still
// has all 17 copies.
//
// The node's half is real: its grid comes from the hub's real GridSync, the
// REGISTER's T0 is where the node's own uplink aim (gridstate::aimUplink) puts
// it, and "caught" is judged against the window the node itself would arm.
TEST_F(Seam, TheLoginAnsweringAModeBNodesRegisterLandsInItsOwnWindow) {
    proto_sim_timer_set_now_us(1'000'000);
    bringUpSession();
    tracker.startGrid();
    rol.enable_timed_mode(true);
    const auto gridsync = lastDownlink();
    ASSERT_GT(tracker.last_earliest_us, 0) << "precondition: the GridSync is placed";
    const int64_t gs_t0 = tracker.last_earliest_us + (int64_t) loratiming::kDownlinkPreambleToT0Us;
    deliverAtT0(gridsync, gs_t0);
    ASSERT_TRUE(disp.gridState().active) << "precondition: the node holds the grid";

    // Some rounds later the node REGISTERs, at the instant its uplink aim picks.
    proto_sim_timer_set_now_us(gs_t0 + 20'000'000);
    const gridstate::UplinkAim aim =
        gridstate::aimUplink(disp.gridState(), esp_timer_get_time(),
                             CmdDispatcherTestPeer::kUplinkAimLeadUs, (int64_t) timedgrid::kRoundUs);
    ASSERT_TRUE(aim.aimed) << "precondition: a node on the grid aims its uplink";
    rol.config_synced_ = false;   // the hub's config changed: the push waits for the session
    disp.sendRegister();
    while (disp.runOneTxCommand()) {}
    auto up = lif.drain_tx_queue();
    ASSERT_FALSE(up.empty());
    uint64_t mac = 0;
    ASSERT_TRUE(proto_sim::wire::registerMac(up.back(), &mac));
    rol.set_address(mac);
    proto_sim_timer_set_now_us(aim.t0_us + 50'000);   // received, being processed
    tracker.last_rx_t0_us_v = aim.t0_us;
    rol.set_response(up.back().data(), up.back().size());
    ASSERT_TRUE(rol.relogin_pending()) << "precondition: the hub took the REGISTER";

    // The LOGIN the REGISTER schedules.
    const size_t from = tracker.sent_raw.size();
    size_t li = 0;
    int64_t sent_at = 0;
    for (int i = 0; i < 100 && li == 0; ++i) {
        proto_sim_timer_set_now_us(esp_timer_get_time() + 100'000);
        clock.tick(100);
        for (size_t k = from; k < tracker.sent_raw.size(); ++k) {
            bool rr = true;
            if (proto_sim::wire::loginRequestRegister(tracker.sent_raw[k], &rr)) {
                li = k;
                sent_at = esp_timer_get_time();
                break;
            }
        }
    }
    ASSERT_NE(li, 0u) << "the hub must answer the REGISTER with a LOGIN";
    EXPECT_NE(tracker.sent_copies[li], 1)
        << "still a burst: a node whose window free-runs (Mode A) needs the copies";

    // Copy 0, judged by the node's own window.
    const int64_t fire0 = (tracker.sent_policy[li].earliest_us > 0)
                              ? tracker.sent_policy[li].earliest_us : sent_at;
    const int64_t t0 = fire0 + (int64_t) loratiming::kDownlinkPreambleToT0Us;
    const std::vector<uint8_t> login = tracker.sent_raw[li];
    const int64_t arm = disp.nextArmInstantUs(t0 - 100'000);
    ASSERT_GT(arm, 0);
    const proto_sim::RxWindow win{arm, timedgrid::kWindowUs};
    const proto_sim::Transmission tx{t0, (uint32_t) login.size(), /*tx_id=*/1, /*seq=*/0};
    EXPECT_TRUE(proto_sim::caught(win, tx, timedgrid::kDetectUs))
        << "copy 0 at T0 " << t0 << ", the node's window [" << win.open_us << ", "
        << win.close_us() << ")";

    // And the conversation it carries: the node adopts the LOGIN, its answer
    // confirms the session on the hub.
    proto_sim_timer_set_now_us(t0 + 1000);
    deliverAtT0(login, t0);
    while (disp.runOneTxCommand()) {}
    for (auto &frame : lif.drain_tx_queue())
        rol.set_response(frame.data(), frame.size());
    EXPECT_TRUE(rol.session_confirmed());
}

// A REGISTER whose stamp is too old to say where the node listens: the LOGIN is
// the unplaced burst, as before.
TEST_F(Seam, ALoginLongAfterTheRegisterIsTheUnplacedBurst) {
    proto_sim_timer_set_now_us(1'000'000);
    rol.config_synced_ = false;
    disp.sendRegister();
    while (disp.runOneTxCommand()) {}
    auto up = lif.drain_tx_queue();
    ASSERT_FALSE(up.empty());
    uint64_t mac = 0;
    ASSERT_TRUE(proto_sim::wire::registerMac(up.back(), &mac));
    rol.set_address(mac);
    tracker.last_rx_t0_us_v = esp_timer_get_time() - 1000;
    rol.set_response(up.back().data(), up.back().size());
    ASSERT_TRUE(rol.relogin_pending());
    // The clock jumps: the stamp is minutes old when the LOGIN goes out.
    proto_sim_timer_set_now_us(esp_timer_get_time() + 300'000'000);
    const size_t from = tracker.sent_raw.size();
    for (int i = 0; i < 100; ++i) clock.tick(100);
    size_t li = 0;
    for (size_t k = from; k < tracker.sent_raw.size(); ++k) {
        bool rr = true;
        if (proto_sim::wire::loginRequestRegister(tracker.sent_raw[k], &rr)) li = k;
    }
    ASSERT_NE(li, 0u);
    EXPECT_EQ(tracker.sent_policy[li].earliest_us, 0) << "nothing to aim at: sent as it always was";
    EXPECT_NE(tracker.sent_copies[li], 1);
}

// ---------------------------------------------------------------------------
// A plain hub restart (no REGISTER) and a node that stays on its Mode B grid
// (round 5, 2026-11-06 09:55:50: node 1 logged in at +2m22s, node 2 at +3m28s,
// after 6 resp. 7 LoginMsgs; neither node sent an uplink the hub could aim
// from). The node keeps its old grid -- the startup GridDemote is rate-limited
// on the node -- and listens only in its own ~29 ms mark window per round. The
// restarted hub has no stamp of the node, so it cannot aim; what it can do is
// make its LOGIN bursts, between them, cover every phase of the round.
//
// Parameterised over where the node's mark falls relative to the restarted hub
// (the hub boots at a different instant of the node's round): for EVERY phase,
// one of the first four LOGINs must have a copy the node's own window catches.
namespace {
struct SeamRestart : Seam, ::testing::WithParamInterface<int> {};
// The restarted hub's own startup login (the setup() path), driven directly.
struct BootLoginProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::do_login_and_arm_retry_;
};
}  // namespace

TEST_P(SeamRestart, OneOfTheFirstFourLoginsAfterAHubRestartReachesAModeBNode) {
    proto_sim_timer_set_now_us(1'000'000);
    bringUpSession();
    tracker.startGrid();
    rol.enable_timed_mode(true);
    const auto gridsync = lastDownlink();
    ASSERT_GT(tracker.last_earliest_us, 0);
    const int64_t gs_t0 = tracker.last_earliest_us + (int64_t) loratiming::kDownlinkPreambleToT0Us;
    deliverAtT0(gridsync, gs_t0);
    ASSERT_TRUE(disp.gridState().active) << "precondition: the node holds the grid";

    // The hub restarts some time later: a new hub, no keys, the node registered
    // and in sync (no REGISTER), at a phase of the node's round set by the param.
    proto_sim_timer_set_now_us(gs_t0 + 30'000'000 + (int64_t) GetParam() * 25'000);
    esphome::lora_tracker::LORAListener::reset_onboarding_gate_for_test();
    LORATracker tracker2;
    BootLoginProbe rol2;
    rol2.set_name("rol2");
    rol2.set_short_address(kAddr);
    rol2.set_subnet_address(kSubnet);
    rol2.set_sleep_duration(21600);
    rol2.set_address(kMac);
    rol2.set_time(&ha_time);
    tracker2.register_client(&rol2);
    rol2.registered_    = true;
    rol2.config_synced_ = true;
    rol2.do_login_and_arm_retry_();

    // Nobody answers: the hub's first LOGIN and its retries, with their send time.
    int caught_in = -1;
    size_t seen = 0;
    int logins = 0;
    int64_t first_at = 0, fourth_at = 0;
    for (int step = 0; step < 40000 && logins < 4; ++step) {   // 5 ms steps, 200 s
        if (seen < tracker2.sent_raw.size()) {
            for (; seen < tracker2.sent_raw.size(); ++seen) {
                bool rr = true;
                if (!proto_sim::wire::loginRequestRegister(tracker2.sent_raw[seen], &rr))
                    continue;
                const int64_t base = (tracker2.sent_policy[seen].earliest_us > 0)
                                         ? tracker2.sent_policy[seen].earliest_us
                                         : esp_timer_get_time();
                const int copies = (tracker2.sent_copies[seen] > 0) ? tracker2.sent_copies[seen] : 17;
                for (int j = 0; j < copies && caught_in < 0; ++j) {
                    const int64_t t0 = base + (int64_t) j * 88'000 +
                                       (int64_t) loratiming::kDownlinkPreambleToT0Us;
                    const int64_t arm = disp.nextArmInstantUs(t0 - 100'000);
                    const proto_sim::RxWindow win{arm, timedgrid::kWindowUs};
                    const proto_sim::Transmission tx{t0, (uint32_t) tracker2.sent_raw[seen].size(), 1, 0};
                    if (arm > 0 && proto_sim::caught(win, tx, timedgrid::kDetectUs))
                        caught_in = logins;
                }
                if (logins == 0) first_at = base;
                if (logins == 3) fourth_at = base;
                ++logins;
            }
        }
        proto_sim_timer_set_now_us(esp_timer_get_time() + 5'000);
        clock.tick(5);
    }
    ASSERT_GE(logins, 4) << "the hub must keep trying";
    EXPECT_GE(caught_in, 0) << "no copy of the first four LOGINs met the node's window "
                               "(node phase offset " << GetParam() * 25 << " ms)";
    EXPECT_LT(fourth_at - first_at, 25'000'000)
        << "the four LOGINs that cover the round go out within ~20 s, not on the doubling ladder";
}

INSTANTIATE_TEST_SUITE_P(EveryPhaseOfTheRound, SeamRestart, ::testing::Range(0, 60));   // 25 ms steps

// The sweep table against the node's real window: for every phase of a Mode B
// node's mark (0.25 ms steps), one copy of one of the four bursts is caught.
TEST(LoginSweep, FourBurstsCoverEveryPhaseOfTheRound) {
    using esphome::lora_tracker::HubSession;
    const int64_t round = (int64_t) timedgrid::kRoundUs;
    int uncovered = 0;
    for (int64_t m = 0; m < round; m += 250) {
        bool caught_any = false;
        for (uint32_t k = 0; k < HubSession::kLoginSweepBursts && !caught_any; ++k)
            for (int j = 0; j < 17 && !caught_any; ++j) {
                const int64_t fire = 10 * round + HubSession::kLoginSweepOffsetsUs[k] + (int64_t) j * 88'000;
                const int64_t t0 = fire + (int64_t) loratiming::kDownlinkPreambleToT0Us;
                // The node's windows at phase m, in the rounds around the copy.
                for (int64_t r = 9; r <= 12 && !caught_any; ++r) {
                    const proto_sim::RxWindow win{timedgrid::windowOpenUs(r * round + m),
                                                  timedgrid::kWindowUs};
                    caught_any = proto_sim::caught(win, proto_sim::Transmission{t0, 34, 1, 0},
                                                   timedgrid::kDetectUs);
                }
            }
        if (!caught_any) ++uncovered;
    }
    EXPECT_EQ(uncovered, 0);
}

TEST_F(Seam, ARealMacPingReachesANodeThatHoldsASession) {
    // Every existing MAC ping test runs on a fresh node with no session, where a
    // plaintext frame is accepted. A node in the field holds a session, and its
    // plaintext gate refuses everything except LOGIN and the grid broadcasts.
    // MAC control is not on that list. So the question the turnaround
    // measurement (HW-7) rests on - does a ping the hub really builds get
    // answered by a node that has a session? - had never been asked.
    tracker.startGrid();
    rol.config_synced_ = true;
    rol.send_login();
    const auto login = lastDownlink();
    ASSERT_FALSE(login.empty());
    disp.onReceiveNew(const_cast<uint8_t *>(login.data()), (int) login.size(),
                      esp_timer_get_time());
    uint32_t nonce = 0;
    ASSERT_TRUE(disp.getSessionIdForTest(1, nonce)) << "precondition: the node holds a session";
    rol.mark_session_confirmed_for_test();

    // Tier 3: the ModeTest frame below is encrypted, which needs the hub's
    // K_enc/K_mac — derived only from the node's real session-opening uplink,
    // not from session_confirmed_ alone. See TheHubsRealBeaconVerifiesOnTheRealNode.
    while (disp.runOneTxCommand()) {}
    auto early_uplinks = lif.drain_tx_queue();
    ASSERT_FALSE(early_uplinks.empty())
        << "handleLogin's sendWakeBeacon() must have transmitted";
    rol.set_response(early_uplinks.front().data(), early_uplinks.front().size());
    ASSERT_EQ(rol.sessionGenerationForTest(), 1u)
        << "the session-opening uplink must have derived the hub's session keys";

    // A ping is answered only while an AUTHENTICATED ModeTest is armed (the frames
    // a test measures need no session; arming does). Arm it the way the hub does:
    // its real ModeTest frame, encrypted under the session, delivered to the node.
    rol.start_mode_test(60, 1093, /*mode=*/1, /*copies=*/1, /*keep_power_profile=*/true,
                        /*enable_counter=*/false, /*enable_crypto=*/false, /*mac_echo=*/true);
    rol.mode_test_tick_for_test();
    const auto mt_frame = lastDownlink();
    disp.onReceiveNew(const_cast<uint8_t *>(mt_frame.data()), (int) mt_frame.size(),
                      esp_timer_get_time());
    ASSERT_TRUE(disp.modeTestActive()) << "precondition: the hub's own ModeTest armed the node";

    const size_t before = radio.hub_to_node_frames().size();
    rol.start_mac_ping(60, 1100, /*want_echo=*/true, 0);
    rol.mac_ping_tick_for_test();
    ASSERT_GT(radio.hub_to_node_frames().size(), before) << "the hub must have sent a ping";
    const auto ping = lastDownlink();

    ASSERT_EQ(disp.macCounters().ping_rx, 0u);
    disp.onReceiveNew(const_cast<uint8_t *>(ping.data()), (int) ping.size(),
                      esp_timer_get_time());
    EXPECT_EQ(disp.macCounters().ping_rx, 1u)
        << "a node that holds a session must still hear the hub's MAC ping";
    EXPECT_EQ(disp.macCounters().echo_tx, 1u) << "and answer it from MAC-0";
}

// ---------------------------------------------------------------------------
// ROOM GROUPS across the seam: the group frames the hub's coordinator really builds
// are verified, held and run by the real node, and the node's real ack finds its
// way back to the coordinator. Room 5 = this node (rank 0) and a second hub-side
// member with no node behind it (it never answers).
// ---------------------------------------------------------------------------
namespace {
constexpr uint8_t kRoom = 5;
constexpr uint8_t kGhostAddr = 19;
}

// The listener's room-key members, reached the way the other probes do.
struct RoomClient : LORAClient {
    using esphome::lora_tracker::LORAListener::send_group_install_;
    using esphome::lora_tracker::LORAListener::group_key_installed_;
};
static RoomClient &P(LORAClient &c) { return static_cast<RoomClient &>(c); }

struct SeamRoom : Seam {
    LORAClient ghost;

    void SetUp() override {
        Seam::SetUp();
        ghost.set_name("ghost");
        ghost.set_short_address(kGhostAddr);
        ghost.set_subnet_address(kSubnet);
        ghost.set_sleep_duration(21600);
        ghost.set_address(0x0011223355ULL);
        ghost.set_time(&ha_time);
        tracker.register_client(&ghost);
        ghost.registered_ = true;
        ghost.mark_session_confirmed_for_test();
        tracker.startGrid();
        tracker.set_expand_bursts(true);
        tracker.set_stamp_copies(true);
        esphome::lora_tracker::GroupHubHost::hub().clearForTest();
        esphome::lora_tracker::groupbook::GroupKeyBook::hub().clearForTest();
        ASSERT_EQ(esphome::lora_tracker::groupbook::GroupKeyBook::hub().declare(kRoom, {kAddr, kGhostAddr}),
                  esphome::lora_tracker::groupbook::Declare::Ok);
        proto_sim_timer_advance_us(10'000'000);
    }
    void TearDown() override {
        esphome::lora_tracker::groupbook::GroupKeyBook::hub().clearForTest();
        mac2::LinkSecurity::hub().removeGroupKey(kRoom);
        Seam::TearDown();
    }

    // The node's queued uplinks, delivered to the hub as the radio would.
    void nodeToHub() {
        while (disp.runOneTxCommand()) {}
        for (auto &frame : lif.drain_tx_queue())
            rol.set_response(frame.data(), frame.size());
    }
};

TEST_F(SeamRoom, TheHubsRoomKeyInstallIsAdoptedByTheRealNodeAndAckedBack) {
    bringUpSession();
    const size_t from = radio.hub_to_node_frames().size();
    P(rol).send_group_install_();
    const auto &fr = radio.hub_to_node_frames();
    ASSERT_GT(fr.size(), from) << "the hub sent the install";
    for (size_t i = from; i < fr.size(); ++i)
        disp.onReceiveNew(const_cast<uint8_t *>(fr[i].bytes.data()), (int) fr[i].bytes.size(), esp_timer_get_time());
    const uint32_t key_id = esphome::lora_tracker::groupbook::GroupKeyBook::hub().keyIdOf(kAddr);
    EXPECT_EQ(disp.groupLink().keyId(), key_id) << "the real node adopted the hub's key";
    EXPECT_EQ(disp.groupLink().groupId(), kRoom);
    EXPECT_EQ(disp.groupLink().rank(), 0u);
    EXPECT_EQ(disp.groupLink().size(), 2u);
    nodeToHub();
    EXPECT_EQ(P(rol).group_key_installed_, key_id) << "the node's ack reached the hub";
}

TEST_F(SeamRoom, ARoomCommandIsHeldByTheRealNodeRunsAtItsStartAndItsAckReachesTheCoordinator) {
    bringUpSession();
    size_t from = radio.hub_to_node_frames().size();
    P(rol).send_group_install_();
    const auto install = radio.hub_to_node_frames();   // by value: never hold a reference into it
    for (size_t i = from; i < install.size(); ++i)
        disp.onReceiveNew(const_cast<uint8_t *>(install[i].bytes.data()), (int) install[i].bytes.size(),
                          esp_timer_get_time());
    nodeToHub();
    ASSERT_NE(P(rol).group_key_installed_, 0u);
    P(ghost).group_key_installed_ = P(rol).group_key_installed_;   // the ghost "has" the key: a burst member
    while (uxQueueMessagesWaiting(disp.rxCmdQueueNew)) { blinds_syscmd_base_t c; xQueueReceive(disp.rxCmdQueueNew, &c, 0); }

    from = radio.hub_to_node_frames().size();
    const auto is = esphome::lora_tracker::GroupHubHost::hub().issue(
        kRoom, esphome::lora_tracker::GroupCommand{false, 0.0f, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(is.result.status, esphome::lora_tracker::GroupCoordinator::Status::Sent);
    ASSERT_FALSE(is.fell_back);
    const auto frames = radio.hub_to_node_frames();
    ASSERT_GE(frames.size() - from, 17u) << "one burst of 17 copies for the burst members";

    // The node hears one copy (the first) as the radio would.
    const auto &first = frames[from];
    {
        macwire::WireHdr h;
        size_t off = 0, blen = 0;
        ASSERT_TRUE(macwire::decode(first.bytes.data(), first.bytes.size(), &h, &off, &blen));
        EXPECT_TRUE(h.group());
        EXPECT_TRUE(h.stamped()) << "each copy declares its own fire instant on the hub grid";
        EXPECT_EQ(h.subnet, kRoom);
    }
    disp.onReceiveNew(const_cast<uint8_t *>(first.bytes.data()), (int) first.bytes.size(), esp_timer_get_time());
    EXPECT_EQ(uxQueueMessagesWaiting(disp.rxCmdQueueNew), 0u) << "held: the start is in the future";
    EXPECT_TRUE(disp.groupHoldPending()) << "the real node accepted the hub's start and armed its hold";

    // Its group ack goes back to the hub and the coordinator counts it.
    nodeToHub();

    // The start comes: the node runs the command.
    proto_sim_timer_advance_us(is.result.start_at_us - esp_timer_get_time() + 50'000);
    proto_sim_timer_fire_all();
    EXPECT_EQ(uxQueueMessagesWaiting(disp.rxCmdQueueNew), 1u) << "the held command ran at its start";

    // After the grace: the member that answered gets no fallback, the ghost (no node) does.
    proto_sim_timer_advance_us(5'000'000);
    esphome::lora_tracker::GroupHubHost::hub().tick();
    EXPECT_FALSE(rol.awaitingAck()) << "the node's real ack was matched by (key, FCNT)";
    EXPECT_TRUE(ghost.awaitingAck()) << "the silent member gets the ordinary op under the same cmd_id";
}

TEST_F(SeamRoom, TheFallbackTheHubSendsToANodeThatNeverHeardTheRoomFrameRunsItAndShutsTheGroupWindow) {
    bringUpSession();
    size_t from = radio.hub_to_node_frames().size();
    P(rol).send_group_install_();
    {
        const auto install = radio.hub_to_node_frames();
        for (size_t i = from; i < install.size(); ++i)
            disp.onReceiveNew(const_cast<uint8_t *>(install[i].bytes.data()), (int) install[i].bytes.size(),
                              esp_timer_get_time());
    }
    nodeToHub();
    P(ghost).group_key_installed_ = P(rol).group_key_installed_;
    while (uxQueueMessagesWaiting(disp.rxCmdQueueNew)) { blinds_syscmd_base_t c; xQueueReceive(disp.rxCmdQueueNew, &c, 0); }

    const auto is = esphome::lora_tracker::GroupHubHost::hub().issue(
        kRoom, esphome::lora_tracker::GroupCommand{false, 0.0f, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(is.result.status, esphome::lora_tracker::GroupCoordinator::Status::Sent);
    ASSERT_EQ(disp.groupLink().windowMark(), 0u) << "precondition: the node heard none of the room's copies";

    // The hub hears nothing and, after the grace, sends the ordinary op under the same cmd_id.
    const size_t before = radio.hub_to_node_frames().size();
    proto_sim_timer_advance_us(is.result.start_at_us - esp_timer_get_time() + 5'000'000);
    esphome::lora_tracker::GroupHubHost::hub().tick();
    ASSERT_TRUE(rol.awaitingAck());
    const auto after = radio.hub_to_node_frames();
    ASSERT_GT(after.size(), before);
    for (size_t i = before; i < after.size(); ++i)
        disp.onReceiveNew(const_cast<uint8_t *>(after[i].bytes.data()), (int) after[i].bytes.size(),
                          esp_timer_get_time());
    EXPECT_EQ(uxQueueMessagesWaiting(disp.rxCmdQueueNew), 1u) << "the node never ran it: the fallback does";
    EXPECT_EQ(disp.groupLink().windowMark(), is.result.fcnt)
        << "the fallback's floor is the group counter at issue: the jammed frames are now stale";
    nodeToHub();
    EXPECT_FALSE(rol.awaitingAck()) << "and the node's ack ended the fallback";
}
