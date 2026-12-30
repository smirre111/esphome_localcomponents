// Phase 3 node side — drives the REAL production CmdDispatcher.cpp.
//
// The class under test is `CmdDispatcher` defined in
// BlindsESP/main/include/CmdDispatcher.h. FreeRTOS queues, ESP-IDF system
// APIs and the MotorCtrl/SystemCtrl/LoraInterface siblings are shimmed
// (synchronous fakes); no tasks are spawned. Tests drive onReceiveNew()
// directly and inspect the resulting state + TX buffers.

#include "RateFit.h"
#include "TrackLoop.h"
#include <gtest/gtest.h>

#include <cstdlib>

#include "AckCache.h"
#include <iostream>
#include "nvs.h"
#include <chrono>
#include <thread>

#include "esp_err.h"
#include "esp_mac.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "MotorCtrl.h"
#include "SystemCtrl.h"
#include "LoraInterface.h"
#include "LoraTiming.h"
#include "GroupStart.h"
#include "CmdDispatcher.h"
#include "CmdDispatcherTestPeer.h"   // review N19: private members via the peer

extern "C" {
#include "blinds.pb-c.h"
#include "comm_utils.h"
}

#include "sim/crypto.h"

extern "C" uint64_t proto_sim_timer_last_once_us;   // esp_idf_stubs.c: the last esp_timer_start_once timeout
extern "C" int proto_sim_timer_create_fail;   // esp_idf_stubs.c: make esp_timer_create fail

#include <array>
#include <psa/crypto.h>

#include <cstring>
#include <ctime>
#include <sys/time.h>
#include <vector>
#include "GridState.h"
#include "NodeClock.h"   // settledFlagForTest: the boot-minute anchor tests
#include "NodeFrames.h"  // DownlinkView: the command a test frame carries
#include "MacWire.h"

namespace {

// The hub is peer 1 in production ("CMD_LOGIN from peer 1"), NOT 0xFF.
//
// This was 0xFF, which is also the broadcast address AND the value
// persistHubAddr_ defaults to. That collision made a whole class of bug
// structurally invisible here: "we used the 0xFF default instead of the hub's
// real address" cannot fail in a fixture whose hub address IS 0xFF. Three
// attempts to unit-test the persistHubAddr_ fix all passed under mutation for
// exactly this reason, and the bug had to be caught on hardware instead.
constexpr uint8_t kHubAddr = 0x01;
constexpr uint8_t kNodeAddr = 18;
constexpr uint8_t kSubnet = 2;
constexpr uint64_t kNodeMac = 0xE08CFE5F9EC4ULL;


// ---------------------------------------------------------------------------
// MAC wire v1 is the only wire (S8 / W5). A test describes a hub downlink as
// the node's own DownlinkView (one command) plus its MacFrameHdr (DlHdr), and
// these builders put it on the air as v1: AUTH =
// NONE, a LOGIN under K_AUTH, or sealed under the node's CURRENT session keys
// (the node minted the node nonce, so only it can derive K_enc / K_mac).
// ---------------------------------------------------------------------------
using DlHdr = MacFrameHdr;
struct DlMsg : DownlinkView {
    DlHdr *header{nullptr};
};

uint8_t dl_port(DownlinkCase c) {
    switch (c) {
    case DL_LOGIN:
        return macwire::kPortSession;
    case DL_MACCONTROL: case DL_GRIDSYNC: case DL_MODETEST:
    case DL_GRIDBEACON: case DL_GRIDDEMOTE: case DL_GROUPKEY:
        return macwire::kPortMac0Mgmt;
    default:
        return macwire::kPortApp;
    }
}

// The hub asks for a MAC ACK on exactly these (spec 2.5, HubWire's route table).
bool dl_ack_req(DownlinkCase c) {
    return c == DL_OPERATION || c == DL_SYSOP || c == DL_SCHEDULE || c == DL_GRIDSYNC ||
           c == DL_GROUPKEY;
}

// A sysop carries cmd_id 0 ("none") unless a test sets this.
static uint32_t g_sysop_cmd_id = 0;

// The body PDU the PORT names, packed.
std::vector<uint8_t> dl_body(const DownlinkView &op) {
    std::vector<uint8_t> out;
    auto pack = [&](const ProtobufCMessage *m) {
        out.resize(protobuf_c_message_get_packed_size(m));
        protobuf_c_message_pack(m, out.data());
    };
    const uint8_t port = dl_port(op.cmd_case);
    if (port == macwire::kPortSession) {
        if (op.login) pack(&op.login->base);
        return out;
    }
    if (port == macwire::kPortMac0Mgmt) {
        HubMacPdu p = HUB_MAC_PDU__INIT;
        GridDemote empty = GRID_DEMOTE__INIT;
        p.pdu_case = (HubMacPdu__PduCase) op.cmd_case;
        switch (op.cmd_case) {
        case DL_MACCONTROL: p.maccontrol = op.maccontrol; break;
        case DL_GRIDSYNC:   p.gridsync   = op.gridsync;   break;
        case DL_MODETEST:   p.modetest   = op.modetest;   break;
        case DL_GRIDBEACON: p.gridbeacon = op.gridbeacon; break;
        case DL_GRIDDEMOTE: p.griddemote = op.griddemote ? op.griddemote : &empty; break;
        case DL_GROUPKEY:   p.groupkey   = op.groupkey;   break;
        default: break;
        }
        pack(&p.base);
        return out;
    }
    HubAppPdu p = HUB_APP_PDU__INIT;
    SysopCmd sc = SYSOP_CMD__INIT;
    p.pdu_case = (HubAppPdu__PduCase) op.cmd_case;
    switch (op.cmd_case) {
    case DL_OPERATION:    p.operation    = op.operation;    break;
    case DL_CLIENTCONFIG: p.clientconfig = op.clientconfig; break;
    case DL_COVERCONFIG:  p.coverconfig  = op.coverconfig;  break;
    case DL_TIMESYNC:     p.timesync     = op.timesync;     break;
    case DL_SCHEDULE:     p.schedule     = op.schedule;     break;
    case DL_SYSOP:        sc.op = op.sysop; sc.cmd_id = g_sysop_cmd_id; p.sysop = &sc; break;
    default: break;
    }
    pack(&p.base);
    return out;
}

macwire::WireHdr dl_wire_hdr(const DlHdr &h, DownlinkCase c, macwire::Auth a) {
    macwire::WireHdr w;
    uint8_t flags = dl_ack_req(c) ? macwire::kFlagAckReq : 0;
    if (h.onmark) flags |= macwire::kFlagOnMark;
    if (h.firestamped) {
        flags |= macwire::kFlagStamped;
        w.fire_round     = h.fireround & macwire::kU24Max;
        w.fire_offset_us = h.fireoffsetus & macwire::kU24Max;
    }
    w.flags     = macwire::withAuth(flags, a);
    w.dst       = (uint8_t) h.destaddress;
    w.src       = (uint8_t) h.senderaddress;
    w.subnet    = (uint8_t) h.destsubnet;
    w.fcnt      = h.fcnt;
    w.port      = dl_port(c);
    w.burst_idx = (uint8_t) h.burstindex;
    w.burst_cnt = (uint8_t) h.burstcount;
    return w;
}

// Node review N10 (node d3eb776): a node WITHOUT a session accepts in the
// clear only the provisioning frames (ClientConfig, CoverConfig, GridSync)
// plus LOGIN / GridBeacon / GridDemote. Tests whose subject is a command's
// effect (not the plaintext gate) therefore run in a session
// (RealNodeFixture::useSession), and pack_op then seals every frame the hub
// seals in a session, under the node's own current keys.
struct AutoSeal {
    CmdDispatcherTestPeer *disp{nullptr};
    uint32_t       nonce{0};
};
AutoSeal g_auto_seal;
std::vector<uint8_t> seal_op(CmdDispatcherTestPeer &disp, const DownlinkView &inner, const DlHdr &h,
                             uint32_t nonce);
bool sealed_in_session(DownlinkCase c) {
    return c != DL_LOGIN && c != DL_GRIDBEACON && c != DL_GRIDDEMOTE;
}

// A plaintext downlink (AUTH = NONE), or a LOGIN under K_AUTH -- or, inside
// useSession(), the frame sealed as the hub seals it in a session.
std::vector<uint8_t> pack_op(const DlMsg &op) {
    static const DlHdr none{};
    const DlHdr &h = op.header ? *op.header : none;
    if (g_auto_seal.disp != nullptr && sealed_in_session(op.cmd_case))
        return seal_op(*g_auto_seal.disp, op, h, g_auto_seal.nonce);
    if (op.cmd_case == DL_LOGIN)
        return proto_sim::v1_kauth_frame(/*downlink=*/true, dl_wire_hdr(h, DL_LOGIN, macwire::Auth::KAuth),
                                         dl_body(op));
    return proto_sim::v1_plain_frame(dl_wire_hdr(h, op.cmd_case, macwire::Auth::None), dl_body(op));
}

// `inner` sealed (AUTH = SESSION) under the node's current session keys, as
// the hub seals it for session id `nonce` (the LOGIN's hub_nonce).
std::vector<uint8_t> seal_op(CmdDispatcherTestPeer &disp, const DownlinkView &inner, const DlHdr &h,
                             uint32_t nonce) {
    const macwire::WireHdr w = dl_wire_hdr(h, inner.cmd_case, macwire::Auth::Session);
    const std::vector<uint8_t> body = dl_body(inner);
    std::vector<uint8_t> f = proto_sim::v1_plain_frame(w, body);   // header || body || tag room
    const size_t hlen = macwire::headerLen(w);
    uint8_t iv[framecrypto::kCtrBlockBytes];
    framecrypto::buildCtrInitialBlock(nonce, (uint8_t) h.destaddress, /*downlink=*/true, h.fcnt, 0, iv);
    if (!body.empty() && !disp.ctrEncryptForTest(iv, body.data(), body.size(), f.data() + hlen))
        ADD_FAILURE() << "seal_op: no session keys on disp (missing/mismatched LOGIN?)";
    std::vector<uint8_t> mi(macwire::kMacInputPrefixBytes);
    macwire::buildMacInputPrefix(mi.data(), /*downlink=*/true, nonce);
    mi.insert(mi.end(), f.begin(), f.end() - macwire::kTagBytes);
    if (!disp.cmacComputeForTest(mi.data(), mi.size(), f.data() + f.size() - macwire::kTagBytes,
                                 macwire::kTagBytes))
        ADD_FAILURE() << "seal_op: no session keys on disp (missing/mismatched LOGIN?)";
    return f;
}

// A mark belongs to the window it was armed for (review finding 5), and these tests
// exercise the counter and the demotion ladder rather than the windows: one constant
// generation says "the same window each time", which is what they mean.
constexpr uint8_t kTestWindowGen = 1;

std::vector<uint8_t> pack_login_op(uint32_t msgid, uint32_t nonce,
                                   bool hub_rebooted = false) {
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress   = kNodeAddr;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = kHubAddr;
    hdr.fcnt         = msgid;
    op.header         = &hdr;

    LoginMsg login     = LOGIN_MSG__INIT;
    login.nonce        = nonce;
    login.hub_rebooted = hub_rebooted;
    // LOGIN is authenticated by the frame's K_AUTH tag (spec 4.3), which
    // pack_op computes over every byte, so the real handleLogin accepts it.
    op.cmd_case    = DL_LOGIN;
    op.login       = &login;

    std::vector<uint8_t> out = pack_op(op);
    return out;
}

// The mark-hit gate is TWO guards in series: the unknown-window sentinel, then
// the generation match. Host-injected frames never travel through rx_buffer_t,
// so last_rx_window_gen_ stays kNoWindowGen and the sentinel rejects them before
// the unicast check is reached. A mutant restoring `if (mine)` therefore
// SURVIVED (2026-09-20): the test could not see the behaviour it named.
// Exposing the member lets a test neutralise one guard to isolate the other.
struct NodeProbe : CmdDispatcherTestPeer {
    NodeProbe(MotorCtrl *m, SystemCtrl *s, LoraInterface *l,
              portMUX_TYPE &mm, portMUX_TYPE &bm)
        : CmdDispatcherTestPeer(m, s, l, mm, bm) {}
    using CmdDispatcherTestPeer::mac_ping_seq_hw_;       // the MAC ping high-water mark
    // What the HUB was last told, as distinct from what the console last saw.
    // The flicker test has to assert the state the hub ends up believing, and
    // that reason travels inside the beacon BODY (built later, in
    // processTxCommand) rather than in the queued command's arg — so without
    // this the test could only assert that *a* beacon went out, which is not
    // the property "the last state wins" at all.
    // What the HUB was last told now lives in an RTC_DATA_ATTR static, read
    // through CmdDispatcher::lastReasonAnnounced(). It moved out of the class
    // because as a plain member every deep-sleep wake reset it, so the node
    // announced on every wake and then sent its check-in beacon as well —
    // two uplinks for one fact, measured on fw 1.1.2 and again on 1.1.3.
    using CmdDispatcherTestPeer::simulateWakeForTest;
    using CmdDispatcherTestPeer::packUplinkFrame_;   // the v1 seal point, for the msgid guard
};

struct RealNodeFixture : public ::testing::Test {
    MotorCtrl     mot;
    SystemCtrl    sys;
    LoraInterface lif;
    portMUX_TYPE  motorMux{};
    portMUX_TYPE  buttonMux{};
    NodeProbe     disp{&mot, &sys, &lif, motorMux, buttonMux};

    void SetUp() override {
        // Production initialises PSA Crypto in app_main ("PSA Crypto subsystem
        // initialised"). The harness constructs CmdDispatcher directly, so
        // without this every key import fails and decrypt_payload_gcm bails
        // with "PSA key not available".
        ASSERT_EQ(psa_crypto_init(), PSA_SUCCESS);

        // Production CmdDispatcher::onReceiveNew expects the node to know
        // its own address (CLIENTCONFIG path was already exercised).
        sys.setAddress(kNodeAddr, kSubnet);

        // Pin the simulated factory MAC so any code reading
        // esp_read_mac() sees this node's identity.
        uint8_t mac[6] = {
            (uint8_t)((kNodeMac >> 40) & 0xFF),
            (uint8_t)((kNodeMac >> 32) & 0xFF),
            (uint8_t)((kNodeMac >> 24) & 0xFF),
            (uint8_t)((kNodeMac >> 16) & 0xFF),
            (uint8_t)((kNodeMac >>  8) & 0xFF),
            (uint8_t)( kNodeMac        & 0xFF),
        };
        proto_sim_set_factory_mac(mac);

        // A COLD BOOT for the mode-announce state.
        //
        // It lives in RTC_DATA_ATTR, which the host shim defines away, so it is
        // process-lifetime state shared by every test in this binary — the
        // hazard the README already records ("one existing test leaves the
        // interactive override set to 'interactive forever', which suppresses
        // auto mode in every test defined after it"). Every witness here
        // assumes a clean 0xFF start, so each gets one explicitly.
        //
        // A test that wants a WAKE rather than a cold boot calls
        // simulateWakeForTest() instead: that clears what plain RAM loses and
        // keeps what RTC_DATA_ATTR retains, which is the distinction the bench
        // failed to model when it passed a fix that does nothing on hardware.
        CmdDispatcherTestPeer::resetModeAnnounceState();
        g_auto_seal = AutoSeal{};
    }

    void TearDown() override { g_auto_seal = AutoSeal{}; }

    // The node holds a session (a LOGIN under K_AUTH, FCNT 1) and every later
    // pack_op frame is sealed under its keys, as the hub sends in a session.
    // The LOGIN's own uplink is drained so a test sees only what it causes.
    static constexpr uint32_t kAutoSessionNonce = 0x5E55AA01u;
    void useSession() {
        auto login = pack_login_op(/*msgid=*/1, kAutoSessionNonce);
        disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
        ASSERT_GE(disp.sessionGenerationForTest(), 1u) << "useSession: the LOGIN derived no keys";
        CmdDispatcher::tx_command_t drain{};
        while (xQueueReceive(disp.txCmdQueueNew, &drain, 0) == pdTRUE) {}
        g_auto_seal.disp  = &disp;
        g_auto_seal.nonce = kAutoSessionNonce;
    }

    // Pump one item off the TX queue and execute one iteration of
    // processTxCommand-equivalent send logic. We do this by hand because
    // tasks are not spawned.
    void run_one_tx_step() {
        // Production processTxCommand pulls from txCmdQueueNew, builds
        // the LoraClientResponseMessage, and calls send_tx_buffer.
        // We mirror that minimal flow here so the encrypted-path code in
        // pack_response_message() runs.
        // The dispatcher's setStatus(SYSCMD_AVAILABLE) (called from inside
        // onReceiveNew for CMD_LOGIN) pushed an entry into txCmdQueueNew.
        // We trigger one drain by calling processTxCommand once-equivalent —
        // but the real method runs forever. Use sendAvailable's *result*
        // by directly invoking its tail through the queue mechanism.
        // For simplicity: the real CmdDispatcher::sendAvailable already
        // enqueued. We need to make processTxCommand drain it once.
        // The cleanest way: call setStatus(... AVAILABLE) ourselves and
        // then peek the queue ourselves.
        // — left as exercise; this test asserts the side effect of
        // onReceiveNew(LOGIN) directly: peer counter + sendAvailable
        // enqueue.
    }
};

TEST_F(RealNodeFixture, CmdLoginResetsCountersAndStoresNonce) {
    const uint32_t kHubNonce = 0xCAFEBABEu;

    // Pre-set rx_message_id_ to something non-zero so we can verify the
    // CMD_LOGIN handler explicitly resets it.
    // Production CmdDispatcher.cpp:1229-1230 does:
    //     this->tx_message_id_ = 0;
    //     this->rx_message_id_ = 0;
    // We can't directly read these protected members, but we can
    // observe: after CMD_LOGIN, sendAvailable is enqueued in
    // txCmdQueueNew. Verify the queue has exactly one item.
    EXPECT_EQ(uxQueueMessagesWaiting(disp.txCmdQueueNew), 0u);

    auto bytes = pack_login_op(/*msgid=*/1, kHubNonce);
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));

    // CMD_LOGIN enqueues TWO things, in this order:
    //   1. the wake BEACON — this is the first moment it can be sent, because
    //      the login just reset both sides' msgid counters. Sent any earlier
    //      (at boot, during register->login) the hub rejects it as "duplicate
    //      or old message ID" against its NVS-restored rx counter, and then
    //      never learns our clock or schedule version.
    //   2. the AVAILABLE ack — without it the hub never sees login_acked.
    EXPECT_EQ(uxQueueMessagesWaiting(disp.txCmdQueueNew), 2u)
        << "CMD_LOGIN must enqueue the wake beacon AND the AVAILABLE ack";

    CmdDispatcher::tx_command_t first{}, second{};
    ASSERT_EQ(xQueueReceive(disp.txCmdQueueNew, &first, 0), pdTRUE);
    ASSERT_EQ(xQueueReceive(disp.txCmdQueueNew, &second, 0), pdTRUE);
    EXPECT_EQ(first.cmd, (blinds_syscmd_base_t) BlindsStatusCmd::SYSCMD_BEACON)
        << "the beacon must go out on the login path";
    EXPECT_EQ(second.cmd, (blinds_syscmd_base_t) BlindsStatusCmd::SYSCMD_AVAILABLE);
    // Put one back so the rate-limit assertion below still has a baseline.
    xQueueSend(disp.txCmdQueueNew, &second, 0);

    // destAddress is set to the hub's senderaddress (=0xFF) by the
    // CMD_LOGIN handler at CmdDispatcher.cpp:1237.
    EXPECT_EQ(disp.uplinkAddress(), kHubAddr);
    EXPECT_EQ(disp.uplinkSubnet(), kSubnet);

    // The base nonce must be stored under the hub's address. We don't
    // have a public getter; use the friend-style invariant: a second
    // CMD_LOGIN within 5 s must be rate-limited (returns without
    // touching the queue).
    auto bytes2 = pack_login_op(/*msgid=*/1, /*nonce=*/0xDEADBEEFu);
    disp.onReceiveNew(bytes2.data(), static_cast<int>(bytes2.size()));

    EXPECT_EQ(uxQueueMessagesWaiting(disp.txCmdQueueNew), 1u)
        << "Second CMD_LOGIN within 5 s must be rate-limited "
           "(LOGIN_RATE_LIMIT_MS = 5000) — otherwise a rogue can reset "
           "frame counters at will. (Production CmdDispatcher.cpp:1215)";
}

// Tier 3 (mac-separation-implementation-plan.md section 2(b), step 2): the
// hub's own retry of a LOGIN it already got answered (SAME hub_nonce) must
// resend the opening uplink WITHOUT resetting counters or re-deriving keys
// — resetting here is what let the hub's retry path force real nonce reuse
// (U2/F3). Proven directly: a msgid already consumed before the retry must
// still be refused as a replay afterwards, which only holds if rx_message_id_
// was never zeroed.
TEST_F(RealNodeFixture, CmdLoginRetryOfTheSameSessionDoesNotResetCounters) {
    proto_sim_timer_reset();
    constexpr uint32_t kHubNonce = 0x13572468u;

    auto login = pack_login_op(/*msgid=*/1, kHubNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    ASSERT_EQ(disp.sessionGenerationForTest(), 1u)
        << "precondition: the first LOGIN must derive session keys";
    CmdDispatcher::tx_command_t drain{};
    while (xQueueReceive(disp.txCmdQueueNew, &drain, 0) == pdTRUE) {}

    // Consume rx msgid 5 via an ordinary command. The node now holds a
    // session, so its plaintext gate refuses an unencrypted command — build
    // one the way encrypt_op() does, under the node's own CURRENT session
    // keys (ctrEncryptForTest/cmacComputeForTest), since only the node knows
    // the node_nonce handleLogin generated.
    DlMsg inner_op;
    LoraCoverOperation covop = LORA_COVER_OPERATION__INIT;
    covop.covop_case = LORA_COVER_OPERATION__COVOP_OPERATION;
    covop.operation  = COV_OPERATION__CMD_STOP;
    inner_op.cmd_case  = DL_OPERATION;
    inner_op.operation = &covop;
    constexpr uint32_t kOpMsgId = 5;
    DlHdr op_hdr;
    op_hdr.destaddress   = kNodeAddr;
    op_hdr.destsubnet    = kSubnet;
    op_hdr.senderaddress = kHubAddr;
    op_hdr.fcnt         = kOpMsgId;
    std::vector<uint8_t> op_bytes = seal_op(disp, inner_op, op_hdr, kHubNonce);
    disp.onReceiveNew(op_bytes.data(), static_cast<int>(op_bytes.size()));
    ASSERT_EQ(disp.rxFcntForTest(), 5u) << "precondition: msgid 5 was accepted";
    CmdDispatcher::tx_command_t rx_drain{};
    while (xQueueReceive(disp.rxCmdQueueNew, &rx_drain, 0) == pdTRUE) {}
    while (xQueueReceive(disp.txCmdQueueNew, &rx_drain, 0) == pdTRUE) {}

    // Past the 5 s LOGIN rate limit, the hub retries the SAME LOGIN (same
    // hub_nonce) — e.g. because it never saw the AVAILABLE ack.
    proto_sim_timer_advance_us(6'000'000);
    auto retry = pack_login_op(/*msgid=*/1, kHubNonce);
    disp.onReceiveNew(retry.data(), static_cast<int>(retry.size()));

    EXPECT_EQ(disp.sessionGenerationForTest(), 1u)
        << "a retry of the live session must not re-derive K_enc/K_mac";
    EXPECT_EQ(disp.rxFcntForTest(), 5u)
        << "a retry of the live session must not reset rx_message_id_";
    EXPECT_EQ(uxQueueMessagesWaiting(disp.txCmdQueueNew), 2u)
        << "the retry must still resend the beacon + AVAILABLE ack";

    // The clinching proof: msgid 5 again must still be refused as a replay —
    // it would be freely accepted (5 > 0) if the retry had reset the counter.
    disp.onReceiveNew(op_bytes.data(), static_cast<int>(op_bytes.size()));
    EXPECT_EQ(uxQueueMessagesWaiting(disp.rxCmdQueueNew), 0u)
        << "msgid 5 must still be a replay after the retry";
}

TEST_F(RealNodeFixture, CmdOperationReplayRejected) {
    useSession();   // node N10: commands need a session
    // CMD_OPEN with msgid=1, then again with msgid=1.
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress = kNodeAddr;
    hdr.destsubnet = kSubnet;
    hdr.senderaddress = kHubAddr;
    hdr.fcnt = 1;
    op.header = &hdr;

    LoraCoverOperation covop = LORA_COVER_OPERATION__INIT;
    covop.covop_case = LORA_COVER_OPERATION__COVOP_OPERATION;
    covop.operation  = COV_OPERATION__CMD_OPEN;
    op.cmd_case  = DL_OPERATION;
    op.operation = &covop;

    std::vector<uint8_t> bytes = pack_op(op);

    // First delivery: motor command queued.
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));
    EXPECT_EQ(uxQueueMessagesWaiting(disp.rxCmdQueueNew), 1u);

    // Replay with same msgid: must be rejected.
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));
    EXPECT_EQ(uxQueueMessagesWaiting(disp.rxCmdQueueNew), 1u)
        << "Replayed CMD_OPEN with the same msgid must be silently dropped — "
           "rx_message_id_ check at CmdDispatcher.cpp:1044.";
}

// Regression test for the cross-node CMD_LOGIN interference the harness
// surfaced: production used to skip the destAddress check for LOGIN, so a
// LoginMsg destined for addr 17 would also reset node 18's counters and
// install an unrelated base nonce on node 18 — even though node 18's reply
// would be ignored by the hub's address filter, the wrong-nonce state on
// node 18 broke any subsequent legitimate handshake.
//
// Fix: CmdDispatcher.cpp now applies the destAddress check to LOGIN.
TEST_F(RealNodeFixture, CmdLoginDestinedForDifferentNodeIsIgnored) {
    const uint32_t kHubNonce = 0xC0DEFEEDu;

    // Hub sends LoginMsg with destAddress=17 (NOT us — we are 18).
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress   = 17;             // ← addressed to a DIFFERENT node
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = kHubAddr;
    hdr.fcnt         = 1;
    op.header         = &hdr;

    LoginMsg login = LOGIN_MSG__INIT;
    login.nonce    = kHubNonce;
    op.cmd_case    = DL_LOGIN;
    op.login       = &login;

    std::vector<uint8_t> bytes = pack_op(op);

    EXPECT_EQ(uxQueueMessagesWaiting(disp.txCmdQueueNew), 0u);

    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));

    EXPECT_EQ(uxQueueMessagesWaiting(disp.txCmdQueueNew), 0u)
        << "LoginMsg addressed to addr 17 must NOT enqueue an AVAILABLE ack "
           "on the node with cfgAddress=18. If it does, the destAddress "
           "filter for LOGIN regressed and every node within radio range "
           "would re-handshake on every per-node login challenge.";
}

// CoverConfig with full geometry must populate SystemCtrl + MotorCtrl
// roll-geometry state (only when all three floats are non-zero —
// production CmdDispatcher.cpp:1291).
TEST_F(RealNodeFixture, CmdCoverConfigAppliesGeometry) {
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress   = kNodeAddr;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = kHubAddr;
    hdr.fcnt         = 1;
    op.header         = &hdr;

    CoverConfig cc = COVER_CONFIG__INIT;
    cc.opentime          = 60;
    cc.closetime         = 65;
    cc.blindheightmm     = 2000.0f;
    cc.axlediametermm    = 60.0f;
    cc.blindthicknessmm  = 8.0f;
    op.cmd_case    = DL_COVERCONFIG;
    op.coverconfig = &cc;

    std::vector<uint8_t> bytes = pack_op(op);

    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));

    EXPECT_EQ(sys.open_time_s(),  60u);
    EXPECT_EQ(sys.close_time_s(), 65u);
    EXPECT_TRUE(sys.geometry_set())
        << "Real CMD_COVERCONFIG handler must apply geometry when all "
           "three floats are non-zero (production guard at 1291).";
    EXPECT_FLOAT_EQ(sys.height_mm(),    2000.0f);
    EXPECT_FLOAT_EQ(sys.axle_mm(),        60.0f);
    EXPECT_FLOAT_EQ(sys.thickness_mm(),    8.0f);
    EXPECT_TRUE(mot.geometry_set())
        << "Real CMD_COVERCONFIG handler must also push geometry to "
           "MotorCtrl::setRollGeometry().";
}

// CoverConfig with one zero geometry field must NOT apply ANY of them
// (atomic guard — production CmdDispatcher.cpp:1291 requires all three
// non-zero). Documents the "partial = unset" production behaviour.
// Ported from the retired model scenario cover_config_test (G2, 2026-11-08):
// all-zero geometry is the proto3 'unset' encoding, so it must leave the
// geometry the node already holds alone rather than wipe it.
TEST_F(RealNodeFixture, CmdCoverConfigAllZeroGeometryKeepsTheStoredGeometry) {
    auto send = [&](float h, float a, float t, uint32_t msgid) {
        DlMsg op;
        DlHdr hdr;
        hdr.destaddress   = kNodeAddr;
        hdr.destsubnet    = kSubnet;
        hdr.senderaddress = kHubAddr;
        hdr.fcnt         = msgid;
        op.header         = &hdr;
        CoverConfig cc = COVER_CONFIG__INIT;
        cc.opentime         = 60;
        cc.closetime        = 65;
        cc.blindheightmm    = h;
        cc.axlediametermm   = a;
        cc.blindthicknessmm = t;
        op.cmd_case    = DL_COVERCONFIG;
        op.coverconfig = &cc;
        std::vector<uint8_t> bytes = pack_op(op);
        disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));
    };
    send(2000.0f, 60.0f, 8.0f, /*msgid=*/1);
    ASSERT_TRUE(sys.geometry_set()) << "precondition: geometry installed";
    send(0.0f, 0.0f, 0.0f, /*msgid=*/2);
    EXPECT_FLOAT_EQ(sys.height_mm(),    2000.0f) << "an unset geometry is not a zero geometry";
    EXPECT_FLOAT_EQ(sys.axle_mm(),        60.0f);
    EXPECT_FLOAT_EQ(sys.thickness_mm(),    8.0f);
}

TEST_F(RealNodeFixture, CmdCoverConfigRejectsPartialGeometry) {
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress = kNodeAddr;
    hdr.senderaddress = kHubAddr;
    hdr.fcnt = 1;
    op.header = &hdr;

    CoverConfig cc = COVER_CONFIG__INIT;
    cc.opentime         = 60;
    cc.closetime        = 65;
    cc.blindheightmm    = 2000.0f;
    cc.axlediametermm   = 60.0f;
    cc.blindthicknessmm = 0.0f;   // ← one field zero (proto3 unset)
    op.cmd_case    = DL_COVERCONFIG;
    op.coverconfig = &cc;

    std::vector<uint8_t> bytes = pack_op(op);

    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));

    EXPECT_EQ(sys.open_time_s(),  60u)
        << "a real duration is applied — the zero guard added 2026-09-22 only "
           "refuses zeros, it must not make the node unconfigurable";
    EXPECT_EQ(sys.close_time_s(), 65u);
    EXPECT_FALSE(sys.geometry_set())
        << "Partial geometry must be all-or-nothing — applying height+axle "
           "but leaving thickness at the firmware default would silently "
           "produce a position calculation error.";
}

// ---------------------------------------------------------------------------
// The travel-duration zero guard, against the REAL handler.
//
// MEASURED 2026-09-22. Node 2 (fw 1.1.4) held
// "motorOpenDuration":0,"motorCloseDuration":0 in config.txt and every move was
// instant:  MOTCMD_FULL_DOWN -> position 1.000000 -> 0.000000 after ~1 s of
// actual motion. runMsForMove() returns the configured duration for a full
// move, so a zero fires the move timer at once and the FULLY_* TIMER
// transition SNAPS the position to an extreme. The other node reported
// "closed" from a blind stopped at 80 %.
//
// openTime/closeTime were the ONLY fields in CoverConfig applied
// unconditionally; batteryInterval and the roll geometry already treated 0 as
// the proto3 "unset" encoding.
// ---------------------------------------------------------------------------
TEST_F(RealNodeFixture, CmdCoverConfigRefusesZeroTravelDurations) {
    auto send = [&](uint32_t open_s, uint32_t close_s, uint32_t msgid) {
        DlMsg op;
        DlHdr hdr;
        hdr.destaddress   = kNodeAddr;
        hdr.destsubnet    = kSubnet;
        hdr.senderaddress = kHubAddr;
        hdr.fcnt         = msgid;
        op.header         = &hdr;

        CoverConfig cc = COVER_CONFIG__INIT;
        cc.opentime         = open_s;
        cc.closetime        = close_s;
        cc.blindheightmm    = 2000.0f;
        cc.axlediametermm   = 60.0f;
        cc.blindthicknessmm = 8.0f;
        op.cmd_case    = DL_COVERCONFIG;
        op.coverconfig = &cc;

        std::vector<uint8_t> bytes = pack_op(op);
        disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));
    };

    // The node must first HOLD real durations: "a zero is refused" says nothing
    // about a node that never had any.
    send(60, 65, /*msgid=*/1);
    ASSERT_EQ(sys.open_time_s(),  60u) << "precondition: durations installed";
    ASSERT_EQ(mot.open_time_s(),  60u) << "precondition: motor got them too";

    // Now a CoverConfig that leaves openTime/closeTime unset. On the wire that
    // is indistinguishable from an explicit zero.
    send(0, 0, /*msgid=*/2);

    EXPECT_EQ(sys.open_time_s(),  60u)
        << "a zero openTime is proto3 'unset', not a duration";
    EXPECT_EQ(sys.close_time_s(), 65u)
        << "this is the one that reported 'closed' from a blind that had "
           "barely moved";

    // BOTH sinks, deliberately. handleCoverConfig calls setTimes() AND
    // setRuntime(); a guard applied to only one would leave the stored config
    // correct while the live motor still ran on zero for the rest of the
    // session — which is exactly the state node 2 was in.
    EXPECT_EQ(mot.open_time_s(),  60u)
        << "the LIVE motor duration must be guarded too, not just the "
           "persisted config";
    EXPECT_EQ(mot.close_time_s(), 65u);
}

TEST_F(RealNodeFixture, CmdCoverConfigStillAppliesRealTravelDurations) {
    // The half a "always keep what we have" mutant breaks: a stopwatch
    // recalibration must still reach the node, and one zero must not drag its
    // non-zero partner down with it.
    auto send = [&](uint32_t open_s, uint32_t close_s, uint32_t msgid) {
        DlMsg op;
        DlHdr hdr;
        hdr.destaddress   = kNodeAddr;
        hdr.destsubnet    = kSubnet;
        hdr.senderaddress = kHubAddr;
        hdr.fcnt         = msgid;
        op.header         = &hdr;

        CoverConfig cc = COVER_CONFIG__INIT;
        cc.opentime         = open_s;
        cc.closetime        = close_s;
        cc.blindheightmm    = 2000.0f;
        cc.axlediametermm   = 60.0f;
        cc.blindthicknessmm = 8.0f;
        op.cmd_case    = DL_COVERCONFIG;
        op.coverconfig = &cc;

        std::vector<uint8_t> bytes = pack_op(op);
        disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));
    };

    send(60, 65, /*msgid=*/1);
    ASSERT_EQ(sys.open_time_s(), 60u);

    send(38, 36, /*msgid=*/2);
    EXPECT_EQ(sys.open_time_s(),  38u) << "recalibration must reach the node";
    EXPECT_EQ(sys.close_time_s(), 36u);
    EXPECT_EQ(mot.open_time_s(),  38u) << "and reach the motor this session";

    // One zero must not clobber its non-zero partner. Unlike geometry, which is
    // all-or-nothing, the two durations are independent.
    send(42, 0, /*msgid=*/3);
    EXPECT_EQ(sys.open_time_s(),  42u) << "the real openTime is applied";
    EXPECT_EQ(sys.close_time_s(), 36u) << "the zero closeTime keeps its stored value";
}

namespace {
std::vector<uint8_t> plaintextClientConfigFor(uint64_t mac, uint32_t addr, uint32_t msgid) {
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress   = 18;
    hdr.senderaddress = 1;
    hdr.fcnt         = msgid;
    op.header         = &hdr;
    ClientConfig cc = CLIENT_CONFIG__INIT;
    cc.mac_addr = mac;
    cc.addr     = addr;
    cc.subnt    = 2;
    op.cmd_case     = DL_CLIENTCONFIG;
    op.clientconfig = &cc;
    std::vector<uint8_t> bytes = pack_op(op);
    return bytes;
}
void pinFactoryMac(uint64_t mac) {
    uint8_t b[6];
    for (int i = 0; i < 6; ++i) b[i] = static_cast<uint8_t>((mac >> (40 - 8 * i)) & 0xFF);
    proto_sim_set_factory_mac(b);
}
}  // namespace

// Measured 2026-09-15 on node 2 (fw 1.0.85): a reset during a config save left
// config.txt empty (address 0) while the session survived in NVS. The hub pushed
// ClientConfig in the clear, as REGISTER(needs_config) asks, and the node refused
// every copy as "plaintext while holding a session" — stranded for good.
TEST(RealCmdDispatcherFresh, AnUnprovisionedNodeWithAStaleSessionStillAcceptsItsConfig) {
    MotorCtrl     mot;
    SystemCtrl    sys;          // cfgAddress=0: config lost
    LoraInterface lif;
    portMUX_TYPE  motorMux{}, buttonMux{};
    CmdDispatcherTestPeer disp(&mot, &sys, &lif, motorMux, buttonMux);
    constexpr uint64_t kMac = 0xCAFEBABEFEEDULL;
    pinFactoryMac(kMac);
    disp.setSessionIdForTest(1, 0xABCDEF01);   // the session NVS restored
    ASSERT_EQ(sys.getConfigAddress(), 0u);

    auto cfg = plaintextClientConfigFor(kMac, 18, 5);
    disp.onReceiveNew(cfg.data(), static_cast<int>(cfg.size()));
    EXPECT_EQ(sys.getConfigAddress(), 18u)
        << "a node with no address has no provisioning for a session to protect";
}

TEST(RealCmdDispatcherFresh, AProvisionedNodeWithASessionStillRefusesPlaintextConfig) {
    MotorCtrl     mot;
    SystemCtrl    sys;
    sys.setAddress(18, 2);      // provisioned
    LoraInterface lif;
    portMUX_TYPE  motorMux{}, buttonMux{};
    CmdDispatcherTestPeer disp(&mot, &sys, &lif, motorMux, buttonMux);
    constexpr uint64_t kMac = 0xCAFEBABEFEEDULL;
    pinFactoryMac(kMac);
    disp.setSessionIdForTest(1, 0xABCDEF01);

    auto cfg = plaintextClientConfigFor(kMac, 42, 5);
    disp.onReceiveNew(cfg.data(), static_cast<int>(cfg.size()));
    EXPECT_EQ(sys.getConfigAddress(), 18u)
        << "the bootstrap exemption must not let plaintext re-address a provisioned node";
}

// A fresh node with cfgAddress=0 must still accept CLIENTCONFIG (the MAC
// inside the message is the gate) and END UP with cfgAddress set. This
// is the first-boot bootstrap path on the real CmdDispatcher.
TEST(RealCmdDispatcherFresh, FreshNodeAcceptsClientConfigByMac) {
    MotorCtrl     mot;
    SystemCtrl    sys;          // unconfigured: cfgAddress=0
    LoraInterface lif;
    portMUX_TYPE  motorMux{}, buttonMux{};
    CmdDispatcherTestPeer disp(&mot, &sys, &lif, motorMux, buttonMux);

    // Pin the simulated factory MAC.
    constexpr uint64_t kFreshMac = 0xCAFEBABEFEEDULL;
    uint8_t mac_bytes[6];
    for (int i = 0; i < 6; ++i)
        mac_bytes[i] = static_cast<uint8_t>((kFreshMac >> (40 - 8 * i)) & 0xFF);
    proto_sim_set_factory_mac(mac_bytes);

    ASSERT_EQ(sys.getConfigAddress(), 0u) << "Sanity: starting unconfigured";

    DlMsg op;
    DlHdr hdr;
    hdr.destaddress   = 18;      // hub-intended address (node has cfgAddress=0)
    hdr.senderaddress = 0xFF;
    hdr.fcnt         = 1;
    op.header         = &hdr;

    ClientConfig cc = CLIENT_CONFIG__INIT;
    cc.mac_addr = kFreshMac;
    cc.addr     = 18;
    cc.subnt    = 2;
    op.cmd_case     = DL_CLIENTCONFIG;
    op.clientconfig = &cc;

    std::vector<uint8_t> bytes = pack_op(op);

    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));

    EXPECT_EQ(sys.getConfigAddress(), 18u)
        << "Fresh boot bootstrap: a node with cfgAddress=0 must accept "
           "CLIENTCONFIG whose MAC matches its factory MAC and apply the "
           "hub-assigned address. The CLIENTCONFIG exception to the "
           "destAddress check is exactly what makes this work.";
}

TEST_F(RealNodeFixture, CmdClientConfigAppliesAddressOnlyForMatchingMac) {
    // CLIENTCONFIG addressed to a DIFFERENT MAC — node must NOT apply.
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress = 17;          // CLIENTCONFIG bypasses destaddr check
    hdr.senderaddress = kHubAddr;
    hdr.fcnt = 1;
    op.header = &hdr;

    ClientConfig cfg = CLIENT_CONFIG__INIT;
    cfg.mac_addr = 0xAABBCCDDEEFFULL;   // wrong MAC
    cfg.addr     = 42;
    cfg.subnt    = 9;
    op.cmd_case     = DL_CLIENTCONFIG;
    op.clientconfig = &cfg;

    std::vector<uint8_t> bytes = pack_op(op);

    const uint8_t addr_before = sys.getConfigAddress();
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));

    EXPECT_EQ(sys.getConfigAddress(), addr_before)
        << "CLIENTCONFIG with a non-matching MAC must NOT change cfgAddress — "
           "this is the multi-node-on-one-air guarantee.";
}

} // namespace

// ---------------------------------------------------------------------------
// P1 — TimeSync. The node has no clock source of its own, so this is the only
// way it ever learns the time. Nothing schedules against it yet; these tests
// pin the behaviour the scheduler will later depend on.
//
// NOTE on what is NOT asserted: the handler calls settimeofday(), which
// requires CAP_SYS_TIME and fails as an unprivileged host user. That failure
// is harmless here — every property the scheduler relies on (validity flag,
// UTC offset, local-time rendering) is independent of whether the host clock
// actually moved, so the tests assert those instead of the wall clock.
// ---------------------------------------------------------------------------

namespace {

// sysop is a plain ClientOperation enum field on the operation message, not a
// nested message — see blinds.proto field 11.
std::vector<uint8_t> pack_sysop_op(uint32_t msgid, ClientOperation what,
                                   uint32_t burst_index = 0, bool on_mark = true) {
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress   = kNodeAddr;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = kHubAddr;
    hdr.fcnt         = msgid;
    // Which copy of the hub's burst this is. Re-stamped per copy by the hub,
    // and the number every phase path has to back out before it stamps a mark.
    hdr.burstindex    = burst_index;
    hdr.burstcount    = 17;
    // Placed on this node's mark: the tests that feed a phase sample through
    // this helper model the hub's placed frames. See the onMark tests for the
    // unplaced case.
    hdr.onmark        = on_mark;
    op.header         = &hdr;

    op.cmd_case = DL_SYSOP;
    op.sysop    = what;

    std::vector<uint8_t> out = pack_op(op);
    return out;
}

std::vector<uint8_t> pack_timesync_op(uint32_t msgid, uint64_t epoch,
                                      int32_t utcoffset, uint64_t dstnext = 0,
                                      uint32_t in_slot_uplinks = 0) {
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress   = kNodeAddr;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = kHubAddr;
    hdr.fcnt         = msgid;
    op.header         = &hdr;

    TimeSync ts  = TIME_SYNC__INIT;
    ts.epoch     = epoch;
    ts.utcoffset = utcoffset;
    ts.dstnext   = dstnext;
    // U-4. Defaults to 0, which is what a hub predating the field sends and
    // what keeps the node in Mode A — so every existing caller keeps the
    // conservative reading without saying anything.
    ts.inslotuplinks = in_slot_uplinks;
    op.cmd_case  = DL_TIMESYNC;
    op.timesync  = &ts;

    std::vector<uint8_t> out = pack_op(op);
    return out;
}

} // namespace

TEST_F(RealNodeFixture, TimeSyncEstablishesClockAndOffset) {
    useSession();   // node N10: commands need a session
    auto frame = pack_timesync_op(/*msgid=*/10, /*epoch=*/1787000000ULL,
                                  /*utcoffset=*/7200);
    disp.onReceiveNew(frame.data(), static_cast<int>(frame.size()));

    EXPECT_TRUE(CmdDispatcher::isClockValid());
    EXPECT_EQ(CmdDispatcher::getUtcOffset(), 7200);
}

TEST_F(RealNodeFixture, TimeSyncRendersLocalWallTime) {
    useSession();   // node N10: commands need a session
    auto frame = pack_timesync_op(/*msgid=*/11, /*epoch=*/1787000000ULL,
                                  /*utcoffset=*/7200);
    disp.onReceiveNew(frame.data(), static_cast<int>(frame.size()));

    // 1787000000 = 2026-08-17 20:53:20 UTC; +2 h (CEST) -> 22:53:20 local.
    char buf[32];
    CmdDispatcher::formatLocalTime(1787000000ULL, buf, sizeof(buf));
    EXPECT_STREQ(buf, "2026-08-17 22:53:20");
}

TEST_F(RealNodeFixture, TimeSyncHandlesNegativeUtcOffset) {
    useSession();   // node N10: commands need a session
    auto frame = pack_timesync_op(/*msgid=*/12, /*epoch=*/1787000000ULL,
                                  /*utcoffset=*/-18000);
    disp.onReceiveNew(frame.data(), static_cast<int>(frame.size()));

    EXPECT_EQ(CmdDispatcher::getUtcOffset(), -18000);
    char buf[32];
    CmdDispatcher::formatLocalTime(1787000000ULL, buf, sizeof(buf));
    // 20:53:20 UTC - 5 h -> 15:53:20 same day.
    EXPECT_STREQ(buf, "2026-08-17 15:53:20");
}

TEST_F(RealNodeFixture, TimeSyncWithZeroEpochIsIgnoredAndKeepsPriorClock) {
    useSession();   // node N10: commands need a session
    // The hub sends epoch 0 only if its OWN clock is invalid. A node that
    // already has a good clock must keep it: a known-stale clock is far better
    // than none, because I8 makes a clockless node refuse to sleep at all.
    auto good = pack_timesync_op(/*msgid=*/20, /*epoch=*/1787000000ULL,
                                 /*utcoffset=*/7200);
    disp.onReceiveNew(good.data(), static_cast<int>(good.size()));
    ASSERT_TRUE(CmdDispatcher::isClockValid());

    auto bad = pack_timesync_op(/*msgid=*/21, /*epoch=*/0, /*utcoffset=*/0);
    disp.onReceiveNew(bad.data(), static_cast<int>(bad.size()));

    EXPECT_TRUE(CmdDispatcher::isClockValid()) << "a zero-epoch TimeSync must not invalidate a good clock";
    EXPECT_EQ(CmdDispatcher::getUtcOffset(), 7200) << "offset must survive an ignored TimeSync";
}

TEST_F(RealNodeFixture, TimeSyncStoresDstNextForLaterUse) {
    useSession();   // node N10: commands need a session
    auto frame = pack_timesync_op(/*msgid=*/30, /*epoch=*/1787000000ULL,
                                  /*utcoffset=*/7200, /*dstnext=*/1793491200ULL);
    disp.onReceiveNew(frame.data(), static_cast<int>(frame.size()));
    EXPECT_EQ(CmdDispatcher::getDstNext(), 1793491200ULL);
}

TEST_F(RealNodeFixture, TimeSyncIsNotAcked) {
    // Deliberate: config pushes are not acked either, and the wake beacon is
    // the designed way for the hub to observe the node's clock. Acking here
    // would spend battery on a redundant transmission, so if an ACK ever shows
    // up on the TX queue this test should be the thing that asks why.
    auto frame = pack_timesync_op(/*msgid=*/40, /*epoch=*/1787000000ULL,
                                  /*utcoffset=*/7200);
    disp.onReceiveNew(frame.data(), static_cast<int>(frame.size()));

    CmdDispatcher::tx_command_t cmd{};
    EXPECT_EQ(xQueueReceive(disp.txCmdQueueNew, &cmd, 0), pdFALSE)
        << "TimeSync must not enqueue a reply";
}

// ---------------------------------------------------------------------------
// P2 — wake beacon. Sent on every boot/wake so the hub learns why the node
// woke, what its clock reads (drift, without a serial cable) and whether the
// login handshake can be skipped.
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, WakeReasonFromTimerIsCheckin) {
    proto_sim_set_wakeup_causes(BIT(ESP_SLEEP_WAKEUP_TIMER));
    EXPECT_EQ(CmdDispatcher::classifyWakeReason(), WAKE_REASON__WAKE_TIMER_CHECKIN);
}

TEST_F(RealNodeFixture, WakeReasonFromExt1IsButton) {
    // Now requires a BUTTON pin in the EXT1 mask, not merely an EXT1 wake:
    // the mask also carries the LoRa DIO lines (F18). This test previously
    // set only the cause bit and so encoded the assumption that any EXT1 wake
    // is a press — which is exactly the bug.
    proto_sim_set_wakeup_causes(BIT(ESP_SLEEP_WAKEUP_EXT1));
    proto_sim_set_ext1_status(1ULL << ctrlButtonUpPin);
    EXPECT_EQ(CmdDispatcher::classifyWakeReason(), WAKE_REASON__WAKE_BUTTON);
    proto_sim_set_wakeup_causes(0);
    proto_sim_set_ext1_status(0);
}

TEST_F(RealNodeFixture, WakeReasonPrefersSleepCauseOverResetReason) {
    // A deep-sleep wake IS a reset as far as esp_reset_reason() is concerned
    // (ESP_RST_DEEPSLEEP), so checking the reset reason first would mislabel
    // every scheduled wake as a boot. The sleep cause must win.
    proto_sim_set_wakeup_causes(BIT(ESP_SLEEP_WAKEUP_TIMER));
    proto_sim_set_reset_reason(ESP_RST_DEEPSLEEP);
    EXPECT_EQ(CmdDispatcher::classifyWakeReason(), WAKE_REASON__WAKE_TIMER_CHECKIN);
    proto_sim_set_reset_reason(ESP_RST_POWERON);
}

TEST_F(RealNodeFixture, WakeReasonFromPowerOnIsBoot) {
    proto_sim_set_wakeup_causes(0);
    proto_sim_set_reset_reason(ESP_RST_POWERON);
    EXPECT_EQ(CmdDispatcher::classifyWakeReason(), WAKE_REASON__WAKE_BOOT);
}

TEST_F(RealNodeFixture, CrashLikeResetsReportUnknownNotBoot) {
    // A node that keeps reporting UNKNOWN is reset-looping. Reporting those as
    // a normal BOOT would hide exactly the failure mode behind the earlier
    // silent battery outage.
    proto_sim_set_wakeup_causes(0);
    for (auto r : {ESP_RST_PANIC, ESP_RST_INT_WDT, ESP_RST_TASK_WDT,
                   ESP_RST_WDT, ESP_RST_BROWNOUT}) {
        proto_sim_set_reset_reason(r);
        EXPECT_EQ(CmdDispatcher::classifyWakeReason(), WAKE_REASON__WAKE_UNKNOWN)
            << "reset reason " << (int) r << " must not look like a clean boot";
    }
    proto_sim_set_reset_reason(ESP_RST_POWERON);
}

TEST_F(RealNodeFixture, BeaconIsQueuedWithTheGivenReason) {
    disp.sendWakeBeacon(WAKE_REASON__WAKE_BUTTON);

    CmdDispatcher::tx_command_t cmd{};
    ASSERT_EQ(xQueueReceive(disp.txCmdQueueNew, &cmd, 0), pdTRUE)
        << "sendWakeBeacon must enqueue a TX command";
    EXPECT_EQ(cmd.cmd, (blinds_syscmd_base_t) BlindsStatusCmd::SYSCMD_BEACON);
    EXPECT_EQ(cmd.arg, (uint32_t) WAKE_REASON__WAKE_BUTTON)
        << "the wake reason must travel WITH the queued command — a shared "
           "slot could be overwritten before the TX task reads it";
}

TEST_F(RealNodeFixture, BeaconCarriesClockOnlyWhenValid) {
    useSession();   // node N10: commands need a session
    // I8's precondition: a node that has never been told the time must say so,
    // rather than reporting epoch 0 as if it were a real clock. The hub uses
    // this to decide whether the offset it computes means anything.
    auto ts = pack_timesync_op(/*msgid=*/60, /*epoch=*/1787000000ULL,
                               /*utcoffset=*/7200);
    disp.onReceiveNew(ts.data(), static_cast<int>(ts.size()));
    ASSERT_TRUE(CmdDispatcher::isClockValid());

    disp.sendWakeBeacon(WAKE_REASON__WAKE_BOOT);
    CmdDispatcher::tx_command_t cmd{};
    ASSERT_EQ(xQueueReceive(disp.txCmdQueueNew, &cmd, 0), pdTRUE);
    EXPECT_EQ(cmd.cmd, (blinds_syscmd_base_t) BlindsStatusCmd::SYSCMD_BEACON);
    // The beacon body is built inside processTxCommand (a FreeRTOS task that
    // the harness does not spawn), so the clock-validity plumbing is asserted
    // through the accessor the beacon reads from.
    EXPECT_TRUE(CmdDispatcher::isClockValid());
}

// The test that used to live here asserted kFirmwareVersion == 10014 and
// described itself as the enforcement that "a version bump fails here until
// BOTH are updated". It could not do that: both the constant and the expected
// value were hardcoded, so they could only ever be changed together, and the
// test passed happily while the constant sat at 1.0.14 for three releases.
//
// A guard that requires the thing it guards to be edited in lockstep is not a
// guard. The version is now read from the running image, and the tests for that
// live further down (see the FirmwareVersion suite).

// ---------------------------------------------------------------------------
// P2b — resume-first wake.
//
// The saving: a provisioned node with a live session skips REGISTER -> config
// -> login (~4 s of awake radio) and just sends an encrypted beacon.
//
// The risk being guarded: the hub rebooted while we slept. It holds no nonce,
// cannot decrypt anything we send, and we would sit there believing we are
// connected — a SILENT node, the worst failure this system has. So the resume
// path is always armed with a fallback that re-registers.
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, ResumeFallbackFiresRegisterWhenNothingDecrypts) {
    proto_sim_timer_reset();
    disp.armResumeFallback();
    // TWO timers now: the 12 s REGISTER fallback and the beacon retry ladder
    // that runs inside it (re-send the cheap single frame before escalating to
    // a full handshake). This used to assert 1.
    ASSERT_EQ(proto_sim_timer_armed_count(), 2)
        << "the REGISTER fallback and the beacon retry ladder must both be armed";

    // Drain anything already queued so the assertion below is unambiguous.
    CmdDispatcher::tx_command_t drain{};
    while (xQueueReceive(disp.txCmdQueueNew, &drain, 0) == pdTRUE) {}

    // Hub rebooted: nothing we send can be decrypted, so no downlink ever
    // proves the session. Time passes.
    proto_sim_timer_fire_all();

    // The queue may now hold a re-beacon as well as the REGISTER, and
    // fire_all() gives no ordering guarantee — so scan for the invariant rather
    // than asserting which command happens to be first.
    bool registered = false;
    CmdDispatcher::tx_command_t cmd{};
    while (xQueueReceive(disp.txCmdQueueNew, &cmd, 0) == pdTRUE)
        if (cmd.cmd == (blinds_syscmd_base_t) BlindsStatusCmd::SYSCMD_REGISTER)
            registered = true;

    EXPECT_TRUE(registered)
        << "a resume that was never proven MUST fall back to REGISTER — "
           "otherwise the node is silent until its next wake";
}

TEST_F(RealNodeFixture, ResumeFallbackDoesNotRegisterOnceSessionIsProven) {
    proto_sim_timer_reset();
    disp.armResumeFallback();

    CmdDispatcher::tx_command_t drain{};
    while (xQueueReceive(disp.txCmdQueueNew, &drain, 0) == pdTRUE) {}

    // A downlink decrypted successfully — the hub holds the same base nonce.
    disp.noteSessionProven();
    ASSERT_TRUE(disp.isSessionProven());

    proto_sim_timer_fire_all();

    CmdDispatcher::tx_command_t cmd{};
    EXPECT_EQ(xQueueReceive(disp.txCmdQueueNew, &cmd, 0), pdFALSE)
        << "a proven session must NOT re-register — that would throw away the "
           "~4 s of awake radio the resume path exists to save";
}

TEST_F(RealNodeFixture, ArmingResumeFallbackClearsAnyStaleProof) {
    // session_proven_ survives in the object across wakes; arming must reset it
    // or the second wake would treat the FIRST wake's proof as its own and skip
    // the fallback entirely.
    disp.noteSessionProven();
    ASSERT_TRUE(disp.isSessionProven());

    proto_sim_timer_reset();
    disp.armResumeFallback();
    EXPECT_FALSE(disp.isSessionProven())
        << "arming the fallback must clear stale proof from a previous wake";
}

TEST_F(RealNodeFixture, DecryptedDownlinkProvesSessionEndToEnd) {
    // The real path: a LOGIN establishes the base nonce, then an encrypted
    // downlink arrives and decrypts. That decrypt is what cancels the fallback.
    constexpr uint32_t kNonce = 0xA5A51234;
    auto login = pack_login_op(/*msgid=*/1, kNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));

    proto_sim_timer_reset();
    disp.armResumeFallback();
    ASSERT_FALSE(disp.isSessionProven());

    // Encrypted TimeSync from the hub — the reply a beacon actually triggers.
    TimeSync ts  = TIME_SYNC__INIT;
    ts.epoch     = 1787000000ULL;
    ts.utcoffset = 7200;
    DlMsg inner;
    inner.cmd_case = DL_TIMESYNC;
    inner.timesync = &ts;

    // This test drives a REAL LOGIN into the real node above, so the node
    // derived its own node_nonce via esp_random() -- unobservable from here.
    // seal_op asks the node to seal under its own CURRENT session keys;
    // session_id is the hub_nonce the LOGIN above carried (kNonce).
    constexpr uint32_t kMsgId = 2;
    DlHdr hdr;
    hdr.destaddress   = kNodeAddr;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = kHubAddr;
    hdr.fcnt         = kMsgId;
    std::vector<uint8_t> frame = seal_op(disp, inner, hdr, kNonce);

    disp.onReceiveNew(frame.data(), static_cast<int>(frame.size()));

    EXPECT_TRUE(disp.isSessionProven())
        << "a successfully decrypted downlink must prove the session";
    EXPECT_TRUE(CmdDispatcher::isClockValid()) << "and the TimeSync should have applied";
}

TEST_F(RealNodeFixture, PlaintextDownlinkDoesNotProveSession) {
    // If the hub lost its state it answers in PLAINTEXT (BaseNonceExchange).
    // That must NOT count as proof: the whole point is that we can still be
    // heard. Treating it as proof would cancel the fallback and leave the node
    // half-connected.
    proto_sim_timer_reset();
    disp.armResumeFallback();

    auto login = pack_login_op(/*msgid=*/50, 0xDEADBEEF);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));

    EXPECT_FALSE(disp.isSessionProven())
        << "a plaintext frame must not be mistaken for a working session";
}

// ---------------------------------------------------------------------------
// P3 — automatic mode gating and execution.
//
// The gate matters more than the happy path. A node that sleeps against a
// schedule it cannot evaluate does not fail loudly — it just stops answering,
// possibly for weeks. Every refusal below is a deliberate "stay interactive"
// rather than a guess.
// ---------------------------------------------------------------------------

namespace {

sched::Entry sched_entry(uint16_t minute, uint8_t days,
                         uint8_t action = sched::ACTION_OPEN, bool enabled = true) {
    sched::Entry e;
    e.minuteOfDay = minute;
    e.dayMask     = days;
    e.action      = action;
    e.enabled     = enabled;
    return e;
}

// Give the node a clock via a real CMD_TIMESYNC, the only way it ever gets one.
void give_clock(CmdDispatcherTestPeer &disp, uint32_t msgid, uint64_t epoch, int32_t offset) {
    auto f = pack_timesync_op(msgid, epoch, offset);
    disp.onReceiveNew(f.data(), static_cast<int>(f.size()));
}

} // namespace

TEST_F(RealNodeFixture, AutoModeRefusedWithoutASchedule) {
    // Q9 at runtime: mode can be AUTO while no entry can fire. Sleeping towards
    // nothing would strand the node until its check-in — or forever, if that is
    // disabled too.
    give_clock(disp, 200, 1787000000ULL, 7200);
    sys.setAutoMode(true);
    EXPECT_FALSE(disp.shouldRunAutoMode());
    EXPECT_EQ(disp.computeSleepSeconds(), 0u)
        << "no usable schedule must mean: do not sleep on a schedule";
}

TEST_F(RealNodeFixture, AutoModeRefusedWithAllEntriesDisabled) {
    give_clock(disp, 201, 1787000000ULL, 7200);
    sched::Entry e[] = {sched_entry(450, sched::DAY_ALL, sched::ACTION_OPEN, false)};
    sys.setSchedule(1, 1, 0, 0, 0, 0, 1800, e, 1);
    EXPECT_FALSE(disp.shouldRunAutoMode());
}

TEST_F(RealNodeFixture, AutoModeAcceptedWithClockAndUsableSchedule) {
    useSession();   // node N10: commands need a session
    give_clock(disp, 202, 1787000000ULL, 7200);
    sched::Entry e[] = {sched_entry(450, sched::DAY_ALL)};   // 07:30 daily
    sys.setSchedule(0xABCD, 1, 0, 0, 0, 0, 1800, e, 1);

    EXPECT_TRUE(disp.shouldRunAutoMode());
    EXPECT_NE(disp.computeNextEvent(), 0u);
    EXPECT_GT(disp.computeSleepSeconds(), 0u);
}

TEST_F(RealNodeFixture, AutoModeIgnoredWhenModeIsInteractive) {
    give_clock(disp, 203, 1787000000ULL, 7200);
    sched::Entry e[] = {sched_entry(450, sched::DAY_ALL)};
    sys.setSchedule(1, 0, 0, 0, 0, 0, 1800, e, 1);   // INTERACTIVE
    EXPECT_FALSE(disp.shouldRunAutoMode());
    EXPECT_EQ(disp.computeSleepSeconds(), 0u);
}

TEST_F(RealNodeFixture, SleepIsCappedByTheCheckinInterval) {
    useSession();   // node N10: commands need a session
    // A weekly entry would otherwise mean a week of radio silence, during which
    // no hub-side config change could reach the node at all.
    give_clock(disp, 204, 1787000000ULL, 7200);
    sched::Entry e[] = {sched_entry(450, sched::DAY_MON)};    // weekly
    sys.setSchedule(1, 1, 0, 3600, 0, 0, 1800, e, 1);

    const uint64_t sleep_s = disp.computeSleepSeconds();
    EXPECT_GT(sleep_s, 0u);
    EXPECT_LE(sleep_s, 3600u)
        << "check-in must bound how long hub config can sit unseen";
}

TEST_F(RealNodeFixture, SleepWakesBeaconLeadBeforeTheEvent) {
    useSession();   // node N10: commands need a session
    // I1: wake early, beacon, apply pending config, THEN act — so a schedule
    // edit made an hour ago takes effect on THIS event, cancellation included.
    //
    // NOTE: the epoch handed to TimeSync does NOT become the node's clock here.
    // settimeofday() needs CAP_SYS_TIME and fails for an unprivileged host
    // user, so the node reads the HOST clock; TimeSync only establishes
    // validity and the offset. The assertion is therefore on the invariant
    // (wake == next - lead) measured against the same clock the node used,
    // with a tolerance for the tick between the two reads.
    give_clock(disp, 205, 1787000000ULL, 0);
    sched::Entry e[] = {sched_entry(23 * 60, sched::DAY_ALL)};   // 23:00 UTC
    // check-in disabled, so the schedule alone decides the wake time.
    sys.setSchedule(1, 1, 0, /*checkin=*/0, /*lead=*/30, 0, 1800, e, 1);

    const uint64_t next  = disp.computeNextEvent();
    const uint64_t sleep = disp.computeSleepSeconds();
    ASSERT_NE(next, 0u);
    ASSERT_GT(sleep, 0u);

    struct timeval tv;
    gettimeofday(&tv, nullptr);
    const uint64_t now = static_cast<uint64_t>(tv.tv_sec);

    EXPECT_NEAR(static_cast<double>(now + sleep + 30),
                static_cast<double>(next), 2.0)
        << "must wake at (next - beacon_lead), not at next";
}

TEST_F(RealNodeFixture, ScheduleConfigIsAppliedAndAcked) {
    useSession();   // node N10: commands need a session
    // Unlike TimeSync, a schedule push IS acked: the hub retransmits until
    // acknowledged and must know its pending config actually landed.
    ScheduleEntry e1 = SCHEDULE_ENTRY__INIT;
    e1.minuteofday = 450;              // 07:30
    e1.daymask     = sched::DAY_ALL;
    e1.action      = SCHED_ACTION__SCHED_OPEN;
    ScheduleEntry *entries[] = {&e1};

    ScheduleConfig sc = SCHEDULE_CONFIG__INIT;
    sc.version              = 0xC0FFEE;
    sc.mode                 = NODE_MODE__MODE_AUTO;
    sc.interactivetimeout_s = 900;
    sc.checkininterval_s    = 7200;
    sc.beaconlead_s         = 45;
    sc.posteventwindow_s    = 25;
    sc.catchupwindow_s      = 600;
    sc.n_entries            = 1;
    sc.entries              = entries;

    DlMsg op;
    DlHdr hdr;
    hdr.destaddress   = kNodeAddr;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = kHubAddr;
    hdr.fcnt         = 300;
    op.header   = &hdr;
    op.cmd_case = DL_SCHEDULE;
    op.schedule = &sc;

    std::vector<uint8_t> frame = pack_op(op);

    disp.onReceiveNew(frame.data(), static_cast<int>(frame.size()));

    EXPECT_EQ(sys.getSchedVersion(), 0xC0FFEEu);
    EXPECT_TRUE(sys.getAutoMode());
    EXPECT_EQ(sys.getEntryCount(), 1);
    EXPECT_EQ(sys.getInteractiveTimeout(), 900u);
    EXPECT_EQ(sys.getCheckinInterval(), 7200u);
    EXPECT_EQ(sys.getBeaconLead(), 45u);
    EXPECT_EQ(sys.getPostEventWindow(), 25u);
    EXPECT_EQ(sys.getCatchupWindow(), 600u);
    EXPECT_TRUE(sys.hasUsableSchedule());

    CmdDispatcher::tx_command_t cmd{};
    ASSERT_EQ(xQueueReceive(disp.txCmdQueueNew, &cmd, 0), pdTRUE)
        << "a schedule push must be acked so the hub stops retransmitting";
    EXPECT_EQ(cmd.cmd, (blinds_syscmd_base_t) BlindsStatusCmd::SYSCMD_ACK);
    EXPECT_EQ(cmd.arg, 300u) << "the ack must echo the pushed msgid";
}

TEST_F(RealNodeFixture, ZeroHandlingFollowsWhatTheProtoDocumentsPerField) {
    // Zero is NOT uniform across these fields, and making it uniform would
    // silently disable whatever the hub actually asked for. blinds.proto
    // documents a meaningful zero for three of them; the other two have none,
    // and a 0 there would quietly defeat the wake-early-then-act behaviour.
    sched::Entry e[] = {sched_entry(450, sched::DAY_ALL)};
    sys.setSchedule(1, 1, 0, 0, 0, 0, 0, e, 1);

    EXPECT_EQ(sys.getInteractiveTimeout(), 0u)
        << "0 means 'stay interactive until told otherwise'";
    EXPECT_EQ(sys.getCheckinInterval(), 0u)
        << "0 means 'no periodic check-in wake'";
    EXPECT_EQ(sys.getCatchupWindow(), 0u)
        << "0 means 'never execute a missed event'";
    EXPECT_EQ(sys.getBeaconLead(), 30u)
        << "no documented zero — default must survive";
    EXPECT_EQ(sys.getPostEventWindow(), 20u)
        << "no documented zero — default must survive";
}

TEST_F(RealNodeFixture, DisabledCheckinLeavesSleepDrivenPurelyByTheSchedule) {
    useSession();   // node N10: commands need a session
    // The counterpart to SleepIsCappedByTheCheckinInterval: with check-in
    // explicitly disabled, the sleep must run all the way to the next event.
    give_clock(disp, 206, 1787000000ULL, 0);
    // The sleep is computed against the wall clock, so the event is placed two
    // hours after the current UTC minute. A fixed 23:00 UTC made this fail for
    // the hour before it (measured 2026-09-15 00:07 CEST: sleep 3138 s).
    struct timeval tv_place;
    gettimeofday(&tv_place, nullptr);
    const uint32_t now_min = static_cast<uint32_t>((tv_place.tv_sec % 86400) / 60);
    sched::Entry e[] = {sched_entry((now_min + 120) % 1440, sched::DAY_ALL)};
    sys.setSchedule(1, 1, 0, /*checkin=*/0, /*lead=*/30, 0, 1800, e, 1);

    const uint64_t next  = disp.computeNextEvent();
    const uint64_t sleep = disp.computeSleepSeconds();
    ASSERT_NE(next, 0u);
    ASSERT_GT(sleep, 0u);

    struct timeval tv;
    gettimeofday(&tv, nullptr);
    const uint64_t now = static_cast<uint64_t>(tv.tv_sec);

    EXPECT_NEAR(static_cast<double>(now + sleep + 30),
                static_cast<double>(next), 2.0)
        << "with no check-in cap the sleep runs to (next - beacon_lead)";
    EXPECT_GT(sleep, 3600u)
        << "and is NOT clipped to the 6 h default check-in that a 0 must disable";
}

TEST_F(RealNodeFixture, OutOfRangeEntriesAreDroppedNotStored) {
    // Keeping a corrupt entry would make next_occurrence silently skip it,
    // which is far harder to diagnose than never loading it.
    sched::Entry e[] = {
        sched_entry(1440, sched::DAY_ALL),   // invalid: 24:00
        sched_entry(450,  sched::DAY_ALL),   // valid
    };
    sys.setSchedule(1, 1, 0, 0, 0, 0, 1800, e, 2);
    EXPECT_EQ(sys.getEntryCount(), 1);
    EXPECT_EQ(sys.getEntries()[0].minuteOfDay, 450);
}

TEST_F(RealNodeFixture, ScheduleReplacesWholesaleRatherThanMerging) {
    // The hub always sends the complete blob, so there is no partial-update
    // state to get out of sync. A merge would leave deleted entries firing.
    sched::Entry three[] = {
        sched_entry(400, sched::DAY_ALL),
        sched_entry(500, sched::DAY_ALL),
        sched_entry(600, sched::DAY_ALL),
    };
    sys.setSchedule(1, 1, 0, 0, 0, 0, 1800, three, 3);
    ASSERT_EQ(sys.getEntryCount(), 3);

    sched::Entry one[] = {sched_entry(700, sched::DAY_ALL)};
    sys.setSchedule(2, 1, 0, 0, 0, 0, 1800, one, 1);

    EXPECT_EQ(sys.getEntryCount(), 1) << "the old entries must be gone, not merged";
    EXPECT_EQ(sys.getEntries()[0].minuteOfDay, 700);
}

// ---------------------------------------------------------------------------
// D4 — the interactive override.
//
// A button press must give whoever is standing at the blind a responsive
// device. The trap it is designed around: doing that by writing autoMode=false
// to config.txt means ONE press silently disables the schedule until somebody
// notices and re-enables it in Home Assistant — and on a node that then only
// wakes on its check-in, "somebody notices" could be days.
//
// So the hub's configured mode is never touched; the override is local and
// expires on its own.
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, ButtonPressSuspendsAutoModeWithoutDisablingIt) {
    useSession();   // node N10: commands need a session
    give_clock(disp, 400, 1787000000ULL, 0);
    sched::Entry e[] = {sched_entry(450, sched::DAY_ALL)};
    sys.setSchedule(1, /*mode=*/1, /*interactive=*/1800, 0, 0, 0, 1800, e, 1);
    ASSERT_TRUE(disp.shouldRunAutoMode());

    disp.enterInteractiveMode();

    EXPECT_TRUE(disp.isTemporarilyInteractive());
    EXPECT_FALSE(disp.shouldRunAutoMode()) << "auto mode must be suspended";
    EXPECT_TRUE(sys.getAutoMode())
        << "the CONFIGURED mode must be untouched — otherwise one press "
           "disables the schedule permanently";
    EXPECT_EQ(disp.computeSleepSeconds(), 0u)
        << "a suspended node must not sleep on its schedule";
}

TEST_F(RealNodeFixture, InteractiveOverrideExpiresAndAutoModeResumes) {
    useSession();   // node N10: commands need a session
    give_clock(disp, 401, 1787000000ULL, 0);
    sched::Entry e[] = {sched_entry(450, sched::DAY_ALL)};
    // 1 s window so expiry is observable without waiting.
    sys.setSchedule(1, 1, /*interactive=*/1, 0, 0, 0, 1800, e, 1);

    disp.enterInteractiveMode();
    EXPECT_TRUE(disp.isTemporarilyInteractive());

    // The node reads the HOST clock here (settimeofday needs CAP_SYS_TIME and
    // fails unprivileged), so real time passing is what expires the window.
    struct timespec ts{0, 0};
    ts.tv_sec = 2;
    nanosleep(&ts, nullptr);

    EXPECT_FALSE(disp.isTemporarilyInteractive()) << "the window must expire";
    EXPECT_TRUE(disp.shouldRunAutoMode()) << "auto mode must resume by itself";
}

TEST_F(RealNodeFixture, ZeroTimeoutMeansStayInteractiveIndefinitely) {
    // blinds.proto documents interactiveTimeout == 0 as "stay interactive until
    // told otherwise". It must NOT be read as "expire immediately".
    give_clock(disp, 402, 1787000000ULL, 0);
    sched::Entry e[] = {sched_entry(450, sched::DAY_ALL)};
    sys.setSchedule(1, 1, /*interactive=*/0, 0, 0, 0, 1800, e, 1);
    ASSERT_EQ(sys.getInteractiveTimeout(), 0u);

    disp.enterInteractiveMode();

    EXPECT_TRUE(disp.isTemporarilyInteractive());
    EXPECT_EQ(disp.interactiveRemaining(), UINT32_MAX)
        << "a zero timeout must never expire";
    EXPECT_FALSE(disp.shouldRunAutoMode());
}

TEST_F(RealNodeFixture, EachPressRestartsTheWindow) {
    // Someone adjusting the blind by hand should not have it fall asleep
    // mid-adjustment because the FIRST press's timeout ran out.
    give_clock(disp, 403, 1787000000ULL, 0);
    sched::Entry e[] = {sched_entry(450, sched::DAY_ALL)};
    sys.setSchedule(1, 1, /*interactive=*/60, 0, 0, 0, 1800, e, 1);

    disp.enterInteractiveMode();
    const uint32_t first = disp.interactiveRemaining();
    ASSERT_GT(first, 0u);

    struct timespec ts{1, 0};
    nanosleep(&ts, nullptr);
    const uint32_t decayed = disp.interactiveRemaining();
    EXPECT_LE(decayed, first) << "the window should be counting down";

    disp.enterInteractiveMode();   // second press
    EXPECT_GE(disp.interactiveRemaining(), decayed)
        << "a fresh press must restart the window, not let it keep decaying";
}

TEST_F(RealNodeFixture, OverrideIsIgnoredWhenAutoModeWasNeverOn) {
    // An interactive-mode node pressing buttons is just... an interactive node.
    // The override must not invent state for it.
    give_clock(disp, 404, 1787000000ULL, 0);
    sched::Entry e[] = {sched_entry(450, sched::DAY_ALL)};
    sys.setSchedule(1, /*mode=*/0, 1800, 0, 0, 0, 1800, e, 1);

    disp.enterInteractiveMode();
    EXPECT_FALSE(disp.shouldRunAutoMode()) << "still interactive, as configured";
    EXPECT_FALSE(sys.getAutoMode());
}

TEST_F(RealNodeFixture, NoOverrideMeansNoSuspension) {
    useSession();   // node N10: commands need a session
    give_clock(disp, 405, 1787000000ULL, 0);
    sched::Entry e[] = {sched_entry(450, sched::DAY_ALL)};
    sys.setSchedule(1, 1, 1800, 0, 0, 0, 1800, e, 1);
    EXPECT_FALSE(disp.isTemporarilyInteractive());
    EXPECT_EQ(disp.interactiveRemaining(), 0u);
    EXPECT_TRUE(disp.shouldRunAutoMode());
}

// ---------------------------------------------------------------------------
// Sleep-path coverage.
//
// SystemCtrl::enterDeepsleep() used to be a bare no-op in this harness, so the
// entire sleep path had ZERO host coverage — and the path automatic mode
// depends on most is exactly the one that was invisible. A change that called
// enterDeepsleep() from the CMD_SCHEDULE handler therefore passed the suite and
// crashed on hardware.
//
// These pin WHEN sleep is requested, and — more usefully — when it must not be.
// ---------------------------------------------------------------------------

namespace {
bool drain_for_sleep(CmdDispatcherTestPeer &d) {
    bool found = false;
    CmdDispatcher::tx_command_t c{};
    while (xQueueReceive(d.sysCmdQueueNew, &c, 0) == pdTRUE)
        if (c.cmd == (blinds_syscmd_base_t) BlindsSysCmd::SYSCMD_SLEEP) found = true;
    return found;
}

// Entering auto mode arms a quiet-window timer rather than sleeping on the
// spot, so a test that wants the sleep has to let that window elapse.
bool drain_for_sleep_after_quiet_window(CmdDispatcherTestPeer &d) {
    if (drain_for_sleep(d)) return true;   // should not happen; caller asserts
    proto_sim_timer_fire_all();
    return drain_for_sleep(d);
}
}  // namespace

TEST_F(RealNodeFixture, ApplyingAScheduleDoesNotSleepImmediately) {
    useSession();   // node N10: commands need a session
    // Direct regression for the crash: entering deep sleep from the RX task
    // right after applying a schedule reset the node. Auto mode takes effect at
    // the next boot/wake instead. If someone reinstates the immediate sleep,
    // this fails first — on the host, not on a node in a window.
    give_clock(disp, 500, 1787000000ULL, 0);
    sys.reset_deepsleep_calls();

    ScheduleEntry e1 = SCHEDULE_ENTRY__INIT;
    e1.minuteofday = 450;
    e1.daymask     = sched::DAY_ALL;
    e1.action      = SCHED_ACTION__SCHED_OPEN;
    ScheduleEntry *entries[] = {&e1};

    ScheduleConfig sc = SCHEDULE_CONFIG__INIT;
    sc.version   = 0xBEEF;
    sc.mode      = NODE_MODE__MODE_AUTO;   // switches the node INTO auto mode
    sc.n_entries = 1;
    sc.entries   = entries;

    DlMsg op;
    DlHdr hdr;
    hdr.destaddress   = kNodeAddr;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = kHubAddr;
    hdr.fcnt         = 501;   // must differ from the TimeSync above, or the
                               // replay filter drops it and the test lies
    op.header   = &hdr;
    op.cmd_case = DL_SCHEDULE;
    op.schedule = &sc;

    std::vector<uint8_t> frame = pack_op(op);
    disp.onReceiveNew(frame.data(), static_cast<int>(frame.size()));

    ASSERT_TRUE(sys.getAutoMode()) << "the schedule should still have been applied";
    EXPECT_EQ(sys.deepsleep_calls(), 0)
        << "applying a schedule must NOT call enterDeepsleep() from the "
           "RX/dispatcher task — tearing the radio down from inside the receive "
           "path crashed the node on hardware";

    // It must still ENTER auto mode, just via the queue: SYSCMD_SLEEP is
    // handled by processSysCommand's own task, the same context the nightly
    // CMD_SLEEP has always used.
    EXPECT_FALSE(drain_for_sleep(disp))
        << "the sleep must be deferred behind the quiet window so our "
           "CommandAck is actually transmitted and the hub can follow up";
    EXPECT_TRUE(drain_for_sleep_after_quiet_window(disp))
        << "a schedule that switches the node INTO auto mode must queue a "
           "sleep — otherwise auto mode never actually sleeps and the whole "
           "battery saving is lost";
}

TEST_F(RealNodeFixture, EnterDeepsleepStillReachesSystemCtrl) {
    // The counterpart to the assertion above: sleep must still be REACHABLE,
    // otherwise "did not sleep" could be satisfied by sleep being broken
    // outright rather than by the schedule handler correctly not calling it.
    //
    // Driven directly rather than through processSysCommand(), which is a task
    // body with an infinite xQueueReceive loop — calling it from a test hangs
    // the suite (learned the hard way).
    sys.reset_deepsleep_calls();
    disp.enterDeepsleep();
    EXPECT_GE(sys.deepsleep_calls(), 1)
        << "enterDeepsleep() must still delegate to SystemCtrl";
}

// ---------------------------------------------------------------------------
// Unprovisioned REGISTER retry.
//
// Address 0 means the node rejects every addressed downlink — including the
// LoginMsg carrying request_register. So it cannot be TOLD to re-register; it
// has to keep asking. The boot REGISTER used to be sent exactly once, so one
// lost frame stranded the node until a physical reset. Observed on node 2.
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, UnprovisionedNodeIsDetected) {
    sys.setAddress(0, 0);
    EXPECT_FALSE(disp.isProvisioned());
    sys.setAddress(kNodeAddr, kSubnet);
    EXPECT_TRUE(disp.isProvisioned());
}

TEST_F(RealNodeFixture, RegisterRetryReSendsWhileUnprovisioned) {
    proto_sim_timer_reset();
    sys.setAddress(0, 0);
    disp.armRegisterRetry();
    ASSERT_EQ(proto_sim_timer_armed_count(), 1) << "retry must be armed";

    CmdDispatcher::tx_command_t drain{};
    while (xQueueReceive(disp.txCmdQueueNew, &drain, 0) == pdTRUE) {}

    proto_sim_timer_fire_all();   // the retry interval elapses

    CmdDispatcher::tx_command_t cmd{};
    ASSERT_EQ(xQueueReceive(disp.txCmdQueueNew, &cmd, 0), pdTRUE)
        << "an unprovisioned node must keep asking — one lost REGISTER must "
           "not strand it until somebody walks over and resets it";
    EXPECT_EQ(cmd.cmd, (blinds_syscmd_base_t) BlindsStatusCmd::SYSCMD_REGISTER);

    sys.setAddress(kNodeAddr, kSubnet);
}

namespace {
bool queueHoldsRegister(CmdDispatcherTestPeer &d) {
    bool found = false;
    CmdDispatcher::tx_command_t cmd{};
    while (xQueueReceive(d.txCmdQueueNew, &cmd, 0) == pdTRUE)
        if (cmd.cmd == (blinds_syscmd_base_t) BlindsStatusCmd::SYSCMD_REGISTER)
            found = true;
    return found;
}
}  // namespace

TEST_F(RealNodeFixture, RegisterRetryStopsOnceProvisionedAndLoggedIn) {
    proto_sim_timer_reset();
    sys.setAddress(0, 0);
    disp.armRegisterRetry();

    CmdDispatcher::tx_command_t drain{};
    while (xQueueReceive(disp.txCmdQueueNew, &drain, 0) == pdTRUE) {}

    // The hub provisions us, and logs us in: both halves of being reachable.
    sys.setAddress(kNodeAddr, kSubnet);
    auto login = pack_login_op(/*msgid=*/1, 0x13572468u);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    while (xQueueReceive(disp.txCmdQueueNew, &drain, 0) == pdTRUE) {}

    proto_sim_timer_fire_all();

    EXPECT_FALSE(queueHoldsRegister(disp))
        << "a provisioned, logged-in node must stop re-registering — otherwise "
           "every node spends radio time and battery on pointless REGISTERs forever";
}

TEST_F(RealNodeFixture, ArmingRetryIsANoOpWhenProvisionedWithASession) {
    sys.setAddress(kNodeAddr, kSubnet);
    auto login = pack_login_op(/*msgid=*/1, 0x13572468u);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    proto_sim_timer_reset();
    disp.armRegisterRetry();
    EXPECT_EQ(proto_sim_timer_armed_count(), 0)
        << "nothing to retry when we have an address and a session";
}

// The 2026-09-13 bench lockout: a PROVISIONED node sends REGISTER (dropping its
// session), the REGISTER is lost, the hub never logs it in, and the node cannot
// decrypt anything the hub sends for as long as it stays up.
TEST_F(RealNodeFixture, AProvisionedNodeWithoutASessionKeepsRegistering) {
    proto_sim_timer_reset();
    sys.setAddress(kNodeAddr, kSubnet);
    uint32_t nonce = 0;
    ASSERT_FALSE(disp.getSessionIdForTest(kHubAddr, nonce))
        << "precondition: no session with the hub";

    disp.sendRegister();              // boot REGISTER - lost on air
    CmdDispatcher::tx_command_t drain{};
    while (xQueueReceive(disp.txCmdQueueNew, &drain, 0) == pdTRUE) {}

    proto_sim_timer_fire_all();       // no LoginMsg ever came

    EXPECT_TRUE(queueHoldsRegister(disp))
        << "a provisioned node that has given up its session must keep asking "
           "for a login, or one lost REGISTER leaves it deaf to the hub";
}

TEST_F(RealNodeFixture, ALoginEndsTheRegisterRetry) {
    proto_sim_timer_reset();
    sys.setAddress(kNodeAddr, kSubnet);
    disp.sendRegister();
    CmdDispatcher::tx_command_t drain{};
    while (xQueueReceive(disp.txCmdQueueNew, &drain, 0) == pdTRUE) {}

    auto login = pack_login_op(/*msgid=*/1, 0x2468ACE0u);   // the hub answered
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    while (xQueueReceive(disp.txCmdQueueNew, &drain, 0) == pdTRUE) {}

    proto_sim_timer_fire_all();
    EXPECT_FALSE(queueHoldsRegister(disp))
        << "once a login installed a session the retry has nothing left to ask for";
}

// ---------------------------------------------------------------------------
// Boot policy: a node always comes up INTERACTIVE.
//
// Automatic mode is never resumed from stored config. An unexplained reboot is
// precisely when you most want to be able to reach the node — resuming a
// schedule would put it straight back to sleep instead. Home Assistant (via the
// hub's schedule push) is what re-arms it.
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, BootPolicyLeavesTheNodeInteractive) {
    useSession();   // node N10: commands need a session
    // Simulates what app_main does after loading config: forget the stored mode
    // and version, whatever they were.
    give_clock(disp, 600, 1787000000ULL, 0);
    sched::Entry e[] = {sched_entry(450, sched::DAY_ALL)};
    sys.setSchedule(0xABCD, /*mode=*/1, 0, 0, 0, 0, 1800, e, 1);
    ASSERT_TRUE(disp.shouldRunAutoMode()) << "precondition: auto mode was active";

    sys.setAutoMode(false);
    sys.setSchedVersion(0);

    EXPECT_FALSE(disp.shouldRunAutoMode())
        << "a reboot must leave the node interactive and reachable";
    EXPECT_EQ(disp.computeSleepSeconds(), 0u)
        << "and it must not sleep on the stored schedule";
    EXPECT_TRUE(sys.hasUsableSchedule())
        << "the schedule ENTRIES are kept — only the mode and version are cleared";
}

TEST_F(RealNodeFixture, ClearedVersionMakesTheHubRePushAndReArmAutoMode) {
    useSession();   // node N10: commands need a session
    // Version 0 is what the node reports in its beacon, so the hub sees a
    // mismatch and pushes again. That push is what re-arms auto mode, which is
    // why clearing the version is not a one-way door.
    sys.setSchedVersion(0);
    EXPECT_EQ(sys.getSchedVersion(), 0u);

    give_clock(disp, 601, 1787000000ULL, 0);
    sched::Entry e[] = {sched_entry(450, sched::DAY_ALL)};
    sys.setSchedule(0x1234, /*mode=*/1, 0, 0, 0, 0, 1800, e, 1);   // the re-push

    EXPECT_TRUE(disp.shouldRunAutoMode())
        << "the hub's push must be able to put the node back into auto mode";
    EXPECT_EQ(sys.getSchedVersion(), 0x1234u);
}

// ---------------------------------------------------------------------------
// TimeSync / ScheduleConfig arrival order.
//
// The hub sends these as two frames ~1.25 s apart and nothing guarantees the
// order — or that both arrive. Observed live: the schedule landed while the
// TimeSync was still missing, so the I8 guard correctly refused auto mode, and
// the node then stayed interactive FOREVER because nothing asked again. Every
// trial looked like a broken scheduler when configuration was in fact fine.
// ---------------------------------------------------------------------------

namespace {

std::vector<uint8_t> pack_schedule_op(uint32_t msgid, uint32_t version, uint32_t mode,
                                      uint32_t sender = kHubAddr) {
    static ScheduleEntry e1;
    schedule_entry__init(&e1);
    e1.minuteofday = 450;
    e1.daymask     = sched::DAY_ALL;
    e1.action      = SCHED_ACTION__SCHED_OPEN;
    static ScheduleEntry *entries[1];
    entries[0] = &e1;

    ScheduleConfig sc = SCHEDULE_CONFIG__INIT;
    sc.version   = version;
    sc.mode      = (NodeMode) mode;
    sc.n_entries = 1;
    sc.entries   = entries;

    DlMsg op;
    DlHdr hdr;
    hdr.destaddress   = kNodeAddr;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = sender;
    hdr.fcnt         = msgid;
    op.header   = &hdr;
    op.cmd_case = DL_SCHEDULE;
    op.schedule = &sc;

    std::vector<uint8_t> out = pack_op(op);
    return out;
}

} // namespace

TEST_F(RealNodeFixture, ScheduleBeforeTimeSyncStillEntersAutoMode) {
    useSession();   // node N10: commands need a session
    // The order that broke it live. The schedule cannot start auto mode on its
    // own (no clock yet), so the TimeSync that follows must do it.
    CmdDispatcher::tx_command_t drain{};
    while (xQueueReceive(disp.sysCmdQueueNew, &drain, 0) == pdTRUE) {}

    auto sched_frame = pack_schedule_op(/*msgid=*/700, 0xAAAA, NODE_MODE__MODE_AUTO);
    disp.onReceiveNew(sched_frame.data(), static_cast<int>(sched_frame.size()));
    ASSERT_TRUE(sys.getAutoMode()) << "the schedule itself must still be stored";

    // Now the clock arrives.
    auto ts = pack_timesync_op(/*msgid=*/701, 1787000000ULL, 7200);
    disp.onReceiveNew(ts.data(), static_cast<int>(ts.size()));

    EXPECT_TRUE(CmdDispatcher::isClockValid());
    EXPECT_FALSE(drain_for_sleep(disp))
        << "the TimeSync must not sleep the node on the spot: the hub's "
           "ScheduleConfig follows ~1.25 s later, and sleeping here would miss "
           "it and every one of its retransmits";
    EXPECT_TRUE(drain_for_sleep_after_quiet_window(disp))
        << "whichever of TimeSync/Schedule arrives LAST must start auto mode — "
           "otherwise a lost or reordered TimeSync leaves the node interactive "
           "forever with nothing to re-trigger it";
}

TEST_F(RealNodeFixture, TimeSyncBeforeScheduleAlsoEntersAutoMode) {
    useSession();   // node N10: commands need a session
    // The intended order, which must keep working.
    CmdDispatcher::tx_command_t drain{};
    while (xQueueReceive(disp.sysCmdQueueNew, &drain, 0) == pdTRUE) {}

    auto ts = pack_timesync_op(/*msgid=*/710, 1787000000ULL, 7200);
    disp.onReceiveNew(ts.data(), static_cast<int>(ts.size()));
    (void) drain_for_sleep(disp);   // no schedule yet, so nothing to start

    auto sched_frame = pack_schedule_op(/*msgid=*/711, 0xBBBB, NODE_MODE__MODE_AUTO);
    disp.onReceiveNew(sched_frame.data(), static_cast<int>(sched_frame.size()));

    EXPECT_TRUE(drain_for_sleep_after_quiet_window(disp))
        << "the schedule must start auto mode when the clock is already valid";
}

TEST_F(RealNodeFixture, TimeSyncAloneDoesNotStartAutoModeWithoutASchedule) {
    // The guard must not over-trigger: a clock with no usable schedule is still
    // a node that has nothing to sleep towards.
    sys.setSchedule(0, /*mode=*/0, 0, 0, 0, 0, 1800, nullptr, 0);
    CmdDispatcher::tx_command_t drain{};
    while (xQueueReceive(disp.sysCmdQueueNew, &drain, 0) == pdTRUE) {}

    auto ts = pack_timesync_op(/*msgid=*/720, 1787000000ULL, 7200);
    disp.onReceiveNew(ts.data(), static_cast<int>(ts.size()));

    EXPECT_FALSE(drain_for_sleep(disp))
        << "no schedule means nothing to sleep towards";
}

// ---------------------------------------------------------------------------
// Deferred auto-sleep.
//
// Regression for the failure that made the node look like a radio problem: it
// woke, sent its REGISTER, and queued a sleep ~3 s later — while the hub defers
// its LoginMsg by ~4 s. The handshake could never complete. The hub logged
// "Login not acknowledged" up to 24 times per cycle, the node looped every
// 600 s carrying a stale schedule, and there was no path by which it could ever
// be told about a new one. Captured live on 2026-08-23:
//
//   Device not registered yet, going to register mode
//   Sending REGISTER response
//   Entering deep sleep — state persisted        <- 30 ms later
//   Auto mode: sleeping 600 s until next scheduled wake
// ---------------------------------------------------------------------------

// post_event_window must actually do something.
//
// It is configured in YAML, fed into the schedule CRC, pushed over the air,
// persisted on the node and echoed back in the beacon — and its only consumer
// was that beacon field. The quiet window used a hard-coded constant, so
// setting post_event_window had no effect on anything the node did.
// ---------------------------------------------------------------------------
// F14 — a node that wants auto mode but has no clock must keep asking.
//
// TimeSync is a single unbursted, unacknowledged frame, and the hub sends it
// only on the login-ack and beacon paths. An AWAKE node does neither, so losing
// that one frame left the node sitting interactive with nothing to re-trigger
// it. Observed live: CMD_LOGIN and CMD SCHEDULE both arrived, TimeSync did not,
// and the node stayed awake 25 minutes repeating
// "Auto mode is on but the clock is not valid yet".
//
// The node now re-sends its wake beacon, which the hub already answers with a
// TimeSync — reusing that path rather than retransmitting TimeSync blindly.
// ---------------------------------------------------------------------------

namespace {
int drain_beacons(CmdDispatcherTestPeer &d) {
    int n = 0;
    CmdDispatcher::tx_command_t c{};
    while (xQueueReceive(d.txCmdQueueNew, &c, 0) == pdTRUE)
        if (c.cmd == (blinds_syscmd_base_t) BlindsStatusCmd::SYSCMD_BEACON) ++n;
    return n;
}
}  // namespace

// The deep-sleep drain-wait must not sleep while the motor is still running.
//
// checkQueuesIdle() only counted queue depth. It happened to hold the node
// awake through a move because MotorCtrl leaves the command in motCmdQueueNew
// for the duration — a property of the current queue discipline, not a
// guarantee. Dequeue earlier and track state in the FSM (a perfectly reasonable
// refactor) and the node would deep-sleep mid-travel, leaving the blind half
// closed and its stored position wrong. The invariant is now asked for
// explicitly.
// NOTE: there is deliberately no test here for restorePosition() publishing
// into state_ (the variable the wake beacon reports). MotorCtrl.cpp is not
// compiled by the harness — MotorCtrl is a shim — so any such test would assert
// the shim's behaviour, survive every mutation of the real code, and claim
// coverage it does not have. The shim mirrors production so that OTHER tests
// are not misled; the fix itself is verified on hardware, where the beacon goes
// from pos=0.00 to the real position on a wake.

TEST_F(RealNodeFixture, DeepSleepWaitsForTheMotorEvenWithEmptyQueues) {
    // Drain everything: by the old check, this is "idle".
    CmdDispatcher::tx_command_t c{};
    while (xQueueReceive(disp.rxCmdQueueNew, &c, 0) == pdTRUE) {}
    while (xQueueReceive(disp.txCmdQueueNew, &c, 0) == pdTRUE) {}
    while (xQueueReceive(disp.sysCmdQueueNew, &c, 0) == pdTRUE) {}
    MotorCmd_t m{};
    while (xQueueReceive(mot.motCmdQueueNew, &m, 0) == pdTRUE) {}
    while (xQueueReceive(mot.motorCmdQueueNew, &m, 0) == pdTRUE) {}

    mot.set_busy(true);
    EXPECT_FALSE(disp.checkQueuesIdle())
        << "empty queues with the motor still running must NOT count as idle — "
           "sleeping here stops the blind mid-travel and records the wrong "
           "position";

    mot.set_busy(false);
    EXPECT_TRUE(disp.checkQueuesIdle())
        << "and once the motor is idle and the queues are empty, sleep";
}

// ---------------------------------------------------------------------------
// F18 — EXT1 is not synonymous with "a button was pressed".
//
// The deep-sleep wake mask contains the three buttons AND the LoRa DIO0/DIO1
// lines. classifyWakeReason() returned WAKE_BUTTON for any EXT1 wake without
// looking at which pin fired — and WAKE_BUTTON makes main.cpp suspend automatic
// mode for the whole interactive_timeout (5 min here, 30 min on node 1) and
// keep the node awake. A single radio interrupt would therefore stop the
// schedule with nobody having touched the blind.
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, AButtonPinMakesItAButtonWake) {
    proto_sim_set_wakeup_causes(BIT(ESP_SLEEP_WAKEUP_EXT1));
    proto_sim_set_ext1_status(1ULL << ctrlButtonDownPin);

    EXPECT_EQ(CmdDispatcher::classifyWakeReason(), WAKE_REASON__WAKE_BUTTON)
        << "a real press must still flip the node to interactive";

    proto_sim_set_wakeup_causes(0);
    proto_sim_set_ext1_status(0);
}

TEST_F(RealNodeFixture, ARadioPinIsNotAButtonWake) {
    // EXT1 fired, but from a LoRa DIO line rather than a button.
    proto_sim_set_wakeup_causes(BIT(ESP_SLEEP_WAKEUP_EXT1));
    // GPIO26 is the LoRa DIO0 on this board variant; the value matters less
    // than it not being one of the button pins (34/35/36).
    proto_sim_set_ext1_status(1ULL << 26);

    EXPECT_NE(CmdDispatcher::classifyWakeReason(), WAKE_REASON__WAKE_BUTTON)
        << "a radio interrupt reported as a button press suspends automatic "
           "mode for the full interactive_timeout with nobody at the blind";
    EXPECT_EQ(CmdDispatcher::classifyWakeReason(),
              WAKE_REASON__WAKE_TIMER_CHECKIN)
        << "it is an ordinary check-in: beacon, listen, sleep again";

    proto_sim_set_wakeup_causes(0);
    proto_sim_set_ext1_status(0);
}

// ---------------------------------------------------------------------------
// The beacon retry ladder.
//
// The link is asymmetric: every hub->node message is bursted 17x across a full
// round (the node's receiver is windowed), while a node uplink is sent ONCE. The
// wake beacon is therefore the least protected frame in the system — and it is
// the one the exchange hangs on, since the hub answers it with TimeSync and, if
// the version differs, the schedule.
//
// Losing it used to cost a full REGISTER -> ClientConfig -> login handshake,
// because armResumeFallback() was the only recovery. Re-sending the beacon
// costs one frame. The hub always answers a beacon, so a decrypted downlink is
// a reliable implicit ACK.
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, AnUnansweredBeaconIsResent) {
    (void) drain_beacons(disp);
    disp.armResumeFallback();      // "beacon sent, expecting a reply"
    (void) drain_beacons(disp);    // ignore anything armResumeFallback queued

    // No decrypted downlink arrives; the ack timer expires.
    proto_sim_timer_fire_all();

    EXPECT_GT(drain_beacons(disp), 0)
        << "an unanswered beacon must be re-sent — it is a single unbursted "
           "frame, and the alternative is a full REGISTER handshake";
}

TEST_F(RealNodeFixture, AnAnsweredBeaconIsNotResent) {
    (void) drain_beacons(disp);
    disp.armResumeFallback();
    (void) drain_beacons(disp);

    // A decrypted downlink IS the acknowledgement.
    disp.noteSessionProven();
    proto_sim_timer_fire_all();

    // NOTE: two things enforce this — noteSessionProven() cancels the timer,
    // and beaconRetryCb re-checks session_proven_ and self-cancels if it fires
    // anyway. So removing the handler-side cancel does NOT fail this test; it
    // only costs one extra timer expiry. The behaviour is what is asserted.
    EXPECT_EQ(drain_beacons(disp), 0)
        << "the hub answered, so re-sending would be pure airtime — and on a "
           "shared channel that is airtime taken from the other node";
}

TEST_F(RealNodeFixture, BeaconRetriesAreBounded) {
    (void) drain_beacons(disp);
    disp.armResumeFallback();
    (void) drain_beacons(disp);

    // Fire well past the ladder's length. Each expiry re-arms, so this walks
    // the whole ladder and then some.
    int total = 0;
    for (int i = 0; i < 6; i++) {
        proto_sim_timer_fire_all();
        total += drain_beacons(disp);
    }

    EXPECT_LE(total, CmdDispatcherTestPeer::kMaxBeaconRetries)
        << "the ladder must stop and hand over to the REGISTER fallback — an "
           "unbounded retry against a hub that cannot answer (its own clock "
           "invalid, so it sends no TimeSync) would beacon forever";
    EXPECT_GT(total, 0) << "but it must retry at least once";
}

// ---------------------------------------------------------------------------
// F19 — the nightly CMD_SLEEP belongs to interactive mode only.
//
// It exists to put an AWAKE node down for sleep_duration. An auto-mode node
// derives its wake from the schedule, so obeying it would replace a
// schedule-derived wake with a fixed-duration one.
//
// The node-side ignore is belt and braces (the hub no longer sends it to an
// auto-mode node), but it matters for a node whose mode the hub has stale
// knowledge of — exactly the divergence that caused the damage.
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, AutoModeIgnoresTheNightlySleepCommand) {
    sched::Entry e = sched_entry(450, sched::DAY_ALL);
    sys.setSchedule(1, /*mode=*/1, 1800, 21600, 30, 20, 1800, &e, 1);
    ASSERT_TRUE(sys.getAutoMode()) << "precondition: node is in auto mode";

    CmdDispatcher::tx_command_t drain{};
    while (xQueueReceive(disp.sysCmdQueueNew, &drain, 0) == pdTRUE) {}

    auto frame = pack_sysop_op(/*msgid=*/860, CLIENT_OPERATION__CMD_SLEEP);
    disp.onReceiveNew(frame.data(), static_cast<int>(frame.size()));

    EXPECT_FALSE(drain_for_sleep(disp))
        << "an auto-mode node must keep its schedule-derived wake — obeying a "
           "fixed sleep_duration puts its next wake where the hub guesses "
           "rather than where the schedule says";
}

TEST_F(RealNodeFixture, InteractiveModeStillObeysTheNightlySleep) {
    useSession();   // node N10: commands need a session
    // The case the command exists for must keep working.
    sys.setAutoMode(false);
    ASSERT_FALSE(sys.getAutoMode()) << "precondition: node is interactive";

    CmdDispatcher::tx_command_t drain{};
    while (xQueueReceive(disp.sysCmdQueueNew, &drain, 0) == pdTRUE) {}

    auto frame = pack_sysop_op(/*msgid=*/861, CLIENT_OPERATION__CMD_SLEEP);
    disp.onReceiveNew(frame.data(), static_cast<int>(frame.size()));

    EXPECT_TRUE(drain_for_sleep(disp))
        << "an interactive node has no schedule to sleep towards — the nightly "
           "sleep is the only thing that puts it down for the night";
}

TEST_F(RealNodeFixture, NoClockMakesTheNodeAskAgain) {
    // Auto mode configured, but no TimeSync has arrived.
    sched::Entry e = sched_entry(450, sched::DAY_ALL);
    sys.setSchedule(1, /*mode=*/1, 1800, 600, 30, 20, 1800, &e, 1);

    ASSERT_FALSE(CmdDispatcher::isClockValid())
        << "precondition: no clock yet";
    ASSERT_FALSE(disp.shouldRunAutoMode())
        << "I8: a node that cannot evaluate its schedule must stay interactive";

    (void) drain_beacons(disp);
    proto_sim_timer_fire_all();

    EXPECT_GT(drain_beacons(disp), 0)
        << "the node must re-send its wake beacon to ask for a TimeSync — "
           "otherwise one lost frame strands it in interactive mode with "
           "nothing to re-trigger it";
}

TEST_F(RealNodeFixture, AClockStopsTheAsking) {
    useSession();   // node N10: commands need a session
    sched::Entry e = sched_entry(450, sched::DAY_ALL);
    sys.setSchedule(1, /*mode=*/1, 1800, 600, 30, 20, 1800, &e, 1);
    ASSERT_FALSE(disp.shouldRunAutoMode());   // arms the retry

    // The TimeSync we were asking for.
    give_clock(disp, /*msgid=*/900, 1787000000ULL, 0);
    ASSERT_TRUE(CmdDispatcher::isClockValid());

    (void) drain_beacons(disp);
    proto_sim_timer_fire_all();

    // NOTE: two things enforce this — the TimeSync handler cancels the timer,
    // and clockRetryCb re-checks isClockValid() and self-cancels if it fires
    // anyway. So removing the handler-side cancel does NOT fail this test; it
    // only costs one extra firing. The behaviour is what is asserted here.
    EXPECT_EQ(drain_beacons(disp), 0)
        << "once the clock is established the node must stop asking — a retry "
           "that never stops is just a slower kind of stuck";
}

TEST_F(RealNodeFixture, QuietWindowComesFromPostEventWindow) {
    sched::Entry e = sched_entry(450, sched::DAY_ALL);
    // 45 s window, comfortably above the floor.
    sys.setSchedule(1, /*mode=*/1, /*interactiveTimeout=*/1800, /*checkin=*/600,
                    /*beaconLead=*/30, /*postEventWindow=*/45,
                    /*catchup=*/1800, &e, 1);

    EXPECT_EQ(disp.autoSleepQuietMs(), 45000u)
        << "a configured post_event_window must be what the node actually waits";
}

TEST_F(RealNodeFixture, AZeroPostEventWindowNeverYieldsAnUnusableWindow) {
    // A zero window would sleep the node the instant it stopped transmitting,
    // so it must never take effect. TWO mechanisms enforce that — setSchedule()
    // ignores a zero push (there is no meaningful "zero listening window"), and
    // the floor clamps anything too short — so no single mutation will fail
    // this test. It is here to state the property, not to pin one line.
    //
    // An earlier version of this test claimed to cover a fallback branch for
    // the zero case. It could not: Config defaults postEventWindow_s to 20 and
    // setSchedule ignores zeroes, so the branch was unreachable and the test
    // passed only because the default happened to equal the constant it
    // asserted. The branch has been deleted.
    sched::Entry e = sched_entry(450, sched::DAY_ALL);
    sys.setSchedule(1, 1, 1800, 600, 30, /*postEventWindow=*/0, 1800, &e, 1);

    EXPECT_GE(disp.autoSleepQuietMs(), CmdDispatcherTestPeer::kAutoSleepQuietMinMs)
        << "a zero push must never leave the node with a window too short to "
           "survive the hub's inter-frame gaps";
}

TEST_F(RealNodeFixture, QuietWindowIsFlooredBelowTheHubsInterFrameGaps) {
    sched::Entry e = sched_entry(450, sched::DAY_ALL);
    // 2 s is shorter than the hub's schedule-push retransmit interval (5 s), so
    // the node would sleep between two frames of a conversation in progress —
    // reintroducing F8 from YAML.
    sys.setSchedule(1, 1, 1800, 600, 30, /*postEventWindow=*/2, 1800, &e, 1);

    EXPECT_EQ(disp.autoSleepQuietMs(), CmdDispatcherTestPeer::kAutoSleepQuietMinMs)
        << "a window shorter than the hub's inter-frame gaps must be clamped, "
           "not honoured — honouring it makes the node unreachable";
}

TEST_F(RealNodeFixture, AutoSleepWaitsForTheQuietWindow) {
    useSession();   // node N10: commands need a session
    give_clock(disp, 730, 1787000000ULL, 0);
    auto sched = pack_schedule_op(/*msgid=*/731, 0xC0DE, NODE_MODE__MODE_AUTO);
    disp.onReceiveNew(sched.data(), static_cast<int>(sched.size()));
    CmdDispatcher::tx_command_t drain{};
    while (xQueueReceive(disp.sysCmdQueueNew, &drain, 0) == pdTRUE) {}

    disp.armAutoSleep();
    EXPECT_FALSE(drain_for_sleep(disp))
        << "arming must not sleep the node immediately — that is the bug: on the "
           "register path the hub's LoginMsg has not even been sent yet";

    proto_sim_timer_fire_all();
    EXPECT_TRUE(drain_for_sleep(disp))
        << "once the hub goes quiet the node must actually sleep, or auto mode "
           "costs the whole battery saving it exists for";
}

TEST_F(RealNodeFixture, EachRefreshRestartsOneTimerRatherThanStacking) {
    give_clock(disp, 740, 1787000000ULL, 0);
    auto sched = pack_schedule_op(/*msgid=*/741, 0xC0DF, NODE_MODE__MODE_AUTO);
    disp.onReceiveNew(sched.data(), static_cast<int>(sched.size()));

    // Measured relative to one arm, not to an absolute count: other timers
    // (the interactive-return timer, the register retry) may also be armed, and
    // the invariant under test is only that REFRESHING does not add more.
    disp.armAutoSleep();
    const int after_one = proto_sim_timer_armed_count();
    disp.armAutoSleep();
    disp.armAutoSleep();
    EXPECT_EQ(proto_sim_timer_armed_count(), after_one)
        << "every downlink refreshes the window, so repeated arming must restart "
           "ONE timer; stacking them would sleep the node on the first expiry "
           "while the hub was still talking to it";
}

TEST_F(RealNodeFixture, ButtonPressCancelsAPendingAutoSleep) {
    give_clock(disp, 750, 1787000000ULL, 0);
    auto sched = pack_schedule_op(/*msgid=*/751, 0xC0E0, NODE_MODE__MODE_AUTO);
    disp.onReceiveNew(sched.data(), static_cast<int>(sched.size()));
    CmdDispatcher::tx_command_t drain{};
    while (xQueueReceive(disp.sysCmdQueueNew, &drain, 0) == pdTRUE) {}

    disp.armAutoSleep();
    disp.enterInteractiveMode();   // person at the blind

    proto_sim_timer_fire_all();
    EXPECT_FALSE(drain_for_sleep(disp))
        << "a sleep armed seconds before a button press must not still fire — "
           "the blind would go unresponsive in the person's hands";
}

// The node wakes beacon_lead seconds BEFORE its event, so nothing is due at
// boot. Normally the sleep that follows clamps to now+1 s for an imminent event
// and the node naps and wakes to execute it. But every downlink refreshes the
// quiet window, so a talkative hub can hold the node awake PAST the event — and
// next_occurrence() then reports the event AFTER it, skipping the entry
// outright. Observed live: woken 15:27:23 for a 15:28:00 CLOSE, still awake at
// 15:28:03, slept until 15:36, blind never moved.
// ---------------------------------------------------------------------------
// Firmware version in the wake beacon.
//
// This was a hand-maintained constant with a "KEEP IN SYNC with PROJECT_VER"
// comment on it, and it did not stay in sync: a node running 1.0.17 announced
// 10014 in every beacon. A field whose only job is to tell the hub which
// firmware a node is running is worse than useless when it can quietly lie —
// this project has already lost a session to not knowing what was on a node.
// It is now derived from the running image.
// ---------------------------------------------------------------------------

TEST(FirmwareVersion, ParsesDottedVersions) {
    EXPECT_EQ(CmdDispatcher::parseFirmwareVersion("1.0.17"), 10017u);
    EXPECT_EQ(CmdDispatcher::parseFirmwareVersion("1.0.14"), 10014u);
    EXPECT_EQ(CmdDispatcher::parseFirmwareVersion("2.10.3"), 21003u);
    EXPECT_EQ(CmdDispatcher::parseFirmwareVersion("v1.0.17"), 10017u);
}

TEST(FirmwareVersion, OrdersAsTheHubExpects) {
    // The hub compares with >= to gate capabilities, so the encoding has to be
    // monotonic across a minor rollover — the reason for the 100/10000 bases.
    EXPECT_LT(CmdDispatcher::parseFirmwareVersion("1.0.99"),
              CmdDispatcher::parseFirmwareVersion("1.1.0"));
    EXPECT_LT(CmdDispatcher::parseFirmwareVersion("1.99.0"),
              CmdDispatcher::parseFirmwareVersion("2.0.0"));
}

TEST(FirmwareVersion, StopsAtASuffixRatherThanFoldingItIn) {
    // A build that appends "-dirty" or "-rc1" must not have those digits
    // silently absorbed into the patch number.
    EXPECT_EQ(CmdDispatcher::parseFirmwareVersion("1.0.17-dirty"), 10017u);
    EXPECT_EQ(CmdDispatcher::parseFirmwareVersion("1.0.17-rc2"), 10017u);
}

TEST(FirmwareVersion, ReportsZeroRatherThanAMisleadingNumber) {
    // "Unknown" is honest; a wrong version is what caused the problem.
    EXPECT_EQ(CmdDispatcher::parseFirmwareVersion(nullptr), 0u);
    EXPECT_EQ(CmdDispatcher::parseFirmwareVersion(""), 0u);
    EXPECT_EQ(CmdDispatcher::parseFirmwareVersion("not-a-version"), 0u);
    // Out of range: 100 in any field would carry into the next one.
    EXPECT_EQ(CmdDispatcher::parseFirmwareVersion("1.100.0"), 0u);
    EXPECT_EQ(CmdDispatcher::parseFirmwareVersion("1.0.100"), 0u);
    // THIS TEST WAS GREEN WHILE THE SHIPPED PROJECT_VER WAS "1.0.100"
    // (2026-09-20), because nothing connected the two. The node was built,
    // committed and flashed, and the only evidence was one line in its boot
    // log. A node reporting 0 is FirmwareUnknown to the hub, which then bursts
    // 17 copies forever — the failure this file's header warns about, in a new
    // direction: the field no longer lies with a WRONG number, it lies with
    // "unknown". The build-time guard now sits beside PROJECT_VER in the
    // node's CMakeLists.txt; this test is the behaviour that guard protects,
    // so if one changes the other must.
}

TEST(FirmwareVersion, ComesFromTheRunningImageNotAConstant) {
    // The shim pins the image to 9.8.7. If this ever returns a number that
    // looks like a real release, the value has been hard-coded again.
    EXPECT_EQ(CmdDispatcher::firmwareVersion(), 90807u);
}

// A ClientConfig for ANOTHER node must not wedge our link.
//
// CLIENTCONFIG is the one message that skips the address filter (a fresh node
// has cfgAddress 0 and cannot match the hub's destaddress). That exemption let
// a foreign CLIENTCONFIG reach the msgid check and, with a higher msgid, ratchet
// rx_message_id_ onto another node's sequence — after which every legitimate
// command to us is rejected as a replay until the next login. Same counter
// pollution the address filter was moved ahead of the msgid check to prevent;
// CLIENTCONFIG was the hole left in it.
//
// Observed live on node 2 (address 18), harmless only because the ids happened
// to fall the other way round:
//     Dest Adreess: 17 / Config Address: 18
//     Message ID check
//     Rejected message ID: 2, ignoring, my MsgID: 3
//
// Asserted through behaviour rather than the counter: what matters is that the
// hub can still talk to us afterwards.
// The boot path must gate the resume on isProvisioned(), not getRegistered().
//
// getRegistered() is set ONLY by the CLIENTCONFIG / COVERCONFIG handlers, which
// the hub sends only when a node's config is unsynced THAT boot. A node the hub
// already knows registers and receives a bare LoginMsg:
//
//     Registered with LORA server
//     LoginMsg sent (request_register=0)      <- no config push, so no flag
//
// so the flag stays false for the life of the RTC domain. It guarded the
// beacon-first resume, which therefore never ran: every wake did a full
// REGISTER -> config -> login handshake. Observed on node 2 as a REGISTER on
// every 10-minute check-in, and "Device not registered yet" logged on a wake
// with rtc_ram=VALID.
//
// This pins the predicate, not main.cpp's branch (main.cpp is not compiled by
// the harness) — but the predicate is the whole of the bug: the two disagree
// for exactly the node that has been provisioned and not re-pushed.
// A session established by login must survive a save/load round trip.
//
// persistHubAddr_ defaulted to 0xFF and was only ever assigned from a blob the
// node had just loaded, so it stayed 255 while the live nonce was filed under
// the hub's real address. savePersistentState() looked up get_base_nonce(255)
// and — because a peer entry is created valid with base_nonce 0 — got a
// "session" that could not decrypt anything, so it saved that instead.
//
// The node then restored identical stale state on every boot:
//     F-5: restored state hub=255 base_nonce=0x20fc0cdd tx=390(+64) rx=0
// and its resume beacon used a nonce the hub had never held.
//
// This test was written during that fix and REMOVED, because it passed under
// mutation: the zero-nonce peer satisfied get_base_nonce() either way. Now that
// a zero nonce is correctly reported as "no session", it discriminates.
TEST(RealCmdDispatcherPersist, ASessionFromLoginSurvivesSaveAndLoad) {
    MotorCtrl mot; SystemCtrl sys; LoraInterface lif;
    portMUX_TYPE mmux{}, bmux{};

    // The node NVS shim is process-global; without this the load below can pick
    // up a blob an earlier test saved.
    proto_sim_nvs_reset();

    {
        CmdDispatcherTestPeer d{&mot, &sys, &lif, mmux, bmux};
        sys.setAddress(kNodeAddr, kSubnet);
        ASSERT_EQ(psa_crypto_init(), PSA_SUCCESS);

        auto login = pack_login_op(/*msgid=*/1, /*nonce=*/0xA1B2C3D4);
        d.onReceiveNew(login.data(), static_cast<int>(login.size()));
        d.savePersistentState();
    }

    CmdDispatcherTestPeer d2{&mot, &sys, &lif, mmux, bmux};
    d2.loadPersistentState();

    EXPECT_EQ(d2.uplinkAddress(), static_cast<uint32_t>(kHubAddr))
        << "the restored session must point at the HUB — with the wrong peer "
           "key it restored hub=255 (broadcast)";
    EXPECT_TRUE(d2.hasValidPersistentState())
        << "the login's session must actually have been written";
    EXPECT_TRUE(d2.canResumeSession())
        << "and the restored session must be usable, or the beacon-first "
           "resume encrypts with a nonce the hub has never held";
}

// Tier 3 (mac-separation-implementation-plan.md section 2(b), item 6): Mode C
// resume must cost no LOGIN round-trip. K_enc/K_mac are RAM-only PSA key
// slots that do NOT survive a reboot/deep sleep — only {hub_nonce, node_nonce}
// are persisted (under the separate "lsess" NVS key, saveSession()/
// loadSession()) — so loadPersistentState() must re-derive them, or every
// encrypted frame after a resume fails with no session keys at all.
TEST(RealCmdDispatcherPersist, ResumedSessionHasWorkingKeysWithNoLogin) {
    MotorCtrl mot; SystemCtrl sys; LoraInterface lif;
    portMUX_TYPE mmux{}, bmux{};

    proto_sim_nvs_reset();
    uint8_t node_ct[16] = {0};
    const uint8_t plain[16] = "ResumeKeyProof!";
    uint8_t iv[16] = {0};
    iv[0] = 0x11; iv[15] = 0x22;

    {
        CmdDispatcherTestPeer d{&mot, &sys, &lif, mmux, bmux};
        sys.setAddress(kNodeAddr, kSubnet);
        ASSERT_EQ(psa_crypto_init(), PSA_SUCCESS);

        auto login = pack_login_op(/*msgid=*/1, /*nonce=*/0xA1B2C3D4);
        d.onReceiveNew(login.data(), static_cast<int>(login.size()));
        ASSERT_EQ(d.sessionGenerationForTest(), 1u)
            << "precondition: LOGIN must derive session keys";
        ASSERT_TRUE(d.ctrEncryptForTest(iv, plain, sizeof(plain), node_ct));
        d.savePersistentState();
    }

    // A fresh dispatcher — the deep-sleep reboot. No LOGIN follows.
    CmdDispatcherTestPeer d2{&mot, &sys, &lif, mmux, bmux};
    d2.loadPersistentState();

    EXPECT_EQ(d2.sessionGenerationForTest(), 1u)
        << "loadPersistentState() must re-derive K_enc/K_mac from the "
           "persisted nonces without a LOGIN round-trip";
    uint8_t resumed_ct[16] = {0};
    ASSERT_TRUE(d2.ctrEncryptForTest(iv, plain, sizeof(plain), resumed_ct))
        << "the resumed session must actually have usable keys";
    EXPECT_EQ(memcmp(node_ct, resumed_ct, sizeof(node_ct)), 0)
        << "the re-derived K_enc must be bit-identical to the pre-sleep one, "
           "or every downlink after a resume fails to decrypt";
}

TEST_F(RealNodeFixture, ProvisionedNodeIsRecognisedWithoutAConfigPush) {
    // The fixture sets an address, as a provisioned node has from config.txt,
    // WITHOUT any CLIENTCONFIG/COVERCONFIG having arrived this boot.
    ASSERT_NE(sys.getConfigAddress(), 0)
        << "precondition: the node has a persisted address";

    EXPECT_TRUE(disp.isProvisioned())
        << "a node with a persisted address is provisioned — this is what "
           "'the hub can address us' actually means, and it is what the boot "
           "path must gate the beacon-first resume on";
}

TEST(RealCmdDispatcherFresh, UnprovisionedNodeIsNotMistakenForProvisioned) {
    // The other side of the predicate: address 0 means the hub cannot reach us,
    // so the node must register rather than try to resume.
    MotorCtrl     mot;
    SystemCtrl    sys;
    LoraInterface lif;
    portMUX_TYPE  motorMux{};
    portMUX_TYPE  buttonMux{};
    CmdDispatcherTestPeer disp{&mot, &sys, &lif, motorMux, buttonMux};

    ASSERT_EQ(sys.getConfigAddress(), 0) << "precondition: fresh node";
    EXPECT_FALSE(disp.isProvisioned());
}

TEST_F(RealNodeFixture, ForeignClientConfigDoesNotWedgeOurLink) {
    useSession();   // node N10: commands need a session
    give_clock(disp, /*msgid=*/50, 1787000000ULL, 0);

    // A ClientConfig for a different node, carrying a much higher msgid.
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress   = 17;              // not us
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = kHubAddr;
    hdr.fcnt         = 900;             // far ahead of our stream
    op.header = &hdr;

    ClientConfig cfg = CLIENT_CONFIG__INIT;
    cfg.mac_addr = 0xAABBCCDDEEFFULL;    // not our MAC either
    cfg.addr     = 17;
    cfg.subnt    = kSubnet;
    op.cmd_case     = DL_CLIENTCONFIG;
    op.clientconfig = &cfg;

    std::vector<uint8_t> bytes = pack_op(op);
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));

    EXPECT_EQ(sys.getConfigAddress(), kNodeAddr)
        << "a non-matching MAC must not reconfigure us";

    // The hub's NEXT real command to us continues our own sequence (51). If the
    // foreign frame had advanced our counter to 900, this is silently dropped.
    auto sched = pack_schedule_op(/*msgid=*/51, 0xFEED, NODE_MODE__MODE_AUTO);
    disp.onReceiveNew(sched.data(), static_cast<int>(sched.size()));

    EXPECT_EQ(sys.getSchedVersion(), 0xFEEDu)
        << "after a CLIENTCONFIG for another node, the hub's next command to US "
           "must still be accepted — otherwise one overheard provisioning frame "
           "silences the node until its next login";
}

TEST_F(RealNodeFixture, AnEntryThatFallsDueWhileAwakeIsStillExecuted) {
    useSession();   // node N10: commands need a session
    // NOTE: the harness has no settimeofday shim, so glibc's fails without root
    // and the node clock is real wall time. The schedule below is therefore
    // built RELATIVE TO NOW rather than from a pinned epoch.
    const uint64_t now_s = static_cast<uint64_t>(time(nullptr));
    const uint16_t now_minute = static_cast<uint16_t>((now_s / 60) % 1440);
    // One minute ago, in UTC — the entry is given utc_offset 0 below. Skip the
    // test in the one minute after midnight UTC rather than wrap into
    // yesterday, where "missed" depends on the day mask instead of the time.
    if (now_minute == 0) GTEST_SKIP() << "would wrap past midnight UTC";

    sched::Entry e = sched_entry(static_cast<uint16_t>(now_minute - 1),
                                 sched::DAY_ALL, sched::ACTION_CLOSE);
    sys.setSchedule(/*version=*/0xD00D, /*mode=*/1,
                    /*interactiveTimeout=*/1, /*checkin=*/600,
                    /*beaconLead=*/30, /*postEventWindow=*/20,
                    /*catchup=*/1800, &e, 1);

    give_clock(disp, 770, now_s, 0);

    // The interactive override is a file-level static shared by every test in
    // this binary, and an earlier one leaves it set to "interactive forever".
    // Replace it with a 1 s deadline and wait that out — the clock is real, so
    // it cannot simply be stepped forward.
    disp.enterInteractiveMode();
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));
    ASSERT_FALSE(disp.isTemporarilyInteractive())
        << "precondition: override expired; remaining=" << disp.interactiveRemaining();
    ASSERT_TRUE(disp.shouldRunAutoMode())
        << "precondition: the node must actually be in auto mode here";

    // Schedule entries execute via setBlindOperation(), which posts the OPEN /
    // CLOSE onto the RX command queue.
    CmdDispatcher::tx_command_t drain_rx{};
    while (xQueueReceive(disp.rxCmdQueueNew, &drain_rx, 0) == pdTRUE) {}

    disp.armAutoSleep();
    proto_sim_timer_fire_all();

    int closes = 0;
    CmdDispatcher::tx_command_t got{};
    while (xQueueReceive(disp.rxCmdQueueNew, &got, 0) == pdTRUE)
        if (got.cmd == (blinds_syscmd_base_t) BlindsOpCmd::SYSCMD_CLOSE) ++closes;

    EXPECT_GT(closes, 0)
        << "an entry that fell due while the hub kept us awake must still run — "
           "otherwise a talkative hub silently skips scheduled events and the "
           "blind never moves";
}

// ---------------------------------------------------------------------------
// Catch-up window (I3).
//
// last_missed() — the calendar primitive — is covered in scheduler_test,
// including its window boundaries. What is covered here is the layer above:
// runDueScheduleEntry() deriving that window from catchupWindow, and refusing
// to run the same entry twice.
//
// The double-execution guard matters more since the quiet-window re-check was
// added: runDueScheduleEntry() is now called both at boot AND when the hub goes
// quiet, so a broken s_last_exec_epoch guard would replay an entry on every
// single wake.
// ---------------------------------------------------------------------------

namespace {
// Arms one schedule entry `minutes_ago` in the past with the given catch-up
// window, and clears the interactive override (a file-level static an earlier
// test leaves set to "forever" — see the harness notes in the README).
// Returns the entry's minute-of-day.
uint16_t arm_missed_entry(CmdDispatcherTestPeer &d, SystemCtrl &s,
                          int minutes_ago, uint32_t catchup) {
    // Clear the interactive override FIRST, before the entry is computed.
    //
    // This dance costs 1.2 s of real time, and the entry's age is measured
    // against a 120 s grace window. Computing the entry before the sleep made
    // a 1-minute-old entry 61..120 s old at arming and up to 121 s old at use —
    // so the test failed whenever the sleep straddled a minute boundary, about
    // 2% of runs. Caught in a full-suite run that passed 3/3 in isolation.
    sched::Entry placeholder = sched_entry(0, sched::DAY_ALL, sched::ACTION_CLOSE);
    s.setSchedule(/*version=*/0xCA7C, /*mode=*/1, /*interactiveTimeout=*/1,
                  /*checkin=*/600, /*beaconLead=*/30, /*postEventWindow=*/20,
                  catchup, &placeholder, 1);
    give_clock(d, /*msgid=*/800, static_cast<uint64_t>(time(nullptr)), 0);
    d.enterInteractiveMode();
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));

    // NOW compute the entry, so its age is what the test intends.
    const uint64_t now_s = static_cast<uint64_t>(time(nullptr));
    const int now_minute = static_cast<int>((now_s / 60) % 1440);
    const int entry_minute = now_minute - minutes_ago;
    if (entry_minute < 0) return 0xFFFF;      // caller skips: wraps past midnight

    sched::Entry e = sched_entry(static_cast<uint16_t>(entry_minute),
                                 sched::DAY_ALL, sched::ACTION_CLOSE);
    s.setSchedule(/*version=*/0xCA7C, /*mode=*/1, /*interactiveTimeout=*/1,
                  /*checkin=*/600, /*beaconLead=*/30, /*postEventWindow=*/20,
                  catchup, &e, 1);
    give_clock(d, /*msgid=*/801, now_s, 0);
    return static_cast<uint16_t>(entry_minute);
}

int drain_closes(CmdDispatcherTestPeer &d) {
    int n = 0;
    CmdDispatcher::tx_command_t c{};
    while (xQueueReceive(d.rxCmdQueueNew, &c, 0) == pdTRUE)
        if (c.cmd == (blinds_syscmd_base_t) BlindsOpCmd::SYSCMD_CLOSE) ++n;
    return n;
}
}  // namespace

TEST_F(RealNodeFixture, CatchupZeroNeverReplaysAMissedEntry) {
    useSession();   // node N10: commands need a session
    // catchup_window == 0 is documented as "never replay a miss". A node that
    // was off overnight must not slam the blind on the morning it comes back.
    //
    // 10 minutes, comfortably outside the fixed kDueGraceS (120 s) window that
    // is always searched. This used to say 2 minutes, which passed only because
    // the window is exclusive at its start — a one-second margin, i.e. an
    // accidental pass.
    if (arm_missed_entry(disp, sys, /*minutes_ago=*/10, /*catchup=*/0) == 0xFFFF)
        GTEST_SKIP() << "would wrap past midnight UTC";
    ASSERT_TRUE(disp.shouldRunAutoMode());
    (void) drain_closes(disp);

    EXPECT_FALSE(disp.runDueScheduleEntry())
        << "catchup_window 0 must mean no replay at all";
    EXPECT_EQ(drain_closes(disp), 0);
}

TEST_F(RealNodeFixture, AnEntryOlderThanTheCatchupWindowIsNotReplayed) {
    useSession();   // node N10: commands need a session
    // Outside the window the miss is stale — acting on it would move the blind
    // for a reason hours in the past.
    if (arm_missed_entry(disp, sys, /*minutes_ago=*/20, /*catchup=*/300) == 0xFFFF)
        GTEST_SKIP() << "would wrap past midnight UTC";
    ASSERT_TRUE(disp.shouldRunAutoMode());
    (void) drain_closes(disp);

    EXPECT_FALSE(disp.runDueScheduleEntry())
        << "a miss 20 min old must not replay under a 5 min catch-up window";
    EXPECT_EQ(drain_closes(disp), 0);
}

TEST_F(RealNodeFixture, AnEntryInsideTheCatchupWindowIsReplayedExactlyOnce) {
    useSession();   // node N10: commands need a session
    // Inside the window it replays — and, crucially, only once. Since the quiet
    // window now re-checks, a broken guard would re-run the entry on every wake
    // and on every hub lull.
    if (arm_missed_entry(disp, sys, /*minutes_ago=*/3, /*catchup=*/1800) == 0xFFFF)
        GTEST_SKIP() << "would wrap past midnight UTC";
    ASSERT_TRUE(disp.shouldRunAutoMode());
    (void) drain_closes(disp);

    EXPECT_TRUE(disp.runDueScheduleEntry()) << "the miss is inside the window";
    EXPECT_EQ(drain_closes(disp), 1);

    EXPECT_FALSE(disp.runDueScheduleEntry())
        << "the same entry must not run twice — runDueScheduleEntry() is called "
           "at boot AND when the hub goes quiet, so replaying here would move "
           "the blind again on every wake for the whole catch-up window";
    EXPECT_EQ(drain_closes(disp), 0);
}

// ORDERING NOTE: this test must come AFTER the two above. s_last_exec_epoch is
// a file-level static shared by every test in the binary, and an entry is
// skipped when `due <= s_last_exec_epoch`. This test executes the most recent
// entry of the group (1 minute ago), so running it earlier would block the
// older entries the other tests rely on. Defined last so each execution uses a
// strictly later epoch than the one before.
// catchup_window == 0 must NOT disable the schedule itself.
//
// runDueScheduleEntry() is the only thing that executes an entry, and it used
// to `return false` outright when catchup was 0 — so setting "never replay a
// missed event" silently turned automatic mode into a no-op. Observed live on
// node 1: it woke on time for its 21:45 close, beaconed either side of the
// event, and never moved the blind.
//
// An entry falling due NOW is not a missed event. It must run whatever
// catchup_window says.
TEST_F(RealNodeFixture, CatchupZeroStillRunsAnEntryThatIsDueNow) {
    useSession();   // node N10: commands need a session
    if (arm_missed_entry(disp, sys, /*minutes_ago=*/1, /*catchup=*/0) == 0xFFFF)
        GTEST_SKIP() << "would wrap past midnight UTC";
    ASSERT_TRUE(disp.shouldRunAutoMode());
    (void) drain_closes(disp);

    EXPECT_TRUE(disp.runDueScheduleEntry())
        << "catchup_window 0 means 'do not replay a MISS', not 'never run the "
           "schedule' — this is what left the blind untouched all night";
    EXPECT_EQ(drain_closes(disp), 1);
}


TEST_F(RealNodeFixture, AutoSleepRechecksTheConditionWhenItFires) {
    give_clock(disp, 760, 1787000000ULL, 0);
    auto sched = pack_schedule_op(/*msgid=*/761, 0xC0E1, NODE_MODE__MODE_AUTO);
    disp.onReceiveNew(sched.data(), static_cast<int>(sched.size()));
    CmdDispatcher::tx_command_t drain{};
    while (xQueueReceive(disp.sysCmdQueueNew, &drain, 0) == pdTRUE) {}

    disp.armAutoSleep();
    // The hub switches the node back to interactive during the quiet window.
    sys.setAutoMode(false);

    proto_sim_timer_fire_all();
    EXPECT_FALSE(drain_for_sleep(disp))
        << "the timer must re-check rather than trust a condition evaluated "
           "before the mode changed";
}

// ---------------------------------------------------------------------------
// Mode sysops must actually change the mode
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, ModeSysopsSwitchTheNodeMode) {
    // The bug this pins down. CMD_MODE_AUTO (5) and CMD_MODE_INTERACTIVE (6)
    // had no case in blindsSysPbToCmd(), so they fell to `default: return 0`
    // and the node did NOTHING with them.
    //
    // It hid for two reasons, both of which made the system look healthy:
    // the ack is sent regardless, so the hub logged "Tracked op acknowledged"
    // and believed the mode had changed; and ScheduleConfig also carries mode,
    // so any change followed by a schedule push landed anyway. It failed only
    // for a node AWAKE and not beaconing -- exactly what this sysop is for.
    // Observed on hardware: hub switch ON and acked, node still interactive 27
    // minutes later.
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress = kNodeAddr; hdr.destsubnet = kSubnet;
    hdr.senderaddress = kHubAddr; hdr.fcnt = 1;
    op.header = &hdr;
    op.cmd_case = DL_SYSOP;

    sys.setAutoMode(false);
    ASSERT_FALSE(sys.getAutoMode());

    op.sysop = CLIENT_OPERATION__CMD_MODE_AUTO;
    disp.handleSysop(&op, &hdr);
    EXPECT_TRUE(sys.getAutoMode())
        << "CMD_MODE_AUTO must switch the node to automatic mode";

    op.sysop = CLIENT_OPERATION__CMD_MODE_INTERACTIVE;
    disp.handleSysop(&op, &hdr);
    EXPECT_FALSE(sys.getAutoMode())
        << "CMD_MODE_INTERACTIVE must switch it back";
}

TEST_F(RealNodeFixture, MotorDryRunSysopsSwitchTheFlagAndTellTheMotor) {
    // Dry-run lets a group/STOP test run with no blind moving. The sysop must
    // reach the dispatcher's flag (MotorCtrl reads it at each move start) and
    // tell the motor, which keeps/restores the real position.
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress = kNodeAddr; hdr.destsubnet = kSubnet;
    hdr.senderaddress = kHubAddr; hdr.fcnt = 3;
    op.header = &hdr;
    op.cmd_case = DL_SYSOP;
    ASSERT_FALSE(disp.debugMotorDryRunEnabled());

    op.sysop = CLIENT_OPERATION__CMD_DEBUG_MOTOR_DRYRUN_ON;
    disp.handleSysop(&op, &hdr);
    EXPECT_TRUE(disp.debugMotorDryRunEnabled());

    op.sysop = CLIENT_OPERATION__CMD_DEBUG_MOTOR_DRYRUN_OFF;
    disp.handleSysop(&op, &hdr);
    EXPECT_FALSE(disp.debugMotorDryRunEnabled());

    ASSERT_EQ(mot.dry_run_toggles_.size(), 2u);
    EXPECT_TRUE(mot.dry_run_toggles_[0]);
    EXPECT_FALSE(mot.dry_run_toggles_[1]);
}

TEST_F(RealNodeFixture, TheChannelSenseSysopsSwitchTheModeAndQueueNothing) {
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress = kNodeAddr; hdr.destsubnet = kSubnet;
    hdr.senderaddress = kHubAddr; hdr.fcnt = 5;
    op.header = &hdr;
    op.cmd_case = DL_SYSOP;
    ASSERT_EQ(disp.channelSenseMode(), chansense::Mode::CadRssi) << "the default after every boot";
    CmdDispatcher::tx_command_t drain{};
    while (xQueueReceive(disp.sysCmdQueueNew, &drain, 0) == pdTRUE) {}

    const std::pair<ClientOperation, chansense::Mode> cases[] = {
        {CLIENT_OPERATION__CMD_DEBUG_SENSE_CAD, chansense::Mode::Cad},
        {CLIENT_OPERATION__CMD_DEBUG_SENSE_RSSI, chansense::Mode::Rssi},
        {CLIENT_OPERATION__CMD_DEBUG_SENSE_CAD_RSSI, chansense::Mode::CadRssi}};
    for (const auto &c : cases) {
        op.sysop = c.first;
        disp.handleSysop(&op, &hdr);
        EXPECT_EQ(disp.channelSenseMode(), c.second) << (int) c.first;
        EXPECT_EQ(xQueueReceive(disp.sysCmdQueueNew, &drain, 0), pdFALSE);
    }
}

TEST_F(RealNodeFixture, AMotorDryRunSysopDoesNotLeakIntoTheSystemCommandQueue) {
    // Like the mode sysops: no BlindsSysCmd equivalent, so it must not reach
    // setSystemCommand() as a 0.
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress = kNodeAddr; hdr.destsubnet = kSubnet;
    hdr.senderaddress = kHubAddr; hdr.fcnt = 4;
    op.header = &hdr;
    op.cmd_case = DL_SYSOP;
    op.sysop = CLIENT_OPERATION__CMD_DEBUG_MOTOR_DRYRUN_ON;
    CmdDispatcher::tx_command_t drain{};
    while (xQueueReceive(disp.sysCmdQueueNew, &drain, 0) == pdTRUE) {}

    disp.handleSysop(&op, &hdr);
    EXPECT_EQ(xQueueReceive(disp.sysCmdQueueNew, &drain, 0), pdFALSE);
}

TEST_F(RealNodeFixture, AModeSysopDoesNotLeakIntoTheSystemCommandQueue) {
    // A mode sysop has no BlindsSysCmd equivalent, so blindsSysPbToCmd()
    // returns 0 for it. Falling through to the normal dispatch would hand that
    // 0 to setSystemCommand() -- a command that means nothing, executed for
    // every mode change.
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress = kNodeAddr; hdr.destsubnet = kSubnet;
    hdr.senderaddress = kHubAddr; hdr.fcnt = 2;
    op.header = &hdr;
    op.cmd_case = DL_SYSOP;
    op.sysop = CLIENT_OPERATION__CMD_MODE_AUTO;

    disp.handleSysop(&op, &hdr);
    EXPECT_TRUE(sys.getAutoMode());   // handled, and handled only once
}

// ---------------------------------------------------------------------------
// M1 — the MAC control frame terminates at MAC-0.
//
// Built with the REAL protobuf-c stubs rather than the sim's hand-written
// mirror, so the bytes are exactly what the hub puts on the air. The mirror
// never covered DriftTest either; for a frame whose whole purpose is to be
// measured, byte fidelity is the point.
//
// What these assert is the layer boundary: a MacControl frame is counted,
// timestamped and echoed, and NO application handler runs. That is why it is
// safe to send at any time — there is no inert command to design, because
// there is no application dispatch.
// ---------------------------------------------------------------------------
namespace {

std::vector<uint8_t> build_mac_ping(uint32_t seq, bool want_echo,
                                    uint32_t msgid, size_t pad_bytes = 0) {
    DlHdr hdr;
    hdr.destaddress   = kNodeAddr;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = 1;          // the hub
    hdr.fcnt         = msgid;
    hdr.onmark        = true;       // a phase sample in the tests that time it

    MacControl mc = MAC_CONTROL__INIT;
    mc.kind     = MAC_CONTROL__KIND__MAC_PING;
    mc.seq      = seq;
    mc.wantecho = want_echo;

    std::vector<uint8_t> pad(pad_bytes, 0xAB);
    if (pad_bytes) { mc.pad.len = pad.size(); mc.pad.data = pad.data(); }

    DlMsg op;
    op.header     = &hdr;
    op.cmd_case   = DL_MACCONTROL;
    op.maccontrol = &mc;

    std::vector<uint8_t> out = pack_op(op);
    return out;
}

}  // namespace

TEST_F(RealNodeFixture, MacPingIsCountedAndTimestamped) {
    useSession();   // node N10: commands need a session
    ASSERT_EQ(disp.macCounters().ping_rx, 0u);

    auto bytes = build_mac_ping(/*seq=*/7, /*want_echo=*/false, /*msgid=*/1000);
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));

    EXPECT_EQ(disp.macCounters().ping_rx, 1u);
    EXPECT_EQ(disp.macCounters().last_seq, 7u);
}

TEST_F(RealNodeFixture, MacPingWithoutEchoSendsNothing) {
    useSession();   // node N10: commands need a session
    auto bytes = build_mac_ping(/*seq=*/1, /*want_echo=*/false, /*msgid=*/1000);
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));

    EXPECT_EQ(disp.macCounters().ping_rx, 1u);
    EXPECT_EQ(disp.macCounters().echo_tx, 0u);
}

TEST_F(RealNodeFixture, MacPingWithEchoRepliesFromMac0) {
    useSession();   // node N10: commands need a session
    auto bytes = build_mac_ping(/*seq=*/42, /*want_echo=*/true, /*msgid=*/1000);
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));

    EXPECT_EQ(disp.macCounters().ping_rx, 1u);
    EXPECT_EQ(disp.macCounters().echo_tx, 1u)
        << "MAC-0 must answer without any application round trip";
    EXPECT_EQ(disp.macCounters().echo_failed, 0u);
    EXPECT_EQ(disp.macCounters().last_seq, 42u);
}

TEST_F(RealNodeFixture, SeqIsCarriedNotDerivedFromMsgid) {
    useSession();   // node N10: commands need a session
    // A frame lost to the air must leave a GAP rather than shifting every
    // later sample, which is why seq is its own field. Send marks 5 and 9 with
    // consecutive msgids: the node reports the MARK, not the msgid.
    // msgids stay near the node's own counter: the replay window rejects an
    // id too far ahead ("Rejected message ID: 2000 ... my MsgID: 0"). That
    // check is MAC-1 admission, and today it is entangled with MAC-0 — which
    // is exactly why mac-layer.md wants the sublayer independently switchable.
    auto a = build_mac_ping(/*seq=*/5, false, /*msgid=*/100);
    disp.onReceiveNew(a.data(), static_cast<int>(a.size()));
    EXPECT_EQ(disp.macCounters().last_seq, 5u);

    auto b = build_mac_ping(/*seq=*/9, false, /*msgid=*/101);
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()));
    EXPECT_EQ(disp.macCounters().last_seq, 9u);
    EXPECT_EQ(disp.macCounters().ping_rx, 2u);
}

TEST_F(RealNodeFixture, MacEchoFromAPeerIsIgnored) {
    // Only a PING is actionable. An echo arriving at a node is either our own
    // frame looped back or a peer misbehaving; if the node answered it, two
    // nodes could echo each other indefinitely.
    DlHdr hdr;
    hdr.destaddress = kNodeAddr;
    hdr.destsubnet  = kSubnet;
    hdr.senderaddress = 1;
    hdr.fcnt = 300;

    MacControl mc = MAC_CONTROL__INIT;
    mc.kind     = MAC_CONTROL__KIND__MAC_ECHO;
    mc.seq      = 3;
    mc.wantecho = true;                 // even so: no reply

    DlMsg op;
    op.header = &hdr;
    op.cmd_case = DL_MACCONTROL;
    op.maccontrol = &mc;

    std::vector<uint8_t> bytes = pack_op(op);
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));

    EXPECT_EQ(disp.macCounters().ping_rx, 0u);
    EXPECT_EQ(disp.macCounters().echo_tx, 0u);
}

TEST_F(RealNodeFixture, PaddingSweepsTimeOnAirWithoutChangingBehaviour) {
    useSession();   // node N10: commands need a session
    // The FIFO read is per byte, so turnaround has to be measurable as a
    // function of frame length. Padding must not change what the MAC does.
    for (size_t pad : {size_t{0}, size_t{20}, size_t{100}}) {
        disp.resetMacCounters();
        // Three independent pings, so three increasing seqs: MAC-1 is on by
        // default and a repeated seq is (correctly) a duplicate.
        auto bytes = build_mac_ping(/*seq=*/(uint32_t)(pad + 1), /*want_echo=*/true,
                                    /*msgid=*/(uint32_t)(200 + pad), pad);
        EXPECT_GT(bytes.size(), pad);
        disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));
        EXPECT_EQ(disp.macCounters().ping_rx, 1u) << "pad " << pad;
        EXPECT_EQ(disp.macCounters().echo_tx, 1u) << "pad " << pad;
    }
}

// ---------------------------------------------------------------------------
// M2 — the funnel advances in the REAL dispatcher, not just in the header.
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, FunnelCountsParsedFrames) {
    ASSERT_EQ(disp.macFunnel().parsed, 0u);
    auto bytes = build_mac_ping(/*seq=*/1, /*want_echo=*/false, /*msgid=*/100);
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));
    EXPECT_EQ(disp.macFunnel().parsed, 1u);
    EXPECT_EQ(disp.macFunnel().parse_failures, 0u);
}

TEST_F(RealNodeFixture, FunnelCountsGarbageAsAParseFailureNotLoss) {
    // Noise and foreign protocols reach the dispatcher constantly on a shared
    // channel. They are counted, not treated as link loss.
    uint8_t junk[24];
    for (size_t i = 0; i < sizeof(junk); ++i) junk[i] = static_cast<uint8_t>(0xF0 | (i & 0x0F));
    disp.onReceiveNew(junk, static_cast<int>(sizeof(junk)));

    EXPECT_EQ(disp.macFunnel().parse_failures, 1u);
    EXPECT_EQ(disp.macFunnel().parsed, 0u);
    EXPECT_EQ(disp.macFunnel().crc_errors, 0u)
        << "a parse failure is not a CRC error — different stage, different fix";
}

TEST_F(RealNodeFixture, FunnelCountsTheReplayWindowAsDuplicatesNotLoss) {
    useSession();   // node N10: commands need a session
    auto a = build_mac_ping(/*seq=*/1, /*want_echo=*/false, /*msgid=*/150);
    disp.onReceiveNew(a.data(), static_cast<int>(a.size()));
    const uint32_t accepted_after_first = disp.macFunnel().counter_accepted;
    EXPECT_GE(accepted_after_first, 1u);

    // Same msgid again — exactly what copies 2..17 of a burst look like.
    disp.onReceiveNew(a.data(), static_cast<int>(a.size()));
    EXPECT_EQ(disp.macFunnel().duplicates, 1u);
    EXPECT_EQ(disp.macFunnel().counter_accepted, accepted_after_first)
        << "a duplicate must not advance the accepted count";
}

TEST_F(RealNodeFixture, DetectedIsReportedByTheRadioPathNotInferred) {
    // The DIO0 task owns stages 2-3 because that is the only place the CRC flag
    // exists. The dispatcher must not invent them from frames it happened to
    // parse, or a frame lost before RxDone would never be counted at all.
    auto bytes = build_mac_ping(/*seq=*/1, /*want_echo=*/false, /*msgid=*/160);
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));
    EXPECT_EQ(disp.macFunnel().detected, 0u);

    disp.noteFrameDetected(/*crc_ok=*/true);
    disp.noteFrameDetected(/*crc_ok=*/false);
    EXPECT_EQ(disp.macFunnel().detected, 2u);
    EXPECT_EQ(disp.macFunnel().crc_valid, 1u);
    EXPECT_EQ(disp.macFunnel().crc_errors, 1u);
}

// ---------------------------------------------------------------------------
// M3 — the sublayer switches, in the REAL dispatcher.
// ---------------------------------------------------------------------------
namespace {

// Negative sense on the wire, so a zeroed message is the SAFE one.
std::vector<uint8_t> build_mac_config(bool disable_counter, bool disable_crypto,
                                      uint32_t duration_s, uint32_t msgid) {
    DlHdr hdr;
    hdr.destaddress   = kNodeAddr;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = 1;
    hdr.fcnt         = msgid;

    MacControl mc = MAC_CONTROL__INIT;
    mc.kind          = MAC_CONTROL__KIND__MAC_CONFIG;
    mc.disablecounter = disable_counter;
    mc.disablecrypto  = disable_crypto;
    mc.durations     = duration_s;

    DlMsg op;
    op.header     = &hdr;
    op.cmd_case   = DL_MACCONTROL;
    op.maccontrol = &mc;

    std::vector<uint8_t> out = pack_op(op);
    return out;
}

}  // namespace

TEST_F(RealNodeFixture, PlaintextMacConfigIsRefused) {
    // The security property, end to end through production code: a PLAINTEXT
    // frame asking to disable authentication must change nothing.
    ASSERT_TRUE(disp.macSublayers().counter_enabled);
    ASSERT_TRUE(disp.macSublayers().crypto_enabled);

    auto bytes = build_mac_config(/*disable_counter=*/true, /*disable_crypto=*/true,
                                  /*duration_s=*/60, /*msgid=*/400);
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));

    EXPECT_TRUE(disp.macSublayers().counter_enabled)
        << "an unauthenticated frame must not disable the replay window";
    EXPECT_TRUE(disp.macSublayers().crypto_enabled)
        << "an unauthenticated frame must not disable authentication";
}

TEST_F(RealNodeFixture, MacConfigDoesNotDriveTheApplication) {
    // A MAC_CONFIG frame is consumed at MAC-0 whether accepted or refused —
    // nothing reaches a cover, a schedule or the motor.
    auto bytes = build_mac_config(true, true, 60, 401);
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));
    EXPECT_EQ(disp.macCounters().ping_rx, 0u);
    EXPECT_EQ(disp.macCounters().echo_tx, 0u);
}

TEST_F(RealNodeFixture, ApplicationFramesStillFaceTheReplayWindow) {
    useSession();   // node N10: commands need a session
    // Even if the switches were somehow off, a non-MAC-control frame must be
    // checked. Asserted through the real admission path with a replayed msgid.
    auto a = build_mac_ping(/*seq=*/1, /*want_echo=*/false, /*msgid=*/420);
    disp.onReceiveNew(a.data(), static_cast<int>(a.size()));
    const uint32_t dup_before = disp.macFunnel().duplicates;

    disp.onReceiveNew(a.data(), static_cast<int>(a.size()));
    EXPECT_EQ(disp.macFunnel().duplicates, dup_before + 1u)
        << "with MAC-1 on (the default) a replay must still be rejected";
}


TEST_F(RealNodeFixture, AZeroedMacConfigDoesNotDisableAnything) {
    // proto3 bools default FALSE. With an "enable" field a hub sending
    // MAC_CONFIG with only durationS set — meaning to extend a run — silently
    // switched off the replay window. Negative sense makes the zero value safe.
    auto bytes = build_mac_config(/*disable_counter=*/false, /*disable_crypto=*/false,
                                  /*duration_s=*/0, /*msgid=*/402);
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));
    EXPECT_TRUE(disp.macSublayers().counter_enabled);
    EXPECT_TRUE(disp.macSublayers().crypto_enabled);
}

TEST_F(RealNodeFixture, AddressedIsCountedOnBothOutcomes) {
    // `addressed` used to be incremented nowhere, so stage 4->5 read as 100 %
    // loss on a perfectly healthy link.
    auto mine = build_mac_ping(/*seq=*/1, /*want_echo=*/false, /*msgid=*/430);
    disp.onReceiveNew(mine.data(), static_cast<int>(mine.size()));
    EXPECT_GE(disp.macFunnel().addressed, 1u);
    EXPECT_EQ(disp.macFunnel().foreign, 0u);
}

TEST_F(RealNodeFixture, ForeignPlaintextFramesAreCountedNotIgnored) {
    DlHdr hdr;
    hdr.destaddress   = kNodeAddr + 7;   // someone else's
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = 1;
    hdr.fcnt         = 440;
    MacControl mc = MAC_CONTROL__INIT;
    mc.kind = MAC_CONTROL__KIND__MAC_PING;
    mc.seq  = 1;
    DlMsg op;
    op.header = &hdr;
    op.cmd_case = DL_MACCONTROL;
    op.maccontrol = &mc;
    std::vector<uint8_t> bytes = pack_op(op);

    const uint32_t before = disp.macFunnel().foreign;
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));
    EXPECT_EQ(disp.macFunnel().foreign, before + 1u);
    EXPECT_EQ(disp.macCounters().ping_rx, 0u);
}

// ---------------------------------------------------------------------------
// B2 — phase samples are committed only for frames addressed to this node.
//
// This is the bug the design warns about, exercised through production code:
// The RxDone stamp is taken before parsing, so without the commit-late split
// a node stamps its neighbours' frames and phaseErrUs goes bimodal at 0 and
// one slot pitch.
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, NoPhaseSampleWithoutAGrid) {
    // expected_t0_us_ is 0 until B3 publishes a grid. Committing against 0
    // would make every error the node's whole uptime.
    ASSERT_EQ(disp.expectedT0Us(), 0);
    auto bytes = build_mac_ping(/*seq=*/1, /*want_echo=*/false, /*msgid=*/500);
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));
    EXPECT_EQ(disp.phaseStats().n, 0u);
}

TEST_F(RealNodeFixture, AForeignFrameCommitsNoPhaseSample) {
    disp.setExpectedT0Us(1000000);
    disp.resetPhaseStats();

    // Addressed to a different node — exactly the traffic a node hears most of
    // the time on a shared channel.
    DlHdr hdr;
    hdr.destaddress   = kNodeAddr + 5;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = 1;
    hdr.fcnt         = 510;
    MacControl mc = MAC_CONTROL__INIT;
    mc.kind = MAC_CONTROL__KIND__MAC_PING;
    mc.seq  = 1;
    DlMsg op;
    op.header = &hdr;
    op.cmd_case = DL_MACCONTROL;
    op.maccontrol = &mc;
    std::vector<uint8_t> bytes = pack_op(op);

    // A real timestamp, so what rejects this sample is the ADDRESS FILTER and
    // not the missing-timestamp guard. Without this the test passed either way.
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()),
                      /*rx_us=*/1040000);

    EXPECT_EQ(disp.phaseStats().n, 0u)
        << "stamping a neighbour's frame is what makes phaseErrUs bimodal";
    EXPECT_GE(disp.macFunnel().foreign, 1u) << "but it IS counted as foreign";
}


TEST_F(RealNodeFixture, RtcSourceDefaultsToUnknownNotCrystal) {
    // The safe reading of a node that has not reported is that it cannot hold
    // phase — Mode B is gated on the crystal.
    EXPECT_EQ(disp.rtcSlowSrc(), phase::RtcSlowSrc::Unknown);
}

// ---------------------------------------------------------------------------
// B3 — the real dispatcher adopts, refuses and withdraws a grid.
// ---------------------------------------------------------------------------
namespace {

std::vector<uint8_t> build_grid_sync(bool enable, uint32_t slot, uint32_t msgid,
                                     uint32_t slot_count = timedgrid::kSlotCount,
                                     uint32_t pitch_us = timedgrid::kSlotPitchUs,
                                     uint32_t burst_index = 0,
                                     // Defaulted so every existing caller is
                                     // unchanged. Overridden only to build the
                                     // BROADCAST frame finding 13 turns on:
                                     // GridBeacon and GridDemote go to 0xFF.
                                     uint32_t dest_address = kNodeAddr,
                                     // Non-zero: the frame is fire-stamped with this hub round.
                                     uint32_t stamp_round = 0) {
    DlHdr hdr;
    hdr.destaddress   = dest_address;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = 1;
    hdr.fcnt         = msgid;
    hdr.burstindex    = burst_index;
    hdr.burstcount    = 17;
    hdr.onmark        = true;   // the hub places a GridSync on the node's mark
    if (stamp_round != 0) {
        hdr.firestamped  = true;
        hdr.fireround    = stamp_round;
        hdr.fireoffsetus = 0;
    }

    GridSync gs = GRID_SYNC__INIT;
    gs.enable            = enable;
    gs.slotindex         = slot;
    gs.slotcount         = slot_count;
    gs.roundus           = timedgrid::kRoundUs;
    gs.pitchus           = pitch_us;
    gs.txround           = 0;
    gs.txslot            = slot;
    gs.beaconslotindex   = timedgrid::kSlotCount - 1;
    gs.beaconeveryrounds = 233;
    gs.symtimeout        = timedgrid::kSymbolTimeoutSymbols;
    gs.resyncmaxs        = 350;
    gs.uloffsetus        = 60000;

    DlMsg op;
    op.header   = &hdr;
    op.cmd_case = DL_GRIDSYNC;
    op.gridsync = &gs;

    std::vector<uint8_t> out = pack_op(op);
    return out;
}

}  // namespace

TEST_F(RealNodeFixture, NodeStartsWithNoGrid) {
    EXPECT_FALSE(disp.gridState().active);
    EXPECT_EQ(disp.expectedT0Us(), 0);
}

TEST_F(RealNodeFixture, AnAgreeingGridIsAdoptedAndAnchored) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    auto bytes = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/600);
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));

    ASSERT_TRUE(disp.gridState().active);
    EXPECT_EQ(disp.lastGridRefusal(), gridstate::Refusal::None);
    EXPECT_EQ(disp.gridState().params.slot_index, 4u);
    EXPECT_GT(disp.expectedT0Us(), 0) << "a grid must produce a next mark";
}

TEST_F(RealNodeFixture, AGridWeDisagreeWithIsRefusedNotHalfAdopted) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    // Different pitch: a node that adopted this would miss every window and
    // look like a dead radio.
    auto bytes = build_grid_sync(true, 4, 610, timedgrid::kSlotCount, 31250);
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));

    EXPECT_FALSE(disp.gridState().active);
    EXPECT_EQ(disp.lastGridRefusal(), gridstate::Refusal::PitchMismatch);
    EXPECT_EQ(disp.expectedT0Us(), 0);
}

namespace {
// An RxDone instant for a frame of `len` bytes whose T0 sits on the grid's next
// mark after `near_us`. A phase sample must be near a mark to count: one further
// than half a slot pitch is refused (2026-09-15), and an arbitrary rx instant is
// typically hundreds of ms from any mark.
int64_t rxOnMark(const CmdDispatcherTestPeer &d, size_t len, int64_t near_us, int64_t err_us = 0) {
    return gridstate::nextT0Us(d.gridState(), near_us) + err_us
         + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) len);
}
}  // namespace

TEST_F(RealNodeFixture, WithdrawalIsUnconditionalAndClearsPhase) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    auto on = build_grid_sync(true, 4, 620);
    disp.onReceiveNew(on.data(), static_cast<int>(on.size()));
    ASSERT_TRUE(disp.gridState().active);

    // Feed a phase sample so there is something to clear.
    auto ping = build_mac_ping(1, false, 621);
    disp.onReceiveNew(ping.data(), static_cast<int>(ping.size()),
                      /*rx_us=*/1040000);

    auto off = build_grid_sync(false, 4, 622);
    disp.onReceiveNew(off.data(), static_cast<int>(off.size()));

    EXPECT_FALSE(disp.gridState().active);
    EXPECT_EQ(disp.expectedT0Us(), 0);
    EXPECT_EQ(disp.phaseStats().n, 0u)
        << "samples against a withdrawn anchor describe a grid that is gone";
}

TEST_F(RealNodeFixture, ReAnchoringResetsPhaseStats) {
    useSession();   // node N10: commands need a session
    auto a = build_grid_sync(true, 4, 630);
    disp.onReceiveNew(a.data(), static_cast<int>(a.size()));
    auto ping = build_mac_ping(1, false, 631);
    disp.onReceiveNew(ping.data(), static_cast<int>(ping.size()),
                      rxOnMark(disp, ping.size(), 1040000));
    ASSERT_GE(disp.phaseStats().n, 1u);

    auto b = build_grid_sync(true, 9, 632);   // new slot, new anchor
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()));
    EXPECT_EQ(disp.gridState().params.slot_index, 9u);
    EXPECT_EQ(disp.phaseStats().n, 0u)
        << "old samples describe the old anchor";
}

TEST_F(RealNodeFixture, GridSyncDoesNotReachTheApplication) {
    auto bytes = build_grid_sync(true, 4, 640);
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));
    EXPECT_EQ(disp.macCounters().ping_rx, 0u);
    EXPECT_EQ(disp.macCounters().echo_tx, 0u);
}

// ---------------------------------------------------------------------------
// B3 — one receive window per round. Default OFF until T_detect is measured.
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, TimedRxDefaultsToOff) {
    // Narrowing three windows to one trades a 3x reception margin for battery
    // on the strength of an unmeasured T_detect. The mechanism ships; the
    // switch waits for HW-2's number.
    EXPECT_FALSE(disp.timedRxEnabled());
    EXPECT_FALSE(disp.timedRxActive());
}

TEST_F(RealNodeFixture, TimedRxNeedsAGridEvenWhenEnabled) {
    disp.setTimedRxEnabled(true);
    EXPECT_FALSE(disp.timedRxActive()) << "no grid, no timed window";
}

TEST_F(RealNodeFixture, TimedRxNeedsTheCrystal) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    disp.setTimedRxEnabled(true);
    auto g = build_grid_sync(true, 4, 700);
    disp.onReceiveNew(g.data(), static_cast<int>(g.size()));
    ASSERT_TRUE(disp.gridState().active);

    // rtcSlowSrc is Unknown by default — the safe reading.
    EXPECT_FALSE(disp.timedRxActive())
        << "a node that cannot hold phase must stay in Mode A, visibly";

    disp.setRtcSlowSrc(phase::RtcSlowSrc::InternalRc);
    EXPECT_FALSE(disp.timedRxActive()) << "~5 % is not a clock";
}

TEST_F(RealNodeFixture, ALaterBurstCopyAnchorsWhereCopyZeroWas) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    // A GridSync declares the position of COPY 0, and it is sent as a 17-copy
    // burst one stride apart. The node adopts from whichever copy it decodes
    // first — and it is in Mode A when it is told about the grid, sweeping a
    // free-running window, so that is rarely copy 0. Solving the anchor from a
    // later copy's T0 displaced every mark the node would ever arm, by an
    // amount that is not even a whole number of slots: the stride is 88000 us
    // against a 46875 us pitch.
    //
    // burstIndex is re-stamped per copy by the hub and the node already backs
    // it out for the drift estimate, so the correction costs nothing new on the
    // wire.
    constexpr int64_t kT0Copy0 = 5'000'000;

    // RxDone is derived from each copy's OWN length. T0 is preamble-relative,
    // so the copies are exactly one stride apart at T0 however long each frame
    // is — but proto3 omits burstIndex when it is 0, so copy 0 really is a
    // couple of bytes shorter than copy 5 and its RxDone sits correspondingly
    // earlier. Handing both the same offset would compare two different T0s.
    auto deliver = [&](const std::vector<uint8_t>& f, int64_t t0) {
        const int64_t rxdone =
            t0 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) f.size());
        disp.onReceiveNew(const_cast<uint8_t*>(f.data()),
                          static_cast<int>(f.size()), rxdone);
    };

    auto copy0 = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/780);
    deliver(copy0, kT0Copy0);
    ASSERT_TRUE(disp.gridState().active);
    const int64_t anchor_from_copy0 = disp.gridState().anchor_us;

    // The same frame, five copies later — so its T0 is five strides after
    // copy 0's, which is what the radio would hand the node.
    constexpr uint32_t kIdx = 5;
    auto copy5 = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/781,
                                 timedgrid::kSlotCount, timedgrid::kSlotPitchUs,
                                 /*burst_index=*/kIdx);
    deliver(copy5, kT0Copy0 + (int64_t) kIdx * drift::kCopySpacingUs);
    ASSERT_TRUE(disp.gridState().active);

    EXPECT_EQ(disp.gridState().anchor_us, anchor_from_copy0)
        << "which copy of the burst the node happens to decode must not move "
           "its anchor — the declaration describes copy 0";
}

TEST_F(RealNodeFixture, TimedRxNeedsATrustworthyPhase) {
    disp.setTimedRxEnabled(true);
    disp.setRtcSlowSrc(phase::RtcSlowSrc::Crystal);
    auto g = build_grid_sync(true, 4, 710);
    disp.onReceiveNew(g.data(), static_cast<int>(g.size()));

    // Adoption resets the phase stats, so there is no baseline yet.
    EXPECT_EQ(disp.phaseStats().n, 0u);
    EXPECT_FALSE(disp.timedRxActive())
        << "promotion needs a long baseline; demotion is immediate";
}

TEST_F(RealNodeFixture, ArmInstantLeadsTheMarkByTheArmLead) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    auto g = build_grid_sync(true, 4, 720);
    disp.onReceiveNew(g.data(), static_cast<int>(g.size()));
    ASSERT_TRUE(disp.gridState().active);

    const int64_t now = disp.expectedT0Us() - 100000;
    const int64_t arm = disp.nextArmInstantUs(now);
    const int64_t t0  = gridstate::nextT0Us(disp.gridState(), now);
    EXPECT_EQ(t0 - arm, (int64_t) timedgrid::kArmLeadUs);
}

TEST_F(RealNodeFixture, MissedMarksCountButNeitherDemoteNorCostTheGrid) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    // This asserted, until 2026-09-20, that three missed marks demote.
    //
    // They no longer do. The hub publishes pending::allListening() in both
    // GridSync and GridBeacon — deliberately — so every node arms its window
    // every round and almost every one of those windows is legitimately empty.
    // Three of them is 4.5 s of ordinary quiet, not evidence of a broken link.
    // Demotion rests on the beacon heartbeat (SyncStale) instead; see the
    // Demotion banner in TimedModePolicy.h.
    //
    // The count SURVIVES: WMR is built on it. It is the demotion that went.
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/820);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);

    for (uint32_t i = 0; i < 6; ++i) {
        disp.noteMarkArmed(kTestWindowGen);
        disp.noteMarkMissed(kTestWindowGen);
    }
    EXPECT_EQ(disp.consecutiveMissedMarks(), 6u)
        << "counted, and well past the old threshold of three";
    EXPECT_TRUE(disp.gridState().active)
        << "the grid was kept across a demotion since fw 1.0.89, and now there "
           "is no demotion here to keep it across";
}

TEST_F(RealNodeFixture, AMarkThatHeardNothingForThisNodeIsMissedAtTheNextMark) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    // Review finding 5 (2026-09-15). A mark window that received a CRC failure or a
    // neighbour's frame was neither hit nor closed empty, so it was never counted —
    // and a node hearing its neighbour instead of its own frame every round never
    // demoted, while the rule says a miss is "no frame ADDRESSED to me at my mark".
    // Arming the NEXT mark resolves it: that round is over, and the dispatcher task
    // has had a full round to deliver a hit for it.
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/760);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);

    disp.noteMarkArmed(kTestWindowGen);
    ASSERT_EQ(disp.consecutiveMissedMarks(), 0u) << "nothing resolved yet";

    disp.noteMarkArmed(kTestWindowGen + 1);
    EXPECT_EQ(disp.consecutiveMissedMarks(), 1u)
        << "the previous mark was armed and nothing addressed to this node arrived";

    // A hit resolves a mark, so the one after it owes nothing — but only when it
    // comes from the mark's OWN window, so it is passed that generation.
    disp.noteMarkHit(kTestWindowGen + 1);
    disp.noteMarkArmed(kTestWindowGen + 2);
    EXPECT_EQ(disp.consecutiveMissedMarks(), 1u) << "a hit is not a miss";
}

// ---------------------------------------------------------------------------
// Review finding 13 (2026-09-20): a mark is kept only by the window that armed
// it. Before this, the hit keyed on "addressed to me" alone, so any frame heard
// by ANY window resolved whatever mark was open — and a sweep deliberately
// mis-arming its windows still reported `armed 189, hit 189` at every offset,
// including +19 000 us (window opens 760 us AFTER T0) and -20 000 us (38 ms
// early). The miss path had carried the generation since finding 5; the hit
// path never got it.
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, AWindowThatIsNotTheMarksOwnCannotHitIt) {
    disp.noteMarkArmed(kTestWindowGen);

    // Some other window heard the frame. It proves the node was served; it says
    // nothing about whether THIS mark's window opened in the right place.
    disp.noteMarkHit(kTestWindowGen + 7);
    EXPECT_TRUE(disp.markWindowOpen())
        << "a foreign window must not resolve the mark";

    disp.noteMarkHit(kTestWindowGen);
    EXPECT_FALSE(disp.markWindowOpen()) << "the mark's own window keeps it";
}

TEST_F(RealNodeFixture, ABroadcastFrameDoesNotBookAMarkHit) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    // The beacon half of finding 13. GridBeacon and GridDemote are addressed to
    // the BROADCAST address, and the node's "is this mine" test accepts
    // broadcast — so every beacon used to close whatever grid mark was open,
    // inflating windows_hit by ~1 per 233 rounds and resetting the demotion
    // counter on a frame that says nothing about whether this node's own window
    // worked. The phase path has always refused CMD_GRIDBEACON explicitly; the
    // hit path did not.
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/781);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);

    disp.noteMarkArmed(kTestWindowGen);
    ASSERT_TRUE(disp.markWindowOpen());

    // NEUTRALISE THE SENTINEL so the unicast check is the only thing deciding.
    // A host-injected frame carries no window generation, so without this the
    // sentinel rejects it first and this test passes whatever the unicast check
    // does — which is exactly how a mutant restoring `if (mine)` survived.
    disp.mac0ForTest().setRxWindowGen(kTestWindowGen);

    // Same frame shape, but addressed to everyone rather than to this node.
    auto bcast = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/782,
                                 timedgrid::kSlotCount, timedgrid::kSlotPitchUs,
                                 /*burst_index=*/0,
                                 /*dest_address=*/LoraInterface::broadcastAddressing);
    disp.onReceiveNew(bcast.data(), static_cast<int>(bcast.size()));

    EXPECT_TRUE(disp.markWindowOpen())
        << "a broadcast frame is not evidence that THIS node's window worked";

    // POSITIVE CONTROL. Without it the assertion above could hold simply because
    // nothing in this fixture can ever book a hit — a negative that proves
    // nothing. A unicast frame in the mark's own window must close it.
    auto uni = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/783);
    disp.mac0ForTest().setRxWindowGen(kTestWindowGen);
    disp.onReceiveNew(uni.data(), static_cast<int>(uni.size()));
    EXPECT_FALSE(disp.markWindowOpen())
        << "a unicast frame in the mark's own window must still keep the mark";
}

TEST_F(RealNodeFixture, AFrameCarryingNoWindowGenerationResolvesNothing) {
    // kNoWindowGen is what every non-radio path carries: host-injected frames,
    // anything that did not come through rx_buffer_t. Such a frame cannot say
    // which window heard it, so it must not be allowed to claim a mark — the
    // sentinel has to fail CLOSED, or the gate is decorative on exactly the
    // paths that bypass the radio.
    //
    // THE MARK IS ARMED WITH kNoWindowGen ITSELF, and that is the whole point.
    // Armed with any other generation, the plain generation check below the
    // sentinel would reject the frame anyway, so the test would pass whether or
    // not the sentinel existed — a mutation removing the sentinel SURVIVED
    // exactly that way (2026-09-20). Only when the unknown generation collides
    // with the armed one does the sentinel become separately observable.
    disp.noteMarkArmed(CmdDispatcherTestPeer::kNoWindowGen);
    disp.noteMarkHit(CmdDispatcherTestPeer::kNoWindowGen);
    EXPECT_TRUE(disp.markWindowOpen())
        << "an unknown window must not resolve the mark, even one armed as unknown";
}

TEST_F(RealNodeFixture, AWindowThatIsNotTheMarksOwnCannotMissIt) {
    // The other half: only the window a mark was armed for may close it.
    disp.noteMarkArmed(kTestWindowGen);
    disp.noteMarkMissed(kTestWindowGen + 7);   // some other window closed empty
    EXPECT_EQ(disp.consecutiveMissedMarks(), 0u);
    EXPECT_TRUE(disp.markWindowOpen());

    disp.noteMarkMissed(kTestWindowGen);
    EXPECT_EQ(disp.consecutiveMissedMarks(), 1u);
    EXPECT_FALSE(disp.markWindowOpen());
}

TEST_F(RealNodeFixture, MissedMarksKeyOnAddressedFramesNotOnSilence) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    auto g = build_grid_sync(true, 4, 730);
    disp.onReceiveNew(g.data(), static_cast<int>(g.size()));
    ASSERT_TRUE(disp.gridState().active);

    EXPECT_EQ(disp.consecutiveMissedMarks(), 0u);
    disp.noteMarkOutcome(/*addressed=*/false);
    EXPECT_EQ(disp.consecutiveMissedMarks(), 1u);

    // A frame FOR ME clears it. A window walked through by a neighbour's burst
    // is not empty, which is why the caller passes "addressed", not "received".
    disp.noteMarkOutcome(/*addressed=*/true);
    EXPECT_EQ(disp.consecutiveMissedMarks(), 0u);
}

TEST_F(RealNodeFixture, MarkOutcomesAreTheOnlySourceOfWmr) {
    // windows_armed stayed 0 until this existed, so the rate the design calls
    // "the one that actually distinguishes the modes" read a permanent zero.
    const uint32_t before = disp.macFunnel().windows_armed;
    disp.noteMarkOutcome(true);
    disp.noteMarkOutcome(false);
    EXPECT_EQ(disp.macFunnel().windows_armed, before + 2u);
    EXPECT_EQ(disp.macFunnel().windows_hit, 1u);
    EXPECT_EQ(macfunnel::wmrPpm(disp.macFunnel()), 500000u) << "one of two missed";
}

TEST_F(RealNodeFixture, NoteMarkOutcomeCountsMissesWithoutDemoting) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    // The one-call counting path, beside noteMarkArmed/Hit/Missed. It demoted
    // after kMaxMissedMarks until 2026-09-20 — see
    // MissedMarksCountButNeitherDemoteNorCostTheGrid for why that went.
    auto g = build_grid_sync(true, 4, 740);
    disp.onReceiveNew(g.data(), static_cast<int>(g.size()));
    ASSERT_TRUE(disp.gridState().active);

    for (uint32_t i = 0; i < 5; ++i)
        disp.noteMarkOutcome(false);

    EXPECT_EQ(disp.consecutiveMissedMarks(), 5u) << "every one of them counted";
    EXPECT_TRUE(disp.gridState().active);

    // The other half is unchanged: an addressed frame zeroes the run.
    disp.noteMarkOutcome(true);
    EXPECT_EQ(disp.consecutiveMissedMarks(), 0u);
}

// ---------------------------------------------------------------------------
// B4 — a byte-identical retransmit is answered, not dropped
// ---------------------------------------------------------------------------
//
// The hub packs a tracked command ONCE and retransmits the stored bytes, so a
// retry carries the SAME msgid. The node's replay filter admits only
// msgid > rx_id_, so before this the retry was dropped in silence and no ack
// could ever be regenerated: the hub retried four times, gave up, and tore the
// session down. Shipping the hub's pack-once half alone made the retry path
// strictly WORSE than the fresh-msgid behaviour it replaced.
//
// The whole difficulty is that Mode A sends seventeen copies of every command,
// so sixteen duplicates per command are expected and must stay silent. The
// discriminator is time — see AckCache.h.

namespace {
int drain_acks(CmdDispatcherTestPeer &d) {
    int n = 0;
    CmdDispatcher::tx_command_t c{};
    while (xQueueReceive(d.txCmdQueueNew, &c, 0) == pdTRUE)
        if (c.cmd == (blinds_syscmd_base_t) BlindsStatusCmd::SYSCMD_ACK) ++n;
    return n;
}
}  // namespace

TEST_F(RealNodeFixture, AnAcceptedSysopIsAcked) {
    useSession();   // node N10: commands need a session
    auto op = pack_sysop_op(/*msgid=*/900, CLIENT_OPERATION__CMD_STATUS);
    disp.onReceiveNew(op.data(), static_cast<int>(op.size()));
    EXPECT_EQ(drain_acks(disp), 1);
}

// Measured 2026-09-15 on node 2: the only GridSync after a login was lost and
// never re-sent; the node sat in Mode A for 13 minutes. The hub now re-publishes
// until the node confirms, so the node must confirm — once per GridSync.
TEST_F(RealNodeFixture, AnAdoptedGridSyncIsAckedOnce) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/800);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);

    // Another copy of the same burst: same msgid, stops at the replay check.
    auto copy = build_grid_sync(true, 4, 800, timedgrid::kSlotCount,
                                timedgrid::kSlotPitchUs, /*burst_index=*/1);
    disp.onReceiveNew(copy.data(), static_cast<int>(copy.size()));

    EXPECT_EQ(drain_acks(disp), 1) << "one confirmation per GridSync, not per copy";
}

TEST_F(RealNodeFixture, ARefusedGridSyncIsNotAcked) {
    // A node that disagrees with the grid must not tell the hub it is on it.
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/810,
                              /*slot_count=*/7);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_FALSE(disp.gridState().active) << "precondition: refused";
    EXPECT_EQ(drain_acks(disp), 0);
}

TEST_F(RealNodeFixture, TheOtherSixteenBurstCopiesStaySilent) {
    useSession();   // node N10: commands need a session
    // The trap the cache exists for. A naive cached ack answers all sixteen —
    // sixteen uplinks per command, on a battery node, for a command that
    // already succeeded. That is worse than the bug it fixes.
    auto op = pack_sysop_op(/*msgid=*/901, CLIENT_OPERATION__CMD_STATUS);
    disp.onReceiveNew(op.data(), static_cast<int>(op.size()));
    ASSERT_EQ(drain_acks(disp), 1) << "the first copy is acked";

    for (int copy = 2; copy <= 17; ++copy)
        disp.onReceiveNew(op.data(), static_cast<int>(op.size()));

    EXPECT_EQ(drain_acks(disp), 0)
        << "every duplicate inside the burst span must be silent";
}

TEST_F(RealNodeFixture, AnUnseenIdBehindTheMarkIsAcceptedOnceThenRefused) {
    useSession();   // node N10: commands need a session
    // This test USED TO assert that an id the node had "already moved past" was
    // an ordinary replay and must be dropped. That was the assumption, and it
    // is what made a retried command undeliverable: pack-once retransmits the
    // byte-identical frame, so a retry is never a forward jump.
    //
    // The replay filter is now a sliding window. An id BELOW the mark that the
    // node has never seen is a reordered frame and is accepted — once. The
    // second attempt finds its bit set and is refused, which is the property
    // the filter actually exists for.
    auto a = pack_sysop_op(/*msgid=*/910, CLIENT_OPERATION__CMD_STATUS);
    disp.onReceiveNew(a.data(), static_cast<int>(a.size()));
    ASSERT_EQ(drain_acks(disp), 1);

    auto behind = pack_sysop_op(/*msgid=*/905, CLIENT_OPERATION__CMD_STATUS);
    disp.onReceiveNew(behind.data(), static_cast<int>(behind.size()));
    EXPECT_EQ(drain_acks(disp), 1)
        << "a frame the node has never seen must be acted on, not discarded "
           "because something with a higher id arrived first";

    disp.onReceiveNew(behind.data(), static_cast<int>(behind.size()));
    EXPECT_EQ(drain_acks(disp), 0)
        << "and the same id a second time is a replay again — within the burst "
           "span it is a copy, so it is silent either way";
}

TEST_F(RealNodeFixture, APlaintextDuplicateNeverMakesTheNodeTransmit) {
    // The security half. Recovering a lost ack must not become an
    // unauthenticated uplink trigger: an attacker who observed a msgid could
    // otherwise replay it in plaintext to make the node transmit on demand.
    // These frames are plaintext (no session in this fixture). Since node N10
    // a plaintext sysop before a session is not executed at all, so neither
    // the first copy nor a duplicate old enough to be a genuine retry may
    // produce an uplink.
    auto op = pack_sysop_op(/*msgid=*/920, CLIENT_OPERATION__CMD_STATUS);
    disp.onReceiveNew(op.data(), static_cast<int>(op.size()));
    ASSERT_EQ(drain_acks(disp), 0) << "a plaintext sysop before a session is refused (N10)";

    // Past the burst span, so classify() would say ReAck on an encrypted frame.
    std::this_thread::sleep_for(
        std::chrono::microseconds(ackcache::kBurstSpanUs + 50000));

    disp.onReceiveNew(op.data(), static_cast<int>(op.size()));
    EXPECT_EQ(drain_acks(disp), 0)
        << "a plaintext duplicate must never produce an uplink, however old";
}

TEST_F(RealNodeFixture, AckingACommandArmsTheReAckCache) {
    useSession();   // node N10: commands need a session
    // Wiring half 1: sendCommandAck populates the cache. It is recorded there
    // rather than at the three handler call sites so a handler added later
    // cannot forget to do it — this asserts that placement holds.
    EXPECT_FALSE(disp.ackCacheForTest().valid()) << "nothing acked yet";

    auto op = pack_sysop_op(/*msgid=*/930, CLIENT_OPERATION__CMD_STATUS);
    disp.onReceiveNew(op.data(), static_cast<int>(op.size()));
    ASSERT_EQ(drain_acks(disp), 1);

    EXPECT_TRUE(disp.ackCacheForTest().valid());
    EXPECT_EQ(disp.ackCacheForTest().fcnt(), 930u);
    EXPECT_EQ(disp.ackCacheForTest().reacks(), 0);
}

TEST_F(RealNodeFixture, TheArmedCacheWouldReAckOnceTheBurstSpanHasPassed) {
    useSession();   // node N10: commands need a session
    // Wiring half 2: the cache the dispatcher actually built yields ReAck at
    // the right time. Together with the test above and ack_cache_test.cpp this
    // leaves exactly one unverified link — the `&& was_encrypted` conjunction
    // and the sendCommandAck call inside it — because producing an encrypted
    // duplicate needs a hub-side AES-GCM helper the host fixture does not have.
    // Stated here rather than left implicit.
    auto op = pack_sysop_op(/*msgid=*/931, CLIENT_OPERATION__CMD_STATUS);
    disp.onReceiveNew(op.data(), static_cast<int>(op.size()));
    ASSERT_EQ(drain_acks(disp), 1);
    const ackcache::Cache &c = disp.ackCacheForTest();
    ASSERT_TRUE(c.valid());

    const int64_t armed_at = c.firstSeenUs();
    EXPECT_EQ(ackcache::classify(c, 931, armed_at + 1000),
              ackcache::Decision::SilentCopy) << "immediately: a burst copy";
    EXPECT_EQ(ackcache::classify(c, 931, armed_at + ackcache::kBurstSpanUs - 1),
              ackcache::Decision::SilentCopy) << "still inside the burst";
    EXPECT_EQ(ackcache::classify(c, 931, armed_at + ackcache::kBurstSpanUs),
              ackcache::Decision::ReAck) << "past it: a genuine retry";
    EXPECT_EQ(ackcache::classify(c, 999, armed_at + ackcache::kBurstSpanUs),
              ackcache::Decision::NotADuplicate) << "a different command";
}

// ---------------------------------------------------------------------------
// B3 — Mode B was unreachable on the node side; three separate reasons
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, AdoptingAGridEnablesTimedRx) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    // setTimedRxEnabled() had no caller anywhere, so timed_rx_enabled_ was
    // permanently false and timedRxActive() returned false BEFORE consulting
    // the grid at all. A node could accept a GridSync, solve its anchor, and
    // still never arm a timed window. The hub asking for a grid IS the trigger.
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/700);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()), /*rx_us=*/5'000'000);

    ASSERT_TRUE(disp.gridState().active);
    EXPECT_TRUE(disp.timedRxEnabledForTest())
        << "adopting a grid is what makes Mode B reachable";
}

TEST_F(RealNodeFixture, ThePhaseExpectationTracksTheGridInsteadOfFreezing) {
    useSession();   // node N10: commands need a session
    // expected_t0_us_ was assigned once at adoption and never advanced, so
    // every sample after the first was measured against a mark one round
    // further in the past — +1.5 s, +3.0 s, and so on. phaseTrustworthy()
    // requires zero samples outside the guard, so it went permanently false on
    // the SECOND addressed frame and Mode B could never be entered. The failure
    // was silent and looked like a clock fault.
    auto gs = build_grid_sync(true, /*slot=*/0, /*msgid=*/710);
    const int64_t anchor_rx = 10'000'000;
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()), anchor_rx);
    ASSERT_TRUE(disp.gridState().active);

    // Compare two SAMPLED frames, not the adoption-time value: adoption records
    // the next mark, and a frame arriving just after that mark shares it. Two
    // frames a round apart are the honest comparison.
    // Place T0 on the mark, not RxDone. The hub fires EARLIER for a longer
    // frame precisely so that T0 — the SFD end — lands on the mark whatever the
    // payload length; putting RxDone on the mark instead leaves an error equal
    // to the difference in n_sym between two frame sizes, which for a GridSync
    // against a sysop is 14.3 ms and would sail past the 14.08 ms guard. That
    // is a real effect, and getting it wrong here would have looked like a
    // phase bug in the code rather than in the test.
    auto op1 = pack_sysop_op(/*msgid=*/711, CLIENT_OPERATION__CMD_STATUS);
    const int64_t mark1 = disp.expectedT0Us() + timedgrid::kRoundUs;
    const int64_t rx1 = mark1 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) op1.size());
    disp.onReceiveNew(op1.data(), static_cast<int>(op1.size()), rx1);
    const int64_t expectation1 = disp.expectedT0Us();
    ASSERT_NE(expectation1, 0);

    auto op2 = pack_sysop_op(/*msgid=*/712, CLIENT_OPERATION__CMD_STATUS);
    const int64_t mark2 = mark1 + timedgrid::kRoundUs;
    const int64_t rx2 = mark2 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) op2.size());
    disp.onReceiveNew(op2.data(), static_cast<int>(op2.size()), rx2);

    EXPECT_NE(disp.expectedT0Us(), expectation1)
        << "the expectation is frozen — every later sample is a round further out";
    EXPECT_EQ(disp.expectedT0Us() - expectation1, (int64_t) timedgrid::kRoundUs)
        << "it must advance by exactly one round";

    // And the phase error must stay small, which is the whole point: with a
    // frozen expectation the second sample reads +1.5 s and phaseTrustworthy()
    // goes permanently false.
    EXPECT_LT((uint32_t) std::abs((long) disp.phaseStats().last_us), 2000u)
        << "a frame placed exactly on its mark must read a near-zero phase "
           "error; the frozen expectation made the second sample read +1.5 s, "
           "which is what put phaseTrustworthy() permanently false";
}

// MissedMarksActuallyDemote stood here until 2026-09-20. Its subject — that the
// counter must be ACTED on, not merely incremented — was real when the demotion
// body sat in a callerless noteMarkOutcome. The criterion itself is now retired
// (it measured hub silence), so the test asserted the opposite of the contract.
// The counting half it also covered lives in
// MissedMarksCountButNeitherDemoteNorCostTheGrid.

TEST_F(RealNodeFixture, AnAddressedFrameResetsTheMissedMarkCount) {
    useSession();   // node N10: commands need a session
    auto gs = build_grid_sync(true, /*slot=*/7, /*msgid=*/730);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()), 30'000'000);
    ASSERT_TRUE(disp.gridState().active);

    disp.noteMarkArmed(kTestWindowGen);
    disp.noteMarkMissed(kTestWindowGen);
    disp.noteMarkArmed(kTestWindowGen);
    disp.noteMarkMissed(kTestWindowGen);
    ASSERT_EQ(disp.consecutiveMissedMarks(), 2u) << "two is below the threshold";

    // A frame addressed to us resets the count, so the third miss must not
    // demote — it is the FIRST of a new run, not the third of the old one.
    // (A demotion shows as the count being consumed; the grid itself is kept.)
    auto op = pack_sysop_op(/*msgid=*/731, CLIENT_OPERATION__CMD_STATUS);
    disp.onReceiveNew(op.data(), static_cast<int>(op.size()), 30'100'000);

    disp.noteMarkArmed(kTestWindowGen);
    disp.noteMarkMissed(kTestWindowGen);
    EXPECT_EQ(disp.consecutiveMissedMarks(), 1u);
}

TEST_F(RealNodeFixture, AnAddressedFrameCommitsExactlyOnePhaseSample) {
    useSession();   // node N10: commands need a session
    // Adopt a grid first, because that is what production does. This test used
    // to seed the expectation with setExpectedT0Us(), a setter no production
    // path ever calls — and relying on it hid the fact that the expectation was
    // never advanced. The commit now gates on the grid, so the test has to
    // establish one.
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/0, /*msgid=*/519);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()), /*rx_us=*/1'000'000);
    ASSERT_TRUE(disp.gridState().active);
    disp.resetPhaseStats();

    // rx_us must be REAL: onReceiveNew defaults it to 0, and 0 means "no
    // timestamp", which correctly commits nothing. Passing the default here
    // would have made this test pass for the wrong reason.
    auto bytes = build_mac_ping(/*seq=*/1, /*want_echo=*/false, /*msgid=*/520);
    const int64_t rx = rxOnMark(disp, bytes.size(), 1'040'000, /*err_us=*/300);
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()), rx);
    EXPECT_EQ(disp.phaseStats().n, 1u);
}

// (The v0 length re-encode check, FrameCanon.h, and its five tests went with
// the v0 envelope in S8 / W5: v1's header is fixed-layout and the tag covers
// every raw byte, so a padded or unknown-field frame no longer verifies at all;
// the node dropped the check and its counters. Its v1 framing is pinned in the
// node repo's test/unit_mac_wire_test.cpp.)

// ---------------------------------------------------------------------------
// Once a session exists, every command must be encrypted
// ---------------------------------------------------------------------------
//
// The plaintext rejection named CMD_OPERATION and CMD_SYSOP only, so seven
// other authority-bearing downlinks were accepted unauthenticated by a node
// with a live session. The LoraHeader is plaintext on every frame, so an
// attacker in radio range reads destAddress and msgid directly and needs only
// msgid in (rx_id_, rx_id_ + 1024].
//
// The session is established the production way — a LoginMsg, which CARRIES the
// base nonce — rather than by reaching into set_base_nonce(). That matters:
// login is the one exemption in the new rule, so establishing the session this
// way also proves the exemption still works.

TEST_F(RealNodeFixture, AResentScheduleIsAckedButNotWrittenToFlashAgain) {
    useSession();   // node N10: commands need a session
    // The hub re-sends a ScheduleConfig until it hears the ack. Measured
    // 2026-09-15 on node 2 (fw 1.0.85): every copy rewrote config.txt, and the
    // reset that emptied it came during the save of such a repeat.
    auto first = pack_schedule_op(/*msgid=*/300, /*version=*/0x5420144e,
                                  NODE_MODE__MODE_INTERACTIVE);
    disp.onReceiveNew(first.data(), static_cast<int>(first.size()));
    ASSERT_EQ(sys.getSchedVersion(), 0x5420144eu);
    ASSERT_EQ(sys.save_calls(), 1);

    auto again = pack_schedule_op(/*msgid=*/301, /*version=*/0x5420144e,
                                  NODE_MODE__MODE_INTERACTIVE);
    disp.onReceiveNew(again.data(), static_cast<int>(again.size()));
    EXPECT_EQ(sys.save_calls(), 1) << "the same schedule again is not a flash write";
    EXPECT_EQ(drain_acks(disp), 2) << "but it is acked, or the hub keeps re-sending";

    auto changed = pack_schedule_op(/*msgid=*/302, /*version=*/0x5420144f,
                                    NODE_MODE__MODE_INTERACTIVE);
    disp.onReceiveNew(changed.data(), static_cast<int>(changed.size()));
    EXPECT_EQ(sys.save_calls(), 2) << "a new schedule is saved";
}

TEST_F(RealNodeFixture, APlaintextScheduleIsRefusedOnceASessionExists) {
    // The worst of them. ScheduleConfig replaces the schedule WHOLESALE — it is
    // idempotent by design — so one unauthenticated frame saying "open at
    // 03:00, every day" opens every blind every night. A physical-security
    // bypass with no key.
    auto login = pack_login_op(/*msgid=*/800, /*nonce=*/0xABCDEF01);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()), 1'000'000);

    const uint32_t before = disp.macFunnel().addressed;
    auto sched = pack_schedule_op(/*msgid=*/801, /*version=*/0xBEEF,
                                  NODE_MODE__MODE_INTERACTIVE);
    disp.onReceiveNew(sched.data(), static_cast<int>(sched.size()), 1'100'000);

    // It reached the address filter (so this is not an addressing accident) and
    // was then refused for being plaintext.
    EXPECT_GT(disp.macFunnel().addressed, before);
    EXPECT_NE(sys.getSchedVersion(), 0xBEEFu)
        << "an unauthenticated frame must not be able to rewrite the schedule";
}

TEST_F(RealNodeFixture, AnUnauthenticatedFrameCannotRatchetTheReplayCounter) {
    // The gate has to run BEFORE the replay window, not merely exist.
    //
    // The replay check accepts any forward jump inside (rx_id_, rx_id_ + 1024]
    // and ASSIGNS rx_id_ on the way through. While the plaintext rejection sat
    // after it, an attacker did not need to get a command executed to do
    // damage: one injected frame at msgid = observed + 1024 pushed the counter
    // past everything the hub had queued, and every legitimate command was
    // then rejected as a replay until the next LOGIN. The frame was refused
    // and the link was still wedged.
    disp.setSessionIdForTest(kHubAddr, 0xABCDEF01);

    const uint32_t before = disp.rxFcntForTest();
    auto sched = pack_schedule_op(/*msgid=*/before + 1000, /*version=*/0xBEEF,
                                  NODE_MODE__MODE_INTERACTIVE);
    disp.onReceiveNew(sched.data(), static_cast<int>(sched.size()), 1'100'000);

    EXPECT_EQ(disp.rxFcntForTest(), before)
        << "a plaintext frame must be refused before it can touch the counter";
    EXPECT_NE(sys.getSchedVersion(), 0xBEEFu);
}

TEST_F(RealNodeFixture, AnUnknownSenderCannotWalkPastThePlaintextGate) {
    // The gate used to ask "do I hold a base nonce for the SENDER" — and
    // senderaddress is a plaintext field the node never validates. Naming a
    // sender the node has never heard of made get_base_nonce fail, so the gate
    // did not fire AT ALL: the frame went on to ratchet rx_message_id_, set
    // destAddress to the attacker's address, and reach ScheduleConfig,
    // BaseNonceExchange, GridSync, TimeSync and CoverConfig. Four such frames
    // naming four unknown senders also evict the hub's real base nonce, because
    // findOrCreatePeer drops slot 0 when the four-entry peer table is full.
    //
    // The predicate was keyed on the one field the attacker chooses. The test
    // that was meant to cover this sent from kHubAddr — the single sender for
    // which the old gate happened to work.
    disp.setSessionIdForTest(kHubAddr, 0xABCDEF01);

    const uint32_t before = disp.rxFcntForTest();
    auto sched = pack_schedule_op(/*msgid=*/before + 1000, /*version=*/0xBEEF,
                                  NODE_MODE__MODE_INTERACTIVE,
                                  /*sender=*/0x77);   // never seen by this node
    disp.onReceiveNew(sched.data(), static_cast<int>(sched.size()), 1'100'000);

    EXPECT_NE(sys.getSchedVersion(), 0xBEEFu)
        << "naming an unknown sender must not be a way past the gate";
    EXPECT_EQ(disp.rxFcntForTest(), before)
        << "and it must not ratchet the replay counter on its way through";
}

TEST_F(RealNodeFixture, LoginItselfStaysAcceptedInPlaintext) {
    // The single exemption, and it has to be exactly one: LoginMsg carries the
    // base nonce, so it IS the bootstrap. The hub clears session_confirmed_
    // before sending it precisely so it goes out in the clear — which is what
    // lets a node whose nonce has diverged recover. Refusing it would make the
    // link unrecoverable after any nonce divergence.
    //
    // "A session already exists" is seeded directly rather than by sending a
    // first LoginMsg. handleLogin() rate-limits logins to one per 5 s (F-30)
    // off the REAL monotonic clock, which does not advance with the rx_us the
    // test hands in: two logins 100 ms apart on the simulated clock land in the
    // same real millisecond, so the second is dropped by the limiter and the
    // test would be measuring F-30, not the security gate.
    disp.setSessionIdForTest(kHubAddr, 0x11223344);
    uint32_t bn = 0;
    ASSERT_TRUE(disp.getSessionIdForTest(kHubAddr, bn));
    ASSERT_EQ(bn, 0x11223344u) << "precondition: a session exists";

    // Now the recovery case: the hub has lost its state and re-logs in, in the
    // clear. Every other plaintext command from this peer is refused at this
    // point (see APlaintextScheduleIsRefusedOnceASessionExists); LOGIN must not
    // be, or the link can never recover from a nonce divergence.
    auto login = pack_login_op(/*msgid=*/811, /*nonce=*/0x55667788);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()), 2'100'000);

    EXPECT_TRUE(disp.getSessionIdForTest(kHubAddr, bn));
    EXPECT_EQ(bn, 0x55667788u)
        << "plaintext login is the recovery path and must never be refused";
}

// ---------------------------------------------------------------------------
// C2 — the wiring, not the arithmetic
// ---------------------------------------------------------------------------
//
// ClassAWindows.h had a full test suite and noteUplinkSent() had none, which is
// the §11a shape: the sequencing was right and what fed it was not. These three
// pin the feed.

TEST_F(RealNodeFixture, ClassAWindowsOnlyOpenForAnAutomaticModeNode) {
    // An interactive node is awake with the free-running Mode A window, which is
    // wider and already open. Class A exists to buy a SLEEPING node a reply
    // without any clock agreement; taking over the shared one-shot timer for an
    // awake node just moves its windows somewhere less useful.
    sys.setAutoMode(false);
    disp.noteUplinkSent(/*t_txdone_us=*/5'000'000, /*uplink_len=*/60);
    EXPECT_FALSE(disp.classAActive())
        << "an interactive node must not place windows off its own uplink";

    sys.setAutoMode(true);
    disp.noteUplinkSent(/*t_txdone_us=*/5'000'000, /*uplink_len=*/60);
    EXPECT_TRUE(disp.classAActive());
}

TEST_F(RealNodeFixture, AGridBeatsClassAWindows) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    // Mode B's marks ARE the schedule. Both mechanisms drive the same one-shot,
    // so letting an uplink activate Class A while a grid is adopted means
    // whichever ran last wins and the node's mark rate collapses for reasons no
    // beacon field explains.
    sys.setAutoMode(true);
    auto grid = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/900);
    disp.onReceiveNew(grid.data(), static_cast<int>(grid.size()));
    ASSERT_TRUE(disp.gridState().active);

    disp.noteUplinkSent(/*t_txdone_us=*/5'000'000, /*uplink_len=*/60);
    EXPECT_FALSE(disp.classAActive())
        << "a node on the hub's grid must not be pulled onto its own uplink";
}

TEST_F(RealNodeFixture, TheWindowHangsOffT0NotOffTxDone) {
    // T0_uplink is TxDone minus the frame's OWN air time. Using TxDone directly
    // is wrong by n_sym(len)*T_sym — 18.4 ms to 92.2 ms across this fleet's
    // frame sizes — so short frames work and long ones fail, which reads as
    // interference rather than as arithmetic.
    sys.setAutoMode(true);
    const int64_t txdone = 5'000'000;
    disp.noteUplinkSent(txdone, /*uplink_len=*/60);
    ASSERT_TRUE(disp.classAActive());

    const int64_t t0   = classa::t0UplinkUs(txdone, 60);
    // rx1OpenUs already carries the PROTOCOL lead (T_pre + G before the
    // window's own T0); the lead the caller passes is the SOFTWARE one, the
    // ~1 ms between the timer callback and the radio actually listening. Two
    // different leads, both subtracted, exactly as Mode B does it.
    const int64_t open = classa::rx1OpenUs(t0);
    const int64_t kSoftwareLeadUs = 1000;
    const int64_t now   = t0 + 100'000;
    const int64_t delay = disp.classAArmDelayUs(now, kSoftwareLeadUs);
    EXPECT_EQ(now + delay + kSoftwareLeadUs, open)
        << "the arm must be placed from T0_uplink, not from TxDone";

    // And the same length dependence, stated as the failure it caused.
    EXPECT_NE(t0, classa::t0UplinkUs(txdone, 20))
        << "T0 must depend on the frame length, or the error is invisible until "
           "a long frame is sent";
}

TEST_F(RealNodeFixture, TheClassASequenceStopsBeingActiveWhenItIsOver) {
    // "Active" has to mean "there is a window still to open". It used to stay
    // true until the next uplink, so every Mode A window that received anything
    // — for hours — was reported into a finished sequence, and armNextRxWindow
    // kept taking the Class A branch first and relied on a delay of zero to
    // fall through to the mode that actually applied. Both worked. Neither was
    // true, and a state that lies is the thing every other bug in this file
    // grew out of.
    sys.setAutoMode(true);
    disp.noteUplinkSent(/*t_txdone_us=*/5'000'000, /*uplink_len=*/60);
    ASSERT_TRUE(disp.classAActive());

    // RX1 heard something: the reply arrived, so RX2 is pointless and the
    // sequence is done.
    disp.noteClassAWindowResult(/*had_data=*/true);
    EXPECT_FALSE(disp.classAActive())
        << "a reply in RX1 ends the sequence";

    // The other path: RX1 empty leaves RX2 to open, and only then is it over.
    disp.noteUplinkSent(/*t_txdone_us=*/9'000'000, /*uplink_len=*/60);
    ASSERT_TRUE(disp.classAActive());
    disp.noteClassAWindowResult(/*had_data=*/false);
    EXPECT_TRUE(disp.classAActive()) << "RX2 is still to come";
    disp.noteClassAWindowResult(/*had_data=*/false);
    EXPECT_FALSE(disp.classAActive()) << "and after RX2 there is nothing left";
}

TEST_F(RealNodeFixture, ClassAWindowsAreCountedInTheFunnel) {
    // Mode C's FER denominator. The sequence advanced and nothing counted it:
    // every auto-mode wake on node 2 reported windows 0 / hits 0 (2026-09-14)
    // while its RX windows plainly opened.
    sys.setAutoMode(true);
    const macfunnel::Counters before = disp.macFunnelSnapshot();

    disp.noteUplinkSent(/*t_txdone_us=*/5'000'000, /*uplink_len=*/60);
    ASSERT_TRUE(disp.classAActive());
    disp.noteClassAWindowResult(/*had_data=*/false);   // RX1 empty
    disp.noteClassAWindowResult(/*had_data=*/true);    // RX2 heard a frame

    const macfunnel::Counters after = disp.macFunnelSnapshot();
    EXPECT_EQ(after.windows_armed - before.windows_armed, 2u) << "RX1 and RX2 both opened";
    EXPECT_EQ(after.windows_hit - before.windows_hit, 1u) << "only RX2 heard a frame";

    // A result with no sequence running is not a Class A window.
    ASSERT_FALSE(disp.classAActive());
    disp.noteClassAWindowResult(/*had_data=*/true);
    EXPECT_EQ(disp.macFunnelSnapshot().windows_armed, after.windows_armed)
        << "no Class A sequence, nothing to count";
}

// ---------------------------------------------------------------------------
// ModeTest — the mode the node ends up in, not the mode that was asked for.
//
// The policy header has always decided this correctly and been tested for it.
// What went untested was the CALLER: handleModeTest stored `mode` in mt_mode_,
// echoed it into the report, and never touched the node's RX discipline. So the
// "Mode Test B" button produced a Mode A measurement labelled `mode = 2`, and
// the hub logged it as a Mode B result — every Mode B number the fleet could
// produce described the wrong mode.
//
// These drive the real dispatcher through a real encrypted frame, because that
// is the only way to reach the arm path at all: ModeTest requires an
// authenticated frame AND a proven session (mac-layer.md section 4).
// ---------------------------------------------------------------------------
namespace {

constexpr uint32_t kMtNonce = 0x5EED1234;

// The fleet key a test hub hands out, and the AES-CMAC over a beacon's fields.
// Computed here from framecrypto::buildBeaconMacInput rather than from a stored
// golden tag: what can silently disagree between hub and node is WHICH BYTES go
// into the MAC, and a golden tag would pin the node's arithmetic against the
// node's own choice.
const uint8_t kFleetKey[framecrypto::kNetKeyBytes] = {
    0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7,
    0xA8, 0xA9, 0xAA, 0xAB, 0xAC, 0xAD, 0xAE, 0xAF};
constexpr uint32_t kFleetKeyId = 0x5EED0001u;

// What a beacon's FLEET tag is computed over (spec 4.4): the beacon as the
// SIGNER built it. build_grid_beacon writes that tag onto the frame it puts on
// the air, so a signature over different field values is a forgery the node
// must catch -- the substitution the tag exists for.
struct BeaconSig {
    const uint8_t *key;
    uint32_t key_id, round, slot, mask;
    bool mask_valid;
};
BeaconSig beacon_mac(uint32_t key_id, uint32_t round, uint32_t slot, uint32_t mask,
                     bool mask_valid, const uint8_t *key = kFleetKey) {
    return BeaconSig{key, key_id, round, slot, mask, mask_valid};
}

// Wrap an operation message as an encrypted downlink from the hub. Same
// construction as DecryptedDownlinkProvesSessionEndToEnd, hoisted so more than
// one test can reach the authenticated handlers.
// Tier 3: `nonce` is the LOGIN's hub_nonce (== session_id); the node derived
// its own node_nonce via esp_random() when it accepted that LOGIN, which this
// helper cannot know. So it asks the already-logged-in `disp` to seal under
// its own CURRENT session keys instead of re-deriving them — same trick as
// DecryptedDownlinkProvesSessionEndToEnd above. `disp` must already hold a
// session from a LOGIN carrying hub_nonce == `nonce`.
std::vector<uint8_t> encrypt_op(CmdDispatcherTestPeer &disp, DownlinkView &inner,
                                uint32_t msgid, uint32_t nonce = kMtNonce,
                                uint32_t burst_index = 0, bool on_mark = true) {
    DlHdr hdr;
    hdr.destaddress   = kNodeAddr;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = kHubAddr;
    hdr.fcnt         = msgid;
    hdr.burstindex    = burst_index;
    hdr.onmark        = on_mark;   // placed, as the hub places a session downlink
    return seal_op(disp, inner, hdr, nonce);
}

// Encrypted CMD_SYSOP with caller-controlled burstIndex/onMark, for tests
// that need to simulate stamped phase samples on a node that holds a
// session (post-Tier-3, a plaintext SYSOP is refused once one does).
std::vector<uint8_t> encrypted_sysop(CmdDispatcherTestPeer &disp, uint32_t msgid, ClientOperation what,
                                     uint32_t burst_index = 0, bool on_mark = true,
                                     uint32_t nonce = kMtNonce) {
    DlMsg inner;
    inner.cmd_case = DL_SYSOP;
    inner.sysop    = what;
    return encrypt_op(disp, inner, msgid, nonce, burst_index, on_mark);
}

std::vector<uint8_t> encrypted_mode_test(CmdDispatcherTestPeer &disp, ModeTest__Mode mode, uint32_t msgid,
                                         uint32_t grid_period_ms = 1093,
                                         uint32_t seq = 0,
                                         bool counter = true,
                                         bool mac_echo = false,
                                         bool crypto = true) {
    ModeTest mt = MODE_TEST__INIT;
    mt.enable           = true;
    // 0 is the START. The hub resets its sequence immediately before building
    // it, so every later frame in the same test — each mark, and the STOP —
    // carries seq >= 1.
    mt.seq              = seq;
    mt.durations        = 60;
    mt.mode             = mode;
    mt.gridperiodms     = grid_period_ms;
    mt.copies           = 1;
    mt.droppowerprofile = false;
    mt.enablecounter    = counter;
    mt.macecho          = mac_echo;   // the hub always sets it; a test that wants the echo says so
    mt.enablecrypto     = crypto;

    DlMsg inner;
    inner.cmd_case = DL_MODETEST;
    inner.modetest = &mt;
    return encrypt_op(disp, inner, msgid);
}

// A ModeTest that leaves the power-profile field at its proto3 default — the
// frame a sender that has never heard of the field produces. That used to mean
// "pin the CPU at 240 MHz with light sleep off", which is the opposite of what
// the field's own comment promised.
std::vector<uint8_t> encrypted_mode_test_default_profile(CmdDispatcherTestPeer &disp, uint32_t msgid) {
    ModeTest mt = MODE_TEST__INIT;
    mt.enable       = true;
    mt.durations    = 60;
    mt.mode         = MODE_TEST__MODE__MODE_A;
    mt.gridperiodms = 1093;
    mt.copies       = 1;
    // droppowerprofile deliberately NOT set.
    DlMsg inner;
    inner.cmd_case = DL_MODETEST;
    inner.modetest = &mt;
    return encrypt_op(disp, inner, msgid);
}

// The hub's real "ModeTest OFF" frame — the path that restores the node's mode.
std::vector<uint8_t> encrypted_mode_test_off(CmdDispatcherTestPeer &disp, uint32_t msgid) {
    ModeTest mt = MODE_TEST__INIT;
    mt.enable = false;
    DlMsg inner;
    inner.cmd_case = DL_MODETEST;
    inner.modetest = &mt;
    return encrypt_op(disp, inner, msgid);
}

std::vector<uint8_t> encrypted_grid_sync(CmdDispatcherTestPeer &disp, uint32_t slot, uint32_t msgid,
                                        bool with_key = false,
                                        bool enable = true,
                                        uint32_t nonce = kMtNonce) {
    GridSync gs = GRID_SYNC__INIT;
    gs.enable            = enable;
    gs.slotindex         = slot;
    gs.slotcount         = timedgrid::kSlotCount;
    gs.roundus           = timedgrid::kRoundUs;
    gs.pitchus           = timedgrid::kSlotPitchUs;
    gs.txround           = 0;
    gs.txslot            = slot;
    gs.beaconslotindex   = timedgrid::kSlotCount - 1;
    gs.beaconeveryrounds = 233;
    gs.symtimeout        = timedgrid::kSymbolTimeoutSymbols;
    gs.resyncmaxs        = 350;
    gs.uloffsetus        = 60000;
    if (with_key) {
        gs.netkey.data = const_cast<uint8_t *>(kFleetKey);
        gs.netkey.len  = framecrypto::kNetKeyBytes;
        gs.netkeyid    = kFleetKeyId;
    }

    DlMsg inner;
    inner.cmd_case = DL_GRIDSYNC;
    inner.gridsync = &gs;
    return encrypt_op(disp, inner, msgid, nonce);
}

}  // namespace

TEST_F(RealNodeFixture, ModeTestBActuallyPutsTheNodeInTimedRx) {
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));

    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/2);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active) << "the grid must adopt before B is armable";
    ASSERT_TRUE(disp.isSessionProven());

    // Adopting the grid already enables timed RX, so prove the handler is what
    // sets it rather than inheriting a true it never wrote: put the node back
    // in Mode A first, through the same handler.
    auto a = encrypted_mode_test(disp, MODE_TEST__MODE__MODE_A, /*msgid=*/3);
    disp.onReceiveNew(a.data(), static_cast<int>(a.size()));
    ASSERT_TRUE(disp.modeTestActive());
    EXPECT_FALSE(disp.timedRxEnabledForTest())
        << "MODE_A must turn timed RX OFF, or a node with a grid measures B";
    EXPECT_EQ(disp.modeTestReportedMode(), (uint8_t) modetest::Mode::A);

    // Stopped through the hub's own OFF frame, not a test hook: the restore is
    // the half that was already written, and it is what puts Mode A back.
    auto off = encrypted_mode_test_off(disp, /*msgid=*/4);
    disp.onReceiveNew(off.data(), static_cast<int>(off.size()));
    ASSERT_FALSE(disp.modeTestActive());
    ASSERT_TRUE(disp.timedRxEnabledForTest()) << "the restore puts the grid's mode back";

    auto b = encrypted_mode_test(disp, MODE_TEST__MODE__MODE_B, /*msgid=*/5);
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()));
    ASSERT_TRUE(disp.modeTestActive());
    EXPECT_TRUE(disp.timedRxEnabledForTest());
    EXPECT_EQ(disp.modeTestReportedMode(), (uint8_t) modetest::Mode::B);
}

// ---------------------------------------------------------------------------
// A MAC ping and a node that holds a session (HW-7, MAC-1's cost in time).
//
// Every MAC-ping test above runs on a fresh node with no session, where a
// plaintext frame is accepted. A node in the field holds one, and its plaintext
// gate refuses everything but LOGIN and the grid broadcasts - MAC control was
// not on the list. So the hub's ping has never been answered by a real node and
// the turnaround histogram has been `n 0` in every run ever taken.
//
// The ping is deliberately unauthenticated (mac-layer.md section 4: the frames
// being MEASURED may be plaintext; ARMING the test must not be). So the
// exemption is exactly that shape: a PING, and only while a ModeTest that was
// armed by an authenticated frame is running.
// ---------------------------------------------------------------------------
namespace {

std::vector<uint8_t> build_mac_config_plain(bool disable_counter, uint32_t msgid,
                                            uint32_t sender = 1) {
    DlHdr hdr;
    hdr.destaddress   = kNodeAddr;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = sender;
    hdr.fcnt         = msgid;

    MacControl mc = MAC_CONTROL__INIT;
    mc.kind           = MAC_CONTROL__KIND__MAC_CONFIG;
    mc.disablecounter = disable_counter;
    mc.durations      = 60;

    DlMsg op;
    op.header     = &hdr;
    op.cmd_case   = DL_MACCONTROL;
    op.maccontrol = &mc;

    std::vector<uint8_t> out = pack_op(op);
    return out;
}

// Login, then a Mode A ModeTest armed by an ENCRYPTED frame, MAC-1/MAC-2 each
// on or off. crypto_on defaults false: most of the tests below are about the
// ping/counter mechanics, not encryption, and MAC-2 off is the baseline they
// were written against.
void holdSessionAndArmTest(CmdDispatcherTestPeer &disp, bool counter_on, bool crypto_on = false) {
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto a = encrypted_mode_test(disp, MODE_TEST__MODE__MODE_A, /*msgid=*/2, 1093, 0, counter_on,
                                 /*mac_echo=*/true, crypto_on);
    disp.onReceiveNew(a.data(), static_cast<int>(a.size()));
}

// An encrypted MAC ping, built the way a hub with MAC-2 on would send one:
// the WHOLE operation message (header included) sealed under CMD_ENCRYPTED,
// exactly like encrypt_op wraps any other command.
std::vector<uint8_t> build_mac_ping_encrypted(CmdDispatcherTestPeer &disp, uint32_t seq, bool want_echo,
                                              uint32_t msgid, uint32_t nonce = kMtNonce) {
    MacControl mc = MAC_CONTROL__INIT;
    mc.kind     = MAC_CONTROL__KIND__MAC_PING;
    mc.seq      = seq;
    mc.wantecho = want_echo;

    DlMsg inner;
    inner.cmd_case   = DL_MACCONTROL;
    inner.maccontrol = &mc;
    return encrypt_op(disp, inner, msgid, nonce);
}

}  // namespace

TEST_F(RealNodeFixture, APlaintextPingIsRefusedWhenNoTestIsArmed) {
    // The boundary that must hold: outside a test, an unauthenticated frame may
    // not make a session-holding node transmit.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    ASSERT_TRUE(disp.canResumeSession())
        << "precondition: the node holds a session, which is what its plaintext gate asks";
    ASSERT_FALSE(disp.modeTestActive());

    auto ping = build_mac_ping(/*seq=*/1, /*want_echo=*/true, /*msgid=*/500);
    disp.onReceiveNew(ping.data(), static_cast<int>(ping.size()));
    EXPECT_EQ(disp.macCounters().ping_rx, 0u);
    EXPECT_EQ(disp.macCounters().echo_tx, 0u)
        << "an unauthenticated ping must not be a way to make a node transmit";
}

TEST_F(RealNodeFixture, APlaintextPingIsAnsweredWhileAnAuthenticatedTestIsArmed) {
    holdSessionAndArmTest(disp, /*counter_on=*/false);
    ASSERT_TRUE(disp.modeTestActive());

    auto ping = build_mac_ping(/*seq=*/1, /*want_echo=*/true, /*msgid=*/500);
    disp.onReceiveNew(ping.data(), static_cast<int>(ping.size()));
    EXPECT_EQ(disp.macCounters().ping_rx, 1u)
        << "the frames a test MEASURES need no session; only arming does";
    EXPECT_EQ(disp.macCounters().echo_tx, 1u) << "and MAC-0 answers it";
}

TEST_F(RealNodeFixture, APlaintextPingIsRefusedWhenMac2IsOn) {
    // cryptoRequired(cfg, is_mac_control=true) == cfg.crypto_enabled: with MAC-2
    // on, a MAC control frame must be encrypted like everything else. Before
    // this the check existed only in MacSublayers.h and had zero callers, so a
    // plaintext ping was accepted whatever the crypto switch said — the same
    // shape of gap as yesterday's unwired MAC-1 counter check, and it meant
    // MAC-2's cost could never be attributed via the turnaround measurement:
    // the ping the hub sent was never actually encrypted either way.
    holdSessionAndArmTest(disp, /*counter_on=*/false, /*crypto_on=*/true);
    ASSERT_TRUE(disp.modeTestActive());
    ASSERT_TRUE(disp.macSublayers().crypto_enabled);

    auto ping = build_mac_ping(/*seq=*/1, /*want_echo=*/true, /*msgid=*/500);
    disp.onReceiveNew(ping.data(), static_cast<int>(ping.size()));
    EXPECT_EQ(disp.macCounters().ping_rx, 0u)
        << "with MAC-2 on, an unencrypted ping is not the frame the switch asks for";
    EXPECT_EQ(disp.macCounters().echo_tx, 0u);
}

TEST_F(RealNodeFixture, AnEncryptedPingIsAnsweredWhenMac2IsOn) {
    // The other half: with MAC-2 on, a ping sealed the way the hub's downlinks
    // normally are must still reach MAC-0 and be answered — the switch asks for
    // encryption, not for refusing the traffic being measured.
    holdSessionAndArmTest(disp, /*counter_on=*/false, /*crypto_on=*/true);
    ASSERT_TRUE(disp.macSublayers().crypto_enabled);

    auto ping = build_mac_ping_encrypted(disp, /*seq=*/1, /*want_echo=*/true, /*msgid=*/500);
    disp.onReceiveNew(ping.data(), static_cast<int>(ping.size()));
    EXPECT_EQ(disp.macCounters().ping_rx, 1u) << "an encrypted ping must be accepted";
    EXPECT_EQ(disp.macCounters().echo_tx, 1u) << "and answered";
}

TEST_F(RealNodeFixture, APlaintextPingIsStillAnsweredWithMac2Off) {
    // The MAC-0 baseline the MAC-2-on runs above are measured against, pinned
    // explicitly rather than left as an unstated default.
    holdSessionAndArmTest(disp, /*counter_on=*/false, /*crypto_on=*/false);
    ASSERT_FALSE(disp.macSublayers().crypto_enabled);

    auto ping = build_mac_ping(/*seq=*/1, /*want_echo=*/true, /*msgid=*/500);
    disp.onReceiveNew(ping.data(), static_cast<int>(ping.size()));
    EXPECT_EQ(disp.macCounters().ping_rx, 1u);
    EXPECT_EQ(disp.macCounters().echo_tx, 1u);
}

TEST_F(RealNodeFixture, ThePingExemptionEndsWithTheTest) {
    holdSessionAndArmTest(disp, /*counter_on=*/false);
    auto off = encrypted_mode_test_off(disp, /*msgid=*/3);
    disp.onReceiveNew(off.data(), static_cast<int>(off.size()));
    ASSERT_FALSE(disp.modeTestActive());

    auto ping = build_mac_ping(/*seq=*/1, /*want_echo=*/true, /*msgid=*/501);
    disp.onReceiveNew(ping.data(), static_cast<int>(ping.size()));
    EXPECT_EQ(disp.macCounters().ping_rx, 0u) << "a stopped test leaves no door open";
}

TEST_F(RealNodeFixture, APlaintextMacConfigIsStillRefusedWhileATestIsArmed) {
    // Only the PING is exempt. MAC_CONFIG changes what the node enforces; it is
    // honoured only when authenticated, and a plaintext one must not slip
    // through the same door.
    holdSessionAndArmTest(disp, /*counter_on=*/true);
    ASSERT_TRUE(disp.macSublayers().counter_enabled);

    const auto before = disp.uplinkAddress();
    auto cfg = build_mac_config_plain(/*disable_counter=*/true, /*msgid=*/502, /*sender=*/77);
    disp.onReceiveNew(cfg.data(), static_cast<int>(cfg.size()));
    EXPECT_TRUE(disp.macSublayers().counter_enabled)
        << "a plaintext MAC_CONFIG must not be able to switch a sublayer off";
    // The second lock (applying needs authentication) would hold even if the gate
    // let the frame through, so the sublayer state cannot show the gate working.
    // What only the gate protects: uplinks are aimed at the sender of the last
    // frame that passed EVERY gate.
    EXPECT_EQ(disp.uplinkAddress(), before)
        << "a refused frame must not retarget the node's uplinks";
}

TEST_F(RealNodeFixture, WithTheCounterOnAPingSequenceIsChecked) {
    // MAC-1 for control frames is their own sequence: the session's replay
    // window cannot be satisfied by a ping (its msgid is a separate counter) and
    // must not be ratcheted by an unauthenticated frame. So the ping's `seq` is
    // what is checked: strictly increasing.
    holdSessionAndArmTest(disp, /*counter_on=*/true);
    ASSERT_TRUE(disp.macSublayers().counter_enabled);

    auto p5 = build_mac_ping(5, true, 600);
    disp.onReceiveNew(p5.data(), static_cast<int>(p5.size()));
    ASSERT_EQ(disp.macCounters().ping_rx, 1u) << "a first ping must be accepted";

    auto p5again = build_mac_ping(5, true, 601);
    disp.onReceiveNew(p5again.data(), static_cast<int>(p5again.size()));
    EXPECT_EQ(disp.macCounters().ping_rx, 1u) << "the same seq again is a duplicate";

    auto p4 = build_mac_ping(4, true, 602);
    disp.onReceiveNew(p4.data(), static_cast<int>(p4.size()));
    EXPECT_EQ(disp.macCounters().ping_rx, 1u) << "an older seq is a replay";

    auto p9 = build_mac_ping(9, true, 603);
    disp.onReceiveNew(p9.data(), static_cast<int>(p9.size()));
    EXPECT_EQ(disp.macCounters().ping_rx, 2u)
        << "a gap is a lost frame, not a violation: later seqs are accepted";
}

TEST_F(RealNodeFixture, WithTheCounterOffPingRepeatsAreAccepted) {
    // The MAC-0 baseline the counter-on run is measured against: no sequencing.
    holdSessionAndArmTest(disp, /*counter_on=*/false);
    ASSERT_FALSE(disp.macSublayers().counter_enabled);

    auto p5 = build_mac_ping(5, false, 600);
    disp.onReceiveNew(p5.data(), static_cast<int>(p5.size()));
    auto p5b = build_mac_ping(5, false, 601);
    disp.onReceiveNew(p5b.data(), static_cast<int>(p5b.size()));
    EXPECT_EQ(disp.macCounters().ping_rx, 2u);
}

TEST_F(RealNodeFixture, ThePingSequenceRestartsWithEachTest) {
    // The hub's ping seq is its own counter and restarts with the hub; a node
    // that carried the old high-water into the next test would refuse every ping.
    holdSessionAndArmTest(disp, /*counter_on=*/true);
    auto p9 = build_mac_ping(9, false, 600);
    disp.onReceiveNew(p9.data(), static_cast<int>(p9.size()));
    ASSERT_EQ(disp.macCounters().ping_rx, 1u);

    auto off = encrypted_mode_test_off(disp, /*msgid=*/3);
    disp.onReceiveNew(off.data(), static_cast<int>(off.size()));
    auto a = encrypted_mode_test(disp, MODE_TEST__MODE__MODE_A, /*msgid=*/4, 1093, 0, true, true,
                                 /*crypto=*/false);
    disp.onReceiveNew(a.data(), static_cast<int>(a.size()));
    ASSERT_TRUE(disp.modeTestActive());

    auto p1 = build_mac_ping(1, false, 601);
    disp.onReceiveNew(p1.data(), static_cast<int>(p1.size()));
    EXPECT_EQ(disp.macCounters().ping_rx, 2u) << "seq 1 of a NEW test is not a replay";
}

// ---------------------------------------------------------------------------
// A ModeTest measures with the receive path quiet.
//
// Measured 2026-09-26, the first MAC ping a session-holding node ever answered:
// turnaround p50 82 ms, and the node's own log showed why - the ping handler ran
// 70 ms after the DIO0 interrupt, with ~20 INFO lines between them, each ~10 ms
// at 115200 baud. The number was the UART, not the MAC. DriftTest already clamps
// the noisy per-packet tags to WARN for the same reason; ModeTest measures the
// same interval and must do the same, and must give the verbosity back on EVERY
// exit path (a hub that vanishes mid-test must not leave the node mute).
// ---------------------------------------------------------------------------
namespace {
esp_log_level_t tagLevel(const char *tag) {
    auto &m = proto_sim_log_levels();
    auto it = m.find(tag);
    return it == m.end() ? ESP_LOG_INFO : it->second;   // IDF's build default is INFO
}
}  // namespace

TEST_F(RealNodeFixture, AModeTestClampsTheReceivePathTagsToWarn) {
    proto_sim_log_levels().clear();
    holdSessionAndArmTest(disp, /*counter_on=*/false);
    ASSERT_TRUE(disp.modeTestActive());
    for (const char *tag : {"CmdDispatcher", "LoraInterface", "frtosTasks"})
        EXPECT_EQ(tagLevel(tag), ESP_LOG_WARN)
            << tag << ": INFO lines in the receive path are ~10 ms each at 115200 baud "
                      "and land inside the RxDone -> echo interval being measured";
}

TEST_F(RealNodeFixture, TheLogLevelsComeBackWhenTheTestStops) {
    proto_sim_log_levels().clear();
    holdSessionAndArmTest(disp, /*counter_on=*/false);
    auto off = encrypted_mode_test_off(disp, /*msgid=*/3);
    disp.onReceiveNew(off.data(), static_cast<int>(off.size()));
    ASSERT_FALSE(disp.modeTestActive());
    for (const char *tag : {"CmdDispatcher", "LoraInterface", "frtosTasks"})
        EXPECT_EQ(tagLevel(tag), ESP_LOG_INFO) << tag << " must not stay muted after the test";
}

TEST_F(RealNodeFixture, TheLogLevelsComeBackWhenTheNodeEndsItsOwnTest) {
    // The node-owned deadline: no OFF frame arrives, and the node must still
    // restore what it changed.
    proto_sim_log_levels().clear();
    holdSessionAndArmTest(disp, /*counter_on=*/false);
    ASSERT_TRUE(disp.modeTestActive());
    disp.expireModeTestForTest();
    ASSERT_FALSE(disp.modeTestActive());
    for (const char *tag : {"CmdDispatcher", "LoraInterface", "frtosTasks"})
        EXPECT_EQ(tagLevel(tag), ESP_LOG_INFO) << tag;
}

TEST_F(RealNodeFixture, AnOrdinaryTimedRunStillCountsItsMissedMarks) {
    // The control. Identical mechanics with NO arm offset, so the guard must not
    // apply: this is what proves sweepMisArming_() did not simply switch
    // demotion off for every mode.
    disp.setBenchNode(true);

    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/2);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);

    auto b = encrypted_mode_test(disp, MODE_TEST__MODE__MODE_B, /*msgid=*/3);
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()));
    ASSERT_TRUE(disp.modeTestActive());

    disp.noteMarkArmed(/*generation=*/1);
    disp.noteMarkMissed(/*generation=*/1);
    disp.noteMarkArmed(/*generation=*/2);
    disp.noteMarkMissed(/*generation=*/2);

    EXPECT_EQ(disp.consecutiveMissedMarks(), 2u)
        << "without a sweep offset the misses are real evidence and must count";

    // A third miss used to BE the demotion, which consumed the counter as it
    // fired — which is why the assertions above stopped at two. Retired
    // 2026-09-20: nothing demotes on missed marks now, so the run keeps
    // counting and the guard above is still the only thing that stops it.
    disp.noteMarkArmed(/*generation=*/3);
    disp.noteMarkMissed(/*generation=*/3);
    EXPECT_EQ(disp.consecutiveMissedMarks(), 3u)
        << "counted, not consumed: the count is a WMR diagnostic now";
}

TEST_F(RealNodeFixture, ModeTestBIsRefusedWithNoGridRatherThanMislabelled) {
    // No GridSync: there is no anchor to arm a window against. Before the fix
    // this armed happily, ran a Mode A measurement and reported mode = 2.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));

    // Prove the session with something harmless first.
    TimeSync ts  = TIME_SYNC__INIT;
    ts.epoch     = 1787000000ULL;
    ts.utcoffset = 0;
    DlMsg inner;
    inner.cmd_case = DL_TIMESYNC;
    inner.timesync = &ts;
    auto tsf = encrypt_op(disp, inner, /*msgid=*/2);
    disp.onReceiveNew(tsf.data(), static_cast<int>(tsf.size()));
    ASSERT_TRUE(disp.isSessionProven());
    ASSERT_FALSE(disp.gridState().active);

    auto b = encrypted_mode_test(disp, MODE_TEST__MODE__MODE_B, /*msgid=*/3);
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()));

    EXPECT_FALSE(disp.modeTestActive()) << "no grid, no Mode B measurement";
    EXPECT_EQ(disp.modeTestLastRefusal(), (uint32_t) modetest::ArmRefusal::NoGrid);
    EXPECT_FALSE(disp.timedRxEnabledForTest());
}

TEST_F(RealNodeFixture, ModeTestCIsRefusedBecauseTheHandlerCannotApplyIt) {
    // Class A is a sleep discipline, not a flag. Arming it here would have
    // produced a report labelled mode = 3 over a run that never left Mode A.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/2);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.isSessionProven());

    auto c = encrypted_mode_test(disp, MODE_TEST__MODE__MODE_C, /*msgid=*/3);
    disp.onReceiveNew(c.data(), static_cast<int>(c.size()));

    EXPECT_FALSE(disp.modeTestActive());
    EXPECT_EQ(disp.modeTestLastRefusal(), (uint32_t) modetest::ArmRefusal::ModeUnimplemented);
}

// ---------------------------------------------------------------------------
// §4.6's promotion evidence, as the node actually fills it.
//
// The six flat phase fields on NodeWakeBeacon were declared on the wire,
// decoded by the hub and fed into its promotion path — and the node's beacon
// builder assigned none of them. Every one went out as a proto3 zero, the
// hub's guard requires samples and a crystal, and single-shot therefore never
// engaged for any node in any state. The rule failed closed, which is why it
// cost airtime rather than commands.
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, ThePhaseReportCarriesWhatTheTrackerMeasured) {
    useSession();   // node N10: commands need a session
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/900);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);

    // Nothing measured yet: samples is 0, and that is the field the hub reads
    // as "this message says nothing".
    PhaseReport empty = PHASE_REPORT__INIT;
    disp.fillPhaseReport(empty);
    EXPECT_EQ(empty.samples, 0u)
        << "an unmeasured node must report no samples, not a phase of zero";

    // Two addressed frames, which is what feeds the tracker.
    auto p1 = build_mac_ping(1, false, 901);
    disp.onReceiveNew(p1.data(), static_cast<int>(p1.size()),
                      rxOnMark(disp, p1.size(), 1040000, /*err_us=*/400));
    auto p2 = build_mac_ping(1, false, 902);
    disp.onReceiveNew(p2.data(), static_cast<int>(p2.size()),
                      rxOnMark(disp, p2.size(), 1040000 + (int64_t) timedgrid::kRoundUs,
                               /*err_us=*/-600));
    ASSERT_GE(disp.phaseStats().n, 1u);

    PhaseReport pr = PHASE_REPORT__INIT;
    disp.fillPhaseReport(pr);
    EXPECT_EQ(pr.samples, disp.phaseStats().n);
    EXPECT_EQ(pr.errus, disp.phaseStats().mean_us());
    EXPECT_EQ(pr.spreadus, disp.phaseStats().spread_us());
    EXPECT_EQ(pr.outsideguard, disp.phaseStats().outside_guard);
    EXPECT_EQ(pr.rtcslowsrc, (uint32_t) disp.rtcSlowSrc());

    // ppm is the one field with no continuous source: it comes from a DriftTest
    // fit, so until one has run ppmSamples is 0 — which is exactly what the
    // field's own comment says it means.
    EXPECT_EQ(pr.ppmsamples, 0u);
}

TEST_F(RealNodeFixture, ReAnchoringClearsWhatThePhaseReportWouldClaim) {
    useSession();   // node N10: commands need a session
    // The report must not outlive the anchor it describes. A node that adopted
    // a new grid and kept reporting the old fit would hand the hub evidence for
    // a window that has moved.
    auto a = build_grid_sync(true, 4, 910);
    disp.onReceiveNew(a.data(), static_cast<int>(a.size()));
    auto ping = build_mac_ping(1, false, 911);
    disp.onReceiveNew(ping.data(), static_cast<int>(ping.size()),
                      rxOnMark(disp, ping.size(), 1040000));
    ASSERT_GE(disp.phaseStats().n, 1u);

    auto b = build_grid_sync(true, 9, 912);   // new slot, new anchor
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()));

    PhaseReport pr = PHASE_REPORT__INIT;
    disp.fillPhaseReport(pr);
    EXPECT_EQ(pr.samples, 0u) << "old samples describe the old anchor";
}

// ---------------------------------------------------------------------------
// Section 4.4 — the broadcast beacon, on the real dispatcher.
//
// This is the frame that keeps a node IN Mode B: without it a node holds phase
// only for resyncMaxS after each addressed frame, which at 3.5 commands/day is
// 2.9 % of the day on the grid and no battery saving at all.
//
// It is also the only frame the node acts on without authenticating, so most of
// what is pinned here is what it may NOT do.
// ---------------------------------------------------------------------------
namespace {

// The beacon frame: broadcast, PORT 0, one copy; FLEET-tagged when signed.
std::vector<uint8_t> grid_beacon_frame(uint32_t round, uint32_t slot, uint32_t msgid, uint32_t mask,
                                       bool mask_valid, uint32_t key_id, bool fleet) {
    GridBeacon gb = GRID_BEACON__INIT;
    gb.txround          = round;
    gb.txslot           = slot;
    gb.pendingmask      = mask;
    gb.pendingmaskvalid = mask_valid;
    gb.netkeyid         = key_id;
    HubMacPdu pdu = HUB_MAC_PDU__INIT;
    pdu.pdu_case   = HUB_MAC_PDU__PDU_GRIDBEACON;
    pdu.gridbeacon = &gb;
    std::vector<uint8_t> body(hub_mac_pdu__get_packed_size(&pdu));
    hub_mac_pdu__pack(&pdu, body.data());
    macwire::WireHdr w;
    w.flags     = macwire::withAuth(0, fleet ? macwire::Auth::Fleet : macwire::Auth::None);
    w.dst       = 0xFF;          // broadcast: one frame for the fleet
    w.src       = kHubAddr;
    w.subnet    = kSubnet;
    w.fcnt      = msgid;
    w.port      = macwire::kPortMac0Mgmt;
    w.burst_idx = 0;
    w.burst_cnt = 1;
    return proto_sim::v1_plain_frame(w, body);   // tag room at the end when FLEET
}

std::vector<uint8_t> build_grid_beacon(uint32_t round, uint32_t slot,
                                       uint32_t msgid, uint32_t mask = 0,
                                       bool mask_valid = false,
                                       const BeaconSig *sig = nullptr,
                                       uint32_t key_id = 0) {
    if (sig == nullptr)
        return grid_beacon_frame(round, slot, msgid, mask, mask_valid, 0, /*fleet=*/false);
    std::vector<uint8_t> out = grid_beacon_frame(round, slot, msgid, mask, mask_valid, key_id, true);
    const std::vector<uint8_t> as_signed =
        grid_beacon_frame(sig->round, sig->slot, msgid, sig->mask, sig->mask_valid, key_id, true);
    proto_sim::v1_tag(sig->key, /*downlink=*/true, sig->key_id, as_signed.data(),
                      as_signed.size() - macwire::kTagBytes, out.data() + out.size() - macwire::kTagBytes);
    return out;
}

// The rx instant that makes a beacon for `round` land `err_us` from where this
// node predicts the beacon mark. Built from the node's own grid so the test
// states the ERROR it is exercising rather than an opaque timestamp.
int64_t rx_for_beacon(const gridstate::State &st, uint32_t round, int64_t err_us,
                      uint32_t len) {
    const int64_t t0 = gridstate::beaconT0ForRound(st, round) + err_us;
    return t0 + (int64_t) loratiming::t0ToRxDoneUs(len);
}

}  // namespace

TEST_F(RealNodeFixture, ABeaconCorrectsDriftWithoutTouchingTheGeometry) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/1000);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);

    const gridstate::State before = disp.gridState();
    constexpr int64_t kDrift = 900;          // us — a plausible hour of it

    auto b = build_grid_beacon(/*round=*/50, before.params.beacon_slot,
                               /*msgid=*/1);
    const int64_t rx = rx_for_beacon(before, 50, kDrift, (uint32_t) b.size());
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()), rx);

    const gridstate::State after = disp.gridState();
    EXPECT_EQ(after.anchor_us, before.anchor_us + kDrift)
        << "the anchor moves by the measured error, which is the whole point";
    // Geometry is GridSync's, never a broadcast's: a beacon that could rewrite
    // it would hand every node in the fleet the same slot.
    EXPECT_EQ(after.params.slot_index, before.params.slot_index);
    EXPECT_EQ(after.params.pitch_us,   before.params.pitch_us);
    EXPECT_EQ(after.params.beacon_every_rounds, before.params.beacon_every_rounds);
    // And it is the sample an idle node's phase tracking otherwise never gets.
    EXPECT_GE(disp.phaseStats().n, 1u);
}

// A beacon is a T0 source: its own on-air length gives n_sym, so a beacon that
// lands kDrift late moves the anchor by exactly that. (The v0 half of this test,
// a padded beacon that must NOT re-anchor, cannot be built in v1: see above.)
TEST_F(RealNodeFixture, ABeaconReAnchorsByItsOwnLengthsT0) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/1000);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);
    const gridstate::State before = disp.gridState();
    constexpr int64_t kDrift = 900;

    auto good = build_grid_beacon(/*round=*/51, before.params.beacon_slot, /*msgid=*/2);
    disp.onReceiveNew(good.data(), static_cast<int>(good.size()),
                      rx_for_beacon(before, 51, kDrift, (uint32_t) good.size()));
    EXPECT_EQ(disp.gridState().anchor_us, before.anchor_us + kDrift)
        << "the beacon re-anchors by its own T0";
}

// Security review finding 5: burst_index's MAC coverage stops a replay of
// THIS beacon with a rewritten burstIndex, but not a plain delayed replay of
// an EARLIER genuine beacon byte-for-byte — the re-anchor capture window is
// wider than the guard band it is meant to bound. txround monotonicity
// closes it: a round at or behind the last one accepted is never fresher,
// authenticated or not.
TEST_F(RealNodeFixture, AReplayedOlderBeaconDoesNotReAnchor) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/1000);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);

    // Round 50 anchors normally.
    const gridstate::State before = disp.gridState();
    constexpr int64_t kDrift = 900;
    auto b50 = build_grid_beacon(/*round=*/50, before.params.beacon_slot, /*msgid=*/1);
    disp.onReceiveNew(b50.data(), static_cast<int>(b50.size()),
                      rx_for_beacon(before, 50, kDrift, (uint32_t) b50.size()));
    const gridstate::State after50 = disp.gridState();
    ASSERT_EQ(after50.anchor_us, before.anchor_us + kDrift)
        << "precondition: round 50 anchored normally";
    ASSERT_EQ(after50.last_round, 50u);

    // A byte-for-byte replay of an OLDER round (30, before 50) must not
    // re-anchor, even though nothing about the frame itself is forged.
    auto b30 = build_grid_beacon(/*round=*/30, before.params.beacon_slot, /*msgid=*/2);
    constexpr int64_t kReplayDrift = 5000; // a large, obviously-wrong pull if accepted
    disp.onReceiveNew(b30.data(), static_cast<int>(b30.size()),
                      rx_for_beacon(before, 30, kReplayDrift, (uint32_t) b30.size()));

    const gridstate::State afterReplay = disp.gridState();
    EXPECT_EQ(afterReplay.anchor_us, after50.anchor_us)
        << "a replayed older round must not move the anchor";
    EXPECT_EQ(afterReplay.last_round, 50u)
        << "last_round must not move backward";

    // An exact replay of round 50 itself (not just an older one) must also
    // be refused — "at or behind", not just "strictly before".
    auto b50again = build_grid_beacon(/*round=*/50, before.params.beacon_slot, /*msgid=*/3);
    disp.onReceiveNew(b50again.data(), static_cast<int>(b50again.size()),
                      rx_for_beacon(before, 50, kReplayDrift, (uint32_t) b50again.size()));
    EXPECT_EQ(disp.gridState().anchor_us, after50.anchor_us)
        << "an exact replay of the last-accepted round must not re-anchor either";
}

TEST_F(RealNodeFixture, ABeaconOutsideTheGuardIsNotDriftAndIsRefused) {
    // A beacon cannot be sealed with a per-node session key, so this bound is
    // what makes acting on it safe. A whole slot pitch out is the case that
    // matters: adopting it would move this node onto its neighbour's window.
    auto gs = build_grid_sync(true, 4, 1010);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    const gridstate::State before = disp.gridState();

    auto b = build_grid_beacon(60, before.params.beacon_slot, 1);
    const int64_t rx = rx_for_beacon(before, 60,
                                     (int64_t) timedgrid::kSlotPitchUs,
                                     (uint32_t) b.size());
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()), rx);

    EXPECT_EQ(disp.gridState().anchor_us, before.anchor_us)
        << "an error this large is a foreign frame, not drift";
}

TEST_F(RealNodeFixture, ABeaconInTheWrongSlotIsNotOurBeacon) {
    auto gs = build_grid_sync(true, 4, 1020);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    const gridstate::State before = disp.gridState();

    // Correctly timed for ITS slot, but that is not the beacon slot we were
    // told about — a stale beacon from before a re-assignment, or another grid.
    auto b = build_grid_beacon(70, before.params.beacon_slot - 1, 1);
    const int64_t rx = rx_for_beacon(before, 70, 0, (uint32_t) b.size());
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()), rx);

    EXPECT_EQ(disp.gridState().anchor_us, before.anchor_us);
}

TEST_F(RealNodeFixture, APlaintextBeaconMayNotMakeTheNodeListenLess) {
    // A clear bit says "stop listening for up to a beacon interval" — 5.8
    // minutes at the default cadence. Honouring that from an unauthenticated
    // frame would be a cheap, silent way to mute the fleet: cheaper than
    // jamming, and invisible, because a node that skips wrongly reports
    // nothing. An unauthenticated frame may make this node listen MORE, never
    // less.
    auto gs = build_grid_sync(true, 4, 1030);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    const gridstate::State st = disp.gridState();

    // A mask with every bit clear, offered as valid, correctly timed.
    auto b = build_grid_beacon(80, st.params.beacon_slot, 1,
                               /*mask=*/0, /*mask_valid=*/true);
    const int64_t rx = rx_for_beacon(st, 80, 0, (uint32_t) b.size());
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()), rx);

    EXPECT_TRUE(disp.shouldArmNextWindow(rx + 1))
        << "an unauthenticated beacon must not talk this node out of listening";
}

TEST_F(RealNodeFixture, ABeaconDoesNotRatchetTheReplayCounter) {
    // A broadcast belongs to no per-node sequence. Running it through the
    // replay filter would ratchet rx_message_id_ onto the beacon's counter and
    // wedge the node's link to the hub until its next login — the same counter
    // pollution the address filter was moved up to prevent, arriving by a
    // different door.
    const uint32_t kNonce = 0xBEEF0001;
    auto login = pack_login_op(/*msgid=*/1, kNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    const uint32_t rx_id_before = disp.rxFcntForTest();

    auto gs = build_grid_sync(true, 4, 2);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    const gridstate::State st = disp.gridState();

    // A beacon carrying a msgid far ahead of anything this node has seen.
    auto b = build_grid_beacon(90, st.params.beacon_slot, /*msgid=*/999999);
    const int64_t rx = rx_for_beacon(st, 90, 0, (uint32_t) b.size());
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()), rx);

    EXPECT_LE(disp.rxFcntForTest(), rx_id_before + 2)
        << "the beacon's own counter must not become the node's";
    EXPECT_EQ(disp.gridState().anchor_us, st.anchor_us)
        << "and it still re-anchored (by zero) rather than being dropped";
}

// ---------------------------------------------------------------------------
// Section 4.3 — the node reads ulOffsetUs at last
//
// The field has been published in every GridSync since the grid was designed,
// validated on arrival, and stored in gridstate::Params — and nothing ever read
// it. Every uplink went out after an unconditional random 29-290 ms backoff, so
// the hub's in-slot measurement was comparing arrivals against a number the
// node had never heard of. These drive the REAL dispatcher, not the header.
// ---------------------------------------------------------------------------

namespace {
// The bound the transmit path passes (LoraInterface::maxUplinkAimWaitUs).
constexpr int64_t kAimBound = 290000;

// Walk the node onto the grid and give it enough on-mark samples that
// phaseTrustworthy() is satisfied — the gate uplinkCadStartUs() applies before
// it will aim at anything.
int64_t settle_on_grid(CmdDispatcherTestPeer &disp, uint32_t slot, uint32_t first_msgid) {
    auto gs = build_grid_sync(/*enable=*/true, slot, first_msgid);
    const int64_t anchor_rx = 20'000'000;
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()), anchor_rx);
    if (!disp.gridState().active) return 0;

    int64_t mark = disp.expectedT0Us();
    for (uint32_t i = 0; i < 10; ++i) {
        auto op = pack_sysop_op(first_msgid + 1 + i, CLIENT_OPERATION__CMD_STATUS);
        mark = disp.expectedT0Us() + timedgrid::kRoundUs;
        const int64_t rx = mark + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) op.size());
        disp.onReceiveNew(op.data(), static_cast<int>(op.size()), rx);
    }
    return mark;
}
}  // namespace

TEST_F(RealNodeFixture, AnAckIsAimedAtTheMarkTheHubWillSubtract) {
    useSession();   // node N10: commands need a session
    const int64_t mark = settle_on_grid(disp, /*slot=*/4, /*first_msgid=*/900);
    ASSERT_NE(mark, 0);
    ASSERT_TRUE(phase::phaseTrustworthy(disp.phaseStats(), timedgrid::kGuardUs))
        << "the aim is gated on trusted phase; without it this asserts nothing";
    ASSERT_EQ(disp.gridState().params.ul_offset_us, 60000u)
        << "the offset must have survived adoption — it is the number under test";

    // Where an ack really asks: just after RxDone for the frame it is acking.
    const int64_t asks_at = mark + (int64_t) loratiming::t0ToRxDoneUs(60);
    const int64_t cad_start = disp.uplinkCadStartUs(asks_at, kAimBound);
    ASSERT_GT(cad_start, 0) << "an ack inside the offset must be placed";

    // The frame's T0 is one lead after the CAD start, and the hub recovers the
    // mark by subtracting the offset it published. That inverse is the contract.
    const int64_t t0 = cad_start + CmdDispatcherTestPeer::kUplinkAimLeadUs;
    // The send fires at cad_start + kAimedCheckUs; the preamble must be what is left.
    EXPECT_EQ(CmdDispatcherTestPeer::kUplinkAimLeadUs - (int64_t) chansense::kAimedCheckUs,
              (int64_t) loratiming::kUplinkPreambleToT0Us + 400 /* radio start */);
    EXPECT_EQ(t0 - (int64_t) disp.gridState().params.ul_offset_us, mark);
    EXPECT_EQ(disp.uplinkAimHits(), 1u);
    EXPECT_EQ(disp.uplinkAimMisses(), 0u);
}

TEST_F(RealNodeFixture, AnUnplaceableUplinkDeclinesAndSaysSo) {
    useSession();   // node N10: commands need a session
    const int64_t mark = settle_on_grid(disp, /*slot=*/4, /*first_msgid=*/950);
    ASSERT_NE(mark, 0);

    // A turnaround longer than the published offset: the instant is behind us
    // and the next one is a round away. Declining is right; counting it is what
    // makes HW-7's number visible in the field, where a silent fallback would
    // look exactly like the offset working.
    EXPECT_EQ(disp.uplinkCadStartUs(mark + 400'000, kAimBound), 0);
    EXPECT_EQ(disp.uplinkAimMisses(), 1u);
    EXPECT_EQ(disp.uplinkAimHits(), 0u);
}

TEST_F(RealNodeFixture, ANodeOffTheGridNeverAims) {
    // The rollout property: with no grid there is no aim, so every node running
    // today gets exactly the transmit path that shipped, with no flag to set.
    ASSERT_FALSE(disp.gridState().active);
    EXPECT_EQ(disp.uplinkCadStartUs(1'000'000, kAimBound), 0);
}

TEST_F(RealNodeFixture, AnAnchorTheNodeDoesNotTrustIsNotAimedFrom) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    // Adoption enables timed RX immediately, but the phase evidence takes ten
    // frames. In between, aiming would be worse than not aiming: a random
    // backoff lands somewhere harmless, while a confident wrong instant lands
    // on another node's slot — 32 nodes with bad anchors would converge on one
    // window instead of spreading out.
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/980);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()), 20'000'000);
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_TRUE(disp.timedRxEnabledForTest());
    ASSERT_FALSE(phase::phaseTrustworthy(disp.phaseStats(), timedgrid::kGuardUs));

    EXPECT_EQ(disp.uplinkCadStartUs(disp.expectedT0Us(), kAimBound), 0);
}

// ---------------------------------------------------------------------------
// Section 4.4 — the beacon is authenticated, and the fleet key that does it
//
// The beacon is one frame for 32 nodes, so it cannot be ENCRYPTED per session.
// Nothing in it is secret either — round, slot and bitmap are all public — so
// what it needs is AUTHENTICITY: an AES-CMAC under a fleet key the hub hands
// each node inside its already-encrypted GridSync.
//
// A deterministic MAC rather than the AEAD the rest of the link uses, because
// extending AES-GCM to a one-to-many key needs a counter that never repeats
// under it, and a hub reboot restarts the counter while every node still holds
// the key. CMAC has no nonce to reuse.
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, TheFleetKeyIsAdoptedOnlyFromAnAuthenticatedGridSync) {
    // A plaintext GridSync carrying a key would make the whole construction
    // decorative: anything in radio range could install the key it then signs
    // its own beacons with. Since node 7820192 a node without a session refuses
    // a plaintext GridSync outright: neither the grid nor the key is taken.
    auto plain = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/601);
    disp.onReceiveNew(plain.data(), static_cast<int>(plain.size()));
    EXPECT_FALSE(disp.gridState().active) << "a plaintext GridSync is refused before a session";
    EXPECT_FALSE(disp.hasNetKey())
        << "a plaintext frame may not install the key the beacon rests on";

    // The real path: a login proves the session, then an encrypted GridSync
    // carries the key.
    auto login = pack_login_op(/*msgid=*/602, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto enc = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/603, /*with_key=*/true);
    disp.onReceiveNew(enc.data(), static_cast<int>(enc.size()));

    ASSERT_TRUE(disp.gridState().active);
    EXPECT_TRUE(disp.hasNetKey());
    EXPECT_EQ(disp.netKeyId(), kFleetKeyId);
}

TEST_F(RealNodeFixture, AWithdrawnGridKeepsTheFleetKey) {
    auto login = pack_login_op(/*msgid=*/610, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto enc = encrypted_grid_sync(disp, 4, 611, /*with_key=*/true);
    disp.onReceiveNew(enc.data(), static_cast<int>(enc.size()));
    ASSERT_TRUE(disp.hasNetKey());

    // THIS ASSERTED THE OPPOSITE when the fleet key landed, and the reasoning
    // then was wrong. It read "a key that outlived its grid would let a stale
    // beacon look valid" — but the netKeyId check refuses a beacon signed under
    // a different generation, so a stale key is INERT. What clearing it does is
    // put the node back on the no-key policy, where UNSIGNED beacons are
    // accepted; the guard band bounds one anchor nudge and not a sequence, so
    // that is the walk the key exists to close. A withdrawal must not re-open
    // it, and with GridDemote now unauthenticated that matters much more: it
    // would be a one-packet way to strip the key.
    //
    // Encrypted, and that is not incidental: once a node holds a session the
    // plaintext gate refuses every non-LOGIN, non-beacon, non-demote frame, so
    // a plaintext GridSync never reaches this handler at all.
    auto off = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/612, /*with_key=*/false,
                                   /*enable=*/false);
    disp.onReceiveNew(off.data(), static_cast<int>(off.size()));
    EXPECT_FALSE(disp.gridState().active) << "the grid goes";
    EXPECT_TRUE(disp.hasNetKey())
        << "but the key stays: clearing it is how an unsigned beacon gets "
           "believed again";
}

// ---------------------------------------------------------------------------
// D-1 — the hub's startup withdrawal, as its own unauthenticated frame
//
// GridSync{enable=false} could never do this job. It is sent on a fresh boot,
// when no session exists, so it went out in the clear — and the plaintext gate
// refuses every non-LOGIN, non-beacon frame while the node holds a session
// resumed from NVS. The one frame that must not be missed, dropped by exactly
// the nodes it was aimed at.
//
// GridDemote is exempt from that gate. The justification is the rule the beacon
// exemption already rests on: an unauthenticated frame may make this node listen
// MORE and never less, and Mode A is three windows per round against Mode B's
// one. It carries no fields, so there is nothing for a sender to choose.
// ---------------------------------------------------------------------------

namespace {
std::vector<uint8_t> build_grid_demote(uint32_t dest = 0xFF) {
    DlHdr hdr;
    hdr.destaddress   = dest;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = kHubAddr;
    hdr.fcnt         = 0;     // a broadcast belongs to no per-node sequence

    GridDemote gd = GRID_DEMOTE__INIT;
    DlMsg op;
    op.header     = &hdr;
    op.cmd_case   = DL_GRIDDEMOTE;
    op.griddemote = &gd;

    std::vector<uint8_t> out = pack_op(op);
    return out;
}
}  // namespace

TEST_F(RealNodeFixture, APlaintextGridDemoteIsAcceptedEvenWithASession) {
    // The whole point. A node holding a session refuses plaintext everything
    // else, and this is the frame it has to accept from a hub that has just
    // restarted and holds no session to encrypt with.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/2, /*with_key=*/true);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_TRUE(disp.isSessionProven()) << "precondition: the gate is armed";

    auto demote = build_grid_demote();
    disp.onReceiveNew(demote.data(), static_cast<int>(demote.size()));

    EXPECT_FALSE(disp.gridState().active)
        << "a plaintext GridSync would have been refused here; that is the bug "
           "this frame type exists to fix";
}

TEST_F(RealNodeFixture, AGridDemoteMayNotStripTheFleetKey) {
    // The concern that decided the design. A node with no key accepts UNSIGNED
    // beacons again, and the guard bounds ONE anchor nudge rather than a
    // sequence — so if an unauthenticated demote could clear the key, it would
    // be a one-packet way to re-open the anchor walk the key was added to
    // close. Strictly an escalation, not a denial of service.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/2, /*with_key=*/true);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.hasNetKey());

    auto demote = build_grid_demote();
    disp.onReceiveNew(demote.data(), static_cast<int>(demote.size()));

    EXPECT_FALSE(disp.gridState().active);
    EXPECT_TRUE(disp.hasNetKey())
        << "the key must survive an unauthenticated demote, or the demote IS "
           "the attack";
    EXPECT_EQ(disp.netKeyId(), kFleetKeyId);
}

TEST_F(RealNodeFixture, AGridDemoteAddressedToOneNodeIsRefused) {
    // Broadcast-only, so an attacker cannot pick one node out of the fleet —
    // and because a broadcast is what the hub actually sends: after a restart
    // it does not yet know which nodes exist.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/2, /*with_key=*/true);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);

    auto targeted = build_grid_demote(/*dest=*/kNodeAddr);
    disp.onReceiveNew(targeted.data(), static_cast<int>(targeted.size()));

    EXPECT_TRUE(disp.gridState().active)
        << "addressed to this node it is not the hub's startup broadcast";
}

TEST_F(RealNodeFixture, AGridDemoteDoesNotRatchetTheReplayCounter) {
    // Same reason the beacon is exempt: a broadcast belongs to no per-node
    // sequence, and running it through the counter would pull every node's rx id
    // onto the hub's broadcast numbering and wedge the link until the next
    // login.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/2, /*with_key=*/true);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));

    auto demote = build_grid_demote();
    disp.onReceiveNew(demote.data(), static_cast<int>(demote.size()));

    // An ordinary encrypted command with the NEXT msgid must still be accepted.
    auto gs2 = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/3, /*with_key=*/true);
    disp.onReceiveNew(gs2.data(), static_cast<int>(gs2.size()));
    EXPECT_TRUE(disp.gridState().active)
        << "the demote must not have moved the rx counter";
}

// GridDemote hardening (mac-separation-implementation-plan.md): rate-limited
// honor, since authenticating this frame would need the hub to persist
// netKey at rest for marginal benefit on a home-scale system.
TEST_F(RealNodeFixture, ARepeatedGridDemoteWithinTheRateLimitIsIgnored) {
    proto_sim_timer_reset();
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/2, /*with_key=*/true);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);

    auto demote = build_grid_demote();
    disp.onReceiveNew(demote.data(), static_cast<int>(demote.size()));
    ASSERT_FALSE(disp.gridState().active) << "precondition: the first demote is honored";

    auto gs2 = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/3, /*with_key=*/true);
    disp.onReceiveNew(gs2.data(), static_cast<int>(gs2.size()));
    ASSERT_TRUE(disp.gridState().active) << "precondition: the grid is held again";

    // Well within the rate limit — e.g. a repeated attacker broadcast, or a
    // duplicate of the hub's own startup demote.
    disp.onReceiveNew(demote.data(), static_cast<int>(demote.size()));
    EXPECT_TRUE(disp.gridState().active)
        << "a second demote inside the rate-limit window must be ignored";

    // Past CmdDispatcher::kGridDemoteRateLimitMs (1 hour; private, so
    // restated here rather than referenced).
    proto_sim_timer_advance_us(3'600'000LL * 1000 + 1000);
    disp.onReceiveNew(demote.data(), static_cast<int>(demote.size()));
    EXPECT_FALSE(disp.gridState().active)
        << "past the rate-limit window, a demote is honored again";
}

// Demote-on-authenticated-LOGIN: a fresh session implies the hub rebooted,
// which is itself a legitimate, AUTHENTICATED reason to demote — and unlike
// the broadcast GridDemote, it needs no rate limit.
TEST_F(RealNodeFixture, AFreshAuthenticatedLoginReportingAHubRebootDemotesAHeldGrid) {
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/2, /*with_key=*/true);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active) << "precondition: the node holds a grid";

    // A SECOND login, with a different hub_nonce AND hub_rebooted=true — a
    // genuinely new session the hub reports as following its own reboot, not
    // the hub's own retry of the first (CmdLoginRetryOfTheSameSession...
    // covers that case separately, and it must NOT demote).
    proto_sim_timer_advance_us(6'000'000);   // past the 5 s login rate limit
    auto login2 = pack_login_op(/*msgid=*/1, 0xABCDEF01u, /*hub_rebooted=*/true);
    disp.onReceiveNew(login2.data(), static_cast<int>(login2.size()));

    EXPECT_FALSE(disp.gridState().active)
        << "a fresh, authenticated session reporting a hub reboot must "
           "demote any grid held under the previous one";
}

// Security review finding 7: the hub also mints a fresh session (same wire
// shape as a reboot) on tracked-op-retry exhaustion, config_sync_relogin,
// the REGISTER follow-up, and the sleep-fallback timer — none of which mean
// the hub actually restarted. Demoting on every one of those cost a Mode B
// node its phase anchor and ~8 samples to re-promote for no reason.
TEST_F(RealNodeFixture, AFreshSessionNotReportingAHubRebootDoesNotDemoteAHeldGrid) {
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/2, /*with_key=*/true);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active) << "precondition: the node holds a grid";

    proto_sim_timer_advance_us(6'000'000);
    auto login2 = pack_login_op(/*msgid=*/1, 0xABCDEF01u, /*hub_rebooted=*/false);
    disp.onReceiveNew(login2.data(), static_cast<int>(login2.size()));

    EXPECT_TRUE(disp.gridState().active)
        << "a fresh session the hub does NOT report as following a reboot "
           "must not cost the node its grid";
}

// Security review finding H2: the retry check only recognised the CURRENT
// hub_nonce, so a byte-for-byte replay of an OLDER authentic LOGIN (the MIC
// has no freshness/timestamp term) was treated as "genuinely new" — full
// counter reset, key rotation, and an UNRATE-LIMITED grid demote, bypassing
// kGridDemoteRateLimitMs via this second trigger. An attacker who captured
// ANY past accepted LOGIN could replay it once every 5 s indefinitely.
TEST_F(RealNodeFixture, AReplayOfAnOldSupersededLoginIsDroppedNotTreatedAsNew) {
    // Session #1.
    auto login1 = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login1.data(), static_cast<int>(login1.size()));
    ASSERT_EQ(disp.sessionGenerationForTest(), 1u);

    // Session #2 genuinely supersedes #1 — kMtNonce now goes into the
    // recently-superseded history.
    proto_sim_timer_advance_us(6'000'000);
    auto login2 = pack_login_op(/*msgid=*/1, 0xABCDEF01u);
    disp.onReceiveNew(login2.data(), static_cast<int>(login2.size()));
    ASSERT_EQ(disp.sessionGenerationForTest(), 2u);

    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/2, /*with_key=*/true,
                                  /*enable=*/true, 0xABCDEF01u);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active) << "precondition: session #2 holds a grid";

    // Replay session #1's ORIGINAL login — byte-identical, so its MIC still
    // verifies (the MIC has no freshness term of its own).
    proto_sim_timer_advance_us(6'000'000);
    disp.onReceiveNew(login1.data(), static_cast<int>(login1.size()));

    EXPECT_EQ(disp.sessionGenerationForTest(), 2u)
        << "a replay of an old, superseded LOGIN must not rotate keys again";
    EXPECT_TRUE(disp.gridState().active)
        << "and must not demote the grid session #2 is legitimately holding";
}

// Security review finding H1: the MAC-1 freshness query classified EVERY
// frame reaching admitFrame — including a plaintext LOGIN, which is checked
// here BEFORE handleLogin() ever verifies its MIC. A forged LOGIN (bad MIC,
// unicast, msgid in the forward window) classified as New: it reset
// last_addressed_us_ (holding off Demotion::SyncStale indefinitely) and fed
// the bounded phase-sample path, with no rate limit at all (a MIC failure
// never touches last_login_ms_).
TEST_F(RealNodeFixture, AForgedLoginCannotHoldOffSyncStaleOrFeedPhaseTracking) {
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/2, /*with_key=*/true);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_EQ(disp.sessionGenerationForTest(), 1u);

    // A genuine encrypted frame sets the baseline — proves last_addressed_us_
    // DOES move for a real frame, so the forged one failing to move it isn't
    // just a dead accessor.
    auto real_frame = encrypted_sysop(disp, /*msgid=*/3, CLIENT_OPERATION__CMD_STATUS);
    disp.onReceiveNew(real_frame.data(), static_cast<int>(real_frame.size()));
    const int64_t baseline = disp.lastAddressedUsForTest();
    ASSERT_GT(baseline, 0);
    const uint32_t phase_n_before = disp.phaseStats().n;

    proto_sim_timer_advance_us(60'000'000);   // well past the 5 s login rate limit

    // A forged LOGIN: correct header (unicast, msgid inside the forward
    // window), onMark/fireStamped set adversarially (the concrete shape the
    // review names), a BAD mic. handleLogin() must drop this on its MIC
    // check — this test is about what happens BEFORE that, in admitFrame()'s
    // own freshness classification.
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress   = kNodeAddr;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = kHubAddr;
    hdr.fcnt         = 4;
    hdr.onmark        = true;
    hdr.firestamped   = true;
    hdr.fireround     = 999;
    hdr.fireoffsetus  = 123456;
    op.header         = &hdr;
    LoginMsg forged = LOGIN_MSG__INIT;
    forged.nonce     = 0xDEADBEEFu;
    op.cmd_case      = DL_LOGIN;
    op.login         = &forged;
    std::vector<uint8_t> bytes = pack_op(op);
    std::fill(bytes.end() - macwire::kTagBytes, bytes.end(), 0xFF);   // a K_AUTH tag that does not verify

    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));

    EXPECT_EQ(disp.sessionGenerationForTest(), 1u)
        << "precondition: the forged LOGIN must not have been accepted";
    EXPECT_EQ(disp.lastAddressedUsForTest(), baseline)
        << "a forged, unauthenticated LOGIN must not reset last_addressed_us_ "
           "— it classified as New before this fix, holding SyncStale "
           "demotion off indefinitely";
    EXPECT_EQ(disp.phaseStats().n, phase_n_before)
        << "and must not be able to feed the bounded phase-sample path either";
}

TEST_F(RealNodeFixture, AKeyedNodeAdoptsTheMaskFromASignedBeacon) {
    // The gate used to be frame_authenticated_ — the AEAD flag, which is false
    // for every broadcast by construction. So the branch could never be taken
    // and Tier 3's saving was UNREACHABLE rather than merely unused.
    auto login = pack_login_op(/*msgid=*/620, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto enc = encrypted_grid_sync(disp, 4, 621, /*with_key=*/true);
    disp.onReceiveNew(enc.data(), static_cast<int>(enc.size()));
    ASSERT_TRUE(disp.hasNetKey());

    const gridstate::State st = disp.gridState();
    const uint32_t mask = pending::allListening();
    const auto mac = beacon_mac(kFleetKeyId, 90, st.params.beacon_slot, mask, true);
    auto b = build_grid_beacon(90, st.params.beacon_slot, /*msgid=*/1, mask,
                               /*mask_valid=*/true, &mac, kFleetKeyId);
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()),
                      rx_for_beacon(st, 90, 0, (uint32_t) b.size()));

    EXPECT_TRUE(disp.pendingStateForTest().valid)
        << "a signed beacon is the only thing that may set this";
    EXPECT_EQ(disp.pendingStateForTest().bits, mask);
}

TEST_F(RealNodeFixture, ASignedBeaconCanFinallyLetANodeSkipItsWindow) {
    // Tier 3's actual saving, reachable for the first time. An armed window is
    // ~29 ms of receive at ~11 mA against a ~1.2 mA average, and most windows
    // on most nodes are empty.
    //
    // The hub does NOT clear bits today, and that is a separate decision from
    // this one: a cleared bit is a promise it cannot keep for an interactive
    // node, which can be commanded at any instant. What is pinned here is that
    // the MECHANISM now works end to end, so the remaining question is policy.
    auto login = pack_login_op(/*msgid=*/660, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto enc = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/661, /*with_key=*/true);
    disp.onReceiveNew(enc.data(), static_cast<int>(enc.size()));
    ASSERT_TRUE(disp.hasNetKey());

    const gridstate::State st = disp.gridState();
    // Every bit set EXCEPT this node's: the hub has traffic for others and none
    // for us.
    const uint32_t mask = pending::withSlot(pending::allListening(),
                                            st.params.slot_index, false);
    const auto mac = beacon_mac(kFleetKeyId, 98, st.params.beacon_slot, mask, true);
    auto b = build_grid_beacon(98, st.params.beacon_slot, /*msgid=*/1, mask,
                               /*mask_valid=*/true, &mac, kFleetKeyId);
    const int64_t rx = rx_for_beacon(st, 98, 0, (uint32_t) b.size());
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()), rx);

    EXPECT_FALSE(disp.shouldArmNextWindow(rx + 1))
        << "this is the saving section 4.4 Tier 3 exists for, and it needed a "
           "fleet key before a node could believe the bit";
}

TEST_F(RealNodeFixture, AForgedBeaconIsIgnoredEntirelyNotMerelyDistrusted) {
    // The ratchet. Once forgery is DETECTABLE, tolerating an unsigned beacon
    // would leave the whole attack open — an attacker would simply omit the
    // MAC — and the guard band does not save the node there: it bounds ONE
    // nudge, not a sequence of them, so anything in radio range could walk the
    // anchor 14 ms per beacon until the node is off the grid.
    auto login = pack_login_op(/*msgid=*/630, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto enc = encrypted_grid_sync(disp, 4, 631, /*with_key=*/true);
    disp.onReceiveNew(enc.data(), static_cast<int>(enc.size()));
    ASSERT_TRUE(disp.hasNetKey());

    const gridstate::State before = disp.gridState();
    constexpr int64_t kDrift = 900;

    // A tag that is right for a DIFFERENT mask than the one on the wire — the
    // exact substitution the MAC exists to catch, and the one a tag over only
    // the round would miss.
    auto mac = beacon_mac(kFleetKeyId, 95, before.params.beacon_slot,
                          pending::allListening(), true);
    auto b = build_grid_beacon(95, before.params.beacon_slot, /*msgid=*/1,
                               /*mask=*/0u, /*mask_valid=*/true, &mac,
                               kFleetKeyId);
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()),
                      rx_for_beacon(before, 95, kDrift, (uint32_t) b.size()));

    EXPECT_EQ(disp.gridState().anchor_us, before.anchor_us)
        << "a beacon that fails its MAC moves nothing — not even the anchor";
    EXPECT_FALSE(disp.pendingStateForTest().valid) << "and certainly not the mask";
}

TEST_F(RealNodeFixture, ABeaconUnderAnUnknownKeyIdIsRefused) {
    // The hub has rotated — it re-mints on every restart — and this node has
    // not yet had the GridSync carrying the new key. Refusing is right: the
    // node coasts on resyncMaxS and re-syncs off its next addressed frame,
    // which is exactly the behaviour it had before the beacon existed.
    auto login = pack_login_op(/*msgid=*/640, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto enc = encrypted_grid_sync(disp, 4, 641, /*with_key=*/true);
    disp.onReceiveNew(enc.data(), static_cast<int>(enc.size()));
    const gridstate::State before = disp.gridState();

    const uint32_t other_id = kFleetKeyId + 1;
    auto mac = beacon_mac(other_id, 96, before.params.beacon_slot, 0u, false);
    auto b = build_grid_beacon(96, before.params.beacon_slot, 1, 0u, false,
                               &mac, other_id);
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()),
                      rx_for_beacon(before, 96, 500, (uint32_t) b.size()));

    EXPECT_EQ(disp.gridState().anchor_us, before.anchor_us);
}

TEST_F(RealNodeFixture, ANodeWithNoKeyKeepsTheBehaviourThatShipped) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    // The other half of the ratchet, and what makes this safe to ship ahead of
    // the hubs: a node that never receives a key still corrects its anchor from
    // a beacon, bounded by the guard, and still refuses the mask. No regression
    // and no flag to set.
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/650);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_FALSE(disp.hasNetKey());

    const gridstate::State before = disp.gridState();
    constexpr int64_t kDrift = 700;
    auto b = build_grid_beacon(97, before.params.beacon_slot, /*msgid=*/1,
                               /*mask=*/0u, /*mask_valid=*/true);
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()),
                      rx_for_beacon(before, 97, kDrift, (uint32_t) b.size()));

    EXPECT_EQ(disp.gridState().anchor_us, before.anchor_us + kDrift)
        << "an unsigned beacon may still make this node listen at the right time";
    EXPECT_FALSE(disp.pendingStateForTest().valid)
        << "but it may never make it listen LESS";
}

// ---------------------------------------------------------------------------
// 11b — the three things the section listed as still open
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, AnOmittedPowerProfileFieldMeansTheProductionProfile) {
    // The field was `keepPowerProfile`, documented "DEFAULT TRUE". proto3
    // scalars have no presence, so an omitting sender got FALSE and the node
    // ran the measurement with light sleep off at 240 MHz — then reported it as
    // if it were a production number. A comment cannot change a wire default.
    //
    // Inverted to dropPowerProfile, so proto3's own zero is the safe answer.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));

    auto mt = encrypted_mode_test_default_profile(disp, /*msgid=*/2);
    disp.onReceiveNew(mt.data(), static_cast<int>(mt.size()));

    ASSERT_TRUE(disp.modeTestActive());
    EXPECT_TRUE(disp.modeTestProductionProfile())
        << "a sender that omits the field must get the profile the mode exists "
           "to measure, not its opposite";
}

TEST_F(RealNodeFixture, DroppingThePowerProfileIsAnExplicitAct) {
    // The other direction, so the inversion is not merely a constant that
    // happens to read true: asking for the bench profile still works, and now
    // it reads like the bench act it is at the call site.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));

    ModeTest mt = MODE_TEST__INIT;
    mt.enable           = true;
    mt.durations        = 60;
    mt.mode             = MODE_TEST__MODE__MODE_A;
    mt.gridperiodms     = 1093;
    mt.copies           = 1;
    mt.droppowerprofile = true;
    DlMsg inner;
    inner.cmd_case = DL_MODETEST;
    inner.modetest = &mt;
    auto frame = encrypt_op(disp, inner, /*msgid=*/2);
    disp.onReceiveNew(frame.data(), static_cast<int>(frame.size()));

    ASSERT_TRUE(disp.modeTestActive());
    EXPECT_FALSE(disp.modeTestProductionProfile())
        << "and the report must say so, or a bench number can be quoted as a "
           "production one";
}

TEST_F(RealNodeFixture, ABeaconCommitsOneSampleAndItIsInsideTheGuard) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    // The beacon exists to be "the sample an idle node's phase tracking
    // otherwise never gets". It was doing the opposite.
    //
    // A beacon is a BROADCAST, so it passed the address filter, and admitFrame
    // then stamped it against THIS node's own mark — while the beacon sits in
    // the beacon slot, 27 pitches away for a node in slot 4. That is 234 ms
    // against a 14 080 us guard, so outside_guard went to 1; phaseTrustworthy()
    // requires ZERO outside the guard, so one beacon made the node distrust its
    // own anchor permanently. handleGridBeacon then committed a second, correct
    // sample against the beacon slot's mark — which is the one that belongs.
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/700);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_EQ(disp.phaseStats().n, 0u) << "adoption resets the stats";

    const gridstate::State st = disp.gridState();
    auto b = build_grid_beacon(/*round=*/50, st.params.beacon_slot, /*msgid=*/1);
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()),
                      rx_for_beacon(st, 50, 0, (uint32_t) b.size()));

    EXPECT_EQ(disp.phaseStats().n, 1u)
        << "one frame, one sample — the generic path must leave the beacon to "
           "the handler that knows which slot it is in";
    EXPECT_EQ(disp.phaseStats().outside_guard, 0u)
        << "a beacon landing exactly on its own mark must not be recorded as a "
           "quarter-second phase error";
}

TEST_F(RealNodeFixture, AGridOrBeaconUpdateBringsTheReceiveTaskRoundToReArm) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    // Measured 2026-09-14 on node 2: the receive task re-armed as a beacon window
    // closed, before this dispatcher had processed that beacon, so it aimed at the
    // NEXT beacon under the old mask and slept 350 s through the new one.
    ASSERT_EQ(lif.rearmRequests(), 0u);

    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/730);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);
    EXPECT_EQ(lif.rearmRequests(), 1u) << "a new anchor and mask: re-arm now";

    const gridstate::State st = disp.gridState();
    auto b = build_grid_beacon(/*round=*/50, st.params.beacon_slot, /*msgid=*/1);
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()),
                      rx_for_beacon(st, 50, 0, (uint32_t) b.size()));
    EXPECT_EQ(lif.rearmRequests(), 2u) << "a beacon's mask decides the next window too";
}

TEST_F(RealNodeFixture, ABurstCopyIsStampedAsCopyZero) {
    useSession();   // node N10: commands need a session
    // handleGridSync and handleGridBeacon both back out burstIndex; the generic
    // phase path did not. Copies are one 88 ms stride apart, so stamping copy N
    // as copy 0 commits an error of N x 88 ms against a 14 080 us guard — and
    // one such sample is enough to fail phaseTrustworthy() forever.
    //
    // Not a rare case: until the hub promotes to single-shot it sends seventeen
    // copies, and a node that has not promoted is sweeping a free-running
    // window, so the copy it hears first is usually not copy 0.
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/710);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);

    // Copy 3 of a burst whose copy 0 sat exactly on this node's mark.
    constexpr uint32_t kCopy = 3;
    auto op = pack_sysop_op(/*msgid=*/711, CLIENT_OPERATION__CMD_STATUS, kCopy);
    const int64_t mark = disp.expectedT0Us() + timedgrid::kRoundUs;
    const int64_t rx = mark + (int64_t) kCopy * drift::kCopySpacingUs
                     + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) op.size());
    disp.onReceiveNew(op.data(), static_cast<int>(op.size()), rx);

    ASSERT_EQ(disp.phaseStats().n, 1u);
    EXPECT_EQ(disp.phaseStats().outside_guard, 0u)
        << "copy 3 is 264 ms after the mark; read as copy 0 that is a phase "
           "error eighteen guard bands wide";
    EXPECT_LT(std::abs((long) disp.phaseStats().last_us), 2000L);
}

namespace {

// A status request that DECLARES where its T0 is on the hub grid, and is placed
// on no mark at all.
std::vector<uint8_t> pack_stamped_sysop(uint32_t msgid, uint32_t fire_round,
                                        uint32_t fire_offset_us, uint32_t burst_index = 0) {
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress   = kNodeAddr;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = kHubAddr;
    hdr.fcnt         = msgid;
    hdr.burstindex    = burst_index;
    hdr.burstcount    = 17;
    hdr.onmark        = false;
    hdr.firestamped   = true;
    hdr.fireround     = fire_round;
    hdr.fireoffsetus  = fire_offset_us;
    op.header   = &hdr;
    op.cmd_case = DL_SYSOP;
    op.sysop    = CLIENT_OPERATION__CMD_STATUS;
    std::vector<uint8_t> out = pack_op(op);
    return out;
}

// Deliver a stamped frame `err_us` after the instant it declares.
void deliverStamped(CmdDispatcherTestPeer &disp, const std::vector<uint8_t> &f,
                    uint32_t fire_round, uint32_t fire_offset_us, int64_t err_us) {
    const int64_t t0 = gridstate::t0ForHubInstantUs(disp.gridState(), fire_round, fire_offset_us);
    const int64_t rx = t0 + err_us + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) f.size());
    disp.onReceiveNew(const_cast<uint8_t *>(f.data()), static_cast<int>(f.size()), rx);
}

}  // namespace

TEST_F(RealNodeFixture, AStampedFrameIsAPhaseSampleWhereverItWasSent) {
    useSession();   // node N10: commands need a session
    // The declared fire instant makes an UNPLACED frame — a LOGIN, a Mode A burst
    // — as good a phase sample as a mark. Measured 2026-09-14: without it the node
    // waited ~23 s per lucky mark catch for the eight samples promotion needs.
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/740);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);

    // 463 ms into round 20: nowhere near slot 4's mark.
    auto f = pack_stamped_sysop(/*msgid=*/741, /*round=*/20, /*offset=*/463'000);
    deliverStamped(disp, f, 20, 463'000, /*err_us=*/1500);

    ASSERT_EQ(disp.phaseStats().n, 1u);
    EXPECT_EQ(disp.phaseStats().outside_guard, 0u)
        << "463 ms off the mark, but exactly where the hub said it would be";
    EXPECT_EQ(disp.phaseStats().last_us, 1500) << "the node's own error, and nothing else";
}

TEST_F(RealNodeFixture, ASampleFurtherThanHalfAPitchIsNotCountedAgainstPromotion) {
    useSession();   // node N10: commands need a session
    // Measured 2026-09-15 on node 2 (fw 1.0.88): one sample of +86 841 us latched
    // outside_guard and held promotion off for 830 s.
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/830);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);

    auto far = pack_stamped_sysop(/*msgid=*/831, /*round=*/20, /*offset=*/463'000);
    deliverStamped(disp, far, 20, 463'000, /*err_us=*/86'841);
    EXPECT_EQ(disp.phaseStats().n, 0u) << "not drift, not this mark: refused";
    EXPECT_EQ(disp.phaseStats().outside_guard, 0u) << "and so it cannot latch";

    auto near = pack_stamped_sysop(/*msgid=*/832, /*round=*/22, /*offset=*/463'000);
    deliverStamped(disp, near, 22, 463'000, /*err_us=*/1500);
    EXPECT_EQ(disp.phaseStats().n, 1u) << "an ordinary sample still counts";
}

TEST_F(RealNodeFixture, AGridSyncThatLeftLateStillGivesTheTrueGrid) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    // Measured 2026-09-14: a GridSync placed on slot 4's mark went out ~320 ms
    // late; solving the anchor from its placement moved every mark by 320 ms.
    constexpr uint32_t kSlot  = 4;
    constexpr int64_t  kLate  = 320'000;
    constexpr int64_t  kTrueAnchor = 90'000'000;   // where the hub grid really is

    DlHdr hdr;
    hdr.destaddress = kNodeAddr; hdr.destsubnet = kSubnet; hdr.senderaddress = 1;
    hdr.fcnt = 750; hdr.burstcount = 17; hdr.onmark = true;
    hdr.firestamped  = true;
    hdr.fireround    = 0;
    hdr.fireoffsetus = (uint32_t) (kSlot * timedgrid::kSlotPitchUs + kLate);
    GridSync g = GRID_SYNC__INIT;
    g.enable = true; g.slotindex = kSlot; g.slotcount = timedgrid::kSlotCount;
    g.roundus = timedgrid::kRoundUs; g.pitchus = timedgrid::kSlotPitchUs;
    g.txround = 0; g.txslot = kSlot;                 // where it was PLACED
    g.beaconslotindex = timedgrid::kSlotCount - 1; g.beaconeveryrounds = 233;
    g.symtimeout = timedgrid::kSymbolTimeoutSymbols; g.resyncmaxs = 350; g.uloffsetus = 60000;
    DlMsg op;
    op.header = &hdr; op.cmd_case = DL_GRIDSYNC; op.gridsync = &g;
    std::vector<uint8_t> bytes = pack_op(op);

    const int64_t actual_t0 = kTrueAnchor + (int64_t) kSlot * timedgrid::kSlotPitchUs + kLate;
    const int64_t rx = actual_t0 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) bytes.size());
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()), rx);
    ASSERT_TRUE(disp.gridState().active);

    EXPECT_EQ(disp.gridState().anchor_us, kTrueAnchor)
        << "the anchor must follow where the frame declares it LEFT, not the mark "
           "it was placed on";
    EXPECT_EQ(gridstate::t0ForRound(disp.gridState(), 3),
              kTrueAnchor + 3 * (int64_t) timedgrid::kRoundUs + (int64_t) kSlot * timedgrid::kSlotPitchUs);
}

TEST_F(RealNodeFixture, AGridAdoptedOnAnUnsettledClockIsReSolvedOnceItSettles) {
    useSession();   // node N10: commands need a session
    // Measured 2026-09-14 on node 2: a GridSync adopted 10-14 s after boot left
    // every later mark 8 ms off; the same GridSync adopted at 297 s put marks
    // within ~1 ms. The anchor is kept but not trusted until the clock settles.
    constexpr uint32_t kSlot       = 4;
    constexpr int64_t  kTrueAnchor = 90'000'000;
    constexpr int64_t  kBootError  = 8'000;   // the unsettled clock's error

    nodeclock::setSettledForTest(false);

    DlHdr hdr;
    hdr.destaddress = kNodeAddr; hdr.destsubnet = kSubnet; hdr.senderaddress = 1;
    hdr.fcnt = 790; hdr.burstcount = 17; hdr.onmark = true;
    hdr.firestamped = true; hdr.fireround = 0;
    hdr.fireoffsetus = (uint32_t) (kSlot * timedgrid::kSlotPitchUs);
    GridSync g = GRID_SYNC__INIT;
    g.enable = true; g.slotindex = kSlot; g.slotcount = timedgrid::kSlotCount;
    g.roundus = timedgrid::kRoundUs; g.pitchus = timedgrid::kSlotPitchUs;
    g.txround = 0; g.txslot = kSlot;
    g.beaconslotindex = timedgrid::kSlotCount - 1; g.beaconeveryrounds = 233;
    g.symtimeout = timedgrid::kSymbolTimeoutSymbols; g.resyncmaxs = 350; g.uloffsetus = 60000;
    DlMsg op;
    op.header = &hdr; op.cmd_case = DL_GRIDSYNC; op.gridsync = &g;
    std::vector<uint8_t> bytes = pack_op(op);

    const int64_t gs_t0 = kTrueAnchor + (int64_t) kSlot * timedgrid::kSlotPitchUs + kBootError;
    const int64_t gs_rx = gs_t0 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) bytes.size());
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()), gs_rx);
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_EQ(disp.gridState().anchor_us, kTrueAnchor + kBootError)
        << "precondition: adopted with the boot-minute error";

    // Delivered at the TRUE instant for a hub (round, offset).
    auto at_truth = [&](uint32_t msgid, uint32_t round) {
        auto f = pack_stamped_sysop(msgid, round, 300'000);
        const int64_t t0 = kTrueAnchor + (int64_t) round * timedgrid::kRoundUs + 300'000;
        const int64_t rx = t0 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) f.size());
        disp.onReceiveNew(f.data(), static_cast<int>(f.size()), rx);
    };

    at_truth(791, 10);
    EXPECT_EQ(disp.phaseStats().n, 0u) << "no samples against a provisional anchor";
    EXPECT_EQ(disp.gridState().anchor_us, kTrueAnchor + kBootError)
        << "and no re-solve before the clock has settled";

    nodeclock::setSettledForTest(true);
    at_truth(792, 12);
    EXPECT_EQ(disp.gridState().anchor_us, kTrueAnchor)
        << "the first stamped frame on a settled clock re-solves the anchor";
    EXPECT_EQ(disp.phaseStats().n, 0u) << "the re-solving frame is not also a sample";

    at_truth(793, 14);
    ASSERT_EQ(disp.phaseStats().n, 1u);
    EXPECT_LT(std::abs((long) disp.phaseStats().last_us), 50L)
        << "and from there the node measures the true grid";
}

// MAC-1 freshness query (mac-separation-implementation-plan.md): the anchor
// RE-SOLVE is unbounded (no guard-band check of its own, unlike the sample
// commit), so it must run on New only — a replayed copy of a frame already
// accepted must not be able to trigger it, even once the clock has settled
// and the grid is still provisional (the exact state the re-solve is
// waiting for).
TEST_F(RealNodeFixture, AReplayedCopyCannotTriggerTheProvisionalReSolve) {
    useSession();   // node N10: commands need a session
    constexpr uint32_t kSlot       = 4;
    constexpr int64_t  kTrueAnchor = 90'000'000;
    constexpr int64_t  kBootError  = 8'000;

    nodeclock::setSettledForTest(false);

    DlHdr hdr;
    hdr.destaddress = kNodeAddr; hdr.destsubnet = kSubnet; hdr.senderaddress = 1;
    hdr.fcnt = 790; hdr.burstcount = 17; hdr.onmark = true;
    hdr.firestamped = true; hdr.fireround = 0;
    hdr.fireoffsetus = (uint32_t) (kSlot * timedgrid::kSlotPitchUs);
    GridSync g = GRID_SYNC__INIT;
    g.enable = true; g.slotindex = kSlot; g.slotcount = timedgrid::kSlotCount;
    g.roundus = timedgrid::kRoundUs; g.pitchus = timedgrid::kSlotPitchUs;
    g.txround = 0; g.txslot = kSlot;
    g.beaconslotindex = timedgrid::kSlotCount - 1; g.beaconeveryrounds = 233;
    g.symtimeout = timedgrid::kSymbolTimeoutSymbols; g.resyncmaxs = 350; g.uloffsetus = 60000;
    DlMsg op;
    op.header = &hdr; op.cmd_case = DL_GRIDSYNC; op.gridsync = &g;
    std::vector<uint8_t> bytes = pack_op(op);

    const int64_t gs_t0 = kTrueAnchor + (int64_t) kSlot * timedgrid::kSlotPitchUs + kBootError;
    const int64_t gs_rx = gs_t0 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) bytes.size());
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()), gs_rx);
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_EQ(disp.gridState().anchor_us, kTrueAnchor + kBootError)
        << "precondition: adopted with the boot-minute error, still provisional";

    auto rx_for = [&](uint32_t round, size_t len) {
        const int64_t t0 = kTrueAnchor + (int64_t) round * timedgrid::kRoundUs + 300'000;
        return t0 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) len);
    };
    auto at_truth = [&](uint32_t msgid, uint32_t round) {
        auto f = pack_stamped_sysop(msgid, round, 300'000);
        const int64_t rx = rx_for(round, f.size());
        disp.onReceiveNew(f.data(), static_cast<int>(f.size()), rx);
        return f;
    };

    const auto first = at_truth(791, 10);
    ASSERT_EQ(disp.gridState().anchor_us, kTrueAnchor + kBootError)
        << "precondition: accepted while still unsettled, no re-solve yet";

    // The clock settles — the re-solve is now armed, waiting for a stamped
    // frame. Replay the SAME frame (same msgid, same bytes) rather than
    // delivering a genuinely new one.
    nodeclock::setSettledForTest(true);
    const int64_t replay_rx = rx_for(10, first.size());
    disp.onReceiveNew(const_cast<uint8_t *>(first.data()), static_cast<int>(first.size()),
                      replay_rx);
    EXPECT_EQ(disp.gridState().anchor_us, kTrueAnchor + kBootError)
        << "a replayed copy (CurrentBurstCopy, not New) must not resolve the "
           "provisional anchor";

    // A genuinely new stamped frame still does, proving the re-solve itself
    // is intact and it is specifically the replay that was refused.
    at_truth(792, 12);
    EXPECT_EQ(disp.gridState().anchor_us, kTrueAnchor)
        << "a NEW frame still re-solves the anchor once the clock has settled";
}

TEST_F(RealNodeFixture, CopiesOfOneFrameCannotVouchForThemselves) {
    useSession();   // node N10: commands need a session
    // Every heard copy of a stamped burst is a sample, but all copies of one frame
    // share its timing. Promotion needs evidence from more than one transmission.
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/760);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);

    for (uint32_t k = 0; k < 9; ++k) {
        const uint32_t off = 100'000 + k * 88'000;
        auto c = pack_stamped_sysop(/*msgid=*/761, /*round=*/30, off, /*burst_index=*/k);
        deliverStamped(disp, c, 30, off, 800);
    }
    ASSERT_GE(disp.phaseStats().n, 9u);
    EXPECT_EQ(disp.phaseStats().frames, 1u);
    EXPECT_FALSE(phase::phaseTrustworthy(disp.phaseStats(), timedgrid::kGuardUs))
        << "nine copies of one frame are one measurement of the hub's timing";

    auto other = pack_stamped_sysop(/*msgid=*/762, /*round=*/34, 700'000);
    deliverStamped(disp, other, 34, 700'000, -600);
    EXPECT_EQ(disp.phaseStats().frames, 2u);
    EXPECT_TRUE(phase::phaseTrustworthy(disp.phaseStats(), timedgrid::kGuardUs));
}

TEST_F(RealNodeFixture, ANodePromotesFromItsLoginTrafficInSeconds) {
    useSession();   // node N10: commands need a session
    // The ordinary burst traffic after a login — a few frames, three heard copies
    // each — is enough to promote once every copy declares its instant.
    disp.setTimedRxEnabled(true);
    disp.setRtcSlowSrc(phase::RtcSlowSrc::Crystal);
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/770);
    const int64_t t0 = 40'000'000;
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()),
                      t0 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) gs.size()));
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_FALSE(disp.timedRxActive());

    // Three unplaced bursts within ~6 s of the GridSync, three copies heard of each.
    const uint32_t first_round = (uint32_t) ((t0 - disp.gridState().anchor_us) / timedgrid::kRoundUs) + 1;
    for (uint32_t b = 0; b < 3; ++b) {
        for (uint32_t k = 0; k < 3; ++k) {
            const uint32_t off = 210'000 + (k * 2) * 88'000;   // copies 0, 2, 4 heard
            auto c = pack_stamped_sysop(/*msgid=*/780 + b, first_round + 2 * b, off, k * 2);
            deliverStamped(disp, c, first_round + 2 * b, off, (int64_t) (k * 400) - 400);
        }
    }
    EXPECT_TRUE(disp.timedRxActive())
        << "nine samples from three frames within six seconds (demotion reason "
        << (int) disp.demotionReasonNow() << ")";
}

TEST_F(RealNodeFixture, AnUnplacedFrameIsNotAPhaseSample) {
    useSession();   // node N10: commands need a session
    // Measured 2026-09-14 on node 2: two 900 s Mode B production runs armed no
    // window (windows 0/0) although every ModeTest mark read inside the guard
    // (p99 9 377 us). The ModeTest START is unplaced and arrived 463 ms off the
    // mark; committed as a phase error it latched outside_guard, and
    // phaseTrustworthy() — zero samples outside, required — held the node on
    // NoPhase for the whole run. A Mode A burst or a Class A reply does the same.
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/720);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_EQ(disp.phaseStats().n, 0u);

    const int64_t mark = disp.expectedT0Us() + timedgrid::kRoundUs;

    // Unplaced: 463 ms after the mark, as the START was.
    auto unplaced = pack_sysop_op(/*msgid=*/721, CLIENT_OPERATION__CMD_STATUS,
                                  /*burst_index=*/0, /*on_mark=*/false);
    const int64_t rx_u = mark + 463000
                       + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) unplaced.size());
    disp.onReceiveNew(unplaced.data(), static_cast<int>(unplaced.size()), rx_u);

    EXPECT_EQ(disp.phaseStats().n, 0u)
        << "a frame the hub did not place on this node's mark says nothing about "
           "where the mark is";
    EXPECT_EQ(disp.phaseStats().outside_guard, 0u);

    // Placed, one round later and on the mark: that one IS the measurement.
    auto placed = pack_sysop_op(/*msgid=*/722, CLIENT_OPERATION__CMD_STATUS);
    const int64_t rx_p = mark + (int64_t) timedgrid::kRoundUs
                       + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) placed.size());
    disp.onReceiveNew(placed.data(), static_cast<int>(placed.size()), rx_p);

    ASSERT_EQ(disp.phaseStats().n, 1u);
    EXPECT_EQ(disp.phaseStats().outside_guard, 0u);
}

TEST_F(RealNodeFixture, APlaintextFrameCannotFeedThePhaseFit) {
    // 11b's second open item. The sample used to be committed with the address
    // filter, above the plaintext gate, so anything in radio range could bias
    // the fit that decides whether this node trusts its own anchor — and
    // therefore whether it enters Mode B and where it aims its uplinks.
    //
    // Bounded, because poisoning drives outside_guard up and DEMOTES rather
    // than desynchronising silently. A bound is not a reason to accept it.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/2);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_TRUE(disp.isSessionProven());
    const uint32_t n_before = disp.phaseStats().n;

    // A plaintext frame addressed to this node, arriving half a guard band off
    // the mark — a plausible nudge rather than an obvious forgery.
    auto op = pack_sysop_op(/*msgid=*/3, CLIENT_OPERATION__CMD_STATUS);
    const int64_t mark = disp.expectedT0Us() + timedgrid::kRoundUs;
    const int64_t rx = mark + 7000
                     + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) op.size());
    disp.onReceiveNew(op.data(), static_cast<int>(op.size()), rx);

    EXPECT_EQ(disp.phaseStats().n, n_before)
        << "a frame the node refuses to ACT on must not move the belief that "
           "decides where it listens";
}

// ---------------------------------------------------------------------------
// U-4: the node's own promotion, and the criterion that could never fire
//
// EVERY OTHER timedRxActive() test in this file asserts FALSE. Until these,
// nothing anywhere asserted that the node EVER promotes — which is the whole
// point of Mode B, and it is why in_slot_uplinks being hardcoded optimistic
// went unnoticed: with the criterion disabled, nothing that depended on it
// could fail either way.
// ---------------------------------------------------------------------------

namespace {

// Take a node from nothing to the edge of promotion: grid adopted, crystal,
// and a phase baseline of `samples` addressed frames landing exactly on its
// marks. Everything except the hub's confirmation.
void bringNodeToTheEdgeOfPromotion(CmdDispatcherTestPeer &disp, uint32_t samples = 8) {
    disp.setTimedRxEnabled(true);
    disp.setRtcSlowSrc(phase::RtcSlowSrc::Crystal);

    auto g = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/900);
    const int64_t t0 = 40'000'000;
    disp.onReceiveNew(g.data(), static_cast<int>(g.size()),
                      t0 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) g.size()));
    ASSERT_TRUE(disp.gridState().active);

    // Addressed frames, each ON this node's mark, so every sample is a zero
    // error and the spread stays inside the guard. A phase sample is committed
    // only for a frame that PARSES and is ADDRESSED here, which is why these
    // are real operations rather than raw bytes — a status request, because it
    // reaches the phase path without moving a motor.
    //
    // The marks are computed from the grid state the node adopted, and the
    // errors are therefore exactly zero by construction. That is deliberate:
    // what is under test here is the promotion DECISION, and §4.6's geometry
    // has its own tests.
    for (uint32_t i = 0; i < samples; ++i) {
        const int64_t mark = gridstate::nextT0Us(
            disp.gridState(), t0 + (int64_t) i * (int64_t) timedgrid::kRoundUs);
        auto f = pack_sysop_op(/*msgid=*/1000 + i, CLIENT_OPERATION__CMD_STATUS);
        disp.onReceiveNew(f.data(), static_cast<int>(f.size()),
                          mark + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) f.size()));
    }
}

}  // namespace

// THE NODE IS THE AUTHORITY (decided 2026-09-14). Promotion used to wait for the
// hub's count of in-slot uplinks, which a ModeTest can never earn — it sends no
// uplinks — so on the bench no window was ever armed (windows 0/0). The node
// promotes on its own phase evidence and reports the decision; the hub follows.

TEST_F(RealNodeFixture, TheNodePromotesOnItsOwnPhaseEvidence) {
    useSession();   // node N10: commands need a session
    bringNodeToTheEdgeOfPromotion(disp);

    ASSERT_TRUE(phase::phaseTrustworthy(disp.phaseStats(), timedgrid::kGuardUs))
        << "precondition: a trustworthy phase baseline";
    EXPECT_EQ(disp.hubInSlotUplinks(), 0u) << "and no confirmation from the hub at all";
    EXPECT_TRUE(disp.timedRxActive())
        << "grid, crystal and a trustworthy phase: the node knows its window "
           "will be open, and promotes without waiting on the hub";
    EXPECT_EQ(disp.demotionReasonNow(), (uint8_t) timedmode::Demotion::None);
}

// ADemotedNodeKeepingItsGridEarnsPromotionAgain stood here until 2026-09-20.
//
// It drove the node out of Mode B with missed marks, advanced past the 600 s
// anti-flap hold, and asserted NoPhase. All three of those things are gone: the
// misses no longer demote, the hold no longer exists, and demoteIfMarksMissed_
// no longer resets last_reason_logged_ to force promotion to be re-earned.
//
// That reset is not missed, and this is the subtle part worth recording. The
// thin-evidence allowance (in_mode_b && a consistent, possibly EMPTY phase) is
// deliberate — it exists so a rate update that resets the statistics does not
// demote a working node (measured 2026-09-14 on fw 1.0.72). A REAL demotion
// still clears it, because timedRxActive() writes last_reason_logged_ on every
// change, so in_mode_b goes false on the next evaluation by itself.
//
// The policy-level contract is covered by
// TimedModePolicy.AResetThinsTheEvidenceButDoesNotDemoteAModeBNode.

// ---------------------------------------------------------------------------
// Keeping a kept grid honest. Measured 2026-09-15 on node 2 (fw 1.0.92): after
// ~17 minutes in Mode A the node re-promoted 8-11 ms off its marks, and held
// +11 ms until the first beacon.
// ---------------------------------------------------------------------------

namespace {
std::vector<CmdDispatcher::tx_command_t> drainTx(CmdDispatcherTestPeer &d) {
    std::vector<CmdDispatcher::tx_command_t> out;
    CmdDispatcher::tx_command_t c{};
    while (xQueueReceive(d.txCmdQueueNew, &c, 0) == pdTRUE) out.push_back(c);
    return out;
}
std::vector<CmdDispatcher::tx_command_t> gridSyncRequests(CmdDispatcherTestPeer &d) {
    std::vector<CmdDispatcher::tx_command_t> out;
    for (const auto &c : drainTx(d))
        if (c.cmd == (blinds_syscmd_base_t) BlindsStatusCmd::SYSCMD_GRIDSYNC_REQUEST)
            out.push_back(c);
    return out;
}
// Addressed frames on this node's marks from `from_us` on, each `err_us` late.
void framesOnMarks(CmdDispatcherTestPeer &d, int64_t from_us, uint32_t count, int64_t err_us,
                   uint32_t first_msgid) {
    for (uint32_t i = 0; i < count; ++i) {
        const int64_t mark = gridstate::nextT0Us(
            d.gridState(), from_us + (int64_t) i * (int64_t) timedgrid::kRoundUs);
        auto f = pack_sysop_op(first_msgid + i, CLIENT_OPERATION__CMD_STATUS);
        d.onReceiveNew(f.data(), static_cast<int>(f.size()),
                       mark + err_us + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) f.size()));
    }
}
}  // namespace

TEST_F(RealNodeFixture, AKeptGridIsRecentredOnItsOwnSamples) {
    useSession();   // node N10: commands need a session
    disp.setTimedRxEnabled(true);
    disp.setRtcSlowSrc(phase::RtcSlowSrc::Crystal);
    auto g = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/600);
    const int64_t t0 = 40'000'000;
    disp.onReceiveNew(g.data(), static_cast<int>(g.size()),
                      t0 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) g.size()));
    ASSERT_TRUE(disp.gridState().active);
    const int64_t anchor_before = disp.gridState().anchor_us;

    // The bench case: every frame 11 ms after the mark the node predicts.
    constexpr int64_t kOffUs = 11'000;
    framesOnMarks(disp, t0, timedmode::kPromotionPhaseSamples, kOffUs, 610);

    EXPECT_NEAR((double) (disp.gridState().anchor_us - anchor_before), (double) kOffUs, 100.0)
        << "samples that agree off-centre describe a shifted anchor";
    EXPECT_EQ(disp.phaseStats().n, 0u) << "they described the anchor that was moved";

    // And the node promotes on the marks where the hub really transmits.
    framesOnMarks(disp, t0 + 20 * (int64_t) timedgrid::kRoundUs,
                  timedmode::kPromotionPhaseSamples, /*err_us=*/0, 630);
    EXPECT_TRUE(disp.timedRxActive());
    EXPECT_LT(std::abs(disp.phaseStats().mean_us()), 1'000)
        << "promoted on a centred anchor, not at the edge of the guard";
}

TEST_F(RealNodeFixture, InModeBTheBeaconNotTheTrialOwnsTheAnchor) {
    useSession();   // node N10: commands need a session
    bringNodeToTheEdgeOfPromotion(disp);
    ASSERT_TRUE(disp.timedRxActive());
    const int64_t anchor_before = disp.gridState().anchor_us;

    framesOnMarks(disp, 40'000'000 + 20 * (int64_t) timedgrid::kRoundUs,
                  timedmode::kPromotionPhaseSamples, 11'000, 1500);
    EXPECT_EQ(disp.gridState().anchor_us, anchor_before)
        << "a node in Mode B learns its anchor and rate from beacons";
}

// ---------------------------------------------------------------------------
// Telling the hub the mode changed (2026-09-21).
//
// The hub learns a node's Mode B status ONLY from a PhaseReport, and a
// PhaseReport rides an UPLINK — a wake beacon or a CommandAck. An interactive
// node never sleeps, so it never wakes, so it never beacons; with no traffic it
// has nothing to ack. Measured 2026-09-20 on node 2: 12.6 minutes provably in
// Mode B (reason 0 on its own console, 2.44 % RX, 313 consecutive empty marks)
// while the hub reported demotion reason 5 and refusal 7 the entire time — so
// txRefusalFor could never clear NoPhaseReport for exactly the node that most
// deserves single shot.
//
// nowUs() IS the shimmed esp_timer on the host (NodeClock.h), so
// proto_sim_timer_set_now_us advances the clock the floor is measured against.
// ---------------------------------------------------------------------------

// A REAL transition, not a flag toggle. setTimedRxEnabled(false) makes
// timedRxActive() early-return before demotionReasonNow() is called, and the
// reason is GridDisabled either way — so toggling it produces NO edge and a
// test built on it passes while proving nothing. (It did: the first version of
// these three tests announced once at reason 1 and the flicker case was
// vacuous.) Promotion to reason 0, then a real ladder rung, is the edge.
namespace {
void promoteAndSettle(CmdDispatcherTestPeer &disp) {
    bringNodeToTheEdgeOfPromotion(disp);
    ASSERT_EQ(disp.demotionReasonNow(), (uint8_t) timedmode::Demotion::None);
}

// Only the BEACONS out of a drain.
//
// bringNodeToTheEdgeOfPromotion delivers eight addressed status requests, and
// the node ANSWERS them — so the transmit queue is legitimately non-empty after
// a promotion. Asserting drainTx(...).empty() therefore tested "did anything at
// all go out", which is not the question: these tests care only whether a mode
// announcement was spent. A helper rather than the filter repeated four times,
// because the repetition is what let two of the four drift apart.
std::vector<CmdDispatcher::tx_command_t>
beaconsIn(const std::vector<CmdDispatcher::tx_command_t> &sent) {
    std::vector<CmdDispatcher::tx_command_t> out;
    for (const auto &c : sent)
        if (c.cmd == (blinds_syscmd_base_t) BlindsStatusCmd::SYSCMD_BEACON)
            out.push_back(c);
    return out;
}
}  // namespace

TEST_F(RealNodeFixture, AModeChangeIsAnnouncedToTheHubExactlyOnce) {
    useSession();   // node N10: commands need a session
    proto_sim_timer_set_now_us(1'000'000);
    promoteAndSettle(disp);
    drainTx(disp);

    // Evaluating the mode is what detects the edge; the announcement is sent
    // from the arming path, not from the const accessor that raises the flag.
    (void) disp.timedRxActive();
    disp.announceModeChangeIfPending();

    auto sent = drainTx(disp);
    std::vector<CmdDispatcher::tx_command_t> beacons;
    for (const auto &c : sent)
        if (c.cmd == (blinds_syscmd_base_t) BlindsStatusCmd::SYSCMD_BEACON)
            beacons.push_back(c);

    ASSERT_EQ(beacons.size(), 1u)
        << "a mode change must cost exactly one uplink, not one per arming pass";
    EXPECT_EQ(beacons[0].arg, (uint32_t) WAKE_REASON__WAKE_MODE_CHANGED)
        << "a distinct reason: reusing TIMER_CHECKIN would be a beacon claiming "
           "a check-in that never happened";
    EXPECT_EQ(CmdDispatcherTestPeer::lastReasonAnnounced(), (uint8_t) timedmode::Demotion::None)
        << "and the hub was told the state the node is actually in";

    // Nothing changed since, so nothing more is owed however often the arming
    // path runs.
    //
    // PAST THE FLOOR on purpose. Asserting this at the same instant as the
    // first announcement proved nothing: the throttle returns early whatever
    // the flag says, so the test could not tell "flag cleared" from "floor
    // suppressed" and a mutant that never cleared the flag survived it.
    proto_sim_timer_set_now_us(esp_timer_get_time()
                               + (int64_t) (timedmode::kModeAnnounceMinS + 1) * 1'000'000);
    (void) disp.timedRxActive();
    disp.announceModeChangeIfPending();
    EXPECT_TRUE(beaconsIn(drainTx(disp)).empty())
        << "the flag is per CHANGE, not per evaluation — and the floor is not "
           "what is keeping it quiet here";
}

TEST_F(RealNodeFixture, AChangeInsideTheFloorIsHeldNotDropped) {
    useSession();   // node N10: commands need a session
    proto_sim_timer_set_now_us(1'000'000);
    promoteAndSettle(disp);
    (void) disp.timedRxActive();
    disp.announceModeChangeIfPending();
    drainTx(disp);   // the first announcement, asserted by the test above
    ASSERT_EQ(CmdDispatcherTestPeer::lastReasonAnnounced(), (uint8_t) timedmode::Demotion::None);

    // A REAL second change, immediately: off the crystal is BadClockSource, a
    // live rung of the ladder. Inside kModeAnnounceMinS it must NOT go out — an
    // announcement is an uplink on a battery node, and NoPhase <-> None can
    // oscillate when the phase evidence is marginal.
    disp.setRtcSlowSrc(phase::RtcSlowSrc::InternalRc);
    (void) disp.timedRxActive();
    ASSERT_EQ(disp.demotionReasonNow(), (uint8_t) timedmode::Demotion::BadClockSource)
        << "precondition: this really is a different reason from the last one "
           "announced, or the test proves nothing";
    disp.announceModeChangeIfPending();
    EXPECT_TRUE(beaconsIn(drainTx(disp)).empty()) << "throttled inside the floor";

    // HELD, not discarded. Past the floor the pending change goes out — a
    // dropped announcement would leave the hub wrong until the node next
    // happened to change again, which for a quiet node is never.
    proto_sim_timer_set_now_us(esp_timer_get_time()
                               + (int64_t) (timedmode::kModeAnnounceMinS + 1) * 1'000'000);
    disp.announceModeChangeIfPending();

    auto late = drainTx(disp);
    ASSERT_EQ(late.size(), 1u) << "the suppressed change must still be owed";
    EXPECT_EQ(late[0].arg, (uint32_t) WAKE_REASON__WAKE_MODE_CHANGED);
    EXPECT_EQ(CmdDispatcherTestPeer::lastReasonAnnounced(),
              (uint8_t) timedmode::Demotion::BadClockSource)
        << "and it carries the reason, not merely the fact that something moved";
}

TEST_F(RealNodeFixture, TheLastStateWinsWhenTheModeFlickersInsideTheFloor) {
    useSession();   // node N10: commands need a session
    // THE DESIGN DECISION THIS PINS. The announcement carries the reason as it
    // is NOW, not the one that raised the flag. A node that flickered
    // A -> B -> A inside the floor must leave the hub believing A; recording
    // the flag-raising reason would describe a transition that no longer
    // holds, which is the "a field that quietly lies" failure this project has
    // already paid for twice (fwversion reporting 0, mode echoing the request).
    // THREE DISTINCT STATES, deliberately. An earlier version flickered away
    // and back to the SAME state, so a mutant that never updated
    // last_reason_announced_ left it at the first announcement's value and the
    // assertion still passed. Start, intermediate and final must all differ or
    // the test cannot tell "the latest state" from "any of them".
    proto_sim_timer_set_now_us(1'000'000);
    disp.setTimedRxEnabled(true);
    (void) disp.timedRxActive();          // no grid yet -> GridDisabled (1)
    disp.announceModeChangeIfPending();   // first announcement, 0xFF -> 1
    drainTx(disp);
    ASSERT_EQ(CmdDispatcherTestPeer::lastReasonAnnounced(),
              (uint8_t) timedmode::Demotion::GridDisabled)
        << "precondition: the hub has been told state 1";

    // Two further changes, BOTH inside the floor: 1 -> 0 -> 2.
    promoteAndSettle(disp);               // -> None (0), the intermediate
    (void) disp.timedRxActive();
    disp.announceModeChangeIfPending();
    disp.setRtcSlowSrc(phase::RtcSlowSrc::InternalRc);
    (void) disp.timedRxActive();          // -> BadClockSource (2), the final
    disp.announceModeChangeIfPending();
    EXPECT_TRUE(beaconsIn(drainTx(disp)).empty()) << "all of it inside the floor";
    const uint8_t settled = disp.demotionReasonNow();
    ASSERT_EQ(settled, (uint8_t) timedmode::Demotion::BadClockSource)
        << "precondition: the node ended somewhere it did not start";

    // Past the floor: if the node is back where it started, the hub must not be
    // told about the excursion at all.
    proto_sim_timer_set_now_us(esp_timer_get_time()
                               + (int64_t) (timedmode::kModeAnnounceMinS + 1) * 1'000'000);
    disp.announceModeChangeIfPending();
    drainTx(disp);

    ASSERT_EQ(disp.demotionReasonNow(), settled)
        << "precondition: the node really is back in its original state";
    // THE ASSERTION THAT MATTERS: what the hub was told, not merely that it was
    // told something. cmd.arg carries the WakeReason; the DEMOTION reason rides
    // the beacon body built later in processTxCommand, so this reads the field
    // the announcement committed to.
    EXPECT_EQ(CmdDispatcherTestPeer::lastReasonAnnounced(), settled)
        << "after a flicker that returned to its starting state, the hub must "
           "be left believing that state — not the excursion that raised the "
           "flag, which no longer holds";
}

// THE PATH NO WITNESS VISITED, and the defect it hid (found on hardware
// 2026-09-21, fixed in node 1.1.2).
//
// timedRxActive() returned early on !timed_rx_enabled_ BEFORE comparing the
// reason, so withdrawing the grid — the transition the hub most needs — could
// never raise mode_announce_pending_. The node announced at boot and then went
// silent forever, and last_reason_announced_ stayed stale across every off/on
// cycle.
//
// Why the three sibling tests above missed it, which is the part worth
// remembering: TheLastStateWins DOES exercise GridDisabled, but with timed RX
// ENABLED and no grid adopted. That reaches the comparison. Production's
// withdrawal sets timed_rx_enabled_ FALSE, which does not. Same reason, a
// different path — and all four tests were mutation-killed, which proves a
// test CAN fail, never that a path is visited.
//
// Measured before the fix: Timed Mode withdrawn on node 2, 120 s of hub log,
// not one beacon, the hub's demotion-reason sensor still republishing 5.
TEST_F(RealNodeFixture, AWithdrawnGridIsAnnouncedAlthoughTimedRxIsNowOff) {
    useSession();   // node N10: commands need a session
    proto_sim_timer_set_now_us(1'000'000);
    promoteAndSettle(disp);
    (void) disp.timedRxActive();
    disp.announceModeChangeIfPending();
    drainTx(disp);
    ASSERT_EQ(CmdDispatcherTestPeer::lastReasonAnnounced(), (uint8_t) timedmode::Demotion::None)
        << "precondition: the hub has been told the node is in Mode B";

    // PAST THE FLOOR FIRST. Withdrawing inside kModeAnnounceMinS would be
    // suppressed by the throttle, and the test could not tell "the edge was
    // never detected" (the bug) from "the floor held it" (correct behaviour) —
    // the same trap that made an earlier version of the sibling test vacuous.
    proto_sim_timer_set_now_us(esp_timer_get_time()
                               + (int64_t) (timedmode::kModeAnnounceMinS + 1) * 1'000'000);

    // The hub withdraws the grid. demotionReasonNow() reports GridDisabled for
    // exactly this, so there IS a true reason to carry.
    disp.setTimedRxEnabled(false);
    ASSERT_EQ(disp.demotionReasonNow(), (uint8_t) timedmode::Demotion::GridDisabled)
        << "precondition: the node really did leave Mode B";

    (void) disp.timedRxActive();
    disp.announceModeChangeIfPending();

    auto beacons = beaconsIn(drainTx(disp));
    ASSERT_EQ(beacons.size(), 1u)
        << "a node that left Mode B must SAY SO: without this the hub keeps "
           "believing the last reason it was told and single shot is decided "
           "on a stale belief";
    EXPECT_EQ(beacons[0].arg, (uint32_t) WAKE_REASON__WAKE_MODE_CHANGED);
    EXPECT_EQ(CmdDispatcherTestPeer::lastReasonAnnounced(),
              (uint8_t) timedmode::Demotion::GridDisabled)
        << "and it carries GridDisabled, not the None it used to be in";
}

// ACheckInBeaconSatisfiesAPendingModeAnnouncement STOOD HERE and is DELETED
// with the implementation it pinned (2026-09-21).
//
// It asserted that clearing the pending announcement in setStatus() — at
// enqueue — stops a second uplink. Hardware said otherwise: fw 1.1.3 still
// spent 2 MODE_CHANGED + 2 TIMER_CHECKIN across two Mode C wakes, because the
// announcement fires BEFORE the wake beacon is ever queued (the LoRa task at
// priority 6 preempts app_main at priority 1, so the arming pass runs well
// ahead of main.cpp:790). The clearing sat permanently on the losing side of
// that race and fixed nothing.
//
// The test passed only because it queued the beacon first and announced second
// — an order the fix handled and the node never takes. It was written after the
// fix, around the path the fix handled, which is how it certified a change that
// does nothing.
//
// An implementation must fix something or go; a witness for a deleted
// implementation goes with it. The replacement below models the wake in the
// order the node actually performs it, and the real defect turned out to be
// state loss, not ordering: see s_last_reason_announced in CmdDispatcher.cpp.

// THE WAKE, MODELLED AS THE NODE ACTUALLY ORDERS IT.
//
// This test exists because the bench blessed a fix that measurement proved does
// nothing. ACheckInBeaconSatisfiesAPendingModeAnnouncement queues the beacon
// FIRST and then announces — an order the fix handles, and one the node never
// takes. On hardware the order is the opposite, and it is structural:
//
//   main.cpp:762  createApplicationTasks()  spawns the LoRa task at priority 6
//   main.cpp:790  sendWakeBeacon(...)       runs in app_main at priority 1
//
// so the tasks preempt app_main and the arming pass calls
// announceModeChangeIfPending() before the wake beacon is ever queued. Measured
// fw 1.1.3, 2026-09-21: 2 MODE_CHANGED + 2 TIMER_CHECKIN across two Mode C
// wakes — the 1.1.2 behaviour, unchanged by the fix.
//
// WHAT A WAKE KEEPS. RTC_DATA_ATTR survives deep sleep and is lost only at
// power-on; plain members are reset by every wake. The host shim models this
// deliberately (shims_node/esp_attr.h): statics persist for the life of the
// process and a cold boot resets them explicitly. A fresh dispatcher therefore
// models a wake for everything that is NOT RTC-backed — which is the whole
// defect, since last_reason_announced_ and last_mode_announce_us_ are plain
// members, so every wake looks like a first-ever announcement.
//
// Same bug the codebase already fixed once: s_lastBatteryVoltage was a plain
// member, every wake reset it, and every beacon reported v=0.00 for a healthy
// battery.
TEST_F(RealNodeFixture, AWakeWithAnUnchangedReasonSpendsOneUplinkNotTwo) {
    proto_sim_timer_set_now_us(1'000'000);

    // --- BEFORE THE SLEEP: the hub is told the current reason ---
    // SetUp() reset the announce state, so this is a cold boot: the first
    // evaluation is genuinely an edge and the announcement is owed.
    (void) disp.timedRxActive();
    disp.announceModeChangeIfPending();
    const uint8_t told = CmdDispatcherTestPeer::lastReasonAnnounced();
    drainTx(disp);
    ASSERT_NE(told, (uint8_t) 0xFF)
        << "precondition: the hub has been told a reason before the sleep";

    // --- THE WAKE ---
    //
    // simulateWakeForTest() clears exactly what plain RAM loses and keeps
    // exactly what RTC_DATA_ATTR retains. That split IS the property under
    // test, which is why this is an explicit call and not a second dispatcher:
    // building another object tests C++ lifetime, not the node, and that is how
    // a fix which does nothing on hardware passed this suite twice.
    //
    // Note what is deliberately NOT called here: resetModeAnnounceState(). That
    // is a power-on. Calling it would make this test model a cold boot, it
    // would pass for the wrong reason, and the bench would be lying again.
    disp.simulateWakeForTest();

    // Well past the announce floor, so the throttle cannot be what keeps the
    // second beacon away — only the surviving reason can.
    proto_sim_timer_set_now_us(esp_timer_get_time()
                               + (int64_t) (timedmode::kModeAnnounceMinS + 1) * 1'000'000);

    // The arming pass runs FIRST, exactly as the node orders it:
    //   main.cpp:762  createApplicationTasks()  spawns the LoRa task at prio 6
    //   main.cpp:790  sendWakeBeacon(...)       runs in app_main at prio 1
    // so the tasks preempt app_main and the announcement is evaluated before
    // the wake beacon is ever queued.
    (void) disp.timedRxActive();
    disp.announceModeChangeIfPending();

    // ...and only then the wake beacon the node always sends.
    disp.setStatus(BlindsStatusCmd::SYSCMD_BEACON,
                   (uint32_t) WAKE_REASON__WAKE_TIMER_CHECKIN);

    auto sent = beaconsIn(drainTx(disp));
    ASSERT_EQ(sent.size(), 1u)
        << "a wake whose reason has NOT changed must spend ONE uplink: the "
           "check-in beacon already carries the PhaseReport, the demotion "
           "reason and beacon.mode. Two means the announcement fired as well, "
           "which is what hardware measured on fw 1.1.2 AND again on 1.1.3.";
    EXPECT_EQ(sent[0].arg, (uint32_t) WAKE_REASON__WAKE_TIMER_CHECKIN)
        << "and the one uplink is the check-in, not a separate announcement";
    EXPECT_EQ(CmdDispatcherTestPeer::lastReasonAnnounced(), told)
        << "the wake kept what RTC_DATA_ATTR retains — if this is 0xFF the "
           "state did not survive and the whole defect is back";
}

TEST_F(RealNodeFixture, ANodeWithAStaleAnchorAsksTheHubForItsGrid) {
    disp.setTimedRxEnabled(true);
    proto_sim_timer_set_now_us(1'000'000);
    // LOGIN before GridSync, as production always orders them (a session
    // must exist before the hub can send an ENCRYPTED GridSync, and a
    // GridSync now has to BE encrypted once a session exists) — a fresh,
    // authenticated LOGIN demotes any held grid (hub-reboot heuristic,
    // mac-separation-implementation-plan.md's GridDemote hardening), so
    // doing it the other way around here would demote the grid this test
    // means to establish.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()), 900'000);
    drainTx(disp);
    auto g = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/2);
    disp.onReceiveNew(g.data(), static_cast<int>(g.size()), 1'000'000);
    ASSERT_TRUE(disp.gridState().active);

    disp.maybeRequestGridSync();
    EXPECT_TRUE(gridSyncRequests(disp).empty()) << "a fresh anchor needs nothing";

    // build_grid_sync publishes resyncMaxS = 350.
    proto_sim_timer_set_now_us(esp_timer_get_time() + 351LL * 1'000'000);
    disp.maybeRequestGridSync();
    const auto asked = gridSyncRequests(disp);
    ASSERT_EQ(asked.size(), 1u) << "an anchor nothing corrected for resyncMaxS";
    EXPECT_EQ(asked[0].arg, (uint32_t) timedmode::SyncRequestReason::AnchorStale);

    disp.maybeRequestGridSync();
    EXPECT_TRUE(gridSyncRequests(disp).empty()) << "one request per resyncMaxS";
    EXPECT_EQ(disp.gridSyncRequests(), 1u);
}

TEST_F(RealNodeFixture, WithoutASessionTheNodeDoesNotAskForItsGrid) {
    // Since node 7820192 a node without a session cannot even hold a grid (a
    // plaintext GridSync is refused), so the property becomes: whatever
    // plaintext grid it is offered, a sessionless node never sends a
    // GridSyncRequest -- a plaintext request is one anybody could send, and it
    // spends a hub burst.
    disp.setTimedRxEnabled(true);
    proto_sim_timer_set_now_us(1'000'000);
    auto g = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/720);
    disp.onReceiveNew(g.data(), static_cast<int>(g.size()), 1'000'000);
    ASSERT_FALSE(disp.gridState().active) << "a plaintext GridSync is refused before a session";
    drainTx(disp);

    proto_sim_timer_set_now_us(esp_timer_get_time() + 351LL * 1'000'000);
    disp.maybeRequestGridSync();
    EXPECT_TRUE(gridSyncRequests(disp).empty())
        << "a plaintext request is one anybody could send, and it spends a hub burst";
}

TEST_F(RealNodeFixture, SamplesRefusedAsTooFarOffMakeTheNodeAsk) {
    disp.setTimedRxEnabled(true);
    proto_sim_timer_set_now_us(1'000'000);
    // LOGIN before GridSync — see ANodeWithAStaleAnchorAsksTheHubForItsGrid's
    // comment: a fresh LOGIN now demotes any held grid, so it must come
    // first here too, or it would demote the grid this test needs to keep.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()), 900'000);
    drainTx(disp);
    auto g = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/2);
    disp.onReceiveNew(g.data(), static_cast<int>(g.size()), 1'000'000);
    ASSERT_TRUE(disp.gridState().active);

    // More than half a pitch off: the re-centre cannot use them.
    const int64_t far = (int64_t) timedgrid::kSlotPitchUs / 2 + 5'000;
    for (uint32_t i = 0; i < timedmode::kRefusedSamplesForSyncRequest; ++i) {
        auto f = encrypted_sysop(disp, 3 + i, CLIENT_OPERATION__CMD_STATUS);
        disp.onReceiveNew(f.data(), static_cast<int>(f.size()),
                          rxOnMark(disp, f.size(),
                                   2'000'000 + (int64_t) i * (int64_t) timedgrid::kRoundUs, far));
    }
    ASSERT_EQ(disp.phaseStats().n, 0u) << "precondition: both refused";

    disp.maybeRequestGridSync();
    const auto asked = gridSyncRequests(disp);
    ASSERT_EQ(asked.size(), 1u) << "the anchor is fresh, but its samples say it is lost";
    EXPECT_EQ(asked[0].arg, (uint32_t) timedmode::SyncRequestReason::SamplesRefused);
}

TEST_F(RealNodeFixture, ABaselineOneSampleShortStaysInModeA) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    // The node's own threshold: phaseTrustworthy wants kPromotionPhaseSamples.
    bringNodeToTheEdgeOfPromotion(disp, /*samples=*/timedmode::kPromotionPhaseSamples - 1);
    EXPECT_FALSE(disp.timedRxActive());
    EXPECT_EQ(disp.demotionReasonNow(), (uint8_t) timedmode::Demotion::NoPhase);
}

TEST_F(RealNodeFixture, TheHubsInSlotCountNoLongerDecidesTheNodesMode) {
    useSession();   // node N10: commands need a session
    bringNodeToTheEdgeOfPromotion(disp);
    ASSERT_TRUE(disp.timedRxActive());

    // A hub reporting zero in-slot uplinks is still carried as a diagnostic,
    // but it does not take the node's decision away.
    auto zero = pack_timesync_op(2003, 1787000000ULL, 0, 0, /*in_slot_uplinks=*/0);
    disp.onReceiveNew(zero.data(), static_cast<int>(zero.size()));
    EXPECT_EQ(disp.hubInSlotUplinks(), 0u);
    EXPECT_TRUE(disp.timedRxActive());
}

TEST_F(RealNodeFixture, ThePhaseReportCarriesTheNodesOwnDecision) {
    useSession();   // node N10: commands need a session
    // The hub follows this, so it must say what the node actually does.
    {
        PhaseReport pr = PHASE_REPORT__INIT;
        disp.setTimedRxEnabled(true);
        disp.fillPhaseReport(pr);
        EXPECT_FALSE(pr.timedrxactive) << "no grid yet";
        EXPECT_NE(pr.demotionreason, (uint32_t) timedmode::Demotion::None)
            << "and a reason saying why";
    }
    bringNodeToTheEdgeOfPromotion(disp);
    PhaseReport pr = PHASE_REPORT__INIT;
    disp.fillPhaseReport(pr);
    EXPECT_TRUE(pr.timedrxactive) << "promoted: the report must say so";
    EXPECT_EQ(pr.demotionreason, (uint32_t) timedmode::Demotion::None);
}

// ---------------------------------------------------------------------------
// U-3: the hub saying "nothing further for you" ends the Class A sequence
//
// noteClassASleepOk() had zero production callers, and §11a recorded that
// wiring one "would break the invariant that `active` means a window is still
// to open". It does not — the invariant says what to do: sleep_ok is the SECOND
// way for nextAction() to return Sleep, so it needs the same clearing rule the
// first one already had.
// ---------------------------------------------------------------------------

TEST_F(RealNodeFixture, SleepOkEndsTheSequenceRatherThanJustSilencingIt) {
    sys.setAutoMode(true);
    disp.noteUplinkSent(/*t_txdone_us=*/5'000'000, /*uplink_len=*/60);
    ASSERT_TRUE(disp.classAActive());
    ASSERT_EQ(disp.classAAction(), classa::WakeAction::OpenRx1);
    ASSERT_NE(disp.classAArmInstantUs(), 0);

    // The hub has nothing queued for this node.
    disp.noteClassASleepOk(true);

    EXPECT_EQ(disp.classAAction(), classa::WakeAction::Sleep);
    EXPECT_FALSE(disp.classAActive())
        << "'active' means a window is still to open, and there is none — left "
           "active, the node holds the shared one-shot for a sequence with "
           "nothing left in it and armNextRxWindow keeps taking the Class A "
           "branch to fall through on a delay of zero";
    EXPECT_EQ(disp.classAArmInstantUs(), 0)
        << "and nothing to schedule, which the caller must not read as 'now'";
}

TEST_F(RealNodeFixture, SleepOkArrivingAfterRx1SkipsRx2) {
    // The case it is actually for. RX2 exists because the hub's reply may miss
    // RX1; once the hub says its queue is empty there is nothing for RX2 to
    // catch, and opening it costs a wake for a window the hub will not
    // transmit in.
    sys.setAutoMode(true);
    disp.noteUplinkSent(/*t_txdone_us=*/5'000'000, /*uplink_len=*/60);
    disp.noteClassAWindowResult(/*had_data=*/false);   // RX1 closed empty
    ASSERT_EQ(disp.classAAction(), classa::WakeAction::OpenRx2);

    disp.noteClassASleepOk(true);
    EXPECT_EQ(disp.classAAction(), classa::WakeAction::Sleep);
    EXPECT_FALSE(disp.classAActive());
}

TEST_F(RealNodeFixture, ASleepOkDoesNotLeakIntoTheNextUplinksWindows) {
    // The sharp edge if the flag were sticky: one round's "nothing further"
    // would suppress the NEXT round's RX1, and the node would sleep through a
    // reply it had just asked for. noteUplinkSent assigns a fresh WakeState per
    // uplink, which is what makes wiring this safe at all.
    sys.setAutoMode(true);
    disp.noteUplinkSent(5'000'000, 60);
    disp.noteClassASleepOk(true);
    ASSERT_FALSE(disp.classAActive());

    disp.noteUplinkSent(9'000'000, 60);
    EXPECT_TRUE(disp.classAActive());
    EXPECT_EQ(disp.classAAction(), classa::WakeAction::OpenRx1)
        << "a new uplink is a new sequence: last round's sleepOk says nothing "
           "about this one";
}

TEST_F(RealNodeFixture, ATimeSyncCarryingSleepOkIsWhatEndsTheSequence) {
    useSession();   // node N10: commands need a session
    // Through the real handler, so the wiring itself is under test rather than
    // the method it calls. This is the U-3 gap: the field was decoded and acted
    // on for auto-sleep, and the Class A sequence was never told.
    sys.setAutoMode(true);
    disp.noteUplinkSent(5'000'000, 60);
    ASSERT_TRUE(disp.classAActive());

    // SMALL MSGIDS DELIBERATELY. My first draft used 3100 and the handler was
    // never reached: SessionManager::kFcntWindow bounds a forward jump to
    // 1024, because msgid increments by one per frame and a huge jump is a
    // corrupt frame that would wedge the link until the next login. The
    // assertion below is what caught it — without it the test would have
    // "passed" the sleepOk-unset case for the wrong reason.
    auto ts = pack_timesync_op(/*msgid=*/31, /*epoch=*/1787000000ULL,
                               /*utcoffset=*/0);
    disp.onReceiveNew(ts.data(), static_cast<int>(ts.size()));
    ASSERT_TRUE(CmdDispatcher::isClockValid())
        << "precondition: the handler ran at all";
    EXPECT_TRUE(disp.classAActive())
        << "sleepOk unset must mean KEEP WAITING — proto3 sends zero for a hub "
           "that predates the field, and the safe default is the one that costs "
           "power, never the one that drops a reply";

    auto ts_ok = pack_timesync_op(/*msgid=*/3101, /*epoch=*/1787000000ULL,
                                  /*utcoffset=*/0);
    {
        // Rebuild with sleepOk set. The builder does not take it, so this is
        // the one place the frame is assembled by hand.
        DlMsg op;
        DlHdr hdr;
        hdr.destaddress   = kNodeAddr;
        hdr.destsubnet    = kSubnet;
        hdr.senderaddress = kHubAddr;
        hdr.fcnt         = 33;
        op.header         = &hdr;
        TimeSync ts2  = TIME_SYNC__INIT;
        ts2.epoch     = 1787000000ULL;
        ts2.utcoffset = 0;
        ts2.sleepok   = true;
        op.cmd_case   = DL_TIMESYNC;
        op.timesync   = &ts2;
        ts_ok = pack_op(op);
    }
    disp.onReceiveNew(ts_ok.data(), static_cast<int>(ts_ok.size()));

    EXPECT_FALSE(disp.classAActive())
        << "the hub said its queue is empty, so there is nothing for RX1 or "
           "RX2 to catch";
}

TEST_F(RealNodeFixture, ALateMarkAfterTheDeadlineDoesNotArmANewTest) {
    // MEASURED 2026-09-13. The node ends its test at its own deadline; the hub
    // keeps sending marks until duration_s + 5 s. A mark landing in that gap
    // found no test running and, with nothing to tell it from a START, armed a
    // brand-new one — the bench saw a second report, `seq 278..278, elapsed
    // 2 s`, straight after a genuine Mode A run.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));

    auto start = encrypted_mode_test(disp, MODE_TEST__MODE__MODE_A, /*msgid=*/2);
    disp.onReceiveNew(start.data(), static_cast<int>(start.size()));
    ASSERT_TRUE(disp.modeTestActive()) << "a seq-0 START must arm";

    auto off = encrypted_mode_test_off(disp, /*msgid=*/3);
    disp.onReceiveNew(off.data(), static_cast<int>(off.size()));
    ASSERT_FALSE(disp.modeTestActive()) << "and the test must be over before the late mark";

    // The late mark: identical in every field to a START except its seq.
    auto late = encrypted_mode_test(disp, MODE_TEST__MODE__MODE_A, /*msgid=*/4,
                                    /*grid_period_ms=*/1093, /*seq=*/278);
    disp.onReceiveNew(late.data(), static_cast<int>(late.size()));
    EXPECT_FALSE(disp.modeTestActive())
        << "a mark (seq 278) arriving after the test ended must not start a new "
           "one. It re-arms the power profile and timed-RX state of a node whose "
           "run has already been reported";

    // And the guard must not have eaten the legitimate case.
    auto restart = encrypted_mode_test(disp, MODE_TEST__MODE__MODE_A, /*msgid=*/5);
    disp.onReceiveNew(restart.data(), static_cast<int>(restart.size()));
    EXPECT_TRUE(disp.modeTestActive())
        << "a fresh seq-0 START after that must still arm";
}

TEST_F(RealNodeFixture, ANodeThatMissedTheStartJoinsOnAnEarlyMark) {
    // Measured 2026-09-14 on node 2: the 17-copy START burst was not heard, and
    // every mark after it was ignored ("seq 4 with no test running") — a 900 s
    // Mode B run with no report at all. A mark carries the whole request.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));

    auto too_late = encrypted_mode_test(disp, MODE_TEST__MODE__MODE_A, /*msgid=*/2,
                                        /*grid_period_ms=*/1093,
                                        /*seq=*/modetest::kLateStartMaxSeq + 1);
    disp.onReceiveNew(too_late.data(), static_cast<int>(too_late.size()));
    EXPECT_FALSE(disp.modeTestActive()) << "past the join window a mark is still only a mark";

    auto early = encrypted_mode_test(disp, MODE_TEST__MODE__MODE_A, /*msgid=*/3,
                                     /*grid_period_ms=*/1093, /*seq=*/4);
    disp.onReceiveNew(early.data(), static_cast<int>(early.size()));
    ASSERT_TRUE(disp.modeTestActive()) << "mark 4 of a run the node never saw start";

    auto off = encrypted_mode_test_off(disp, /*msgid=*/4);
    disp.onReceiveNew(off.data(), static_cast<int>(off.size()));
    EXPECT_FALSE(disp.modeTestActive()) << "and the hub's STOP still ends it";
}

TEST_F(RealNodeFixture, AModeTestRunMeasuresTheNodesClockRateFromItsMarks) {
    // Mode B's goal is a clock rate within the crystal's rating, measured under
    // the production power profile. Before this, nothing fed a rate estimate
    // during a ModeTest — drift_fit_ is DriftTest's alone — so every ModeTest
    // report carried ppmEstimate = 0 and the goal could not be read off a run.
    //
    // Synthetic marks at a known +50 ppm: the node clock runs slow, so each
    // mark k arrives at k * period * (1 + 50e-6) on it. Marks 3 and 7 are
    // never heard, which is the ordinary case at a ~6 % catch rate and what the
    // nearest-index rule exists for.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));

    constexpr uint32_t kPeriodMs = 1093;
    auto start = encrypted_mode_test(disp, MODE_TEST__MODE__MODE_A, /*msgid=*/2, kPeriodMs);
    disp.onReceiveNew(start.data(), static_cast<int>(start.size()));
    ASSERT_TRUE(disp.modeTestActive());

    constexpr double  kPpm  = 50.0;
    constexpr int64_t kBase = 5'000'000'000LL;   // absolute node clock, large on purpose
    uint32_t msgid = 3, heard = 0;
    for (uint32_t k = 0; k <= 200; ++k) {
        if (k == 3 || k == 7) continue;
        auto mark = encrypted_mode_test(disp, MODE_TEST__MODE__MODE_A, msgid++, kPeriodMs,
                                        /*seq=*/k + 1);
        // The mark's T0 is on the rate; its RxDone is one air time later. The
        // node subtracts the air time of the frame it actually received, and
        // that length is not constant here: msgid and seq each gain a varint
        // byte at 128. Generating RxDone without it put a step into the
        // recovered T0 mid-run, and the fit read 36 ppm for 50 as soon as the
        // header grew by the onMark field.
        const int64_t rx = kBase +
            (int64_t) ((double) k * kPeriodMs * 1000.0 * (1.0 + kPpm * 1e-6)) +
            (int64_t) loratiming::t0ToRxDoneUs((uint32_t) mark.size());
        disp.onReceiveNew(mark.data(), static_cast<int>(mark.size()), rx);
        ++heard;
    }

    EXPECT_EQ(disp.modeTestPpmSamplesForTest(), heard)
        << "one sample per heard mark";
    EXPECT_NEAR(disp.modeTestPpmForTest(), (int32_t) kPpm, 1)
        << "the run's marks must recover the clock rate they were generated at";
}

// ---------------------------------------------------------------------------
// MAC-0 clock discipline: learning the rate from beacons
//
// MEASURED 2026-09-13: under the production power profile node 2 counts +60 ppm
// against the hub. Arrivals below are generated from a TRUTH grid - the adopted
// grid with rate_ppb = 60 000 - and the node has to discover that rate itself.
// ---------------------------------------------------------------------------

namespace {
int64_t rx_for_truth(const gridstate::State &truth, uint32_t round, uint32_t len) {
    return gridstate::beaconT0ForRound(truth, round) + (int64_t) loratiming::t0ToRxDoneUs(len);
}
}  // namespace

TEST_F(RealNodeFixture, ANodeLearnsItsClockRateFromBeaconsAndComesBackInsideTheGuard) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/100);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_EQ(disp.clockRatePpbForTest(), 0);

    gridstate::State truth = disp.gridState();
    truth.rate_ppb = 60000;
    const uint32_t bslot = truth.params.beacon_slot;
    uint32_t msgid = 1;

    // Beacon 1 (round 233): about 21 ms out - beyond the guard, inside half a pitch.
    {
        const int64_t predicted = gridstate::beaconT0ForRound(disp.gridState(), 233);
        const int64_t true_t0   = gridstate::beaconT0ForRound(truth, 233);
        ASSERT_GT(true_t0 - predicted, (int64_t) timedgrid::kGuardUs)
            << "precondition: the first beacon must be outside the guard, as on the bench";
        auto b = build_grid_beacon(233, bslot, msgid++);
        disp.onReceiveNew(b.data(), static_cast<int>(b.size()),
                          rx_for_truth(truth, 233, (uint32_t) b.size()));
        EXPECT_EQ(gridstate::beaconT0ForRound(disp.gridState(), 233), true_t0)
            << "a beacon inside half a pitch must re-anchor, even outside the guard";
    }
    // Beacon 2 (round 466): the residual over 349.5 s reveals the rate.
    {
        auto b = build_grid_beacon(466, bslot, msgid++);
        disp.onReceiveNew(b.data(), static_cast<int>(b.size()),
                          rx_for_truth(truth, 466, (uint32_t) b.size()));
        EXPECT_NEAR(disp.clockRatePpbForTest(), 60000, 200)
            << "two beacons 233 rounds apart must reveal +60 ppm";
        EXPECT_EQ(disp.gridState().rate_ppb, disp.clockRatePpbForTest());
        EXPECT_EQ(disp.phaseStats().outside_guard, 0u)
            << "no sample from before the update may latch outside_guard";
    }
    // Beacon 3 (round 699): the learned rate now predicts it.
    {
        const int64_t predicted = gridstate::beaconT0ForRound(disp.gridState(), 699);
        const int64_t true_t0   = gridstate::beaconT0ForRound(truth, 699);
        EXPECT_LE(std::llabs(true_t0 - predicted), (int64_t) timedgrid::kGuardUs)
            << "after learning, the next beacon must land inside the guard";
        EXPECT_LE(std::llabs(true_t0 - predicted), 500)
            << "and not merely inside it: the rate is exact, so the residual is rounding";
        auto b = build_grid_beacon(699, bslot, msgid++);
        disp.onReceiveNew(b.data(), static_cast<int>(b.size()),
                          rx_for_truth(truth, 699, (uint32_t) b.size()));
        EXPECT_GE(disp.phaseStats().n, 1u)
            << "a beacon inside the guard is a promotion sample again";
        EXPECT_EQ(disp.phaseStats().outside_guard, 0u);
    }
}

TEST_F(RealNodeFixture, LearningTheClockRateDoesNotThrowANodeOutOfModeB) {
    useSession();   // node N10: commands need a session
    // Measured 2026-09-14 on node 2 (fw 1.0.72): in Mode B with 420 in-guard
    // samples, a beacon learned the rate (+9957 ppb), the reset left n = 1, and
    // "Grid arming off" followed at once. It would repeat at every beacon.
    bringNodeToTheEdgeOfPromotion(disp);
    ASSERT_TRUE(disp.timedRxActive()) << "precondition: promoted";

    gridstate::State truth = disp.gridState();
    truth.rate_ppb = 20000;   // +20 ppm: learnable, and a real update
    const uint32_t bslot = truth.params.beacon_slot;
    for (uint32_t i = 1; i <= 2; ++i) {
        auto b = build_grid_beacon(233 * i, bslot, i);
        disp.onReceiveNew(b.data(), static_cast<int>(b.size()),
                          rx_for_truth(truth, 233 * i, (uint32_t) b.size()));
    }
    ASSERT_NE(disp.clockRatePpbForTest(), 0) << "precondition: the rate was learned";
    EXPECT_GE(disp.phaseStats().n, timedmode::kPromotionPhaseSamples)
        << "the samples are restated against the new rate, not thrown away";

    EXPECT_TRUE(disp.timedRxActive())
        << "a better rate is not evidence the window stopped working (reason "
        << (int) disp.demotionReasonNow() << ")";
}

TEST_F(RealNodeFixture, ALearnedRateSurvivesAGridWithdrawalAndReadoption) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    auto gs = build_grid_sync(true, 4, 100);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    // Precondition. Without it a GridSync dropped by the replay window leaves no
    // grid, every beacon is ignored, and the test fails far from its cause.
    ASSERT_TRUE(disp.gridState().active);
    gridstate::State truth = disp.gridState();
    truth.rate_ppb = 60000;
    const uint32_t bslot = truth.params.beacon_slot;
    for (uint32_t i = 1; i <= 2; ++i) {
        auto b = build_grid_beacon(233 * i, bslot, i);
        disp.onReceiveNew(b.data(), static_cast<int>(b.size()),
                          rx_for_truth(truth, 233 * i, (uint32_t) b.size()));
    }
    ASSERT_NEAR(disp.clockRatePpbForTest(), 60000, 200);

    // Withdraw the grid (grid_.clear() runs), then adopt a new one.
    auto off = build_grid_sync(false, 4, 101);
    disp.onReceiveNew(off.data(), static_cast<int>(off.size()));
    ASSERT_FALSE(disp.gridState().active);
    auto again = build_grid_sync(true, 9, 102);
    disp.onReceiveNew(again.data(), static_cast<int>(again.size()));
    ASSERT_TRUE(disp.gridState().active);

    EXPECT_NEAR(disp.clockRatePpbForTest(), 60000, 200)
        << "the rate describes this node clock, not the grid: a withdrawal must not erase it";
    EXPECT_EQ(disp.gridState().rate_ppb, disp.clockRatePpbForTest())
        << "and a new grid must predict with it from the first mark";
}

// ---------------------------------------------------------------------------
// The rate span starts at an exact anchor. Measured 2026-09-15 on node 2
// (fw 1.0.76): the span started only at the first beacon, so the rate arrived at
// the second — 12 min after the grid — and phase drifted +10 ppm to 5.3 ms.
// ---------------------------------------------------------------------------

namespace {
constexpr uint32_t kRefSlot   = 4;
constexpr int64_t  kRefAnchor = 90'000'000;

// A GridSync stamped as leaving on slot kRefSlot's mark of round 0, delivered at
// kRefAnchor + that offset + `err_us`.
void deliverStampedGridSync(CmdDispatcherTestPeer &disp, uint32_t msgid, int64_t err_us) {
    DlHdr hdr;
    hdr.destaddress = kNodeAddr; hdr.destsubnet = kSubnet; hdr.senderaddress = 1;
    hdr.fcnt = msgid; hdr.burstcount = 17; hdr.onmark = true;
    hdr.firestamped = true; hdr.fireround = 0;
    hdr.fireoffsetus = (uint32_t) (kRefSlot * timedgrid::kSlotPitchUs);
    GridSync g = GRID_SYNC__INIT;
    g.enable = true; g.slotindex = kRefSlot; g.slotcount = timedgrid::kSlotCount;
    g.roundus = timedgrid::kRoundUs; g.pitchus = timedgrid::kSlotPitchUs;
    g.txround = 0; g.txslot = kRefSlot;
    g.beaconslotindex = timedgrid::kSlotCount - 1; g.beaconeveryrounds = 233;
    g.symtimeout = timedgrid::kSymbolTimeoutSymbols; g.resyncmaxs = 350; g.uloffsetus = 60000;
    DlMsg op;
    op.header = &hdr; op.cmd_case = DL_GRIDSYNC; op.gridsync = &g;
    std::vector<uint8_t> bytes = pack_op(op);
    const int64_t rx = kRefAnchor + (int64_t) kRefSlot * timedgrid::kSlotPitchUs + err_us
                     + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) bytes.size());
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()), rx);
}

gridstate::State truthAt(const CmdDispatcherTestPeer &disp, int32_t rate_ppb) {
    gridstate::State t = disp.gridState();
    t.anchor_us = kRefAnchor;
    t.rate_ppb  = rate_ppb;
    return t;
}
}  // namespace

TEST_F(RealNodeFixture, AGridSyncAndItsSamplesLogHowFarNodeTimeIsFromTheCrystal) {
    useSession();   // node N10: commands need a session
    nodeclock::aheadForTest() = 1234;
    nodeclock::sinceWakeForTest() = 5000;
    testing::internal::CaptureStderr();
    deliverStampedGridSync(disp, 765, /*err_us=*/0);
    const std::string adopted = testing::internal::GetCapturedStderr();

    nodeclock::aheadForTest() = -2900;
    auto f = pack_stamped_sysop(/*msgid=*/766, /*round=*/20, /*offset=*/463'000);
    testing::internal::CaptureStderr();
    deliverStamped(disp, f, 20, 463'000, /*err_us=*/0);
    const std::string sample = testing::internal::GetCapturedStderr();
    nodeclock::aheadForTest() = 0;
    nodeclock::sinceWakeForTest() = INT64_MAX;

    EXPECT_NE(adopted.find("GridSync clock: node +1234 us ahead of the crystal, woke 5000 us ago"),
              std::string::npos) << adopted;
    const std::string where = "stamp round 0 + " +
        std::to_string(kRefSlot * timedgrid::kSlotPitchUs) + " us, burst 0";
    EXPECT_NE(adopted.find(where), std::string::npos) << adopted;
    EXPECT_NE(sample.find("phase sample clock: node -2900 us ahead of the crystal, woke 5000 us ago"),
              std::string::npos) << sample;
}

TEST_F(RealNodeFixture, AStampedGridSyncStartsTheRateSpanSoTheFirstBeaconLearnsTheRate) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    deliverStampedGridSync(disp, 760, /*err_us=*/0);
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_EQ(disp.gridState().anchor_us, kRefAnchor);
    ASSERT_EQ(disp.clockRatePpbForTest(), 0);

    const gridstate::State truth = truthAt(disp, 60000);
    auto b = build_grid_beacon(233, truth.params.beacon_slot, 1);
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()),
                      rx_for_truth(truth, 233, (uint32_t) b.size()));
    EXPECT_NEAR(disp.clockRatePpbForTest(), 60000, 200)
        << "the first beacon after a stamped GridSync must already reveal the rate";
}

TEST_F(RealNodeFixture, AGridSyncOnAnUnsettledClockDoesNotStartTheRateSpan) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    // Its anchor carries the boot-minute error: counted as drift it would teach
    // the node -23 ppm from nothing.
    nodeclock::setSettledForTest(false);
    deliverStampedGridSync(disp, 770, /*err_us=*/8000);
    nodeclock::setSettledForTest(true);
    ASSERT_TRUE(disp.gridState().active);

    const gridstate::State truth = truthAt(disp, 0);
    auto b = build_grid_beacon(233, truth.params.beacon_slot, 1);
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()),
                      rx_for_truth(truth, 233, (uint32_t) b.size()));
    EXPECT_EQ(disp.clockRatePpbForTest(), 0)
        << "an 8 ms boot-minute offset is not a clock rate";
}

TEST_F(RealNodeFixture, TheBootMinuteReSolveStartsTheRateSpan) {
    useSession();   // node N10: commands need a session
    nodeclock::setSettledForTest(false);
    deliverStampedGridSync(disp, 780, /*err_us=*/8000);
    nodeclock::setSettledForTest(true);
    ASSERT_TRUE(disp.gridState().active);

    const gridstate::State truth = truthAt(disp, 60000);
    // The first stamped frame on the settled clock re-solves the anchor.
    auto f = pack_stamped_sysop(781, /*round=*/12, /*offset=*/300'000);
    const int64_t rx = gridstate::t0ForHubInstantUs(truth, 12, 300'000)
                     + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) f.size());
    disp.onReceiveNew(f.data(), static_cast<int>(f.size()), rx);

    auto b = build_grid_beacon(233, truth.params.beacon_slot, 1);
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()),
                      rx_for_truth(truth, 233, (uint32_t) b.size()));
    EXPECT_NEAR(disp.clockRatePpbForTest(), 60000, 300)
        << "the re-solved anchor is exact, so the first beacon learns the rate";
}

TEST_F(RealNodeFixture, ABeaconBeyondHalfASlotPitchChangesNothing) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    auto gs = build_grid_sync(true, 4, 100);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    // Precondition, and the reason it is here: with msgid 2200 this test used to
    // PASS WITHOUT A GRID. The replay window dropped the GridSync, the beacon
    // handler returned on !grid_.active, and "anchor unchanged, rate 0" held
    // trivially.
    ASSERT_TRUE(disp.gridState().active);
    const gridstate::State before = disp.gridState();
    const int64_t half = (int64_t) before.params.pitch_us / 2;

    auto b = build_grid_beacon(233, before.params.beacon_slot, 1);
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()),
                      rx_for_beacon(before, 233, half + 600, (uint32_t) b.size()));

    EXPECT_EQ(disp.gridState().anchor_us, before.anchor_us)
        << "beyond half a pitch the frame is nearer a neighbouring slot than our mark";
    EXPECT_EQ(disp.clockRatePpbForTest(), 0);
}

// ---------------------------------------------------------------------------
// Residual rate: what the node's CORRECTED prediction still drifts at
//
// Mode B's pass line (|residual| < 20 ppm) is judged on this, not on the raw
// node-vs-hub rate. Marks here come from a TRUTH grid: a node whose clock agrees
// with the hub must show a flat residual, a node 60 ppm off (and not yet
// corrected) must show +60. Learning a rate makes the prediction exact - that is
// the learning tests' job; this one pins that the residual measures the
// PREDICTION error and nothing else.
// ---------------------------------------------------------------------------

namespace {
void armModeBWithGrid(CmdDispatcherTestPeer &disp) {
    disp.setRtcSlowSrc(phase::RtcSlowSrc::Crystal);   // Mode B needs the crystal
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/2);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    auto start = encrypted_mode_test(disp, MODE_TEST__MODE__MODE_B, /*msgid=*/3,
                                     /*grid_period_ms=*/1500, /*seq=*/0);
    disp.onReceiveNew(start.data(), static_cast<int>(start.size()));
}

void feedModeBMarks(CmdDispatcherTestPeer &disp, const gridstate::State &truth) {
    uint32_t msgid = 4;
    for (uint32_t r = 10; r < 70; ++r) {
        auto mark = encrypted_mode_test(disp, MODE_TEST__MODE__MODE_B, msgid++, 1500,
                                        /*seq=*/r);
        const int64_t rx = gridstate::t0ForRound(truth, r)
                         + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) mark.size());
        disp.onReceiveNew(mark.data(), static_cast<int>(mark.size()), rx);
        // The receive task decides on every pass. A node that promotes stops
        // re-centring on its own samples, as a node in Mode B does.
        (void) disp.timedRxActive();
    }
}
}  // namespace

TEST_F(RealNodeFixture, AModeBResidualIsFlatWhenThePredictionMatchesTheClock) {
    armModeBWithGrid(disp);
    ASSERT_TRUE(disp.gridState().active) << "precondition: Mode B needs an adopted grid";
    ASSERT_TRUE(disp.modeTestActive())   << "precondition: the Mode B test must be armed";

    gridstate::State truth = disp.gridState();   // the node clock agrees with the hub
    feedModeBMarks(disp, truth);

    EXPECT_EQ(disp.modeTestResidualSamplesForTest(), 60u) << "one sample per Mode B mark";
    EXPECT_NEAR(disp.modeTestResidualPpmForTest(), 0, 1)
        << "a prediction that matches the clock leaves no residual drift";
}

TEST_F(RealNodeFixture, AModeBResidualShowsTheDriftAnUncorrectedPredictionLeaves) {
    armModeBWithGrid(disp);
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_TRUE(disp.modeTestActive());
    ASSERT_EQ(disp.gridState().rate_ppb, 0) << "precondition: nothing learned yet";

    gridstate::State truth = disp.gridState();
    truth.rate_ppb = 60000;                      // the node clock is +60 ppm off
    feedModeBMarks(disp, truth);

    EXPECT_EQ(disp.modeTestResidualSamplesForTest(), 60u);
    EXPECT_NEAR(disp.modeTestResidualPpmForTest(), 60, 2)
        << "an uncorrected +60 ppm clock leaves +60 ppm of residual drift - the "
           "number Mode B's pass line is read from";
}

// ===========================================================================
// 2026-10-06 node cleanup: BaseNonceExchange removal + the msgid / CTR-space
// guard (FrameCrypto.h kFcntCtrLimit).
// ===========================================================================

namespace {

// An OLD peer's frame: an application body (PORT 2, AUTH = NONE) whose only
// field is the removed BaseNonceExchange (oneof field 15), which HubAppPdu does
// not know: 0x7A (field 15, length-delimited) + len + { base_nonce (field 2) =
// DE AD BE EF }. The body runs to the end of an untagged frame.
std::vector<uint8_t> old_basenonce_frame(uint32_t msgid, uint32_t dest) {
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress   = dest;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = kHubAddr;
    hdr.fcnt         = msgid;
    op.header = &hdr;
    std::vector<uint8_t> out = pack_op(op);
    const uint8_t field15[] = {0x7A, 0x06, 0x12, 0x04, 0xDE, 0xAD, 0xBE, 0xEF};
    out.insert(out.end(), field15, field15 + sizeof(field15));
    return out;
}

bool reg_queued(CmdDispatcherTestPeer &disp, uint32_t *count = nullptr) {
    uint32_t n = 0;
    CmdDispatcher::tx_command_t c{};
    std::vector<CmdDispatcher::tx_command_t> keep;
    while (xQueueReceive(disp.txCmdQueueNew, &c, 0) == pdTRUE) {
        if (c.cmd == (blinds_syscmd_base_t) BlindsStatusCmd::SYSCMD_REGISTER) ++n;
        keep.push_back(c);
    }
    for (auto &k : keep) xQueueSend(disp.txCmdQueueNew, &k, 0);
    if (count) *count = n;
    return n > 0;
}

}  // namespace

TEST_F(RealNodeFixture, AnOldPeersBaseNonceExchangeIsAnUnknownFieldAndInstallsNothing) {
    // Wire safety of removing BaseNonceExchange: field 15 is now reserved, so a
    // peer that still sends it produces a frame whose cmd is NOT SET. The node
    // must neither install the offered nonce nor transmit, and it must stay
    // quiet (handleNotSet logs one INFO line).
    auto frame = old_basenonce_frame(/*msgid=*/1, kNodeAddr);
    disp.onReceiveNew(frame.data(), static_cast<int>(frame.size()));

    uint32_t nonce = 0;
    EXPECT_FALSE(disp.getSessionIdForTest(kHubAddr, nonce))
        << "the removed BaseNonceExchange must not install a session key";
    EXPECT_EQ(uxQueueMessagesWaiting(disp.txCmdQueueNew), 0u) << "and must not make the node transmit";
    EXPECT_EQ(uxQueueMessagesWaiting(disp.rxCmdQueueNew), 0u);

    // Same frame at a node that HOLDS a session: refused as plaintext, session untouched.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    ASSERT_TRUE(disp.getSessionIdForTest(kHubAddr, nonce));
    ASSERT_EQ(nonce, kMtNonce);
    while (disp.runOneTxCommand()) {}
    (void) lif.drain_tx_queue();
    auto frame2 = old_basenonce_frame(/*msgid=*/2, kNodeAddr);
    disp.onReceiveNew(frame2.data(), static_cast<int>(frame2.size()));
    ASSERT_TRUE(disp.getSessionIdForTest(kHubAddr, nonce));
    EXPECT_EQ(nonce, kMtNonce) << "a session must survive an old peer's plaintext key offer";
}

TEST_F(RealNodeFixture, AnAuthenticDownlinkBeyondTheCtrSpaceIsRefusedAndStartsAFreshSession) {
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    while (disp.runOneTxCommand()) {}
    (void) lif.drain_tx_queue();
    ASSERT_EQ(disp.sessionGenerationForTest(), 1u);
    ASSERT_FALSE(disp.fcntReloginPendingForTest());

    // CONTROL: an ordinary authentic downlink is accepted and asks for nothing.
    auto ok = encrypted_sysop(disp, /*msgid=*/2, CLIENT_OPERATION__CMD_STATUS, 0, true);
    disp.onReceiveNew(ok.data(), static_cast<int>(ok.size()));
    ASSERT_EQ(disp.rxFcntForTest(), 2u) << "precondition: the control frame was accepted";
    ASSERT_FALSE(reg_queued(disp));
    ASSERT_FALSE(disp.fcntReloginPendingForTest());

    // msgid 2^31 + 3 aliases msgid 3 in the CTR block but has its own valid tag.
    auto bad = encrypted_sysop(disp, /*msgid=*/0x80000003u, CLIENT_OPERATION__CMD_STATUS, 0, true);
    disp.onReceiveNew(bad.data(), static_cast<int>(bad.size()));

    EXPECT_EQ(disp.rxFcntForTest(), 2u) << "the frame must not advance the replay counter";
    uint32_t n = 0;
    EXPECT_TRUE(reg_queued(disp, &n)) << "a fresh session (REGISTER) must be requested";
    EXPECT_EQ(n, 1u);
    EXPECT_TRUE(disp.fcntReloginPendingForTest());

    // A second such frame does not queue a second REGISTER.
    auto bad2 = encrypted_sysop(disp, /*msgid=*/0x80000004u, CLIENT_OPERATION__CMD_STATUS, 0, true);
    disp.onReceiveNew(bad2.data(), static_cast<int>(bad2.size()));
    reg_queued(disp, &n);
    EXPECT_EQ(n, 1u) << "once per exhaustion";
}

TEST_F(RealNodeFixture, AForgedDownlinkWithAHugeMsgidCannotTearTheSessionDown) {
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    while (disp.runOneTxCommand()) {}
    (void) lif.drain_tx_queue();

    // Valid construction, then one tag bit flipped: it fails CMAC, so it must
    // be dropped before the msgid guard can act on a value an attacker chose.
    auto forged = encrypted_sysop(disp, /*msgid=*/0x80000003u, CLIENT_OPERATION__CMD_STATUS, 0, true);
    std::vector<uint8_t> out = forged;
    out[out.size() - macwire::kTagBytes] ^= 0x01;   // the tag's first byte
    disp.onReceiveNew(out.data(), static_cast<int>(out.size()));

    EXPECT_FALSE(reg_queued(disp)) << "an unauthenticated frame must not trigger a relogin";
    EXPECT_FALSE(disp.fcntReloginPendingForTest());
}

TEST_F(RealNodeFixture, TheTxCounterNeverHandsOutAMsgidBeyondTheCtrSpace) {
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    while (disp.runOneTxCommand()) {}
    (void) lif.drain_tx_queue();

    // Two ids short of the boundary: 2^31-2 and 2^31-1 are still sealable.
    disp.seedTxFcntForTest(0x7FFFFFFDu);
    disp.setStatus(BlindsStatusCmd::SYSCMD_AVAILABLE, 0);
    ASSERT_TRUE(disp.runOneTxCommand());
    EXPECT_EQ(disp.txFcntForTest(), 0x7FFFFFFEu);
    EXPECT_EQ(lif.drain_tx_queue().size(), 1u);

    disp.setStatus(BlindsStatusCmd::SYSCMD_AVAILABLE, 0);
    ASSERT_TRUE(disp.runOneTxCommand());
    EXPECT_EQ(disp.txFcntForTest(), 0x7FFFFFFFu) << "2^31-1 is the last usable id";
    EXPECT_EQ(lif.drain_tx_queue().size(), 1u);
    EXPECT_FALSE(disp.fcntReloginPendingForTest());
    EXPECT_FALSE(reg_queued(disp));

    // The next one would be 2^31: refused, nothing sent, a relogin requested.
    disp.setStatus(BlindsStatusCmd::SYSCMD_AVAILABLE, 0);
    ASSERT_TRUE(disp.runOneTxCommand());
    EXPECT_EQ(disp.txFcntForTest(), 0x7FFFFFFFu) << "the counter must not move past the boundary";
    EXPECT_TRUE(lif.drain_tx_queue().empty()) << "nothing may be sealed with msgid >= 2^31";
    uint32_t n = 0;
    EXPECT_TRUE(reg_queued(disp, &n));
    EXPECT_EQ(n, 1u);
    EXPECT_TRUE(disp.fcntReloginPendingForTest());

    // The REGISTER itself goes out (plaintext, counters restart) and ends the episode.
    while (disp.runOneTxCommand()) {}
    EXPECT_FALSE(disp.fcntReloginPendingForTest()) << "the counters restarted";
    EXPECT_LT(disp.txFcntForTest(), 0x100u) << "msgids start over after the REGISTER";
    EXPECT_FALSE(lif.drain_tx_queue().empty()) << "the REGISTER must reach the air";
}

TEST_F(RealNodeFixture, TheSealPointItselfRefusesAMsgidBeyondTheCtrSpace) {
    // Second line of defence: allocTxId_ never hands such an id out, but
    // packUplinkFrame_ is where the keystream would actually repeat.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    while (disp.runOneTxCommand()) {}
    (void) lif.drain_tx_queue();

    ClientAvailable avail = CLIENT_AVAILABLE__INIT;
    avail.available = 1;
    DlHdr hdr;
    hdr.destaddress   = kHubAddr;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = kNodeAddr;
    hdr.fcnt         = 5;
    UplinkMsg msg;
    msg.header     = &hdr;
    msg.proto_case = UL_AVAIL;
    msg.avail      = &avail;

    uint8_t *buf = nullptr;
    size_t len = 0;
    ASSERT_TRUE(disp.packUplinkFrame_(msg, hdr, &buf, &len)) << "control: an ordinary msgid seals";
    free(buf);
    ASSERT_FALSE(disp.fcntReloginPendingForTest());

    hdr.fcnt = 0x80000005u;     // would reuse msgid 5's keystream
    buf = nullptr;
    EXPECT_FALSE(disp.packUplinkFrame_(msg, hdr, &buf, &len)) << "must not seal";
    EXPECT_EQ(buf, nullptr);
    EXPECT_TRUE(disp.fcntReloginPendingForTest());
}

// ===========================================================================
// admitFrame characterization tests
//
// Added BEFORE the cyclomatic-complexity refactor of CmdDispatcher::admitFrame
// (a ~600-line, CCN-66 receive-path gate, now an ordered pipeline of small
// stages). A mutation run over the pre-refactor body found decision branches
// that no existing test pinned; each test below closes one, and was verified
// to PASS against the pre-refactor source before the refactor, then to FAIL
// under the mutant it names. They pin observable behaviour only: what the
// gate lets through, what it books, and what it does to the uplink target.
// ===========================================================================
namespace {

// A plaintext SYSOP STATUS with every address field caller-controlled.
std::vector<uint8_t> admit_plain_sysop(uint32_t dest, uint32_t sender, uint32_t subnet,
                                       uint32_t msgid, bool on_mark) {
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress   = dest;
    hdr.destsubnet    = subnet;
    hdr.senderaddress = sender;
    hdr.fcnt         = msgid;
    hdr.onmark        = on_mark;
    op.header   = &hdr;
    op.cmd_case = DL_SYSOP;
    op.sysop    = CLIENT_OPERATION__CMD_STATUS;
    std::vector<uint8_t> out = pack_op(op);
    return out;
}

// A plaintext CoverConfig from an arbitrary sender: one of the provisioning
// frames a node WITHOUT a session still admits in the clear (node N10).
std::vector<uint8_t> admit_plain_coverconfig(uint32_t dest, uint32_t sender, uint32_t subnet,
                                             uint32_t msgid) {
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress   = dest;
    hdr.destsubnet    = subnet;
    hdr.senderaddress = sender;
    hdr.fcnt         = msgid;
    op.header   = &hdr;
    static CoverConfig cc = COVER_CONFIG__INIT;
    cc.opentime = 61; cc.closetime = 66;
    cc.blindheightmm = 2000.0f; cc.axlediametermm = 60.0f; cc.blindthicknessmm = 8.0f;
    op.cmd_case    = DL_COVERCONFIG;
    op.coverconfig = &cc;
    return pack_op(op);
}

// A plaintext MAC ping from an arbitrary sender.
std::vector<uint8_t> admit_plain_ping(uint32_t sender, uint32_t seq, uint32_t msgid) {
    DlHdr hdr;
    hdr.destaddress   = kNodeAddr;
    hdr.destsubnet    = kSubnet;
    hdr.senderaddress = sender;
    hdr.fcnt         = msgid;
    hdr.onmark        = true;
    MacControl mc = MAC_CONTROL__INIT;
    mc.kind = MAC_CONTROL__KIND__MAC_PING;
    mc.seq  = seq;
    DlMsg op;
    op.header     = &hdr;
    op.cmd_case   = DL_MACCONTROL;
    op.maccontrol = &mc;
    std::vector<uint8_t> out = pack_op(op);
    return out;
}

// encrypt_op() with a burst position, which the tag covers like every header
// byte (its own header never sets burstCount, which the freshness span depends on).
std::vector<uint8_t> admit_enc_sysop_copy(CmdDispatcherTestPeer &disp, uint32_t msgid,
                                          uint32_t burst_index, uint32_t burst_count) {
    DlMsg inner;
    inner.cmd_case = DL_SYSOP;
    inner.sysop    = CLIENT_OPERATION__CMD_STATUS;
    DlHdr hdr;
    hdr.destaddress = kNodeAddr; hdr.destsubnet = kSubnet; hdr.senderaddress = kHubAddr;
    hdr.fcnt = msgid; hdr.burstindex = burst_index; hdr.burstcount = burst_count;
    return seal_op(disp, inner, hdr, kMtNonce);
}

// Deliver `f` with its T0 on `mark`, as the radio would.
void admit_deliver_on_mark(CmdDispatcherTestPeer &d, const std::vector<uint8_t> &f, int64_t mark) {
    const int64_t rx = mark + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) f.size());
    d.onReceiveNew(const_cast<uint8_t *>(f.data()), static_cast<int>(f.size()), rx);
}

}  // namespace

// --- the unprovisioned-bootstrap carve-out of the plaintext gate -------------

TEST(RealCmdDispatcherFresh, AdmitFrame_AnUnprovisionedNodeWithASessionAcceptsPlaintextCoverConfig) {
    MotorCtrl     mot;
    SystemCtrl    sys;          // cfgAddress=0: config lost, session survived in NVS
    LoraInterface lif;
    portMUX_TYPE  motorMux{}, buttonMux{};
    CmdDispatcherTestPeer disp(&mot, &sys, &lif, motorMux, buttonMux);
    disp.setSessionIdForTest(1, 0xABCDEF01);
    ASSERT_EQ(sys.getConfigAddress(), 0u);

    DlMsg op;
    DlHdr hdr;
    hdr.destaddress = 0; hdr.destsubnet = kSubnet; hdr.senderaddress = kHubAddr; hdr.fcnt = 1;
    op.header = &hdr;
    CoverConfig cc = COVER_CONFIG__INIT;
    cc.opentime = 61; cc.closetime = 66;
    cc.blindheightmm = 2000.0f; cc.axlediametermm = 60.0f; cc.blindthicknessmm = 8.0f;
    op.cmd_case = DL_COVERCONFIG;
    op.coverconfig = &cc;
    std::vector<uint8_t> bytes = pack_op(op);

    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));
    EXPECT_EQ(sys.open_time_s(), 61u)
        << "CoverConfig provisions a node just as ClientConfig does: with no address "
           "there is no provisioning for a session to protect";
}

TEST(RealCmdDispatcherFresh, AdmitFrame_AnUnprovisionedNodeWithASessionStillRefusesOtherPlaintext) {
    MotorCtrl     mot;
    SystemCtrl    sys;          // cfgAddress=0
    LoraInterface lif;
    portMUX_TYPE  motorMux{}, buttonMux{};
    CmdDispatcherTestPeer disp(&mot, &sys, &lif, motorMux, buttonMux);
    ASSERT_EQ(sys.getConfigAddress(), 0u);

    // CONTROL: with no session a provisioning frame is admitted in the clear
    // (node N10 admits only those before a session), and an admitted frame
    // retargets the uplinks at its sender.
    auto f1 = admit_plain_coverconfig(/*dest=*/0, /*sender=*/33, kSubnet, /*msgid=*/1);
    disp.onReceiveNew(f1.data(), static_cast<int>(f1.size()));
    ASSERT_EQ(disp.uplinkAddress(), 33u) << "control: a node without a session admits provisioning";

    disp.setSessionIdForTest(1, 0xABCDEF01);
    auto f2 = admit_plain_sysop(/*dest=*/0, /*sender=*/77, kSubnet, /*msgid=*/2, false);
    disp.onReceiveNew(f2.data(), static_cast<int>(f2.size()));
    EXPECT_EQ(disp.uplinkAddress(), 33u)
        << "only the provisioning frames are exempt, not every plaintext command a "
           "node with no address receives";
}

// --- an admitted frame retargets the uplinks, a refused one does not ---------

TEST_F(RealNodeFixture, AdmitFrame_AnAdmittedFrameRetargetsUplinksAtItsSender) {
    // A provisioning frame: what a node without a session still admits (N10).
    auto f = admit_plain_coverconfig(kNodeAddr, /*sender=*/33, /*subnet=*/9, /*msgid=*/1);
    disp.onReceiveNew(f.data(), static_cast<int>(f.size()));
    EXPECT_EQ(disp.uplinkAddress(), 33u);
    EXPECT_EQ(disp.uplinkSubnet(), 9u);
}

// --- the ping exemption needs an armed test ---------------------------------

TEST_F(RealNodeFixture, AdmitFrame_APlaintextPingOnlyReachesTheNodeWhileATestIsArmed) {
    // MAC-2 can be off OUTSIDE a test too (a bench node's MAC_CONFIG), which is the
    // only state in which the gate's "a test is armed" term is not already implied
    // by the crypto term. A plaintext ping must still be refused there.
    disp.setBenchNode(true);
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    {
        MacControl mc = MAC_CONTROL__INIT;
        mc.kind = MAC_CONTROL__KIND__MAC_CONFIG;
        mc.disablecrypto = true;
        mc.durations = 60;
        DlMsg inner;
        inner.cmd_case = DL_MACCONTROL;
        inner.maccontrol = &mc;
        auto cfg = encrypt_op(disp, inner, /*msgid=*/2, kMtNonce, 0, false);
        disp.onReceiveNew(cfg.data(), static_cast<int>(cfg.size()));
    }
    ASSERT_FALSE(disp.macSublayers().crypto_enabled) << "precondition: MAC-2 is off";
    ASSERT_FALSE(disp.modeTestActive()) << "precondition: and no test is armed";
    ASSERT_EQ(disp.uplinkAddress(), kHubAddr);

    // No test armed: refused at the gate. The handler would count it regardless of
    // the test (it does not look at mode_test_active_), so the witness is the one
    // thing only ADMISSION does -- retarget the uplinks at the sender.
    auto p1 = admit_plain_ping(/*sender=*/77, /*seq=*/1, /*msgid=*/500);
    disp.onReceiveNew(p1.data(), static_cast<int>(p1.size()));
    EXPECT_EQ(disp.uplinkAddress(), kHubAddr)
        << "a plaintext ping with no authenticated test armed is refused at the gate";
    EXPECT_EQ(disp.macCounters().ping_rx, 0u);

    auto a = encrypted_mode_test(disp, MODE_TEST__MODE__MODE_A, /*msgid=*/3, 1093, 0,
                                 /*counter=*/true, /*mac_echo=*/true, /*crypto=*/false);
    disp.onReceiveNew(a.data(), static_cast<int>(a.size()));
    ASSERT_TRUE(disp.modeTestActive());
    ASSERT_FALSE(disp.macSublayers().crypto_enabled);
    ASSERT_EQ(disp.uplinkAddress(), kHubAddr);

    auto p2 = admit_plain_ping(/*sender=*/77, /*seq=*/2, /*msgid=*/501);
    disp.onReceiveNew(p2.data(), static_cast<int>(p2.size()));
    // Admission is witnessed by ping_rx since node F1 (MAC review, node 5ba6900):
    // an unauthenticated frame no longer retargets the uplinks at its sender.
    EXPECT_EQ(disp.macCounters().ping_rx, 1u) << "control: the same ping IS admitted while a test is armed";
    EXPECT_EQ(disp.uplinkAddress(), kHubAddr) << "but a plaintext frame never retargets the uplinks (F1)";
}

// --- the freshness query's inputs -------------------------------------------

TEST_F(RealNodeFixture, AdmitFrame_AForgedLoginAgainstARestoredSessionIsStale) {
    // hasValidState() without session_proven_: a session restored from NVS (or
    // just established by LOGIN) that no encrypted frame has proved yet. The
    // existing H1 test proves the session first, so it cannot tell the two
    // halves of "holds a session" apart.
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    ASSERT_FALSE(disp.isSessionProven()) << "precondition: LOGIN alone does not prove the session";
    const int64_t baseline = disp.lastAddressedUsForTest();

    proto_sim_timer_advance_us(60'000'000);   // past the LOGIN rate limit
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress = kNodeAddr; hdr.destsubnet = kSubnet; hdr.senderaddress = kHubAddr;
    hdr.fcnt = 4;
    op.header = &hdr;
    LoginMsg forged = LOGIN_MSG__INIT;
    forged.nonce = 0xDEADBEEFu;
    op.cmd_case = DL_LOGIN;
    op.login = &forged;
    std::vector<uint8_t> bytes = pack_op(op);
    std::fill(bytes.end() - macwire::kTagBytes, bytes.end(), 0xFF);   // a K_AUTH tag that does not verify
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()));

    EXPECT_EQ(disp.sessionGenerationForTest(), 1u);
    EXPECT_EQ(disp.lastAddressedUsForTest(), baseline)
        << "a bad-MIC LOGIN against a node that holds a session must classify Stale";
}

TEST_F(RealNodeFixture, AdmitFrame_ABurstCopyIsFreshOnlyInsideItsOwnSpan) {
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    ASSERT_EQ(disp.sessionGenerationForTest(), 1u);

    constexpr uint32_t kCopies = 17;
    constexpr int64_t  kT0 = 500'000'000;
    proto_sim_timer_set_now_us(kT0);
    auto copy0 = admit_enc_sysop_copy(disp, /*msgid=*/10, /*burst_index=*/0, kCopies);
    disp.onReceiveNew(copy0.data(), static_cast<int>(copy0.size()));
    const int64_t first = disp.lastAddressedUsForTest();
    ASSERT_GT(first, 0) << "precondition: the first copy is New and books the arrival";

    const int64_t span = mac1freshness::spanUs(kCopies, (uint32_t) copy0.size());

    // (a) a later copy of the same burst, well inside the span: still fresh.
    proto_sim_timer_set_now_us(kT0 + 5 * 88'000);
    auto copy5 = admit_enc_sysop_copy(disp, 10, 5, kCopies);
    disp.onReceiveNew(copy5.data(), static_cast<int>(copy5.size()));
    EXPECT_GT(disp.lastAddressedUsForTest(), first)
        << "copy 5 of a 17-copy burst, 440 ms in, is a CurrentBurstCopy";
    const int64_t after_a = disp.lastAddressedUsForTest();

    // (b) just past the span, measured from the FIRST copy's acceptance: stale.
    proto_sim_timer_set_now_us(kT0 + span + 10'000);
    auto late = admit_enc_sysop_copy(disp, 10, 15, kCopies);
    disp.onReceiveNew(late.data(), static_cast<int>(late.size()));
    EXPECT_EQ(disp.lastAddressedUsForTest(), after_a)
        << "a copy past the burst's computed span (frame length priced in) is Stale";

    // (c) just inside the span: fresh again -- the bound is the span, not less.
    proto_sim_timer_set_now_us(kT0 + span - 10'000);
    auto edge = admit_enc_sysop_copy(disp, 10, 15, kCopies);
    disp.onReceiveNew(edge.data(), static_cast<int>(edge.size()));
    EXPECT_GT(disp.lastAddressedUsForTest(), after_a)
        << "a copy 10 ms inside the span is still a CurrentBurstCopy";

    // (d) a copy of an old command long after: stale, whatever the burst count.
    const int64_t after_c = disp.lastAddressedUsForTest();
    proto_sim_timer_set_now_us(kT0 + 10'000'000);
    auto old = admit_enc_sysop_copy(disp, 10, 1, kCopies);
    disp.onReceiveNew(old.data(), static_cast<int>(old.size()));
    EXPECT_EQ(disp.lastAddressedUsForTest(), after_c)
        << "ten seconds on, a copy is a replay, not part of the burst";
}

// --- MAC ping freshness feeds the bounded phase fit --------------------------

TEST_F(RealNodeFixture, AdmitFrame_APingFeedsThePhaseFitOnlyWhenItsSeqIsNew) {
    holdSessionAndArmTest(disp, /*counter_on=*/true);
    ASSERT_TRUE(disp.modeTestActive());
    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/3);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_TRUE(disp.macSublayers().counter_enabled);
    const uint32_t n0 = disp.phaseStats().n;

    int64_t mark = disp.expectedT0Us() + timedgrid::kRoundUs;
    auto p1 = admit_plain_ping(kHubAddr, /*seq=*/1, /*msgid=*/600);
    admit_deliver_on_mark(disp, p1, mark);
    ASSERT_EQ(disp.macCounters().ping_rx, 1u) << "precondition: the first ping was admitted";
    EXPECT_EQ(disp.phaseStats().n, n0 + 1u)
        << "a ping whose seq is above the high-water mark is Unsequenced: it may feed the fit";

    // The same seq again, one round later and on the mark: a replay. It is
    // refused by the sequence check LATER in the pipeline, but the phase commit
    // runs first and must already have declined it.
    mark += timedgrid::kRoundUs;
    auto p1b = admit_plain_ping(kHubAddr, /*seq=*/1, /*msgid=*/601);
    admit_deliver_on_mark(disp, p1b, mark);
    EXPECT_EQ(disp.macCounters().ping_rx, 1u) << "the replayed ping is not admitted";
    EXPECT_EQ(disp.phaseStats().n, n0 + 1u)
        << "and a Stale (replayed seq) ping must not feed the phase fit";

    // A genuinely new seq is fresh again.
    mark += timedgrid::kRoundUs;
    auto p2 = admit_plain_ping(kHubAddr, /*seq=*/2, /*msgid=*/602);
    admit_deliver_on_mark(disp, p2, mark);
    EXPECT_EQ(disp.macCounters().ping_rx, 2u);
    EXPECT_EQ(disp.phaseStats().n, n0 + 2u);
}

TEST_F(RealNodeFixture, AdmitFrame_WithMac1OffEveryPingMayFeedThePhaseFit) {
    holdSessionAndArmTest(disp, /*counter_on=*/false);
    ASSERT_TRUE(disp.modeTestActive());
    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/3);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_FALSE(disp.macSublayers().counter_enabled);
    const uint32_t n0 = disp.phaseStats().n;

    int64_t mark = disp.expectedT0Us() + timedgrid::kRoundUs;
    auto p1 = admit_plain_ping(kHubAddr, /*seq=*/1, /*msgid=*/600);
    admit_deliver_on_mark(disp, p1, mark);
    mark += timedgrid::kRoundUs;
    auto p1b = admit_plain_ping(kHubAddr, /*seq=*/1, /*msgid=*/601);
    admit_deliver_on_mark(disp, p1b, mark);
    EXPECT_EQ(disp.macCounters().ping_rx, 2u) << "with MAC-1 off nothing sequences a ping";
    EXPECT_EQ(disp.phaseStats().n, n0 + 2u)
        << "and with MAC-1 off an unsequenced ping is Unsequenced, never Stale";
}

// --- sequencing -------------------------------------------------------------

TEST_F(RealNodeFixture, AdmitFrame_ThePingSeqHighWaterMarkOnlyAdvancesOnAcceptedPings) {
    holdSessionAndArmTest(disp, /*counter_on=*/true);
    ASSERT_TRUE(disp.modeTestActive());
    auto p9 = admit_plain_ping(kHubAddr, 9, 700);
    disp.onReceiveNew(p9.data(), static_cast<int>(p9.size()));
    ASSERT_EQ(disp.macCounters().ping_rx, 1u);
    auto p5 = admit_plain_ping(kHubAddr, 5, 701);
    disp.onReceiveNew(p5.data(), static_cast<int>(p5.size()));
    auto p7 = admit_plain_ping(kHubAddr, 7, 702);
    disp.onReceiveNew(p7.data(), static_cast<int>(p7.size()));
    EXPECT_EQ(disp.macCounters().ping_rx, 1u)
        << "a rejected low seq must not drag the high-water mark down";
    auto p10 = admit_plain_ping(kHubAddr, 10, 703);
    disp.onReceiveNew(p10.data(), static_cast<int>(p10.size()));
    EXPECT_EQ(disp.macCounters().ping_rx, 2u);
}

namespace {
std::vector<uint8_t> mac_config_frame(CmdDispatcherTestPeer &disp, uint32_t msgid, bool disable_crypto) {
    MacControl mc = MAC_CONTROL__INIT;
    mc.kind          = MAC_CONTROL__KIND__MAC_CONFIG;
    mc.disablecrypto = disable_crypto;
    mc.durations     = 60;
    DlMsg inner;
    inner.cmd_case   = DL_MACCONTROL;
    inner.maccontrol = &mc;
    return encrypt_op(disp, inner, msgid, kMtNonce, 0, false);
}
}  // namespace

// Node F6 (MAC review, node aa49b93): an AUTHENTICATED MAC_CONFIG is checked
// against the session replay window -- also with the MAC-1 switch for control
// frames OFF (that switch is set by the very frame being sequenced). Before, no
// rule sequenced it, so a captured MAC_CONFIG could be replayed within the
// session to switch MAC-2 off again after the hub had switched it back on.
TEST_F(RealNodeFixture, AdmitFrame_AnAuthenticatedMacConfigIsSequencedByTheSessionWindow) {
    disp.setBenchNode(true);   // a degrading MAC_CONFIG is bench-only
    holdSessionAndArmTest(disp, /*counter_on=*/false, /*crypto_on=*/true);
    ASSERT_TRUE(disp.modeTestActive());
    ASSERT_FALSE(disp.macSublayers().counter_enabled) << "precondition: MAC-1 off for control frames";
    ASSERT_TRUE(disp.macSublayers().crypto_enabled) << "precondition: MAC-2 on";

    // Far outside the window: refused, though authentic.
    auto far = mac_config_frame(disp, /*msgid=*/5000, /*disable_crypto=*/true);
    disp.onReceiveNew(far.data(), static_cast<int>(far.size()));
    EXPECT_TRUE(disp.macSublayers().crypto_enabled) << "a MAC_CONFIG outside the window is refused";

    // In the window: applied.
    auto off = mac_config_frame(disp, /*msgid=*/3, /*disable_crypto=*/true);
    disp.onReceiveNew(off.data(), static_cast<int>(off.size()));
    ASSERT_FALSE(disp.macSublayers().crypto_enabled) << "the genuine MAC_CONFIG applies";
    auto on = mac_config_frame(disp, /*msgid=*/4, /*disable_crypto=*/false);
    disp.onReceiveNew(on.data(), static_cast<int>(on.size()));
    ASSERT_TRUE(disp.macSublayers().crypto_enabled) << "the hub switched MAC-2 back on";

    // The replay of msgid 3 is refused by the window.
    disp.onReceiveNew(off.data(), static_cast<int>(off.size()));
    EXPECT_TRUE(disp.macSublayers().crypto_enabled)
        << "a replayed MAC_CONFIG must not switch MAC-2 off again";
}

TEST_F(RealNodeFixture, AdmitFrame_ApplicationTrafficStaysSequencedWhenMac1IsOff) {
    holdSessionAndArmTest(disp, /*counter_on=*/false);
    ASSERT_FALSE(disp.macSublayers().counter_enabled);

    auto f = encrypted_sysop(disp, /*msgid=*/20, CLIENT_OPERATION__CMD_STATUS);
    disp.onReceiveNew(f.data(), static_cast<int>(f.size()));
    const uint32_t dups = disp.macFunnel().duplicates;
    const uint32_t accepted = disp.macFunnel().counter_accepted;
    disp.onReceiveNew(f.data(), static_cast<int>(f.size()));
    EXPECT_EQ(disp.macFunnel().duplicates, dups + 1u)
        << "MAC-1 can only be switched off for MAC CONTROL frames; a replayed "
           "application command still faces the window";
    EXPECT_EQ(disp.macFunnel().counter_accepted, accepted);
}

TEST_F(RealNodeFixture, AdmitFrame_TheFrameCounterFunnelCountsAcceptsAndDuplicates) {
    useSession();   // node N10: commands need a session
    auto a = admit_plain_sysop(kNodeAddr, kHubAddr, kSubnet, /*msgid=*/30, false);
    const uint32_t acc0 = disp.macFunnel().counter_accepted;
    const uint32_t dup0 = disp.macFunnel().duplicates;
    disp.onReceiveNew(a.data(), static_cast<int>(a.size()));
    EXPECT_EQ(disp.macFunnel().counter_accepted, acc0 + 1u);
    EXPECT_EQ(disp.macFunnel().duplicates, dup0);
    disp.onReceiveNew(a.data(), static_cast<int>(a.size()));
    EXPECT_EQ(disp.macFunnel().counter_accepted, acc0 + 1u);
    EXPECT_EQ(disp.macFunnel().duplicates, dup0 + 1u);
}

TEST_F(RealNodeFixture, AdmitFrame_ABurstCopyIsNeverReAckedAndALateRetryIsBounded) {
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto f = encrypted_sysop(disp, /*msgid=*/40, CLIENT_OPERATION__CMD_STATUS);
    disp.onReceiveNew(f.data(), static_cast<int>(f.size()));
    ASSERT_GE(drain_acks(disp), 1) << "precondition: the first copy was acked";

    // Immediately: a burst copy. Silent.
    disp.onReceiveNew(f.data(), static_cast<int>(f.size()));
    EXPECT_EQ(drain_acks(disp), 0) << "a duplicate inside the burst span must stay silent";

    // Past the span: a genuine retry, re-acked, and each re-ack is booked.
    proto_sim_timer_advance_us(ackcache::kBurstSpanUs + 50'000);
    disp.onReceiveNew(f.data(), static_cast<int>(f.size()));
    EXPECT_EQ(drain_acks(disp), 1) << "a retry after the span gets its ack back";
    EXPECT_EQ(disp.ackCacheForTest().reacks(), 1) << "and the re-ack is booked against the cap";
}

// --- mark-hit bookkeeping ---------------------------------------------------

TEST_F(RealNodeFixture, AdmitFrame_AReplayedUnicastFrameStillResetsMissedMarks) {
    useSession();   // node N10: commands need a session
    auto a = admit_plain_sysop(kNodeAddr, kHubAddr, kSubnet, /*msgid=*/50, false);
    disp.onReceiveNew(a.data(), static_cast<int>(a.size()));
    auto b = admit_plain_sysop(kNodeAddr, kHubAddr, kSubnet, /*msgid=*/51, false);
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()));

    disp.noteMarkArmed(kTestWindowGen);   disp.noteMarkMissed(kTestWindowGen);
    disp.noteMarkArmed(kTestWindowGen);   disp.noteMarkMissed(kTestWindowGen);
    ASSERT_EQ(disp.consecutiveMissedMarks(), 2u);
    const int64_t addressed = disp.lastAddressedUsForTest();

    // msgid 50 again: Stale (it is neither new nor the last accepted). It cannot
    // vouch for the SEQUENCE, but a unicast frame still proves the hub is serving
    // this node at all.
    proto_sim_timer_advance_us(2'000'000);
    disp.onReceiveNew(a.data(), static_cast<int>(a.size()));
    EXPECT_EQ(disp.consecutiveMissedMarks(), 0u)
        << "missed_marks_ answers 'is the hub serving this node AT ALL' -- not gated on freshness";
    EXPECT_EQ(disp.lastAddressedUsForTest(), addressed)
        << "but last_addressed_us_ (the SyncStale clock) is";
}

// --- the phase-sample commit gate, as composed in admitFrame ------------------

TEST_F(RealNodeFixture, AdmitFrame_OnlyAPlacedUnicastFrameIsAPhaseSample) {
    useSession();   // node N10: commands need a session
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/800);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_EQ(disp.phaseStats().n, 0u);
    int64_t mark = disp.expectedT0Us() + timedgrid::kRoundUs;

    // Unplaced and unstamped, but dead ON the mark: an error of zero cannot hide
    // behind the half-pitch refusal, so only the placement gate can decline it.
    auto unplaced = admit_plain_sysop(kNodeAddr, kHubAddr, kSubnet, 801, /*on_mark=*/false);
    admit_deliver_on_mark(disp, unplaced, mark);
    EXPECT_EQ(disp.phaseStats().n, 0u) << "an unplaced frame says nothing about where the mark is";

    // Placed but BROADCAST: the mark is a promise to send to THIS node.
    mark += timedgrid::kRoundUs;
    auto bcast = admit_plain_sysop(LoraInterface::broadcastAddressing, kHubAddr, kSubnet, 802, true);
    admit_deliver_on_mark(disp, bcast, mark);
    EXPECT_EQ(disp.phaseStats().n, 0u) << "a broadcast is not addressed to this node's mark";

    // CONTROL: placed and unicast, same instant arithmetic -- the sample IS taken.
    mark += timedgrid::kRoundUs;
    auto placed = admit_plain_sysop(kNodeAddr, kHubAddr, kSubnet, 803, true);
    admit_deliver_on_mark(disp, placed, mark);
    EXPECT_EQ(disp.phaseStats().n, 1u);
}

TEST_F(RealNodeFixture, AdmitFrame_AFrameWithoutAnArrivalStampIsNotEvenAttempted) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/810);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);
    const uint32_t refused0 = disp.mac0().refusedSinceFix();

    // rx_us = 0: no ISR timestamp. A sample built from it would read as an error
    // of the node's whole uptime and be REFUSED -- which is observable as a count,
    // so the absence of the count proves the gate declined before measuring.
    auto placed = admit_plain_sysop(kNodeAddr, kHubAddr, kSubnet, 811, true);
    disp.onReceiveNew(placed.data(), static_cast<int>(placed.size()), /*rx_us=*/0);
    EXPECT_EQ(disp.mac0().refusedSinceFix(), refused0);
    EXPECT_EQ(disp.phaseStats().n, 0u);
}

TEST_F(RealNodeFixture, AdmitFrame_AFrameHalfARoundOffTheMarkBelongsToTheNextMark) {
    useSession();   // node N10: commands need a session
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/820);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);

    // Exactly midway between two marks the nearest-mark rule ties; the tie goes
    // to the mark AHEAD (a frame a hair early belongs to it).
    const int64_t prev = disp.expectedT0Us() + timedgrid::kRoundUs;
    auto f = admit_plain_sysop(kNodeAddr, kHubAddr, kSubnet, 821, true);
    admit_deliver_on_mark(disp, f, prev + timedgrid::kRoundUs / 2);
    EXPECT_EQ(disp.expectedT0Us(), prev + (int64_t) timedgrid::kRoundUs);
}

// --- the provisional re-solve needs a STAMPED frame ---------------------------

TEST_F(RealNodeFixture, AdmitFrame_AnUnstampedFrameCannotReSolveAProvisionalAnchor) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    constexpr uint32_t kSlot       = 4;
    constexpr int64_t  kTrueAnchor = 90'000'000;
    constexpr int64_t  kBootError  = 8'000;
    nodeclock::setSettledForTest(false);

    DlHdr hdr;
    hdr.destaddress = kNodeAddr; hdr.destsubnet = kSubnet; hdr.senderaddress = 1;
    hdr.fcnt = 830; hdr.burstcount = 17; hdr.onmark = true;
    hdr.firestamped = true; hdr.fireround = 0;
    hdr.fireoffsetus = (uint32_t) (kSlot * timedgrid::kSlotPitchUs);
    GridSync g = GRID_SYNC__INIT;
    g.enable = true; g.slotindex = kSlot; g.slotcount = timedgrid::kSlotCount;
    g.roundus = timedgrid::kRoundUs; g.pitchus = timedgrid::kSlotPitchUs;
    g.txround = 0; g.txslot = kSlot;
    g.beaconslotindex = timedgrid::kSlotCount - 1; g.beaconeveryrounds = 233;
    g.symtimeout = timedgrid::kSymbolTimeoutSymbols; g.resyncmaxs = 350; g.uloffsetus = 60000;
    DlMsg op;
    op.header = &hdr; op.cmd_case = DL_GRIDSYNC; op.gridsync = &g;
    std::vector<uint8_t> bytes = pack_op(op);
    const int64_t gs_t0 = kTrueAnchor + (int64_t) kSlot * timedgrid::kSlotPitchUs + kBootError;
    const int64_t gs_rx = gs_t0 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) bytes.size());
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()), gs_rx);
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_EQ(disp.gridState().anchor_us, kTrueAnchor + kBootError);

    nodeclock::setSettledForTest(true);
    // PLACED (onmark) but not STAMPED: a new frame on a settled clock, which may
    // not re-solve the anchor -- only a frame that declares its instant can.
    auto f = admit_plain_sysop(kNodeAddr, kHubAddr, kSubnet, 831, /*on_mark=*/true);
    const int64_t mark = disp.expectedT0Us() + timedgrid::kRoundUs;
    admit_deliver_on_mark(disp, f, mark);
    EXPECT_EQ(disp.gridState().anchor_us, kTrueAnchor + kBootError)
        << "an unstamped frame must not move a provisional anchor";
}

// --- more of the phase / re-anchor bookkeeping --------------------------------

TEST_F(RealNodeFixture, AdmitFrame_ASettledReSolveRearmsTheWindowsAndStartsARateSpan) {
    useSession();   // node N10: commands need a session
    constexpr uint32_t kSlot       = 4;
    constexpr int64_t  kTrueAnchor = 90'000'000;
    constexpr int64_t  kBootError  = 8'000;
    nodeclock::setSettledForTest(false);
    DlHdr hdr;
    hdr.destaddress = kNodeAddr; hdr.destsubnet = kSubnet; hdr.senderaddress = 1;
    hdr.fcnt = 840; hdr.burstcount = 17; hdr.onmark = true;
    hdr.firestamped = true; hdr.fireround = 0;
    hdr.fireoffsetus = (uint32_t) (kSlot * timedgrid::kSlotPitchUs);
    GridSync g = GRID_SYNC__INIT;
    g.enable = true; g.slotindex = kSlot; g.slotcount = timedgrid::kSlotCount;
    g.roundus = timedgrid::kRoundUs; g.pitchus = timedgrid::kSlotPitchUs;
    g.txround = 0; g.txslot = kSlot;
    g.beaconslotindex = timedgrid::kSlotCount - 1; g.beaconeveryrounds = 233;
    g.symtimeout = timedgrid::kSymbolTimeoutSymbols; g.resyncmaxs = 350; g.uloffsetus = 60000;
    DlMsg op;
    op.header = &hdr; op.cmd_case = DL_GRIDSYNC; op.gridsync = &g;
    std::vector<uint8_t> bytes = pack_op(op);
    const int64_t gs_t0 = kTrueAnchor + (int64_t) kSlot * timedgrid::kSlotPitchUs + kBootError;
    const int64_t gs_rx = gs_t0 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) bytes.size());
    disp.onReceiveNew(bytes.data(), static_cast<int>(bytes.size()), gs_rx);
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_EQ(disp.gridState().anchor_us, kTrueAnchor + kBootError);

    nodeclock::setSettledForTest(true);
    const uint32_t rearms = lif.rearmRequests();
    auto f = pack_stamped_sysop(/*msgid=*/841, /*round=*/10, 300'000);
    const int64_t rx = kTrueAnchor + 10 * (int64_t) timedgrid::kRoundUs + 300'000
                     + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) f.size());
    disp.onReceiveNew(f.data(), static_cast<int>(f.size()), rx);
    ASSERT_EQ(disp.gridState().anchor_us, kTrueAnchor) << "precondition: the anchor was re-solved";
    EXPECT_EQ(lif.rearmRequests(), rearms + 1u)
        << "a moved anchor means the armed window is aimed at the old one: re-arm now";
}

TEST_F(RealNodeFixture, AdmitFrame_AReplayedCopyCannotTriggerAnAnchorRecentre) {
    useSession();   // node N10: commands need a session
    disp.setTimedRxEnabled(true);
    disp.setRtcSlowSrc(phase::RtcSlowSrc::Crystal);
    auto g = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/600);
    const int64_t t0 = 40'000'000;
    disp.onReceiveNew(g.data(), static_cast<int>(g.size()),
                      t0 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) g.size()));
    ASSERT_TRUE(disp.gridState().active);
    const int64_t anchor_before = disp.gridState().anchor_us;
    constexpr int64_t kOffUs = 11'000;

    // kPromotionPhaseSamples - 1 frames, every one 11 ms late.
    framesOnMarks(disp, t0, timedmode::kPromotionPhaseSamples - 1, kOffUs, 610);
    ASSERT_EQ(disp.gridState().anchor_us, anchor_before) << "precondition: not enough evidence yet";

    // A second heard COPY of the last frame (same msgid, burst index 1, 88 ms later):
    // a CurrentBurstCopy. It is a legitimate sample and brings the evidence to the
    // threshold, but a copy must not be what TRIGGERS an unbounded anchor move.
    const uint32_t last_msgid = 610 + (uint32_t) timedmode::kPromotionPhaseSamples - 2;
    const int64_t mark = gridstate::nextT0Us(
        disp.gridState(), t0 + (int64_t) (timedmode::kPromotionPhaseSamples - 2) * (int64_t) timedgrid::kRoundUs);
    auto copy = pack_sysop_op(last_msgid, CLIENT_OPERATION__CMD_STATUS, /*burst_index=*/1);
    const int64_t rx = mark + kOffUs + 88'000 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) copy.size());
    disp.onReceiveNew(copy.data(), static_cast<int>(copy.size()), rx);
    ASSERT_GE(disp.phaseStats().n, timedmode::kPromotionPhaseSamples) << "precondition: the copy was sampled";
    EXPECT_EQ(disp.gridState().anchor_us, anchor_before)
        << "a replayed/duplicate copy cannot be the trigger for re-centring the anchor";

    // A genuinely new frame is.
    const uint32_t rearms = lif.rearmRequests();
    framesOnMarks(disp, t0 + (int64_t) timedmode::kPromotionPhaseSamples * (int64_t) timedgrid::kRoundUs,
                  1, kOffUs, last_msgid + 1);
    EXPECT_NEAR((double) (disp.gridState().anchor_us - anchor_before), (double) kOffUs, 100.0);
    EXPECT_EQ(lif.rearmRequests(), rearms + 1u) << "and the move re-arms the windows";
}

TEST_F(RealNodeFixture, AdmitFrame_AnAddressedFrameLetsAStaleNodeAskForItsGridAgain) {
    auto login = pack_login_op(/*msgid=*/1, kMtNonce);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/2);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_TRUE(disp.timedRxEnabledForTest());
    ASSERT_EQ(disp.gridSyncRequests(), 0u);

    // Well past the published resyncMaxS (350 s) with nothing correcting the anchor.
    (void) drain_acks(disp);
    proto_sim_timer_advance_us(400'000'000);
    auto f = encrypted_sysop(disp, /*msgid=*/3, CLIENT_OPERATION__CMD_STATUS);
    disp.onReceiveNew(f.data(), static_cast<int>(f.size()));
    EXPECT_GE(drain_acks(disp), 1) << "precondition: the frame was admitted and acked";
    EXPECT_EQ(disp.gridSyncRequests(), 1u)
        << "per addressed frame: no timer, no extra wake -- the frame IS the trigger";
}

TEST_F(RealNodeFixture, AdmitFrame_AControlFrameNeverFeedsThePhaseFitUnlessItIsAPing) {
    holdSessionAndArmTest(disp, /*counter_on=*/true);
    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/3);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);
    const uint32_t n0 = disp.phaseStats().n;
    int64_t mark = disp.expectedT0Us() + timedgrid::kRoundUs;

    // A non-degrading MAC_CONFIG that nonetheless carries a seq above the ping
    // high-water mark, placed on the mark. Only a PING is sequenced by `seq`.
    MacControl mc = MAC_CONTROL__INIT;
    mc.kind = MAC_CONTROL__KIND__MAC_CONFIG;
    mc.seq  = 50;
    DlMsg inner;
    inner.cmd_case = DL_MACCONTROL;
    inner.maccontrol = &mc;
    auto cfg = encrypt_op(disp, inner, /*msgid=*/5000, kMtNonce, 0, /*on_mark=*/true);
    admit_deliver_on_mark(disp, cfg, mark);
    EXPECT_EQ(disp.phaseStats().n, n0)
        << "a MAC_CONFIG is Stale for timing purposes whatever seq it carries";

    // CONTROL: an ordinary placed frame on the next mark IS a sample.
    mark += timedgrid::kRoundUs;
    auto ok = encrypted_sysop(disp, /*msgid=*/4, CLIENT_OPERATION__CMD_STATUS);
    admit_deliver_on_mark(disp, ok, mark);
    EXPECT_EQ(disp.phaseStats().n, n0 + 1u);
}

TEST_F(RealNodeFixture, AdmitFrame_APingOnAnUnsequencedLinkIsUnsequencedWhateverTheOldSeq) {
    holdSessionAndArmTest(disp, /*counter_on=*/false);
    auto gs = encrypted_grid_sync(disp, /*slot=*/4, /*msgid=*/3);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_FALSE(disp.macSublayers().counter_enabled);
    disp.mac_ping_seq_hw_ = 100;   // a high-water mark left by an earlier MAC-1-on run
    const uint32_t n0 = disp.phaseStats().n;

    const int64_t mark = disp.expectedT0Us() + timedgrid::kRoundUs;
    auto p = admit_plain_ping(kHubAddr, /*seq=*/1, /*msgid=*/600);
    admit_deliver_on_mark(disp, p, mark);
    EXPECT_EQ(disp.macCounters().ping_rx, 1u);
    EXPECT_EQ(disp.phaseStats().n, n0 + 1u)
        << "with MAC-1 off a ping below the old high-water mark is still Unsequenced, not Stale";
}

TEST_F(RealNodeFixture, AdmitFrame_ANodeWithNoGridNeverAttemptsAPhaseSample) {
    ASSERT_FALSE(disp.gridState().active);
    const uint32_t refused0 = disp.mac0().refusedSinceFix();
    auto f = admit_plain_sysop(kNodeAddr, kHubAddr, kSubnet, /*msgid=*/850, /*on_mark=*/true);
    admit_deliver_on_mark(disp, f, 40'000'000);
    EXPECT_EQ(disp.phaseStats().n, 0u);
    EXPECT_EQ(disp.mac0().refusedSinceFix(), refused0)
        << "with no grid there is nothing to measure against: not even a refused attempt";
}

TEST_F(RealNodeFixture, AdmitFrame_ABeaconIsNotAPhaseSampleEvenWhenAddressedAndPlaced) {
    useSession();   // node N10 (7820192): no plaintext GridSync before a session
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/860);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    ASSERT_TRUE(disp.gridState().active);
    ASSERT_EQ(disp.phaseStats().n, 0u);

    // A beacon addressed to THIS node (not the broadcast) and placed on its mark,
    // for a slot that is not the node's beacon slot, so its handler ignores it.
    // The beacon path has its own bounded sample; the generic commit must skip it.
    DlMsg op;
    DlHdr hdr;
    hdr.destaddress = kNodeAddr; hdr.destsubnet = kSubnet; hdr.senderaddress = kHubAddr;
    hdr.fcnt = 861; hdr.onmark = true;
    op.header = &hdr;
    GridBeacon gb = GRID_BEACON__INIT;
    gb.txround = 5;
    gb.txslot  = 3;   // not the beacon slot (kSlotCount - 1)
    op.cmd_case = DL_GRIDBEACON;
    op.gridbeacon = &gb;
    std::vector<uint8_t> bytes = pack_op(op);

    const int64_t mark = disp.expectedT0Us() + timedgrid::kRoundUs;
    admit_deliver_on_mark(disp, bytes, mark);
    EXPECT_EQ(disp.phaseStats().n, 0u);
}

TEST_F(RealNodeFixture, AdmitFrame_ARecentreCountsAsAnAnchorFixAndClearsTheRefusals) {
    useSession();   // node N10: commands need a session
    disp.setTimedRxEnabled(true);
    disp.setRtcSlowSrc(phase::RtcSlowSrc::Crystal);
    auto g = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/870);
    const int64_t t0 = 40'000'000;
    disp.onReceiveNew(g.data(), static_cast<int>(g.size()),
                      t0 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) g.size()));
    ASSERT_TRUE(disp.gridState().active);

    // One sample far beyond half a pitch from its mark: refused and counted.
    const int64_t mark = gridstate::nextT0Us(disp.gridState(), t0 + (int64_t) timedgrid::kRoundUs);
    auto far = pack_sysop_op(/*msgid=*/871, CLIENT_OPERATION__CMD_STATUS);
    admit_deliver_on_mark(disp, far, mark + 463'000);
    ASSERT_EQ(disp.mac0().refusedSinceFix(), 1u) << "precondition: one refusal on the books";

    // Then the bench case: every frame 11 ms after the mark. The node re-centres.
    const int64_t anchor_before = disp.gridState().anchor_us;
    framesOnMarks(disp, t0 + 4 * (int64_t) timedgrid::kRoundUs,
                  timedmode::kPromotionPhaseSamples, 11'000, 880);
    ASSERT_NEAR((double) (disp.gridState().anchor_us - anchor_before), 11'000.0, 100.0)
        << "precondition: the anchor was re-centred";
    EXPECT_EQ(disp.mac0().refusedSinceFix(), 0u)
        << "a re-centre is an anchor fix: the refusals counted against the old anchor are history";
}

// ---------------------------------------------------------------------------
// Room groups (docs/subnet-groupcast-concept.md): GroupKeyInstall sealed under
// the session, then AUTH = GROUP cover operations under that key.
// ---------------------------------------------------------------------------
namespace {

constexpr uint32_t kGroupKeyId = 0x600DCAFEu;
const std::array<uint8_t, 16> kGroupKey = {0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
                                           0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F};

DlHdr group_unicast_hdr(uint32_t fcnt) {
    DlHdr h;
    h.destaddress   = kNodeAddr;
    h.destsubnet    = kSubnet;
    h.senderaddress = kHubAddr;
    h.fcnt          = fcnt;
    return h;
}

std::vector<uint8_t> pack_group_key(uint32_t fcnt, uint32_t floor, uint32_t key_id = kGroupKeyId,
                                    size_t key_len = 16) {
    DlHdr hdr = group_unicast_hdr(fcnt);
    GroupKeyInstall k = GROUP_KEY_INSTALL__INIT;
    k.group_id   = kSubnet;
    k.key_id     = key_id;
    k.k_gmac.data = const_cast<uint8_t *>(kGroupKey.data());
    k.k_gmac.len  = key_len;
    k.fcnt_floor = floor;
    k.rank       = 1;
    k.size       = 3;
    DlMsg op;
    op.header   = &hdr;
    op.cmd_case = DL_GROUPKEY;
    op.groupkey = &k;
    return pack_op(op);
}

// An AUTH = GROUP frame: broadcast to the group, plaintext body, tag under the
// group key with the key id in the MAC prefix.
std::vector<uint8_t> group_frame(uint32_t fcnt, const DownlinkView &inner, uint32_t key_id = kGroupKeyId,
                                 uint8_t subnet = kSubnet,
                                 uint8_t dst = LoraInterface::broadcastAddressing,
                                 uint32_t burst_idx = 0, uint32_t burst_cnt = 0, bool stamped = false,
                                 uint32_t fire_round = 0, uint32_t fire_off_us = 0) {
    DlHdr h;
    h.destaddress   = dst;
    h.destsubnet    = subnet;
    h.senderaddress = kHubAddr;
    h.fcnt          = fcnt;
    h.burstindex    = burst_idx;
    h.burstcount    = burst_cnt;
    h.firestamped   = stamped;
    h.fireround     = fire_round;
    h.fireoffsetus  = fire_off_us;
    macwire::WireHdr w = dl_wire_hdr(h, inner.cmd_case, macwire::Auth::Group);
    w.flags = macwire::withAuth(macwire::kFlagAckReq | (stamped ? macwire::kFlagStamped : 0), macwire::Auth::Group);
    std::vector<uint8_t> f = proto_sim::v1_plain_frame(w, dl_body(inner));
    std::vector<uint8_t> mi(macwire::kMacInputPrefixBytes);
    macwire::buildMacInputPrefix(mi.data(), /*downlink=*/true, key_id);
    mi.insert(mi.end(), f.begin(), f.end() - macwire::kTagBytes);
    psa_key_id_t kid = PSA_KEY_ID_NULL;
    EXPECT_TRUE(comm_utils_import_cmac_key(kGroupKey.data(), kGroupKey.size(), &kid));
    EXPECT_TRUE(cmac_compute_with_key_id(kid, mi.data(), mi.size(),
                                         f.data() + f.size() - macwire::kTagBytes, macwire::kTagBytes));
    comm_utils_destroy_key(kid);
    return f;
}

std::vector<uint8_t> group_cover(uint32_t fcnt, uint32_t cmd_id, uint32_t key_id = kGroupKeyId,
                                 uint8_t subnet = kSubnet,
                                 uint8_t dst = LoraInterface::broadcastAddressing,
                                 uint32_t burst_idx = 0, uint32_t burst_cnt = 0) {
    LoraCoverOperation covop = LORA_COVER_OPERATION__INIT;
    covop.covop_case = LORA_COVER_OPERATION__COVOP_OPERATION;
    covop.operation  = COV_OPERATION__CMD_OPEN;
    covop.cmd_id     = cmd_id;
    DownlinkView v;
    v.cmd_case  = DL_OPERATION;
    v.operation = &covop;
    return group_frame(fcnt, v, key_id, subnet, dst, burst_idx, burst_cnt);
}

// A group cover op with a common start: the copy is stamped (stamp_round, +0)
// and the command starts `rounds_ahead` rounds after that stamp.
std::vector<uint8_t> group_cover_start(uint32_t fcnt, uint32_t cmd_id, uint32_t stamp_round,
                                       uint32_t rounds_ahead, uint32_t epoch_s = 0,
                                       CovOperation operation = COV_OPERATION__CMD_OPEN,
                                       bool position = false, float pos = 0.5f) {
    LoraCoverOperation covop = LORA_COVER_OPERATION__INIT;
    if (position) {
        covop.covop_case = LORA_COVER_OPERATION__COVOP_POSITION;
        covop.position   = pos;
    } else {
        covop.covop_case = LORA_COVER_OPERATION__COVOP_OPERATION;
        covop.operation  = operation;
    }
    covop.cmd_id          = cmd_id;
    covop.start_round     = (stamp_round + rounds_ahead) & 0xFFFFFFu;
    covop.start_offset_us = 0;
    covop.epoch_s         = epoch_s;
    DownlinkView v;
    v.cmd_case  = DL_OPERATION;
    v.operation = &covop;
    return group_frame(fcnt, v, kGroupKeyId, kSubnet, LoraInterface::broadcastAddressing, 0, 0,
                       /*stamped=*/true, stamp_round, 0);
}

std::vector<uint8_t> unicast_cover(uint32_t fcnt, uint32_t cmd_id, uint32_t floor_fcnt = 0) {
    DlHdr hdr = group_unicast_hdr(fcnt);
    LoraCoverOperation covop = LORA_COVER_OPERATION__INIT;
    covop.floor_fcnt = floor_fcnt;
    covop.covop_case = LORA_COVER_OPERATION__COVOP_OPERATION;
    covop.operation  = COV_OPERATION__CMD_OPEN;
    covop.cmd_id     = cmd_id;
    DlMsg op;
    op.header    = &hdr;
    op.cmd_case  = DL_OPERATION;
    op.operation = &covop;
    return pack_op(op);
}

}  // namespace

struct RoomGroup : RealNodeFixture {
    void feed(std::vector<uint8_t> f) { disp.onReceiveNew(f.data(), static_cast<int>(f.size())); }
    unsigned moves() { return (unsigned) uxQueueMessagesWaiting(disp.rxCmdQueueNew); }
    void drainMoves() {
        blinds_syscmd_base_t c{};
        while (xQueueReceive(disp.rxCmdQueueNew, &c, 0) == pdTRUE) {}
    }
    // A frame with its receive stamp (the default 0 is "unknown"), as on the radio.
    void feedNow(std::vector<uint8_t> f) {
        disp.onReceiveNew(f.data(), static_cast<int>(f.size()), esp_timer_get_time());
    }
    void joinHeld();
    // A session, then the group key installed at session FCNT 2.
    void joinGroup(uint32_t floor = 100) {
        useSession();
        feed(pack_group_key(2, floor));
        ASSERT_EQ(disp.groupLink().keyId(), kGroupKeyId);
        drainTx(disp);
        drainMoves();
    }
    static unsigned count(const std::vector<CmdDispatcher::tx_command_t> &v,
                          blinds_syscmd_base_t cmd, uint32_t arg) {
        unsigned n = 0;
        for (const auto &c : v)
            if (c.cmd == cmd && c.arg == arg) ++n;
        return n;
    }
};

TEST_F(RoomGroup, ASealedInstallIsAdoptedAndAcked) {
    useSession();
    feed(pack_group_key(2, 100));
    EXPECT_EQ(disp.groupLink().keyId(), kGroupKeyId);
    EXPECT_EQ(disp.groupLink().groupId(), kSubnet);
    EXPECT_EQ(disp.groupLink().rank(), 1u);
    EXPECT_EQ(disp.groupLink().size(), 3u);
    EXPECT_EQ(count(drainTx(disp), BlindsStatusCmd::SYSCMD_ACK, 2), 1u);
}

TEST_F(RoomGroup, APlaintextInstallIsRefusedAndAShortKeyIsAnsweredWithAnError) {
    useSession();
    const AutoSeal keep = g_auto_seal;
    g_auto_seal = AutoSeal{};
    feed(pack_group_key(2, 0));
    EXPECT_FALSE(disp.groupLink().holds());
    EXPECT_TRUE(drainTx(disp).empty()) << "a plaintext frame must not make the node transmit";
    g_auto_seal = keep;
    feed(pack_group_key(3, 0, kGroupKeyId, /*key_len=*/8));
    EXPECT_FALSE(disp.groupLink().holds());
    EXPECT_EQ(count(drainTx(disp), BlindsStatusCmd::SYSCMD_ACK_ERROR, 3), 1u);
}

TEST_F(RoomGroup, AGroupCoverOpRunsOnceAndItsAckIsAGroupAck) {
    joinGroup();
    const auto f = group_cover(101, /*cmd_id=*/7);
    feed(f);
    EXPECT_EQ(moves(), 1u);
    auto sent = drainTx(disp);
    EXPECT_EQ(count(sent, BlindsStatusCmd::SYSCMD_GROUP_ACK, 101), 1u);
    EXPECT_EQ(count(sent, BlindsStatusCmd::SYSCMD_ACK, 101), 0u);
    feed(f);   // another copy of the same burst
    EXPECT_EQ(moves(), 1u);
    EXPECT_TRUE(drainTx(disp).empty());
    proto_sim_timer_advance_us(ackcache::kBurstSpanUs + 50'000);
    feed(f);   // a late copy, or a replay: the hub never retries a group counter (I-5)
    EXPECT_EQ(moves(), 1u);
    EXPECT_TRUE(drainTx(disp).empty()) << "no re-ack on the group path: it could only collide";
}

TEST_F(RoomGroup, TheAckOnTheAirNamesTheGroupKey) {
    joinGroup();
    while (disp.runOneTxCommand()) {}
    lif.drain_tx_queue();
    feed(group_cover(101, 7));
    while (disp.runOneTxCommand()) {}
    const auto frames = lif.drain_tx_queue();
    unsigned acks = 0;
    for (const auto &f : frames) {
        macwire::WireHdr h;
        size_t off = 0, len = 0;
        ASSERT_TRUE(macwire::decode(f.data(), f.size(), &h, &off, &len));
        if (h.port != macwire::kPortMac0Mgmt)
            continue;
        std::vector<uint8_t> pt(len);
        uint8_t iv[framecrypto::kCtrBlockBytes];
        framecrypto::buildCtrInitialBlock(kAutoSessionNonce, kNodeAddr, /*downlink=*/false, h.fcnt, 0, iv);
        ASSERT_TRUE(disp.ctrEncryptForTest(iv, f.data() + off, len, pt.data()));
        NodeMacPdu *p = node_mac_pdu__unpack(nullptr, pt.size(), pt.data());
        ASSERT_NE(p, nullptr);
        if (p->pdu_case == NODE_MAC_PDU__PDU_ACK) {
            ++acks;
            EXPECT_EQ(h.acked_fcnt, 101u);
            EXPECT_EQ(p->ack->key_id, kGroupKeyId);
        }
        node_mac_pdu__free_unpacked(p, nullptr);
    }
    EXPECT_EQ(acks, 1u);
}

TEST_F(RoomGroup, FramesForAnotherGroupAnotherKeyOrAUnicastAddressDoNothing) {
    joinGroup();
    feed(group_cover(101, 7, kGroupKeyId + 1));                    // tag under another key id
    feed(group_cover(102, 8, kGroupKeyId, kSubnet + 1));           // another group
    feed(group_cover(103, 9, kGroupKeyId, kSubnet, kNodeAddr));    // not broadcast
    auto bad = group_cover(104, 10);
    bad[bad.size() - 1] ^= 0x01;
    feed(bad);
    EXPECT_EQ(moves(), 0u);
    EXPECT_TRUE(drainTx(disp).empty());
    EXPECT_EQ(disp.groupLink().windowMark(), 100u) << "an unverified frame never moves the window";
}

TEST_F(RoomGroup, WithoutAKeyAGroupFrameIsDropped) {
    useSession();
    feed(group_cover(1, 7));
    EXPECT_EQ(moves(), 0u);
    EXPECT_TRUE(drainTx(disp).empty());
}

TEST_F(RoomGroup, OnlyACoverOperationIsAllowedUnderAGroupKeyAndARefusalLeavesNoTrace) {
    joinGroup();
    DownlinkView v;
    v.cmd_case = DL_SYSOP;
    v.sysop    = CLIENT_OPERATION__CMD_OTA;
    feed(group_frame(101, v));
    EXPECT_EQ(moves(), 0u);
    EXPECT_EQ(uxQueueMessagesWaiting(disp.sysCmdQueueNew), 0u);
    EXPECT_TRUE(drainTx(disp).empty());
    EXPECT_EQ(disp.groupLink().windowMark(), 100u);
    // A case that carries a body: only the allow-list keeps it from the application.
    TimeSync ts = TIME_SYNC__INIT;
    ts.epoch    = 1796320143u;
    v.cmd_case  = DL_TIMESYNC;
    v.timesync  = &ts;
    feed(group_frame(101, v));
    EXPECT_TRUE(drainTx(disp).empty());
    EXPECT_EQ(disp.groupLink().windowMark(), 100u);
    feed(group_cover(101, 7));   // the counter was not consumed
    EXPECT_EQ(moves(), 1u);
}

TEST_F(RoomGroup, TheFloorRefusesOldCountersAndAReinstallNeverLowersIt) {
    joinGroup(/*floor=*/100);
    feed(group_cover(100, 7));
    feed(group_cover(99, 8));
    EXPECT_EQ(moves(), 0u);
    feed(group_cover(150, 9));
    EXPECT_EQ(moves(), 1u);
    drainMoves();
    feed(pack_group_key(3, /*floor=*/10));   // the same key again, with an old floor
    EXPECT_EQ(disp.groupLink().windowMark(), 150u);
    feed(group_cover(150, 12));              // seen
    feed(group_cover(99, 13));               // below the first floor
    EXPECT_EQ(moves(), 0u);
    feed(pack_group_key(4, /*floor=*/200));  // a raised floor closes everything under it
    feed(group_cover(180, 14));
    EXPECT_EQ(moves(), 0u);
    feed(group_cover(201, 15));
    EXPECT_EQ(moves(), 1u);
}

TEST_F(RoomGroup, TheGroupCounterAndTheSessionCounterAreSeparate) {
    joinGroup(/*floor=*/0);
    feed(group_cover(500, 7));
    EXPECT_EQ(moves(), 1u);
    drainMoves();
    feed(unicast_cover(3, 8));   // far below the group counter
    EXPECT_EQ(moves(), 1u);
    drainMoves();
    drainTx(disp);
    feed(group_cover(3, 12));    // the number the session just used
    EXPECT_EQ(moves(), 0u) << "3 is far behind the group window";
    feed(group_cover(501, 13));
    EXPECT_EQ(moves(), 1u);
}

TEST_F(RoomGroup, TheUnicastFallbackOfAnExecutedGroupCommandIsAckedNotRunAgain) {
    joinGroup();
    feed(group_cover(101, /*cmd_id=*/7));
    drainMoves();
    drainTx(disp);
    feed(unicast_cover(3, /*cmd_id=*/7));
    EXPECT_EQ(moves(), 0u);
    EXPECT_EQ(count(drainTx(disp), BlindsStatusCmd::SYSCMD_ACK, 3), 1u);
}

// Command order (D8): a command at or below the last one executed is acked and
// not run, whichever way it arrives.
TEST_F(RoomGroup, AnOlderGroupCommandHeardAfterANewerOneIsAckedNotRun) {
    joinGroup();
    feed(group_cover(101, /*cmd_id=*/9));
    EXPECT_EQ(moves(), 1u);
    drainMoves();
    drainTx(disp);
    feed(group_cover(102, /*cmd_id=*/7));   // overtaken: a late copy of an older command
    EXPECT_EQ(moves(), 0u);
    // Not an OK (review I-1): the hub would count it as done and send no fallback.
    const auto tx = drainTx(disp);
    EXPECT_EQ(count(tx, BlindsStatusCmd::SYSCMD_GROUP_ACK, 102), 0u);
    EXPECT_EQ(count(tx, BlindsStatusCmd::SYSCMD_GROUP_ACK_ERROR, 102), 1u);
    feed(group_cover(103, /*cmd_id=*/10));  // a newer one still runs
    EXPECT_EQ(moves(), 1u);
}

// The same command again (a re-pack under a new counter) is the same decision:
// acknowledged, not run twice.
TEST_F(RoomGroup, TheSameGroupCommandUnderANewCounterIsAckedOkNotRun) {
    joinGroup();
    feed(group_cover(101, /*cmd_id=*/9));
    drainMoves();
    drainTx(disp);
    feed(group_cover(102, /*cmd_id=*/9));
    EXPECT_EQ(moves(), 0u);
    const auto tx = drainTx(disp);
    EXPECT_EQ(count(tx, BlindsStatusCmd::SYSCMD_GROUP_ACK, 102), 1u);
    EXPECT_EQ(count(tx, BlindsStatusCmd::SYSCMD_GROUP_ACK_ERROR, 102), 0u);
}

// The group guard is forgeable (anyone holding the room key), so it must not
// gate the session: an older unicast still runs after a group command. The hub's
// coordinator supersedes a member's pending unicast instead (concept section 14).
TEST_F(RoomGroup, AnOlderUnicastCommandIsNotHeldBackByAGroupCommand) {
    joinGroup();
    feed(group_cover(101, /*cmd_id=*/9));
    drainMoves();
    drainTx(disp);
    feed(unicast_cover(3, /*cmd_id=*/5));
    EXPECT_EQ(moves(), 1u);
    EXPECT_EQ(count(drainTx(disp), BlindsStatusCmd::SYSCMD_ACK, 3), 1u);
}

TEST_F(RoomGroup, AForgedGroupCommandIdCannotShutOutTheSession) {
    joinGroup();
    sys.setAutoMode(false);
    feed(group_cover(101, /*cmd_id=*/0xFFFFFFFFu));   // a key holder's frame
    EXPECT_EQ(moves(), 1u);
    drainMoves();
    drainTx(disp);
    feed(unicast_cover(3, /*cmd_id=*/5));
    EXPECT_EQ(moves(), 1u) << "a unicast cover op still runs";
    EXPECT_EQ(count(drainTx(disp), BlindsStatusCmd::SYSCMD_ACK, 3), 1u);
    drainMoves();

    g_sysop_cmd_id = 6;
    DlHdr hdr = group_unicast_hdr(4);
    DlMsg op;
    op.header   = &hdr;
    op.cmd_case = DL_SYSOP;
    op.sysop    = CLIENT_OPERATION__CMD_MODE_AUTO;
    feed(pack_op(op));
    g_sysop_cmd_id = 0;
    EXPECT_TRUE(sys.getAutoMode()) << "a sysop still runs";

    drainTx(disp);
    feed(group_cover(102, /*cmd_id=*/20));   // the forged id does hold back later group frames
    EXPECT_EQ(moves(), 0u);
    // ...but visibly: an error, so the hub sends the unicast fallback (review I-1).
    const auto tx = drainTx(disp);
    EXPECT_EQ(count(tx, BlindsStatusCmd::SYSCMD_GROUP_ACK, 102), 0u);
    EXPECT_EQ(count(tx, BlindsStatusCmd::SYSCMD_GROUP_ACK_ERROR, 102), 1u);
}

TEST_F(RoomGroup, AnAckQueuedUnderOneKeyIsNotSentUnderAnother) {
    joinGroup();
    while (disp.runOneTxCommand()) {}
    lif.drain_tx_queue();
    feed(group_cover(101, 7));
    // the room's key is replaced before the ack is built; FCNT 101 belonged to the old key
    feed(pack_group_key(3, 0, /*key_id=*/kGroupKeyId + 1));
    ASSERT_EQ(disp.groupLink().keyId(), kGroupKeyId + 1);
    while (disp.runOneTxCommand()) {}
    unsigned acks_for_101 = 0;
    for (const auto &f : lif.drain_tx_queue()) {
        macwire::WireHdr h;
        size_t off = 0, len = 0;
        ASSERT_TRUE(macwire::decode(f.data(), f.size(), &h, &off, &len));
        if (h.ack() && h.acked_fcnt == 101u)
            ++acks_for_101;
    }
    EXPECT_EQ(acks_for_101, 0u) << "it would confirm a frame of the new key";
}

TEST_F(RoomGroup, AnOlderGroupCommandAfterAUnicastOneIsAckedNotRun) {
    joinGroup();
    feed(unicast_cover(3, /*cmd_id=*/12));
    EXPECT_EQ(moves(), 1u);
    drainMoves();
    drainTx(disp);
    feed(group_cover(101, /*cmd_id=*/9));
    EXPECT_EQ(moves(), 0u);
    const auto tx = drainTx(disp);   // overtaken by a newer decision: an error, not an OK (I-1)
    EXPECT_EQ(count(tx, BlindsStatusCmd::SYSCMD_GROUP_ACK, 101), 0u);
    EXPECT_EQ(count(tx, BlindsStatusCmd::SYSCMD_GROUP_ACK_ERROR, 101), 1u);
}

// Ack stagger (D9): after a burst each member's ack waits for its rank's slot.
TEST_F(RoomGroup, AnAckAfterABurstWaitsForItsRankSlot) {
    joinGroup();   // this member is rank 1
    ASSERT_EQ(disp.getReplyNotBeforeUs(), 0);
    feed(group_cover(101, /*cmd_id=*/9, kGroupKeyId, kSubnet, LoraInterface::broadcastAddressing,
                     /*burst_idx=*/5, /*burst_cnt=*/17));
    EXPECT_EQ(moves(), 1u);
    const int64_t end = disp.getBurstEndUs();
    ASSERT_GT(end, nodeclock::nowUs()) << "the burst is still running";
    EXPECT_EQ(disp.getReplyNotBeforeUs(), end + 40'000 + 1 * 50'000);
}

// Review I-6 (F10): a member that hears only the LAST copy processes it after that
// copy's own RxDone, so the burst has already ended by then -- and it must still
// wait for its slot instead of answering in rank 0's.
TEST_F(RoomGroup, AMemberThatHearsOnlyTheLastCopyStillWaitsForItsSlot) {
    joinGroup();   // rank 1
    feed(group_cover(101, /*cmd_id=*/9, kGroupKeyId, kSubnet, LoraInterface::broadcastAddressing,
                     /*burst_idx=*/16, /*burst_cnt=*/17));
    EXPECT_EQ(moves(), 1u);
    const int64_t end = disp.getBurstEndUs();
    ASSERT_LE(end, nodeclock::nowUs()) << "the last copy: the burst is already over";
    EXPECT_EQ(disp.getReplyNotBeforeUs(), end + 40'000 + 1 * 50'000);
}

// HW 2026-12-18: a single placed copy (a STOP) was acked as an ordinary uplink, aimed at the
// node's next mark ~1.4 s later: outside the hub's 400 ms response window every time. It is
// answered one reply margin after it was processed, in the hub's window.
TEST_F(RoomGroup, AnAckOfASingleCopyLeavesOneReplyMarginAfterTheCopy) {
    joinGroup();
    const int64_t before = nodeclock::nowUs();
    feed(group_cover(101, /*cmd_id=*/9));   // no burst
    EXPECT_EQ(moves(), 1u);
    const int64_t nb = disp.getReplyNotBeforeUs();
    EXPECT_GE(nb, before + groupstagger::kReplyMarginUs);
    EXPECT_LT(nb, nodeclock::nowUs() + groupstagger::kReplyMarginUs + 1) << "one margin, not a slot or a mark";
}

TEST(GroupStagger, APlacedCopyIsAnsweredOneReplyMarginAfterNow) {
    EXPECT_EQ(groupstagger::ackPromptUs(1'000'000), 1'040'000);
}

// F11: a room command's move staggers the first in-move publish by the member's rank.
TEST_F(RoomGroup, AGroupCommandThatMovesTheBlindStaggersItsPublishByRank) {
    joinGroup();   // this member is rank 1
    feed(group_cover(101, /*cmd_id=*/7));
    ASSERT_EQ(moves(), 1u);
    ASSERT_EQ(mot.stagger_ranks_.size(), 1u);
    EXPECT_EQ(mot.stagger_ranks_[0], 1u);
    feed(group_cover(101, /*cmd_id=*/7));   // another copy: acked, not run, no second stagger
    EXPECT_EQ(mot.stagger_ranks_.size(), 1u);
}

TEST_F(RoomGroup, AHeldCommandStaggersAtItsReleaseNotAtAccept) {
    joinHeld();
    feedNow(group_cover_start(101, /*cmd_id=*/7, /*stamp_round=*/100, /*rounds_ahead=*/1));
    EXPECT_TRUE(mot.stagger_ranks_.empty()) << "nothing moves at accept";
    proto_sim_timer_advance_us(1'700'000);
    proto_sim_timer_fire_all();
    ASSERT_EQ(moves(), 1u);
    ASSERT_EQ(mot.stagger_ranks_.size(), 1u);
    EXPECT_EQ(mot.stagger_ranks_[0], 1u);
}

TEST_F(RoomGroup, ARefusedGroupCommandStaggersNothing) {
    joinGroup();
    feed(group_cover(101, /*cmd_id=*/0));   // no identity: refused
    EXPECT_TRUE(mot.stagger_ranks_.empty());
}

// D11: the unicast fallback's counter floor shuts the group window behind it.
TEST_F(RoomGroup, TheFallbacksFloorRefusesAJammedGroupFrameThatIsReplayedLater) {
    joinGroup();   // floor 100
    feed(unicast_cover(3, /*cmd_id=*/5, /*floor_fcnt=*/130));
    drainMoves();
    drainTx(disp);
    EXPECT_EQ(disp.groupLink().windowMark(), 130u);
    feed(group_cover(125, /*cmd_id=*/9));   // a frame the hub issued before the fallback
    EXPECT_EQ(moves(), 0u) << "at or below the floor: not run";
    feed(group_cover(131, /*cmd_id=*/9));
    EXPECT_EQ(moves(), 1u) << "a later one still runs";
}

TEST_F(RoomGroup, TheFloorOnlyRisesAndNeedsAHeldKey) {
    joinGroup();
    feed(unicast_cover(3, /*cmd_id=*/5, /*floor_fcnt=*/130));
    feed(unicast_cover(4, /*cmd_id=*/6, /*floor_fcnt=*/110));
    EXPECT_EQ(disp.groupLink().windowMark(), 130u) << "never lowered";
    feed(unicast_cover(5, /*cmd_id=*/7, /*floor_fcnt=*/0));
    EXPECT_EQ(disp.groupLink().windowMark(), 130u) << "0 means no floor stated";
}

TEST_F(RoomGroup, AFloorAloneDoesNotCreateAGroupWindowWithoutAKey) {
    useSession();
    feed(unicast_cover(3, /*cmd_id=*/5, /*floor_fcnt=*/130));
    EXPECT_FALSE(disp.groupLink().holds());
    EXPECT_EQ(disp.groupLink().windowMark(), 0u);
}

TEST(GroupStagger, ASlottedReplySkipsTheRandomBackoffOnlyWhileTheSlotIsRecent) {
    using groupstagger::replyIsSlotted;
    EXPECT_FALSE(replyIsSlotted(0, 1'000'000)) << "no hold was ever set";
    EXPECT_TRUE(replyIsSlotted(1'000'000, 1'000'000)) << "just reached the slot";
    EXPECT_TRUE(replyIsSlotted(1'000'000, 1'400'000));
    EXPECT_FALSE(replyIsSlotted(1'000'000, 1'600'000)) << "a later, unrelated reply backs off as usual";
    EXPECT_TRUE(replyIsSlotted(1'000'000, 900'000)) << "still waiting for the slot";
}

TEST(GroupStagger, RankSetsTheSlotAndItIsCapped) {
    using groupstagger::ackNotBeforeUs;
    EXPECT_EQ(ackNotBeforeUs(1'000'000, 500'000, 0), 1'040'000);
    EXPECT_EQ(ackNotBeforeUs(1'000'000, 500'000, 3), 1'040'000 + 3 * 50'000);
    EXPECT_EQ(ackNotBeforeUs(1'000'000, 500'000, 200), 1'040'000 + 7 * 50'000);
    EXPECT_EQ(ackNotBeforeUs(1'000'000, 1'000'000, 2), 0) << "no burst in progress";
    EXPECT_EQ(ackNotBeforeUs(1'000'000, 2'000'000, 2), 0);
}

TEST_F(RoomGroup, AGroupCommandWithoutAnIdentityIsRefused) {
    joinGroup();
    feed(group_cover(101, /*cmd_id=*/0));
    EXPECT_EQ(moves(), 0u);
    EXPECT_EQ(count(drainTx(disp), BlindsStatusCmd::SYSCMD_GROUP_ACK_ERROR, 101), 1u);
    proto_sim_timer_advance_us(ackcache::kBurstSpanUs + 50'000);
    feed(group_cover(101, 0));
    EXPECT_TRUE(drainTx(disp).empty()) << "a repeated refusal is not answered again (I-5)";
}

TEST_F(RoomGroup, ALoginFromARebootedHubDropsTheGroupKey) {
    joinGroup();
    proto_sim_timer_advance_us(60'000'000);
    g_auto_seal = AutoSeal{};
    feed(pack_login_op(/*msgid=*/1, kAutoSessionNonce + 1, /*hub_rebooted=*/true));
    EXPECT_FALSE(disp.groupLink().holds());
}

// Review N-1: a hold survives a relogin, and the new hub's ids restart low. A command
// older than the one already held is refused, and must not pull the guard back.
TEST_F(RoomGroup, ACommandOlderThanTheHeldOneIsRefusedAndTheGuardStays) {
    joinHeld();
    feedNow(group_cover_start(101, /*cmd_id=*/9, /*stamp_round=*/100, /*rounds_ahead=*/2));
    ASSERT_TRUE(disp.groupHoldPending());
    proto_sim_timer_advance_us(60'000'000);
    g_auto_seal = AutoSeal{};
    feed(pack_login_op(/*msgid=*/1, kAutoSessionNonce + 1, /*hub_rebooted=*/true));
    ASSERT_FALSE(disp.groupLink().holds());
    ASSERT_TRUE(disp.groupHoldPending()) << "a relogin keeps the hold";
    g_auto_seal.disp  = &disp;   // the new session seals what follows
    g_auto_seal.nonce = kAutoSessionNonce + 1;
    feed(pack_group_key(2, /*floor=*/200));
    ASSERT_TRUE(disp.groupLink().holds());
    drainTx(disp);
    feedNow(group_cover_start(201, /*cmd_id=*/3, /*stamp_round=*/100, /*rounds_ahead=*/2));
    const auto tx = drainTx(disp);
    EXPECT_EQ(count(tx, BlindsStatusCmd::SYSCMD_GROUP_ACK_ERROR, 201), 1u) << "refused, not acked";
    EXPECT_EQ(count(tx, BlindsStatusCmd::SYSCMD_GROUP_ACK, 201), 0u);
}

TEST_F(RoomGroup, AQueuedGroupAckIsNotSentOnceTheKeyIsGone) {
    joinGroup();
    while (disp.runOneTxCommand()) {}
    lif.drain_tx_queue();
    feed(group_cover(101, 7));
    feed(pack_group_key(3, 0, /*key_id=*/0, /*key_len=*/0));   // withdrawn before the ack is built
    ASSERT_FALSE(disp.groupLink().holds());
    while (disp.runOneTxCommand()) {}
    unsigned acks_for_101 = 0;
    for (const auto &f : lif.drain_tx_queue()) {
        macwire::WireHdr h;
        size_t off = 0, len = 0;
        ASSERT_TRUE(macwire::decode(f.data(), f.size(), &h, &off, &len));
        if (h.ack() && h.acked_fcnt == 101u)
            ++acks_for_101;
    }
    EXPECT_EQ(acks_for_101, 0u) << "it would read as an ack of session FCNT 101";
}

// ---- the common start: a group command is HELD until its instant (section 15) ----
// The node's clock reads 0 at the start of a test, and a frame arriving at 0 has
// no receive stamp to derive its T0 from; move on first.
void RoomGroup::joinHeld() {
    proto_sim_timer_advance_us(10'000'000);
    joinGroup();
}

TEST_F(RoomGroup, AGroupCommandWithAStartIsAckedAtOnceAndRunsOnlyAtItsInstant) {
    joinHeld();
    feedNow(group_cover_start(101, /*cmd_id=*/7, /*stamp_round=*/100, /*rounds_ahead=*/1));
    EXPECT_EQ(moves(), 0u) << "held: no side effect at receipt";
    EXPECT_EQ(count(drainTx(disp), BlindsStatusCmd::SYSCMD_GROUP_ACK, 101), 1u) << "acked when accepted";
    EXPECT_TRUE(disp.groupHoldPending());
    EXPECT_FALSE(disp.checkQueuesIdle()) << "deep sleep waits for a held start";
    proto_sim_timer_advance_us(1'000'000);
    proto_sim_timer_fire_all();
    EXPECT_EQ(moves(), 0u) << "not yet";
    proto_sim_timer_advance_us(700'000);
    proto_sim_timer_fire_all();
    EXPECT_EQ(moves(), 1u) << "runs at the instant, once";
    proto_sim_timer_advance_us(5'000'000);
    proto_sim_timer_fire_all();
    EXPECT_EQ(moves(), 1u);
}

// Review I-7: with no timer to hold the command, it runs at once (late beats lost)
// and the node does not recurse until the stack is gone.
TEST_F(RoomGroup, AHeldCommandRunsAtOnceWhenTheTimerCannotBeCreated) {
    joinHeld();
    proto_sim_timer_create_fail = 1;
    feedNow(group_cover_start(101, /*cmd_id=*/7, /*stamp_round=*/100, /*rounds_ahead=*/1));
    proto_sim_timer_create_fail = 0;
    EXPECT_EQ(moves(), 1u) << "no timer: started now";
    EXPECT_FALSE(disp.groupHoldPending());
}

// One ack rule for a command with a start (review P5/P6): this member answers in its
// rank's slot of the window that ends a motor lead before the start, whichever copy it
// heard and whether or not a burst is in progress (a placed copy is a single frame).
TEST_F(RoomGroup, AHeldCommandIsAckedInItsRankSlotOfTheWindowThatEndsBeforeTheStart) {
    joinHeld();   // rank 1 of 3
    ASSERT_EQ(disp.getReplyNotBeforeUs(), 0);
    const int64_t before = nodeclock::nowUs();
    feedNow(group_cover_start(101, /*cmd_id=*/7, /*stamp_round=*/100, /*rounds_ahead=*/1));
    const int64_t not_before = disp.getReplyNotBeforeUs();
    ASSERT_NE(not_before, 0);
    // start ~ this copy's T0 + one round; the window (3 members) ends 130 ms before it
    const int64_t want = before + 1'500'000 - 130'000 - groupstagger::listenWindowUs(3) + 40'000 + 1 * 50'000;
    EXPECT_NEAR((double) not_before, (double) want, 150'000.0);
}

// HW 2026-12-18: a STOP is never held, but it may carry the instant of the room's ack window
// (the hub puts it where its last copy's reply window begins). The member stops AT ONCE and
// answers in its rank's slot of that window, like a held start, so the acks of a room do not
// meet the hub's own copies.
TEST_F(RoomGroup, AStopWithAnAckWindowStopsAtOnceAndAnswersInItsRankSlot) {
    joinHeld();   // rank 1 of 3
    const int64_t before = nodeclock::nowUs();
    feedNow(group_cover_start(101, /*cmd_id=*/7, /*stamp_round=*/100, /*rounds_ahead=*/1, /*epoch_s=*/0,
                              COV_OPERATION__CMD_STOP));
    EXPECT_EQ(moves(), 1u) << "stopped now, not held";
    EXPECT_FALSE(disp.groupHoldPending());
    const int64_t want = before + 1'500'000 - 130'000 - groupstagger::listenWindowUs(3) + 40'000 + 1 * 50'000;
    EXPECT_NEAR((double) disp.getReplyNotBeforeUs(), (double) want, 150'000.0);
}

// A copy heard after its window has gone (an earlier copy lost) answers one reply margin from now.
TEST_F(RoomGroup, AStopHeardAfterItsAckWindowAnswersAtOnce) {
    joinHeld();
    const int64_t before = nodeclock::nowUs();
    feedNow(group_cover_start(101, /*cmd_id=*/7, /*stamp_round=*/100, /*rounds_ahead=*/0, /*epoch_s=*/0,
                              COV_OPERATION__CMD_STOP));
    EXPECT_EQ(moves(), 1u);
    const int64_t nb = disp.getReplyNotBeforeUs();
    EXPECT_GE(nb, before + groupstagger::kReplyMarginUs);
    EXPECT_LT(nb, nodeclock::nowUs() + groupstagger::kReplyMarginUs + 1);
}

// HW 2026-12-16 (node 2, Mode B): the receive task sleeps until the next window tick, so a
// held group ack sat in the TX queue for up to a round (1.8 s after receipt, the hub's
// fallback already out) although its instant was ~140 ms away. Queuing a reply that has
// a hold must wake the task, as every other state change the task waits on does.
TEST_F(RoomGroup, AHeldGroupAckWakesTheRadioTaskAndAnOrdinaryReplyDoesNot) {
    joinHeld();
    const uint32_t rearms = lif.rearmRequests();
    feedNow(group_cover_start(101, /*cmd_id=*/7, /*stamp_round=*/100, /*rounds_ahead=*/1));
    ASSERT_GT(disp.getReplyNotBeforeUs(), nodeclock::nowUs());
    ASSERT_TRUE(disp.runOneTxCommand());   // the status command becomes the queued uplink
    EXPECT_EQ(lif.drain_tx_queue().size(), 1u);
    EXPECT_EQ(lif.rearmRequests(), rearms + 1u) << "the held ack is queued and the task must come round";
}

// HW 2026-12-16 (Mode B, start 4 s out): the send task capped the wait for the ack slot at
// 400 ms, so the ack left ~3.5 s early, outside the hub's window. A member now waits as long
// as a command can be held (kMaxHold); only a value beyond that, which no authenticated
// frame can produce, is bounded.
// HW 2026-12-16: with 45 ms slots rank 1's CAD ran into the tail of rank 0's ack (an ack is ~38 ms on
// air and rank 0 leaves a few tens of ms late), reported "channel busy" and backed off 300-500 ms,
// past the hub's window. A slot must hold the ack plus time for the next member's CAD and processing,
// and the largest room's window must fit the hub's response window.
TEST(GroupStagger, ASlotHoldsAnAckAndTheNextMembersCadAndTheLargestRoomFitsTheWindow) {
    const int64_t ack_air_us = (int64_t) loratiming::uplinkTimeOnAirUs(54);   // the largest group ack seen on the air
    EXPECT_GE(groupstagger::kSlotUs, ack_air_us + 10'000)
        << "an ack plus a CAD and a processing tick; a late neighbour is covered by the quick retry (fw 1.1.68)";
    EXPECT_LE(groupstagger::listenWindowUs(6), 400'000) << "the hub's response window (lora_tracker.h)";
}

// fw 1.1.86: a slotted ack that found the channel busy retried 45-64 ms later, inside the NEXT
// member's slot. It now takes its own slot one round later, and the listen window holds that round.
TEST(GroupStagger, ABusySlottedAckTakesItsOwnSlotOneRoundLater) {
    const int64_t round = groupstagger::roundUs(2);
    EXPECT_EQ(round, 2 * groupstagger::kSlotUs);
    EXPECT_EQ(groupstagger::nextRetryUs(1'000'000, 1'004'000, round), 1'000'000 + round);
    EXPECT_EQ(groupstagger::nextRetryUs(1'000'000, 999'000, round), 1'000'000 + round) << "never the same slot again";
    EXPECT_EQ(groupstagger::nextRetryUs(1'000'000, 1'000'000 + round + 5'000, round), 1'000'000 + 2 * round)
        << "a slot already past is skipped, not squeezed into a neighbour's";
    EXPECT_EQ(groupstagger::roundUs(0), 2 * groupstagger::kSlotUs);
}

TEST(GroupStagger, TheListenWindowHoldsTheWholeSecondRound) {
    for (uint8_t n = 2; n <= 3; ++n) {
        const int64_t last_retry_end = groupstagger::kReplyMarginUs + (2 * n - 1) * groupstagger::kSlotUs + groupstagger::kAckAirUs;
        EXPECT_GE(groupstagger::listenWindowUs(n), last_retry_end) << (int) n;
    }
    EXPECT_EQ(groupstagger::listenWindowUs(2), 40'000 + 200'000 + 40'000 + 20'000);
    EXPECT_EQ(groupstagger::listenWindowUs(6), 400'000) << "capped at the hub's response window";
}

TEST(GroupStagger, TheReplyHoldCoversAsLongAsACommandCanBeHeld) {
    using groupstagger::replyHoldMs;
    EXPECT_EQ(replyHoldMs(1'000'000 + 3'700'000, 1'000'000), 3'700);
    EXPECT_EQ(replyHoldMs(1'000'000 + 5'000'000, 1'000'000), 5'000);
    EXPECT_EQ(replyHoldMs(1'000'000 + 60'000'000, 1'000'000), 5'000) << "a bad value cannot stall the radio task";
    EXPECT_EQ(replyHoldMs(1'000'000, 1'000'000), 0);
    EXPECT_EQ(replyHoldMs(500'000, 1'000'000), 0) << "an instant already past";
    EXPECT_EQ(replyHoldMs(0, 1'000'000), 0) << "no hold";
    EXPECT_EQ(groupstagger::kMaxReplyHoldUs, groupstart::kMaxHoldUs);
}

TEST_F(RoomGroup, ACopyAndTheUnicastFallbackOfAHeldCommandAreAckedNotRun) {
    joinHeld();
    feedNow(group_cover_start(101, 7, 100, 1));
    drainTx(disp);
    feedNow(group_cover_start(102, 7, 100, 1));   // same command, another frame
    feed(unicast_cover(3, 7));
    EXPECT_EQ(moves(), 0u);
    proto_sim_timer_advance_us(1'700'000);
    proto_sim_timer_fire_all();
    EXPECT_EQ(moves(), 1u) << "the command ran once";
}

TEST_F(RoomGroup, ANewerUnicastCommandCancelsTheHold) {
    joinHeld();
    feedNow(group_cover_start(101, 7, 100, 1));
    feed(unicast_cover(3, 8));
    EXPECT_EQ(moves(), 1u) << "the unicast runs now";
    drainMoves();
    proto_sim_timer_advance_us(2'000'000);
    proto_sim_timer_fire_all();
    EXPECT_EQ(moves(), 0u) << "the held command was cancelled";
    EXPECT_FALSE(disp.groupHoldPending());
}

TEST_F(RoomGroup, ALocalButtonCancelsTheHold) {
    joinHeld();
    feedNow(group_cover_start(101, 7, 100, 1));
    disp.setMotorCommand(MOTCMD_STOP);
    proto_sim_timer_advance_us(2'000'000);
    proto_sim_timer_fire_all();
    EXPECT_EQ(moves(), 0u);
}

TEST_F(RoomGroup, ALaterGroupCommandReplacesTheHold) {
    joinHeld();
    feedNow(group_cover_start(101, 7, 100, 1, 0, COV_OPERATION__CMD_OPEN));
    feedNow(group_cover_start(102, 8, 100, 2, 0, COV_OPERATION__CMD_CLOSE));
    proto_sim_timer_advance_us(1'700'000);
    proto_sim_timer_fire_all();
    EXPECT_EQ(moves(), 0u) << "the first instant passes without a move";
    proto_sim_timer_advance_us(1'500'000);
    proto_sim_timer_fire_all();
    ASSERT_EQ(moves(), 1u);
    blinds_syscmd_base_t c{};
    ASSERT_EQ(xQueueReceive(disp.rxCmdQueueNew, &c, 0), pdTRUE);
    EXPECT_TRUE(c == BlindsOpCmd::SYSCMD_CLOSE) << "the replacement ran";
}

TEST_F(RoomGroup, AStopIsNeverHeld) {
    joinHeld();
    feedNow(group_cover_start(101, 7, 100, 2, 0, COV_OPERATION__CMD_STOP));
    EXPECT_EQ(moves(), 1u);
}

TEST_F(RoomGroup, AStartTooFarAheadIsRefusedAndTheGuardStaysPut) {
    joinHeld();
    feedNow(group_cover_start(101, 7, 100, /*rounds_ahead=*/5));   // 7.5 s: beyond the 5 s hold limit
    EXPECT_EQ(moves(), 0u);
    EXPECT_EQ(count(drainTx(disp), BlindsStatusCmd::SYSCMD_GROUP_ACK_ERROR, 101), 1u);
    EXPECT_FALSE(disp.groupHoldPending()) << "nothing is held";
    feed(unicast_cover(3, 7));   // the fallback of the same command still runs
    EXPECT_EQ(moves(), 1u);
}

TEST_F(RoomGroup, AStartLongPastIsRefusedAsAReplay) {
    joinHeld();
    proto_sim_timer_advance_us(20'000'000);
    // the stamp says round 100, the start round 98: three seconds in the past
    LoraCoverOperation covop = LORA_COVER_OPERATION__INIT;
    covop.covop_case = LORA_COVER_OPERATION__COVOP_OPERATION;
    covop.operation  = COV_OPERATION__CMD_OPEN;
    covop.cmd_id = 7;
    covop.start_round = 98;
    DownlinkView v;
    v.cmd_case = DL_OPERATION;
    v.operation = &covop;
    feedNow(group_frame(101, v, kGroupKeyId, kSubnet, LoraInterface::broadcastAddressing, 0, 0, true, 100, 0));
    EXPECT_EQ(moves(), 0u);
    EXPECT_EQ(count(drainTx(disp), BlindsStatusCmd::SYSCMD_GROUP_ACK_ERROR, 101), 1u);
}

TEST_F(RoomGroup, AnInvalidHeldPositionIsRefusedAtAccept) {
    joinHeld();
    feedNow(group_cover_start(101, 7, 100, 1, 0, COV_OPERATION__CMD_OPEN, /*position=*/true, 1.5f));
    EXPECT_EQ(count(drainTx(disp), BlindsStatusCmd::SYSCMD_GROUP_ACK_ERROR, 101), 1u);
    proto_sim_timer_advance_us(2'000'000);
    proto_sim_timer_fire_all();
    EXPECT_EQ(moves(), 0u);
}

TEST_F(RoomGroup, AHeldPositionSetsTheTargetOnlyAtItsInstant) {
    joinHeld();
    feedNow(group_cover_start(101, 7, 100, 1, 0, COV_OPERATION__CMD_OPEN, /*position=*/true, 0.25f));
    EXPECT_EQ(moves(), 0u);
    EXPECT_EQ(mot.target_position(), 0.0f) << "no side effect on the motor at receipt";
    proto_sim_timer_advance_us(1'700'000);
    proto_sim_timer_fire_all();
    EXPECT_EQ(moves(), 1u);
    EXPECT_EQ(mot.target_position(), 0.25f) << "the target is set at the instant";
}

TEST_F(RoomGroup, ANodeWithAWallClockRefusesAStaleFrameAndAcceptsAFreshOne) {
    useSession();
    auto ts = pack_timesync_op(/*msgid=*/10, /*epoch=*/1787000000ULL, /*utcoffset=*/7200);
    feed(ts);
    ASSERT_TRUE(CmdDispatcher::isClockValid());
    feed(pack_group_key(3, 100));
    drainTx(disp);
    drainMoves();
    struct timeval tv;
    gettimeofday(&tv, nullptr);
    feedNow(group_cover_start(101, 7, 100, 1, (uint32_t) tv.tv_sec + 120));
    EXPECT_EQ(count(drainTx(disp), BlindsStatusCmd::SYSCMD_GROUP_ACK_ERROR, 101), 1u) << "two minutes off";
    feedNow(group_cover_start(102, 7, 100, 1, 0));
    EXPECT_EQ(count(drainTx(disp), BlindsStatusCmd::SYSCMD_GROUP_ACK_ERROR, 102), 1u) << "no epoch at all";
    feedNow(group_cover_start(103, 7, 100, 1, (uint32_t) tv.tv_sec));
    EXPECT_EQ(count(drainTx(disp), BlindsStatusCmd::SYSCMD_GROUP_ACK, 103), 1u);
}

// A STOP halts the blind whatever the node's wall clock says; a move is refused.
TEST_F(RoomGroup, AStopIsNeverRefusedForItsEpoch) {
    useSession();
    feed(pack_timesync_op(/*msgid=*/10, /*epoch=*/1787000000ULL, /*utcoffset=*/7200));
    ASSERT_TRUE(CmdDispatcher::isClockValid());
    feed(pack_group_key(3, 100));
    drainTx(disp);
    drainMoves();
    struct timeval tv;
    gettimeofday(&tv, nullptr);
    feedNow(group_cover_start(101, 7, 100, 0, (uint32_t) tv.tv_sec + 300, COV_OPERATION__CMD_STOP));
    const auto tx = drainTx(disp);
    EXPECT_EQ(count(tx, BlindsStatusCmd::SYSCMD_GROUP_ACK_ERROR, 101), 0u) << "a STOP is not refused";
    EXPECT_EQ(moves(), 1u) << "and it stops the blind";
}

// The drive edge, not the release, is the start: the hold lets go one motor lead early.
TEST_F(RoomGroup, TheHeldCommandIsReleasedOneMotorLeadBeforeItsStartInstant) {
    joinHeld();
    const auto f = group_cover_start(101, 7, 100, 1);
    const int64_t rx_us = esp_timer_get_time();
    const int64_t start_local =
        loratiming::t0FromRxDoneUs(rx_us, static_cast<uint32_t>(f.size())) + 1'500'000;
    feedNow(f);
    const int64_t release = start_local - groupstart::kMotorLeadUs;
    EXPECT_NEAR(static_cast<double>(proto_sim_timer_last_once_us), static_cast<double>(release - rx_us), 100.0)
        << "the one-shot is armed for the release, not for the start";
    proto_sim_timer_advance_us(release - 20'000 - rx_us);
    proto_sim_timer_fire_all();
    EXPECT_EQ(moves(), 0u) << "20 ms before the release";
    proto_sim_timer_advance_us(40'000);
    proto_sim_timer_fire_all();
    EXPECT_EQ(moves(), 1u) << "20 ms after the release, and well before the start instant";
    EXPECT_LT(esp_timer_get_time(), start_local);
}

// 2026-12-24: the group ack goes ahead of every other uplink.
TEST_F(RoomGroup, AGroupAckOvertakesAStatusCommandAlreadyQueuedAndOnlyItTakesTheSlot) {
    joinGroup();
    while (disp.runOneTxCommand()) {}
    lif.drain_tx_queue();
    disp.sendPosition();                       // a motor report, not yet built
    feed(group_cover(101, 7));
    EXPECT_TRUE(disp.groupAckDue());
    ASSERT_TRUE(disp.runOneTxCommand());
    EXPECT_EQ(lif.tx_classes(), std::vector<TxClass>{TxClass::GroupAck});
    ASSERT_TRUE(disp.runOneTxCommand());
    EXPECT_EQ(lif.tx_classes(), (std::vector<TxClass>{TxClass::GroupAck, TxClass::Yielding}));
    disp.noteGroupAckDequeued();
    EXPECT_FALSE(disp.groupAckDue());
    lif.drain_tx_queue();
}

TEST_F(RoomGroup, AFrameThatGaveWayIsBuiltAgainBehindTheGroupAck) {
    joinGroup();
    while (disp.runOneTxCommand()) {}
    lif.drain_tx_queue();
    feed(group_cover(101, 7));
    disp.requeueUplink(UplinkOrigin{BlindsStatusCmd::SYSCMD_POSITION, 0, 0});
    while (disp.runOneTxCommand()) {}
    EXPECT_EQ(lif.tx_classes(), (std::vector<TxClass>{TxClass::GroupAck, TxClass::Yielding}));
    lif.drain_tx_queue();
}

TEST_F(RoomGroup, ARegisterNeverGivesWayAndALostAckStopsHoldingTheOthersBack) {
    joinGroup();
    while (disp.runOneTxCommand()) {}
    lif.drain_tx_queue();
    feed(group_cover(101, 7));
    feed(pack_group_key(3, 0, /*key_id=*/0, /*key_len=*/0));   // withdrawn: no group ack gets built
    EXPECT_TRUE(disp.groupAckDue());
    while (disp.runOneTxCommand()) {}
    EXPECT_FALSE(disp.groupAckDue());
    lif.drain_tx_queue();

    feed(pack_group_key(4, 101));
    feed(group_cover(102, 8));
    EXPECT_TRUE(disp.groupAckDue());
    proto_sim_timer_advance_us(5'000'000);
    EXPECT_FALSE(disp.groupAckDue()) << "a deadline, not a flag";
    while (disp.runOneTxCommand()) {}
    lif.drain_tx_queue();

    disp.sendRegister();   // last: it abandons the session
    while (disp.runOneTxCommand()) {}
    EXPECT_EQ(lif.tx_classes(), std::vector<TxClass>{TxClass::Fixed});
    lif.drain_tx_queue();
}

TEST_F(RoomGroup, TheFrameThatOpensASessionNeverGivesWay) {
    useSession();
    auto login = pack_login_op(/*msgid=*/1, /*nonce=*/0xC0FFEE01u);
    disp.onReceiveNew(login.data(), static_cast<int>(login.size()));
    lif.drain_tx_queue();
    disp.sendPosition();
    disp.sendPosition();
    while (disp.runOneTxCommand()) {}
    const auto classes = lif.tx_classes();
    ASSERT_GE(classes.size(), 2u);
    EXPECT_EQ(classes.front(), TxClass::Fixed) << "it alone carries the node nonce";
    EXPECT_EQ(classes.back(), TxClass::Yielding);
    lif.drain_tx_queue();
}

// ---------------------------------------------------------------------------
// The rate from stamped frames: a restarted node need not wait for two beacons.
// ---------------------------------------------------------------------------

namespace {
// `count` stamped frames, 5 s of hub time apart, at a node clock `ppm` fast.
void driftingFrames(CmdDispatcherTestPeer &disp, uint32_t first_msgid, uint32_t first_round,
                    int count, int ppm) {
    const gridstate::State at_start = disp.gridState();
    for (int i = 0; i < count; ++i) {
        const uint32_t round = first_round + (uint32_t) i * 4;   // 6 s apart
        auto f = pack_stamped_sysop(first_msgid + (uint32_t) i, round, 463'000);
        gridstate::State truth = at_start;
        truth.rate_ppb = ppm * 1000;
        const int64_t t0 = gridstate::t0ForHubInstantUs(truth, round, 463'000);
        const int64_t rx = t0 + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) f.size());
        disp.onReceiveNew(f.data(), static_cast<int>(f.size()), rx);
    }
}
}  // namespace

TEST_F(RealNodeFixture, StampedFramesTeachTheRateOverFiveMinutesAndKeepThePhaseSamples) {
    useSession();
    // Stamped, so a beacon has a reference it could learn against.
    deliverStampedGridSync(disp, 740, /*err_us=*/0);
    ASSERT_TRUE(disp.gridState().active);

    driftingFrames(disp, 741, 20, 10, 10);           // 54 s: too short to say
    EXPECT_EQ(disp.clockRatePpbForTest(), 0);
    driftingFrames(disp, 751, 220, 4, 10);           // five and a half minutes
    EXPECT_NEAR(disp.clockRatePpbForTest(), 10000, 500);
    EXPECT_EQ(disp.gridState().rate_ppb, disp.clockRatePpbForTest());
    EXPECT_GE(disp.phaseStats().n, 14u) << "a better rate must not discard the evidence";
    EXPECT_EQ(disp.phaseStats().outside_guard, 0u);

    // The grid now predicts the next frame, two minutes on.
    driftingFrames(disp, 760, 320, 1, 10);
    EXPECT_LE(std::abs(disp.phaseStats().last_us), 200);

    // A beacon that reads 2 ms early (as the first hardware beacon did against the
    // stamped frames) must not be taken for drift since the GridSync.
    const int32_t learned = disp.clockRatePpbForTest();
    const uint32_t bslot  = disp.gridState().params.beacon_slot;
    auto bc = build_grid_beacon(466, bslot, 800);
    gridstate::State early = disp.gridState();
    early.anchor_us -= 2000;
    disp.onReceiveNew(bc.data(), static_cast<int>(bc.size()),
                      rx_for_truth(early, 466, (uint32_t) bc.size()));
    EXPECT_EQ(disp.clockRatePpbForTest(), learned);
}

TEST_F(RealNodeFixture, TheSampleThatSetsTheRateIsRestatedAgainstIt) {
    useSession();
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/740);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    const gridstate::State truth_grid = disp.gridState();
    int i = 0;
    for (; i < 60 && disp.clockRatePpbForTest() == 0; ++i) {
        const uint32_t round = 20 + (uint32_t) i * 4;
        auto f = pack_stamped_sysop(741 + (uint32_t) i, round, 463'000);
        gridstate::State truth = truth_grid;
        truth.rate_ppb = 10000;
        const int64_t rx = gridstate::t0ForHubInstantUs(truth, round, 463'000)
                         + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) f.size());
        disp.onReceiveNew(f.data(), static_cast<int>(f.size()), rx);
    }
    ASSERT_NE(disp.clockRatePpbForTest(), 0);
    EXPECT_LE(std::abs(disp.phaseStats().last_us), 100)
        << "3 ms of drift belonged to the old rate";
}

TEST_F(RealNodeFixture, ANewGridSyncStartsTheRateFitAgain) {
    useSession();
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/740);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    driftingFrames(disp, 741, 20, 10, 10);
    auto again = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/760);
    disp.onReceiveNew(again.data(), static_cast<int>(again.size()));
    driftingFrames(disp, 761, 220, 4, 10);
    EXPECT_EQ(disp.clockRatePpbForTest(), 0)
        << "a restarted hub has a new time axis: old points do not belong to it";
}

TEST(RateFit, ALineThroughJitterIsBelievedOnlyWhenItIsGoodEnough) {
    ratefit::Fit fit;
    int32_t ppb = 0;
    int64_t off = 0;
    const int64_t jitter[] = {100, -80, 50, -100, 90, -40, 20, -60};
    for (int i = 0; i < 16; ++i) {
        const int64_t x = 1'000'000'000LL + i * 24'000'000LL;   // six minutes
        fit.add(x, 5'000 + (x - 1'000'000'000LL) / 100'000 /* +10 ppm */ + jitter[i % 8]);
    }
    ASSERT_TRUE(fit.estimate(1'090'000'000LL, ppb, off));
    EXPECT_NEAR(ppb, 10000, 1500);
    EXPECT_NEAR(off, 5'900, 150);

    ratefit::Fit noisy;
    for (int i = 0; i < 16; ++i)
        noisy.add(i * 6'000'000LL, (i % 2 ? 2'000 : -2'000) + i);
    EXPECT_FALSE(noisy.estimate(0, ppb, off)) << "2 ms of scatter cannot give 1.5 ppm in 90 s";
    ratefit::Fit scattered;
    for (int i = 0; i < 16; ++i)
        scattered.add(i * 24'000'000LL, (i % 2 ? 2'000 : -2'000) + i);
    EXPECT_FALSE(scattered.estimate(0, ppb, off)) << "nor in six minutes with this few";

    ratefit::Fit short_run;
    for (int i = 0; i < 16; ++i)
        short_run.add(i * 1'000'000LL, i * 10);
    EXPECT_FALSE(short_run.estimate(0, ppb, off)) << "15 s is no span for a rate";

    fit.add(1'000'000'000LL + ratefit::kMaxSpanUs + 1, 0);
    EXPECT_EQ(fit.n(), 1u) << "old points are dropped: the crystal follows temperature";
}

TEST(PhaseRebase, SamplesFollowThePredictionAndAreDroppedIfTheyLeaveTheGuard) {
    phase::Stats s;
    phase::commit(s, phase::Sample{1500, 0}, 14080);
    phase::commit(s, phase::Sample{2500, 0}, 14080);
    phase::rebase(s, 2000, 14080);
    EXPECT_EQ(s.n, 2u);
    EXPECT_EQ(s.min_us, -500);
    EXPECT_EQ(s.max_us, 500);
    EXPECT_EQ(s.last_us, 500);
    EXPECT_EQ(s.mean_us(), 0);
    phase::rebase(s, 20000, 14080);
    EXPECT_EQ(s.n, 0u);
}

// ---------------------------------------------------------------------------
// The beacon tracking loop: one beacon corrects only part of what it measured.
// ---------------------------------------------------------------------------

namespace {
// A settled node: a grid, and three beacons on it, so the rate is acquired.
void settleOnThreeBeacons(CmdDispatcherTestPeer &disp) {
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/900);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    const gridstate::State truth = disp.gridState();
    for (uint32_t i = 1; i <= 3; ++i) {
        auto b = build_grid_beacon(233 * i, truth.params.beacon_slot, i);
        disp.onReceiveNew(b.data(), static_cast<int>(b.size()),
                          rx_for_truth(truth, 233 * i, (uint32_t) b.size()));
    }
}

// A beacon `late_us` after this node's mark; returns how far that mark moved.
int64_t beaconLate(CmdDispatcherTestPeer &disp, uint32_t round, uint32_t msgid, int64_t late_us) {
    const int64_t before = gridstate::beaconT0ForRound(disp.gridState(), round);
    auto b = build_grid_beacon(round, disp.gridState().params.beacon_slot, msgid);
    const int64_t rx = before + late_us + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) b.size());
    disp.onReceiveNew(b.data(), static_cast<int>(b.size()), rx);
    return gridstate::beaconT0ForRound(disp.gridState(), round) - before;
}
}  // namespace

TEST_F(RealNodeFixture, AcquisitionTakesEachBeaconWholeUntilTheRateIsMeasured) {
    useSession();
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/900);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    gridstate::State truth = disp.gridState();
    truth.rate_ppb = 3000;   // about 1 ms a beacon: small enough to be jitter
    for (uint32_t i = 1; i <= 2; ++i) {
        auto b = build_grid_beacon(233 * i, truth.params.beacon_slot, i);
        disp.onReceiveNew(b.data(), static_cast<int>(b.size()),
                          rx_for_truth(truth, 233 * i, (uint32_t) b.size()));
    }
    EXPECT_NEAR(disp.clockRatePpbForTest(), 3000, 20);
    EXPECT_NEAR(gridstate::beaconT0ForRound(disp.gridState(), 466),
                gridstate::beaconT0ForRound(truth, 466), 20);
}

TEST_F(RealNodeFixture, ASettledNodeTakesOnlyPartOfOneBeaconsError) {
    useSession();
    settleOnThreeBeacons(disp);
    ASSERT_EQ(disp.clockRatePpbForTest(), 0);
    EXPECT_NEAR(beaconLate(disp, 932, 3, 500), 250, 2) << "half the offset";
    EXPECT_NEAR(disp.clockRatePpbForTest(), 1430 / 8, 3) << "an eighth of the rate";
}

TEST_F(RealNodeFixture, ASettledNodeTakesALargeErrorWhole) {
    useSession();
    settleOnThreeBeacons(disp);
    EXPECT_NEAR(beaconLate(disp, 932, 3, 5000), 5000, 2);
    EXPECT_NEAR(disp.clockRatePpbForTest(), 14306, 20);
}

TEST_F(RealNodeFixture, ARateFromStampedFramesCountsAsSettled) {
    useSession();
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/740);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    driftingFrames(disp, 741, 20, 14, 10);
    driftingFrames(disp, 755, 220, 4, 10);
    ASSERT_NE(disp.clockRatePpbForTest(), 0);
    EXPECT_NEAR(beaconLate(disp, 466, 800, 600), 300, 2);
}

TEST_F(RealNodeFixture, AnAnchorTakenOnAnUnsettledClockIsReplacedWhole) {
    useSession();
    settleOnThreeBeacons(disp);
    nodeclock::setSettledForTest(false);
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/950);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    nodeclock::setSettledForTest(true);
    EXPECT_NEAR(beaconLate(disp, 932, 3, 1500), 1500, 2);
}

TEST_F(RealNodeFixture, TheFirstBeaconAfterANewTimeSyncCorrectsTheOffsetAndNotTheRate) {
    useSession();
    settleOnThreeBeacons(disp);
    // Stamped, as the hub sends it: the node has a rate span from this frame on.
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/950, timedgrid::kSlotCount,
                              timedgrid::kSlotPitchUs, 0, kNodeAddr, /*stamp_round=*/699);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    EXPECT_NEAR(beaconLate(disp, 932, 3, 1200), 1200, 2) << "the anchor rested on one frame";
    EXPECT_EQ(disp.clockRatePpbForTest(), 0) << "that frame's error is not clock drift";
    EXPECT_NEAR(beaconLate(disp, 1165, 4, 500), 250, 2) << "from then on it tracks again";
    EXPECT_NEAR(disp.clockRatePpbForTest(), 1430 / 8, 3);
}

TEST_F(RealNodeFixture, TheSamplesMoveWithTheAnchorTheFirstBeaconCorrects) {
    useSession();
    settleOnThreeBeacons(disp);
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/950);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    auto f = pack_stamped_sysop(951, 850, 463'000);
    const int64_t rx = gridstate::t0ForHubInstantUs(disp.gridState(), 850, 463'000) + 1200
                     + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) f.size());
    disp.onReceiveNew(f.data(), static_cast<int>(f.size()), rx);
    ASSERT_EQ(disp.phaseStats().n, 1u);
    beaconLate(disp, 932, 3, 1200);
    EXPECT_NEAR(disp.phaseStats().min_us, 0, 5) << "the earlier sample is on the corrected anchor";
}

TEST_F(RealNodeFixture, TheOffsetOneBeaconLeftBehindIsNotTakenForDriftByTheNext) {
    useSession();
    settleOnThreeBeacons(disp);
    beaconLate(disp, 932, 3, 1500);                       // half taken: 750 us stay behind
    ASSERT_NEAR(disp.clockRatePpbForTest(), 4292 / 8, 3);
    // The same hub as before, 1500 us late: the node's mark has since moved 750 + 187 us.
    beaconLate(disp, 1165, 4, 563);
    EXPECT_NEAR(disp.clockRatePpbForTest(), 536 - 535 / 8, 5) << "563 - 750 left behind is drift the other way";
}

TEST_F(RealNodeFixture, ALargeErrorAfterAHalfStepDoesNotOvershootTheRate) {
    useSession();
    settleOnThreeBeacons(disp);
    beaconLate(disp, 932, 3, 1500);
    beaconLate(disp, 1165, 4, 2500);
    EXPECT_NEAR(disp.clockRatePpbForTest(), 536 + 5007, 10) << "750 of the 2500 us were already known";
}

TEST_F(RealNodeFixture, ARateNeedsFiveMinutesOfStampedFrames) {
    useSession();
    auto gs = build_grid_sync(/*enable=*/true, /*slot=*/4, /*msgid=*/740);
    disp.onReceiveNew(gs.data(), static_cast<int>(gs.size()));
    driftingFrames(disp, 741, 10, 10, 10);
    driftingFrames(disp, 751, 140, 4, 10);      // 217 s from the first
    EXPECT_EQ(disp.clockRatePpbForTest(), 0);
    driftingFrames(disp, 755, 220, 4, 10);      // 337 s
    EXPECT_NEAR(disp.clockRatePpbForTest(), 10000, 500);
}

TEST(TrackLoop, AConstantRateErrorIsTakenUpOverSeveralBeacons) {
    // 3 ppm over 349.5 s is 1049 us a beacon, below the step limit.
    constexpr double kSpanS = 349.5;
    double offset = 0.0, rate = 0.0;       // the estimate, us and ppm
    double truth = 0.0, err = 0.0;
    for (int i = 0; i < 16; ++i) {
        truth += 3.0 * kSpanS;
        const double predicted = offset + rate * kSpanS;
        err = truth - predicted;
        const int32_t residual = (int32_t) (err / kSpanS * 1000.0);
        offset = predicted + (double) trackloop::offsetStepUs((int64_t) err, false);
        rate  += trackloop::rateStepPpb(residual, (int64_t) err, false) / 1000.0;
    }
    EXPECT_LT(std::abs(err), 100.0);
    EXPECT_NEAR(rate, 3.0, 0.2);
}

TEST(TrackLoop, JitterHardlyMovesTheRate) {
    constexpr double kSpanS = 349.5;
    double offset = 0.0, rate = 0.0, worst = 0.0;   // the true ones are zero
    for (int i = 0; i < 40; ++i) {
        const double measured  = (i % 2) ? 500.0 : -500.0;
        const double predicted = offset + rate * kSpanS;
        const double err       = measured - predicted;
        offset = predicted + (double) trackloop::offsetStepUs((int64_t) err, false);
        rate  += trackloop::rateStepPpb((int32_t) (err / kSpanS * 1000.0), (int64_t) err, false) / 1000.0;
        worst = std::max(worst, std::abs(rate));
    }
    EXPECT_LT(worst, 0.6) << "one-for-one, the same beacons swing it by several ppm";
}
