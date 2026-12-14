// S8: the hub side of MAC wire format v1 (docs/mac-wire-format.md).
//
// Part 1:
//   * HubWire: routing, body packing, cmd_id, the uplink decode into the
//     hub-internal view (HubFrames.h);
//   * conformance with the node-owned shared vectors (MacWireVectors.h): the
//     hub's own framing + MAC-0 restamp + copy sealer produce the vector bytes
//     and tags, and the hub's verify/decrypt/decode accept the vector uplinks;
//   * the sim's independent mbedtls implementation agrees with the vectors too.
// Part 2 drives the real listener end to end over v1.

#include "esphome/components/lora_client/lora_client.h"
#include "esphome/components/lora_tracker/lora_tracker.h"
#include "esphome/components/homeassistant/time/homeassistant_time.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"

#include "blinds.pb-c.h"
#include "HubWire.h"
#include "HubLinkSecurity.h"
#include "MacHdrCodec.h"
#include "MacWire.h"
#include "MacWireVectors.h"
#include "DeliveryPolicy.h"
#include "../../../local_components/lora_tracker/burst_frame.h"

#include "sim/sim_clock.h"
#include "sim/sim_radio.h"
#include "sim/crypto.h"

#include <psa/crypto.h>
#include "ClassAWindows.h"
#include "LoraTiming.h"
#include <gtest/gtest.h>

#include <cstring>
#include <string>
#include <vector>

using esphome::lora_tracker::LORAClient;
using esphome::lora_tracker::LORATracker;
using esphome::time::RealTimeClock;
namespace mv = macwire_vectors;

namespace {

constexpr uint64_t kMac = 0xE08CFE5F9EC4ULL;

using Bytes = std::vector<uint8_t>;
Bytes B(const uint8_t *p, size_t n) { return Bytes(p, p + n); }

const mv::Vector &vec(const char *name) {
    for (size_t i = 0; i < mv::kVectorCount; ++i)
        if (std::string(mv::kVectors[i].name) == name)
            return mv::kVectors[i];
    ADD_FAILURE() << "no vector " << name;
    return mv::kVectors[0];
}

psa_key_id_t importKey(const uint8_t k[16], bool cmac) {
    EXPECT_EQ(psa_crypto_init(), PSA_SUCCESS);
    psa_key_attributes_t a = PSA_KEY_ATTRIBUTES_INIT;
    if (cmac) {
        psa_set_key_usage_flags(&a, PSA_KEY_USAGE_SIGN_MESSAGE | PSA_KEY_USAGE_VERIFY_MESSAGE);
        psa_set_key_algorithm(&a, PSA_ALG_AT_LEAST_THIS_LENGTH_MAC(PSA_ALG_CMAC, 8));
    } else {
        psa_set_key_usage_flags(&a, PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT);
        psa_set_key_algorithm(&a, PSA_ALG_CTR);
    }
    psa_set_key_type(&a, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&a, 128);
    psa_key_id_t id = PSA_KEY_ID_NULL;
    EXPECT_EQ(psa_import_key(&a, k, 16, &id), PSA_SUCCESS);
    return id;
}

mac2::KeyPair vectorKeys() { return {importKey(mv::kKEnc, false), importKey(mv::kKMac, true)}; }

// The vector session (K_enc/K_mac, session id) installed for the node, as a
// LOGIN + session-opening uplink would leave it. Forgotten on destruction.
struct VectorSession {
    explicit VectorSession(uint8_t peer = mv::kNodeAddr) : peer_(peer) {
        auto &st = mac2::LinkSecurity::hub().store();
        st.setSessionId(peer, mv::kSessionId);
        st.install(peer, mv::kSessionId, vectorKeys());
    }
    ~VectorSession() { mac2::LinkSecurity::hub().store().forget(peer_); }
    uint8_t peer_;
};

// The vector K_auth swapped in for the hub's derived one, swapped back after.
struct VectorAuthKey {
    VectorAuthKey() : mine_(importKey(mv::kKAuth, true)) {
        old_ = mac2::LinkSecurity::hub().swapAuthKeyForTest(mine_);
    }
    ~VectorAuthKey() {
        mac2::LinkSecurity::hub().swapAuthKeyForTest(old_);
        psa_destroy_key(mine_);
    }
    psa_key_id_t mine_, old_{PSA_KEY_ID_NULL};
};

// The protected v1 framing of the listener, and the Control slot (cmd_id).
struct V1Probe : LORAClient {
    using esphome::lora_tracker::LORAListener::v1_frame_;
    using esphome::lora_tracker::LORAListener::v1_login_frame_;
    using esphome::lora_tracker::LORAListener::v1_demote_frame_;
    using esphome::lora_tracker::LORAListener::ctl;
    using esphome::lora_tracker::LORAListener::ctl_cmd_;
    using esphome::lora_tracker::LORAListener::do_login_and_arm_retry_;
    using esphome::lora_tracker::LORAListener::schedule_startup_login_;
};
V1Probe &P(LORAClient &r) { return static_cast<V1Probe &>(r); }

struct Hub {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    LORATracker tracker;
    LORAClient rol;
    RealTimeClock time;
    Hub(uint8_t addr = mv::kNodeAddr, uint8_t subnet = 0x02) {
        EXPECT_EQ(psa_crypto_init(), PSA_SUCCESS);
        esphome::shim_hooks::set_active_clock(&clock);
        esphome::shim_hooks::reset_nvs();
        esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
        rol.set_name("rol");
        rol.set_short_address(addr);
        rol.set_subnet_address(subnet);
        rol.set_sleep_duration(21600);
        rol.set_address(kMac);
        time.set_now(0, true);
        rol.set_time(&time);
        tracker.register_client(&rol);
    }
    ~Hub() {
        esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
        esphome::shim_hooks::set_active_clock(nullptr);
    }
};

// MAC-0's per-copy work, with the vector's copy position and stamp: the real
// WireBurstFrame and the frame's own sealer (exactly what sendPacketBurst does).
Bytes restampLike(const Bytes &frame, const mv::Vector &v, const mac2::FrameSeal &seal) {
    mac0::WireBurstFrame fr(frame.data(), frame.size());
    EXPECT_TRUE(fr.ok());
    fr.setBurst(v.burst_cnt, (v.flags & macwire::kFlagOnMark) != 0);
    fr.setIndex(v.burst_idx);
    if (v.flags & macwire::kFlagStamped)
        fr.setFireStamp(true, v.fire_round, v.fire_offset_us);
    uint64_t binding = seal.binding();
    if (fr.encrypted())
        EXPECT_TRUE(fr.seal(&mac2::LinkSecurity::copySealerV1, &binding));
    Bytes out(fr.packedSize());
    fr.packInto(out.data());
    return out;
}

} // namespace

// ===========================================================================
// HubWire
// ===========================================================================

TEST(HubWireRoute, EveryAckedDeliveryAndOnlyThoseAskForAMacAck) {
    // Spec 2.5: ACK_REQ on every Acked delivery -- Control (cover op, sysop),
    // Config (ScheduleConfig), Mac (GridSync); never on a Fire push or a stream.
    struct Row { hubframes::DownCase c; uint8_t port; bool ack; };
    const Row rows[] = {
        {hubframes::DL_OPERATION,    macwire::kPortApp,      true},
        {hubframes::DL_SYSOP,        macwire::kPortApp,      true},
        {hubframes::DL_SCHEDULE,     macwire::kPortApp,      true},
        {hubframes::DL_CLIENTCONFIG, macwire::kPortApp,      true},   // sealed only (D1)
        {hubframes::DL_COVERCONFIG,  macwire::kPortApp,      true},
        {hubframes::DL_TIMESYNC,     macwire::kPortApp,      false},
        {hubframes::DL_GRIDSYNC,     macwire::kPortMac0Mgmt, true},
        {hubframes::DL_MODETEST,     macwire::kPortMac0Mgmt, false},
        {hubframes::DL_MACCONTROL,   macwire::kPortMac0Mgmt, false},
        {hubframes::DL_GRIDBEACON,   macwire::kPortMac0Mgmt, false},
        {hubframes::DL_GRIDDEMOTE,   macwire::kPortMac0Mgmt, false},
    };
    for (const Row &r : rows) {
        const hubwire::Route got = hubwire::routeDownlink(r.c);
        EXPECT_TRUE(got.ok) << r.c;
        EXPECT_EQ(got.port, r.port) << r.c;
        EXPECT_EQ(got.ack_req, r.ack) << r.c;
    }
    // ...which is exactly what the delivery policies say (DeliveryPolicy.h).
    using deliverypolicy::Mode;
    struct P2 { hubframes::DownCase c; const deliverypolicy::Policy &p; };
    const P2 pol[] = {
        {hubframes::DL_OPERATION,    deliverypolicy::kCoverPolicy},
        {hubframes::DL_SYSOP,        deliverypolicy::kSysopPolicy},
        {hubframes::DL_SCHEDULE,     deliverypolicy::kSchedulePolicy},
        {hubframes::DL_GRIDSYNC,     deliverypolicy::kGridSyncPolicy},
        {hubframes::DL_TIMESYNC,     deliverypolicy::kTimeSyncPolicy},
        // Sealed only: the bootstrap plaintext push (kConfigPushPolicy, no
        // session) goes without ACK_REQ -- HubSession::frame ANDs it with seal.
        {hubframes::DL_CLIENTCONFIG, deliverypolicy::kConfigAckedPolicy},
        {hubframes::DL_COVERCONFIG,  deliverypolicy::kConfigAckedPolicy},
    };
    for (const P2 &x : pol)
        EXPECT_EQ(hubwire::routeDownlink(x.c).ack_req, x.p.mode == Mode::Acked) << x.c;
}

TEST(HubWireRoute, LoginAndNoCommandHaveNoAppOrMacBody) {
    EXPECT_FALSE(hubwire::routeDownlink(hubframes::DL_LOGIN).ok);
    EXPECT_FALSE(hubwire::routeDownlink(hubframes::DL_NOT_SET).ok);
}

TEST(HubWireBody, ACoverOpCarriesItsCmdIdAndTheCallersMessageIsUntouched) {
    hubframes::Down op{};
    LoraCoverOperation covop = LORA_COVER_OPERATION__INIT;
    covop.covop_case = LORA_COVER_OPERATION__COVOP_POSITION;
    covop.position   = 0.25f;
    op.cmd_case  = hubframes::DL_OPERATION;
    op.operation = &covop;
    uint8_t buf[64];
    size_t len = 0;
    ASSERT_TRUE(hubwire::packDownlinkBody(&op, 7, buf, sizeof(buf), &len));
    const mv::Vector &v = vec("cover_op");
    EXPECT_EQ(B(buf, len), B(v.body, v.body_len))
        << "the vector's body: HubAppPdu.operation{position 0.25, cmd_id 7}";
    EXPECT_EQ(covop.cmd_id, 0u) << "the caller's message must not be modified";
}

TEST(HubWireBody, ASysopBecomesSysopCmdWithItsCmdId) {
    hubframes::Down op{};
    op.cmd_case = hubframes::DL_SYSOP;
    op.sysop    = CLIENT_OPERATION__CMD_OTA;
    uint8_t buf[32];
    size_t len = 0;
    ASSERT_TRUE(hubwire::packDownlinkBody(&op, 300, buf, sizeof(buf), &len));
    const mv::Vector &v = vec("sysop_ota");
    EXPECT_EQ(B(buf, len), B(v.body, v.body_len));
}

TEST(HubWireBody, AMacCommandIsAHubMacPduAndAFireCommandHasNoCmdId) {
    hubframes::Down op{};
    MacControl mc = MAC_CONTROL__INIT;
    mc.kind = MAC_CONTROL__KIND__MAC_PING;
    mc.seq = 75;
    mc.wantecho = true;
    op.cmd_case   = hubframes::DL_MACCONTROL;
    op.maccontrol = &mc;
    uint8_t buf[32];
    size_t len = 0;
    ASSERT_TRUE(hubwire::packDownlinkBody(&op, 999, buf, sizeof(buf), &len));
    const mv::Vector &v = vec("mac_ping_plain");
    EXPECT_EQ(B(buf, len), B(v.body, v.body_len)) << "cmd_id is ignored outside Control";

    TimeSync ts = TIME_SYNC__INIT;
    op.cmd_case = hubframes::DL_TIMESYNC;
    op.timesync = &ts;
    ASSERT_TRUE(hubwire::packDownlinkBody(&op, 999, buf, sizeof(buf), &len));
    HubAppPdu *app = hub_app_pdu__unpack(nullptr, len, buf);
    ASSERT_NE(app, nullptr);
    EXPECT_EQ(app->pdu_case, HUB_APP_PDU__PDU_TIMESYNC);
    hub_app_pdu__free_unpacked(app, nullptr);
}

TEST(HubWireBody, RefusesWhatHasNoBodyOrDoesNotFit) {
    hubframes::Down op{};
    uint8_t buf[4];
    size_t len = 0;
    EXPECT_FALSE(hubwire::packDownlinkBody(&op, 0, buf, sizeof(buf), &len)) << "no command";
    LoraCoverOperation covop = LORA_COVER_OPERATION__INIT;
    covop.covop_case = LORA_COVER_OPERATION__COVOP_POSITION;
    covop.position   = 0.5f;
    op.cmd_case  = hubframes::DL_OPERATION;
    op.operation = &covop;
    EXPECT_FALSE(hubwire::packDownlinkBody(&op, 7, buf, sizeof(buf), &len)) << "4 B is too small";
    op.operation = nullptr;
    uint8_t big[64];
    EXPECT_FALSE(hubwire::packDownlinkBody(&op, 7, big, sizeof(big), &len)) << "no operation";
}

TEST(HubWireAssemble, HeaderBodyAndTagRoomOrNothing) {
    macwire::WireHdr h;
    h.flags = macwire::withAuth(macwire::kFlagAckReq, macwire::Auth::Session);
    h.dst = 0x12; h.src = 1; h.subnet = 2; h.fcnt = 9; h.port = macwire::kPortApp;
    const uint8_t body[3] = {1, 2, 3};
    Bytes f;
    ASSERT_TRUE(hubwire::assemble(h, body, sizeof(body), &f));
    ASSERT_EQ(f.size(), 12u + 3u + 8u);
    EXPECT_EQ(f[0], macwire::kVersion);
    EXPECT_EQ(Bytes(f.begin() + 12, f.begin() + 15), B(body, 3));
    EXPECT_EQ(Bytes(f.end() - 8, f.end()), Bytes(8, 0)) << "tag room, zero until sealed";
    Bytes big(250, 0xAB);
    EXPECT_FALSE(hubwire::assemble(h, big.data(), big.size(), &f)) << "past 255 B";
    h.port = 9;
    EXPECT_FALSE(hubwire::assemble(h, body, 3, &f)) << "not encodable";
}

TEST(HubWireUplink, EachPortDecodesAsItsOwnMessage) {
    {   // PORT 2: NodeAppPdu.position
        const mv::Vector &v = vec("position_uplink");
        macwire::WireHdr h;
        h.port = macwire::kPortApp; h.src = 0x12; h.fcnt = 10;
        hubwire::Uplink u;
        ASSERT_TRUE(u.parse(h, v.body, v.body_len));
        ASSERT_EQ(u.view()->proto_case, hubframes::UL_POSITION);
        EXPECT_FLOAT_EQ(u.view()->position->position, 1.0f);
        EXPECT_EQ(u.view()->header->senderaddress, 0x12u);
        EXPECT_EQ(u.view()->header->fcnt, 10u) << "FCNT is the msgid";
    }
    {   // PORT 0: MacAck needs FLAGS.ACK; ACKED_FCNT becomes ack_msg_id
        const mv::Vector &v = vec("mac_ack");
        macwire::WireHdr h;
        h.port = macwire::kPortMac0Mgmt;
        hubwire::Uplink u;
        EXPECT_FALSE(u.parse(h, v.body, v.body_len)) << "a MacAck without FLAGS.ACK";
        h.flags = macwire::kFlagAck;
        h.acked_fcnt = 7;
        ASSERT_TRUE(u.parse(h, v.body, v.body_len));
        ASSERT_EQ(u.view()->proto_case, hubframes::UL_ACK);
        EXPECT_EQ(u.view()->ack->ack_fcnt, 7u);
        ASSERT_NE(u.view()->ack->phase, nullptr) << "the phase report still rides on the ack";
    }
    {   // PORT 1: ClientRegister
        const mv::Vector &v = vec("register");
        macwire::WireHdr h;
        h.port = macwire::kPortSession;
        hubwire::Uplink u;
        ASSERT_TRUE(u.parse(h, v.body, v.body_len));
        ASSERT_EQ(u.view()->proto_case, hubframes::UL_REGISTER);
        EXPECT_TRUE(u.view()->register_->needs_config);
    }
}

TEST(HubWireUplink, AHubBodyOrGarbageOrAnEmptyCaseIsRefused) {
    macwire::WireHdr h;
    h.port = macwire::kPortApp;
    hubwire::Uplink u;
    const uint8_t garbage[] = {0xFF, 0xFF, 0xFF};
    EXPECT_FALSE(u.parse(h, garbage, sizeof(garbage)));
    EXPECT_FALSE(u.parse(h, nullptr, 0)) << "an empty NodeAppPdu has no case";
    h.port = macwire::kPortMac0Mgmt;
    const mv::Vector &gs = vec("grid_sync_copy3");   // a HubMacPdu: case 21 is not a node case
    EXPECT_FALSE(u.parse(h, gs.body, gs.body_len));
}

TEST(HubWireUplink, TheSessionOpeningNonceReachesTheHeaderView) {
    macwire::WireHdr h;
    h.flags = macwire::kFlagSessionOpening;
    h.node_nonce = 0x0BADCAFE;
    hubframes::Hdr lh;
    hubwire::toHdr(h, &lh);
    EXPECT_EQ(lh.sessionnonce, 0x0BADCAFEu);
    h.flags = 0;
    hubwire::toHdr(h, &lh);
    EXPECT_EQ(lh.sessionnonce, 0u) << "only a SESSION_OPENING frame carries it";
}

// ===========================================================================
// Shared vectors: the hub produces the same bytes and tags
// ===========================================================================

TEST(MacWireVectorsHub, LoginIsFramedAndKAuthTaggedPerCopy) {
    VectorAuthKey auth;
    Hub hub;
    const mv::Vector &v = vec("login");
    LoginMsg *login = login_msg__unpack(nullptr, v.body_len, v.body);
    ASSERT_NE(login, nullptr);
    esphome::lora_tracker::DeliveryFrame f;
    ASSERT_TRUE(P(hub.rol).v1_login_frame_(*login, v.fcnt, &f));
    login_msg__free_unpacked(login, nullptr);
    EXPECT_TRUE(f.seal.sealed && f.seal.kauth) << "MAC-0 must recompute the tag per copy";
    EXPECT_EQ(restampLike(f.bytes, v, f.seal), B(v.frame, v.frame_len));
}

TEST(MacWireVectorsHub, CoverOpSealedStampedOnMark) {
    VectorSession s;
    Hub hub;
    const mv::Vector &v = vec("cover_op");
    P(hub.rol).ctl_cmd_.generation = 7;   // cmd_id = the Control slot's generation
    hubframes::Down op{};
    LoraCoverOperation covop = LORA_COVER_OPERATION__INIT;
    covop.covop_case = LORA_COVER_OPERATION__COVOP_POSITION;
    covop.position   = 0.25f;
    op.cmd_case  = hubframes::DL_OPERATION;
    op.operation = &covop;
    esphome::lora_tracker::DeliveryFrame f;
    ASSERT_TRUE(P(hub.rol).v1_frame_(&op, v.fcnt, /*encrypt=*/true, &f));
    EXPECT_TRUE(f.seal.sealed);
    EXPECT_FALSE(f.seal.kauth);
    // As packed (before any restamp) the frame already carries a valid tag.
    uint8_t tag[8];
    proto_sim::v1_tag(mv::kKMac, true, mv::kSessionId, f.bytes.data(), f.bytes.size() - 8, tag);
    EXPECT_EQ(B(tag, 8), Bytes(f.bytes.end() - 8, f.bytes.end()));
    EXPECT_EQ(restampLike(f.bytes, v, f.seal), B(v.frame, v.frame_len));
}

// A room-group frame (AUTH = GROUP): the hub's own framing, group seal, MAC-0 restamp
// and per-copy sealer produce the node's vector bytes and tag.
TEST(MacWireVectorsHub, GroupCoverOpSealedStampedAndRetaggedPerCopy) {
    const mv::Vector &v = vec("group_cover_op");
    ASSERT_EQ(psa_crypto_init(), PSA_SUCCESS);
    ASSERT_TRUE(mac2::LinkSecurity::hub().installGroupKey(v.subnet, mv::kGroupKeyId, mv::kKGroup));
    LoraCoverOperation covop = LORA_COVER_OPERATION__INIT;
    covop.covop_case = LORA_COVER_OPERATION__COVOP_POSITION;
    covop.position   = 0.25f;
    Bytes frame;
    ASSERT_TRUE(hubwire::assembleGroupCover(v.subnet, mv::kHubAddr, v.fcnt, &covop, 7, &frame));
    mac2::FrameSeal seal;
    ASSERT_EQ(mac2::LinkSecurity::hub().sealGroupFrameV1(frame.data(), frame.size(), &seal),
              mac2::LinkSecurity::Seal::Ok);
    EXPECT_TRUE(seal.sealed && seal.group && !seal.kauth);
    // As packed it already carries a valid tag (no stamp, copy 0 of 1).
    uint8_t tag[8];
    proto_sim::v1_tag(mv::kKGroup, true, mv::kGroupKeyId, frame.data(), frame.size() - 8, tag);
    EXPECT_EQ(B(tag, 8), Bytes(frame.end() - 8, frame.end()));
    // The binding survives its trip through MAC-0 (a u64) intact.
    const mac2::FrameSeal back = mac2::FrameSeal::fromBinding(seal.binding());
    EXPECT_TRUE(back.sealed && back.group && !back.kauth);
    EXPECT_EQ(back.peer, v.subnet);
    EXPECT_EQ(back.key_epoch, mv::kGroupKeyId);
    EXPECT_EQ(restampLike(frame, v, seal), B(v.frame, v.frame_len));
    mac2::LinkSecurity::hub().removeGroupKey(v.subnet);
}

TEST(MacWireV1Group, ACopyIsRetaggedOnlyUnderTheKeyItWasSealedWith) {
    const mv::Vector &v = vec("group_cover_op");
    auto &sec = mac2::LinkSecurity::hub();
    ASSERT_EQ(psa_crypto_init(), PSA_SUCCESS);
    ASSERT_TRUE(sec.installGroupKey(v.subnet, mv::kGroupKeyId, mv::kKGroup));
    LoraCoverOperation covop = LORA_COVER_OPERATION__INIT;
    covop.covop_case = LORA_COVER_OPERATION__COVOP_POSITION;
    covop.position   = 0.25f;
    Bytes frame;
    ASSERT_TRUE(hubwire::assembleGroupCover(v.subnet, mv::kHubAddr, v.fcnt, &covop, 7, &frame));
    mac2::FrameSeal seal;
    ASSERT_EQ(sec.sealGroupFrameV1(frame.data(), frame.size(), &seal), mac2::LinkSecurity::Seal::Ok);
    uint64_t binding = seal.binding();
    mac::MacHdr copy;
    copy.dst = macwire::kBroadcast; copy.subnet = v.subnet; copy.fcnt = v.fcnt;
    uint8_t tag[8];
    EXPECT_TRUE(mac2::LinkSecurity::copySealerV1(&binding, copy, frame.data(), frame.size() - 8, tag));

    mac::MacHdr other = copy;
    other.subnet = v.subnet + 1;
    EXPECT_FALSE(mac2::LinkSecurity::copySealerV1(&binding, other, frame.data(), frame.size() - 8, tag))
        << "a copy of another room's frame";
    other = copy;
    other.dst = 0x12;
    EXPECT_FALSE(mac2::LinkSecurity::copySealerV1(&binding, other, frame.data(), frame.size() - 8, tag))
        << "a unicast copy is never a group copy";

    // Rotation: the new key makes every copy of the old frame stale, none is tagged.
    ASSERT_TRUE(sec.installGroupKey(v.subnet, mv::kGroupKeyId + 1, mv::kKGroup));
    EXPECT_FALSE(mac2::LinkSecurity::copySealerV1(&binding, copy, frame.data(), frame.size() - 8, tag));
    sec.removeGroupKey(v.subnet);
    EXPECT_EQ(sec.groupKeyId(v.subnet), 0u);
    Bytes again;
    ASSERT_TRUE(hubwire::assembleGroupCover(v.subnet, mv::kHubAddr, v.fcnt, &covop, 7, &again));
    mac2::FrameSeal none;
    EXPECT_EQ(sec.sealGroupFrameV1(again.data(), again.size(), &none), mac2::LinkSecurity::Seal::NoKey);
    EXPECT_FALSE(none.sealed);
}

TEST(MacWireV1Group, OnlyAGroupFrameForTheBroadcastAddressIsSealedAsOne) {
    const mv::Vector &v = vec("group_cover_op");
    auto &sec = mac2::LinkSecurity::hub();
    ASSERT_EQ(psa_crypto_init(), PSA_SUCCESS);
    ASSERT_TRUE(sec.installGroupKey(v.subnet, mv::kGroupKeyId, mv::kKGroup));
    LoraCoverOperation covop = LORA_COVER_OPERATION__INIT;
    covop.covop_case = LORA_COVER_OPERATION__COVOP_POSITION;
    covop.position   = 0.25f;
    Bytes frame;
    mac2::FrameSeal seal;
    EXPECT_FALSE(hubwire::assembleGroupCover(v.subnet, mv::kHubAddr, 0, &covop, 7, &frame)) << "FCNT 0";
    EXPECT_FALSE(hubwire::assembleGroupCover(v.subnet, mv::kHubAddr, 1, nullptr, 7, &frame));
    // A session frame handed to the group sealer is refused, tag untouched.
    ASSERT_TRUE(hubwire::assembleGroupCover(v.subnet, mv::kHubAddr, 1, &covop, 7, &frame));
    Bytes unicast = frame;
    unicast[2] = 0x12;   // DST
    EXPECT_EQ(sec.sealGroupFrameV1(unicast.data(), unicast.size(), &seal), mac2::LinkSecurity::Seal::Failed);
    Bytes sessionAuth = frame;
    sessionAuth[1] = (uint8_t)((sessionAuth[1] & 0x1F) | (1u << 5));   // AUTH = SESSION
    EXPECT_EQ(sec.sealGroupFrameV1(sessionAuth.data(), sessionAuth.size(), &seal), mac2::LinkSecurity::Seal::Failed);
    EXPECT_FALSE(seal.sealed);
    // A spent counter is refused.
    Bytes spent;
    ASSERT_TRUE(hubwire::assembleGroupCover(v.subnet, mv::kHubAddr, macwire::kFcntLimit, &covop, 7, &spent));
    EXPECT_EQ(sec.sealGroupFrameV1(spent.data(), spent.size(), &seal), mac2::LinkSecurity::Seal::FcntSpent);
    sec.removeGroupKey(v.subnet);
}

TEST(MacWireVectorsHub, SysopOtaCarriesItsCmdId) {
    VectorSession s;
    Hub hub;
    const mv::Vector &v = vec("sysop_ota");
    P(hub.rol).ctl_cmd_.generation = 300;
    hubframes::Down op{};
    op.cmd_case = hubframes::DL_SYSOP;
    op.sysop    = CLIENT_OPERATION__CMD_OTA;
    esphome::lora_tracker::DeliveryFrame f;
    ASSERT_TRUE(P(hub.rol).v1_frame_(&op, v.fcnt, true, &f));
    EXPECT_EQ(restampLike(f.bytes, v, f.seal), B(v.frame, v.frame_len));
}

TEST(MacWireVectorsHub, GridSyncCopyThreeOfABurst) {
    VectorSession s;
    Hub hub;
    const mv::Vector &v = vec("grid_sync_copy3");
    HubMacPdu *pdu = hub_mac_pdu__unpack(nullptr, v.body_len, v.body);
    ASSERT_NE(pdu, nullptr);
    ASSERT_EQ(pdu->pdu_case, HUB_MAC_PDU__PDU_GRIDSYNC);
    hubframes::Down op{};
    op.cmd_case = hubframes::DL_GRIDSYNC;
    op.gridsync = pdu->gridsync;
    esphome::lora_tracker::DeliveryFrame f;
    ASSERT_TRUE(P(hub.rol).v1_frame_(&op, v.fcnt, true, &f));
    hub_mac_pdu__free_unpacked(pdu, nullptr);
    EXPECT_EQ(restampLike(f.bytes, v, f.seal), B(v.frame, v.frame_len));
}

TEST(MacWireVectorsHub, PlaintextPingAndDemoteAreUntagged) {
    Hub hub;
    {
        const mv::Vector &v = vec("mac_ping_plain");
        hubframes::Down op{};
        MacControl mc = MAC_CONTROL__INIT;
        mc.kind = MAC_CONTROL__KIND__MAC_PING;
        mc.seq = 75;
        mc.wantecho = true;
        op.cmd_case   = hubframes::DL_MACCONTROL;
        op.maccontrol = &mc;
        esphome::lora_tracker::DeliveryFrame f;
        ASSERT_TRUE(P(hub.rol).v1_frame_(&op, v.fcnt, /*encrypt=*/false, &f));
        EXPECT_FALSE(f.seal.sealed);
        EXPECT_EQ(f.bytes, B(v.frame, v.frame_len)) << "as packed: burst 0/0, no tag";
    }
    {
        const mv::Vector &v = vec("grid_demote");
        esphome::lora_tracker::DeliveryFrame f;
        ASSERT_TRUE(P(hub.rol).v1_demote_frame_(&f));
        EXPECT_EQ(restampLike(f.bytes, v, f.seal), B(v.frame, v.frame_len));
    }
}

TEST(MacWireVectorsHub, NoSessionMeansPlaintextAndASpentFcntIsRefused) {
    Hub hub;
    hubframes::Down op{};
    TimeSync ts = TIME_SYNC__INIT;
    op.cmd_case = hubframes::DL_TIMESYNC;
    op.timesync = &ts;
    esphome::lora_tracker::DeliveryFrame f;
    ASSERT_TRUE(P(hub.rol).v1_frame_(&op, 5, /*encrypt=*/true, &f));
    EXPECT_EQ(macwire::authOf(f.bytes[1]), macwire::Auth::None)
        << "no session id for the node: plaintext, the pre-session rule";

    VectorSession s;
    hub.rol.clearFcntReloginForTest();
    EXPECT_FALSE(P(hub.rol).v1_frame_(&op, macwire::kFcntLimit, true, &f));
    EXPECT_TRUE(f.bytes.empty());
    EXPECT_TRUE(hub.rol.fcntReloginPendingForTest()) << "FCNT bit 31: a fresh session";
}

TEST(MacWireVectorsHub, UplinksVerifyDecryptAndDecode) {
    auto &sec = mac2::LinkSecurity::hub();
    mac2::KeyPair kp = vectorKeys();
    for (const char *name : {"session_opening_beacon", "mac_ack", "position_uplink"}) {
        const mv::Vector &v = vec(name);
        ASSERT_EQ(sec.verifyUplinkV1(mv::kSessionId, kp, v.frame, v.frame_len),
                  mac2::LinkSecurity::Verify::Ok) << name;
        macwire::WireHdr h;
        size_t off = 0, blen = 0;
        ASSERT_TRUE(macwire::decode(v.frame, v.frame_len, &h, &off, &blen));
        mac::MacHdr mh;
        machdr::fromWireHdr(h, &mh);
        Bytes pt(blen);
        ASSERT_TRUE(sec.decryptUplink(mh, mv::kSessionId, kp, v.frame + off, blen, pt.data()));
        EXPECT_EQ(pt, B(v.body, v.body_len)) << name;
        hubwire::Uplink u;
        EXPECT_TRUE(u.parse(h, pt.data(), pt.size())) << name;

        Bytes bad = B(v.frame, v.frame_len);
        bad[macwire::kOffFcnt + 3] ^= 1;   // any header byte is covered
        EXPECT_EQ(sec.verifyUplinkV1(mv::kSessionId, kp, bad.data(), bad.size()),
                  mac2::LinkSecurity::Verify::BadTag) << name;
        EXPECT_EQ(sec.verifyUplinkV1(mv::kSessionId + 1, kp, v.frame, v.frame_len),
                  mac2::LinkSecurity::Verify::BadTag) << "the session id binds the tag";
    }
    mac2::LinkSecurity::destroy(kp);
}

TEST(MacWireVectorsHub, RegisterVerifiesUnderKAuthAndOnlyAsAnUplink) {
    VectorAuthKey auth;
    auto &sec = mac2::LinkSecurity::hub();
    const mv::Vector &v = vec("register");
    EXPECT_TRUE(sec.verifyAuthFrameV1(/*downlink=*/false, v.frame, v.frame_len));
    EXPECT_FALSE(sec.verifyAuthFrameV1(/*downlink=*/true, v.frame, v.frame_len))
        << "the direction byte binds the tag";
    Bytes bad = B(v.frame, v.frame_len);
    bad[12] ^= 0x80;   // a body byte
    EXPECT_FALSE(sec.verifyAuthFrameV1(false, bad.data(), bad.size()));
    const mv::Vector &l = vec("login");
    EXPECT_TRUE(sec.verifyAuthFrameV1(true, l.frame, l.frame_len));
    const mv::Vector &p = vec("position_uplink");
    EXPECT_FALSE(sec.verifyAuthFrameV1(false, p.frame, p.frame_len)) << "AUTH = SESSION is not K_AUTH";
}

TEST(MacWireVectorsHub, ACopyForAnotherNodeOrAfterReloginIsNotTagged) {
    VectorSession s;
    Hub hub;
    const mv::Vector &v = vec("cover_op");
    hubframes::Down op{};
    LoraCoverOperation covop = LORA_COVER_OPERATION__INIT;
    covop.covop_case = LORA_COVER_OPERATION__COVOP_OPERATION;
    op.cmd_case  = hubframes::DL_OPERATION;
    op.operation = &covop;
    esphome::lora_tracker::DeliveryFrame f;
    ASSERT_TRUE(P(hub.rol).v1_frame_(&op, v.fcnt, true, &f));
    uint64_t binding = f.seal.binding();
    mac::MacHdr copy;
    copy.dst = 0x13;
    copy.fcnt = v.fcnt;
    uint8_t tag[8];
    EXPECT_FALSE(mac2::LinkSecurity::copySealerV1(&binding, copy, f.bytes.data(), f.bytes.size() - 8, tag))
        << "a copy addressed elsewhere is never this frame's";
    copy.dst = mv::kNodeAddr;
    EXPECT_TRUE(mac2::LinkSecurity::copySealerV1(&binding, copy, f.bytes.data(), f.bytes.size() - 8, tag));
    mac2::LinkSecurity::hub().store().install(mv::kNodeAddr, mv::kSessionId, vectorKeys());
    EXPECT_FALSE(mac2::LinkSecurity::copySealerV1(&binding, copy, f.bytes.data(), f.bytes.size() - 8, tag))
        << "keys moved on (F4): the frame is stale";
    EXPECT_FALSE(mac2::LinkSecurity::copySealerV1(nullptr, copy, f.bytes.data(), 1, tag));
}

// The seal and retag refusals, ported from the v0 characterization (S8 / W5:
// packOperationForTest / retagLikeLastFrameForTest went with the v0 sealer).
namespace {
hubframes::Down timeSyncOp(TimeSync *ts) {
    *ts = TIME_SYNC__INIT;
    ts->epoch = 1787000000;
    hubframes::Down op{};
    op.cmd_case = hubframes::DL_TIMESYNC;
    op.timesync = ts;
    return op;
}
// A sealed frame for the vector node and the binding MAC-0 hands back per copy.
struct SealedFrame {
    esphome::lora_tracker::DeliveryFrame f;
    mac::MacHdr copy;
    uint8_t tag[8];
    explicit SealedFrame(LORAClient &rol, uint32_t fcnt = 999) {
        TimeSync ts;
        hubframes::Down op = timeSyncOp(&ts);
        EXPECT_TRUE(P(rol).v1_frame_(&op, fcnt, true, &f));
        copy.dst  = mv::kNodeAddr;
        copy.fcnt = fcnt;
        memset(tag, 0xAA, sizeof(tag));
    }
    mac2::LinkSecurity::Retag retag() {
        return mac2::LinkSecurity::hub().retagFrameV1(f.seal, copy, f.bytes.data(),
                                                      f.bytes.size() - 8, tag);
    }
    bool untouched() const {
        for (uint8_t b : tag) if (b != 0xAA) return false;
        return true;
    }
};
}  // namespace

TEST(MacWireV1Seal, ASpentFcntIsRefusedOnlyWhenSealing) {
    VectorSession s;
    Hub hub;
    TimeSync ts;
    hubframes::Down op = timeSyncOp(&ts);
    esphome::lora_tracker::DeliveryFrame f;
    hub.rol.clearFcntReloginForTest();
    EXPECT_FALSE(P(hub.rol).v1_frame_(&op, 0x80000005u, true, &f)) << "2^31 + 5 would reuse FCNT 5's keystream";
    EXPECT_TRUE(f.bytes.empty());
    EXPECT_TRUE(hub.rol.fcntReloginPendingForTest());

    // The same FCNT in the clear is not a CTR problem (no keystream).
    hub.rol.clearFcntReloginForTest();
    ASSERT_TRUE(P(hub.rol).v1_frame_(&op, 0x80000005u, /*encrypt=*/false, &f));
    EXPECT_EQ(macwire::authOf(f.bytes[1]), macwire::Auth::None);
    EXPECT_FALSE(hub.rol.fcntReloginPendingForTest());
}

TEST(MacWireV1Seal, NoKeysOrASessionIdOfZeroSealsNothingAndAsksForNothing) {
    Hub hub;
    TimeSync ts;
    hubframes::Down op = timeSyncOp(&ts);
    esphome::lora_tracker::DeliveryFrame f;
    auto &st = mac2::LinkSecurity::hub().store();
    {
        VectorSession s;
        st.clearKeys(mv::kNodeAddr);   // the session id stays; K_enc/K_mac are gone
        hub.rol.clearFcntReloginForTest();
        EXPECT_FALSE(P(hub.rol).v1_frame_(&op, 5, true, &f));
        EXPECT_TRUE(f.bytes.empty()) << "never sent half-sealed, never downgraded";
        EXPECT_FALSE(hub.rol.fcntReloginPendingForTest()) << "not an FCNT-space refusal";
    }
    {
        VectorSession s;
        const psa_key_id_t saved = st.liveKeys(mv::kNodeAddr).mac;
        st.setMacKeyForTest(mv::kNodeAddr, PSA_KEY_ID_NULL);   // keys held, but not a whole pair
        EXPECT_FALSE(P(hub.rol).v1_frame_(&op, 6, true, &f));
        EXPECT_TRUE(f.bytes.empty()) << "half a key pair seals nothing";
        st.setMacKeyForTest(mv::kNodeAddr, saved);
    }
    {
        VectorSession s;
        st.setSessionId(mv::kNodeAddr, 0);   // an entry, but zero: found, then refused
        EXPECT_FALSE(P(hub.rol).v1_frame_(&op, 5, true, &f));
        EXPECT_TRUE(f.bytes.empty());
    }
}

TEST(MacWireV1Seal, TheCopyTagIsExactlyTheCmacOverTheCopysBytes) {
    VectorSession s;
    Hub hub;
    SealedFrame sf(hub.rol);
    ASSERT_TRUE(sf.f.seal.sealed);
    ASSERT_EQ(sf.retag(), mac2::LinkSecurity::Retag::Ok);
    uint8_t want[8];
    proto_sim::v1_tag(mv::kKMac, true, mv::kSessionId, sf.f.bytes.data(), sf.f.bytes.size() - 8, want);
    EXPECT_EQ(B(sf.tag, 8), B(want, 8));
    // Every byte is covered: one header byte and one body byte move the tag.
    for (size_t i : {(size_t) macwire::kOffBurstIdx, sf.f.bytes.size() - 9}) {
        SealedFrame c(hub.rol);
        c.f.bytes[i] ^= 1;
        ASSERT_EQ(c.retag(), mac2::LinkSecurity::Retag::Ok);
        EXPECT_NE(B(c.tag, 8), B(want, 8)) << "byte " << i;
    }
}

TEST(MacWireV1Seal, EveryRetagRefusalLeavesTheTagBytesAlone) {
    using R = mac2::LinkSecurity::Retag;
    VectorSession s;
    Hub hub;
    auto &st = mac2::LinkSecurity::hub().store();
    {
        SealedFrame c(hub.rol);
        c.copy.fcnt = macwire::kFcntLimit;
        const uint32_t before = st.staleDrops(mv::kNodeAddr);
        EXPECT_EQ(c.retag(), R::FcntSpent);
        EXPECT_TRUE(c.untouched());
        EXPECT_EQ(st.staleDrops(mv::kNodeAddr), before) << "refused for the FCNT, not as stale";
    }
    {   // no MAC key installed: not stale, not tagged, not counted
        SealedFrame c(hub.rol);
        const psa_key_id_t saved = st.liveKeys(mv::kNodeAddr).mac;
        const uint32_t before = st.staleDrops(mv::kNodeAddr);
        st.setMacKeyForTest(mv::kNodeAddr, PSA_KEY_ID_NULL);
        EXPECT_EQ(c.retag(), R::Failed);
        st.setMacKeyForTest(mv::kNodeAddr, saved);
        EXPECT_TRUE(c.untouched());
        EXPECT_EQ(st.staleDrops(mv::kNodeAddr), before);
    }
    {   // a MAC key id PSA does not know: psa_mac_compute fails, nothing is written
        SealedFrame c(hub.rol);
        const psa_key_id_t saved = st.liveKeys(mv::kNodeAddr).mac;
        st.setMacKeyForTest(mv::kNodeAddr, static_cast<psa_key_id_t>(0x7FFFFFF0u));
        EXPECT_EQ(c.retag(), R::Failed);
        st.setMacKeyForTest(mv::kNodeAddr, saved);
        EXPECT_TRUE(c.untouched());
    }
    {   // keys moved on since the seal (a re-login mid-burst): stale, counted
        SealedFrame c(hub.rol);
        const uint32_t before = st.staleDrops(mv::kNodeAddr);
        st.install(mv::kNodeAddr, mv::kSessionId, vectorKeys());
        EXPECT_EQ(c.retag(), R::Stale);
        EXPECT_TRUE(c.untouched());
        EXPECT_EQ(st.staleDrops(mv::kNodeAddr), before + 1) << "counted as a stale-session drop";
        EXPECT_EQ(hub.rol.staleSessionDropsForTest(), before + 1) << "and visible on the listener";
    }
    {   // the peer's session is gone altogether
        SealedFrame c(hub.rol);
        st.forget(mv::kNodeAddr);
        EXPECT_EQ(c.retag(), R::NoSession);
        EXPECT_TRUE(c.untouched());
    }
}

// ===========================================================================
// WireBurstFrame (MAC-0's per-copy work)
// ===========================================================================

TEST(WireBurstFrame, TouchesOnlyTheDocumentedOffsets) {
    const mv::Vector &v = vec("sysop_ota");   // unstamped, SESSION
    Bytes in = B(v.frame, v.frame_len);
    mac0::WireBurstFrame fr(in.data(), in.size());
    ASSERT_TRUE(fr.ok());
    ASSERT_TRUE(fr.encrypted());
    EXPECT_EQ(fr.fcnt(), v.fcnt);
    fr.setBurst(9, true);
    fr.setIndex(4);
    Bytes out(fr.packedSize());
    fr.packInto(out.data());
    ASSERT_EQ(out.size(), in.size());
    for (size_t i = 0; i < in.size(); ++i) {
        if (i == macwire::kOffFlags || i == macwire::kOffBurstIdx || i == macwire::kOffBurstCnt)
            continue;
        EXPECT_EQ(out[i], in[i]) << "byte " << i;
    }
    EXPECT_EQ(out[macwire::kOffFlags], in[macwire::kOffFlags] | macwire::kFlagOnMark);
    EXPECT_EQ(out[macwire::kOffBurstIdx], 4);
    EXPECT_EQ(out[macwire::kOffBurstCnt], 9);
}

TEST(WireBurstFrame, TheStampIsInsertedOnceBeforeTheBodyAndCanBeTakenOut) {
    const mv::Vector &v = vec("sysop_ota");
    Bytes in = B(v.frame, v.frame_len);
    mac0::WireBurstFrame fr(in.data(), in.size());
    fr.setFireStamp(true, 0x01ABCDEF, 140625);   // the round is compared modulo 2^24
    ASSERT_TRUE(fr.ok());
    Bytes out(fr.packedSize());
    fr.packInto(out.data());
    ASSERT_EQ(out.size(), in.size() + macwire::kStampBytes);
    macwire::WireHdr h;
    size_t off = 0, blen = 0;
    ASSERT_TRUE(macwire::decode(out.data(), out.size(), &h, &off, &blen));
    EXPECT_TRUE(h.stamped());
    EXPECT_EQ(h.fire_round, 0xABCDEFu);
    EXPECT_EQ(h.fire_offset_us, 140625u);
    EXPECT_EQ(Bytes(out.begin() + off, out.end()), Bytes(in.begin() + 12, in.end()))
        << "body and tag move unchanged";
    fr.setFireStamp(true, 5, 6);   // same layout: no second insertion
    EXPECT_EQ(fr.packedSize(), in.size() + macwire::kStampBytes);
    fr.setFireStamp(false, 0, 0);
    Bytes back(fr.packedSize());
    fr.packInto(back.data());
    EXPECT_EQ(back, in);
}

TEST(WireBurstFrame, AFleetOrNonV1FrameIsNotTouched) {
    const mv::Vector &b = vec("grid_beacon");
    mac0::WireBurstFrame fleet(b.frame, b.frame_len);
    EXPECT_FALSE(fleet.ok()) << "MAC-0 holds no fleet key: sent verbatim";
    const uint8_t not_v1[] = {0x0A, 0x02, 0x08, 0x01};   // VER is not 0x01
    mac0::WireBurstFrame old(not_v1, sizeof(not_v1));
    EXPECT_FALSE(old.ok());
    Bytes big(256, 0x01);
    mac0::WireBurstFrame toolong(big.data(), big.size());
    EXPECT_FALSE(toolong.ok());
}

TEST(WireBurstFrame, AFrameWithNoRoomForTheStampIsDropped) {
    macwire::WireHdr h;
    h.dst = 0x12; h.src = 1; h.port = macwire::kPortApp;
    Bytes body(255 - 12, 0x55);
    Bytes f;
    ASSERT_TRUE(hubwire::assemble(h, body.data(), body.size(), &f));
    mac0::WireBurstFrame fr(f.data(), f.size());
    ASSERT_TRUE(fr.ok());
    fr.setFireStamp(true, 1, 2);
    EXPECT_FALSE(fr.ok());
}

TEST(WireBurstFrame, ASealerRefusalDropsTheCopy) {
    const mv::Vector &v = vec("sysop_ota");
    mac0::WireBurstFrame fr(v.frame, v.frame_len);
    uint64_t binding = 0;
    EXPECT_FALSE(fr.seal(nullptr, &binding));
    EXPECT_FALSE(fr.seal(&mac2::LinkSecurity::copySealerV1, &binding)) << "an unsealed binding";
}

// ===========================================================================
// The sim's independent implementation agrees with the vectors
// ===========================================================================

TEST(MacWireVectorsSim, EveryTagFromAnIndependentImplementation) {
    for (size_t i = 0; i < mv::kVectorCount; ++i) {
        const mv::Vector &v = mv::kVectors[i];
        if (v.auth == 0)
            continue;
        uint8_t tag[8];
        proto_sim::v1_tag(v.key, v.downlink, v.mac_id, v.frame, v.frame_len - 8, tag);
        EXPECT_EQ(B(tag, 8), B(v.tag, v.tag_len)) << v.name;
        if (v.auth != 1)
            continue;
        Bytes ct(v.body_len);
        proto_sim::v1_ctr(mv::kKEnc, mv::kSessionId, mv::kNodeAddr, v.downlink, v.fcnt, v.body,
                          v.body_len, ct.data());
        EXPECT_EQ(ct, B(v.frame + v.header_len, v.body_len)) << v.name;
    }
}

// ===========================================================================
// Part 2: the real listener, end to end over v1
// ===========================================================================

namespace {

constexpr uint32_t kNodeNonce = 0xACE55001u;
constexpr uint8_t  kNode = 0x12;
constexpr uint8_t  kHub  = 0x01;

// The last hub->node frame on the air.
Bytes lastDown(const proto_sim::SimRadio &r) {
    for (auto it = r.transcript().rbegin(); it != r.transcript().rend(); ++it)
        if (it->dir == proto_sim::AirFrame::Dir::HubToNode)
            return it->bytes;
    return {};
}

macwire::WireHdr hdrOf(const Bytes &f) {
    macwire::WireHdr h;
    size_t off = 0, blen = 0;
    EXPECT_TRUE(macwire::decode(f.data(), f.size(), &h, &off, &blen));
    return h;
}

Bytes availBody() {
    ClientAvailable a = CLIENT_AVAILABLE__INIT;
    a.available = true;
    NodeAppPdu pdu = NODE_APP_PDU__INIT;
    pdu.pdu_case = NODE_APP_PDU__PDU_AVAIL;
    pdu.avail = &a;
    Bytes b(node_app_pdu__get_packed_size(&pdu));
    node_app_pdu__pack(&pdu, b.data());
    return b;
}

Bytes ackBody() {
    MacAck ack = MAC_ACK__INIT;
    NodeMacPdu pdu = NODE_MAC_PDU__INIT;
    pdu.pdu_case = NODE_MAC_PDU__PDU_ACK;
    pdu.ack = &ack;
    Bytes b(node_mac_pdu__get_packed_size(&pdu));
    node_mac_pdu__pack(&pdu, b.data());
    return b;
}

macwire::WireHdr uplinkHdr(uint32_t fcnt, uint8_t port, macwire::Auth a, uint8_t extra = 0) {
    macwire::WireHdr h;
    h.flags = macwire::withAuth(extra, a);
    h.dst = kHub; h.src = kNode; h.subnet = 0x02; h.fcnt = fcnt; h.port = port;
    return h;
}

// LOGIN, then the node's session-opening uplink under the keys the sim derives
// from the LOGIN's nonce: the hub's session is then confirmed.
uint32_t openSession(Hub &hub) {
    hub.rol.registered_    = true;   // a provisioned node (REGISTER is its own test)
    hub.rol.config_synced_ = true;   // ...whose config was pushed (no follow-up re-login)
    hub.rol.send_login();
    const Bytes login = lastDown(hub.radio);
    LoginMsg *lm = nullptr;
    {
        macwire::WireHdr h;
        size_t off = 0, blen = 0;
        EXPECT_TRUE(macwire::decode(login.data(), login.size(), &h, &off, &blen));
        lm = login_msg__unpack(nullptr, blen, login.data() + off);
    }
    EXPECT_NE(lm, nullptr);
    const uint32_t session = lm ? lm->nonce : 0;
    if (lm) login_msg__free_unpacked(lm, nullptr);
    macwire::WireHdr h = uplinkHdr(1, macwire::kPortApp, macwire::Auth::Session,
                                   macwire::kFlagSessionOpening);
    h.node_nonce = kNodeNonce;
    Bytes up = proto_sim::v1_session_frame(session, kNodeNonce, kHub, kNode, false, h, availBody());
    hub.rol.set_response(up.data(), up.size());
    return session;
}

} // namespace

TEST(MacWireV1Listener, LoginIsKAuthOnTheSessionPortAndVerifiesAtTheNode) {
    Hub hub;
    hub.rol.send_login();
    const Bytes f = lastDown(hub.radio);
    ASSERT_FALSE(f.empty());
    const macwire::WireHdr h = hdrOf(f);
    EXPECT_EQ(h.auth(), macwire::Auth::KAuth);
    EXPECT_EQ(h.port, macwire::kPortSession);
    EXPECT_EQ(h.dst, kNode);
    EXPECT_TRUE(proto_sim::v1_verify_kauth_frame(/*downlink=*/true, f))
        << "the sim's own K_auth implementation accepts the hub's tag";
}

TEST(MacWireV1Listener, TheSessionOpeningUplinkConfirmsTheSession) {
    Hub hub;
    openSession(hub);
    EXPECT_TRUE(hub.rol.session_confirmed());
    EXPECT_TRUE(hub.rol.login_acked());
}

TEST(MacWireV1Listener, ATamperedOrV0UplinkConfirmsNothing) {
    Hub hub;
    hub.rol.registered_ = true;
    hub.rol.send_login();
    const Bytes login = lastDown(hub.radio);
    macwire::WireHdr lh;
    size_t off = 0, blen = 0;
    ASSERT_TRUE(macwire::decode(login.data(), login.size(), &lh, &off, &blen));
    LoginMsg *lm = login_msg__unpack(nullptr, blen, login.data() + off);
    ASSERT_NE(lm, nullptr);
    const uint32_t session = lm->nonce;
    login_msg__free_unpacked(lm, nullptr);

    macwire::WireHdr h = uplinkHdr(1, macwire::kPortApp, macwire::Auth::Session,
                                   macwire::kFlagSessionOpening);
    h.node_nonce = kNodeNonce;
    Bytes up = proto_sim::v1_session_frame(session, kNodeNonce, kHub, kNode, false, h, availBody());
    up[up.size() - 1] ^= 0x01;
    hub.rol.set_response(up.data(), up.size());
    EXPECT_FALSE(hub.rol.session_confirmed()) << "a bad tag";

    Bytes v0 = {0x0A, 0x04, 0x18, 0x12, 0x20, 0x01, 0x52, 0x02, 0x08, 0x01};
    hub.rol.set_response(v0.data(), v0.size());
    EXPECT_FALSE(hub.rol.session_confirmed()) << "a v0 frame is not a v1 frame";
}

TEST(MacWireV1Listener, ACoverOpIsSealedAsksForAnAckAndCarriesItsCmdId) {
    Hub hub;
    const uint32_t session = openSession(hub);
    ASSERT_TRUE(hub.rol.session_confirmed());
    ASSERT_TRUE(hub.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, 0.75f));
    const Bytes f = lastDown(hub.radio);
    macwire::WireHdr h;
    auto pt = proto_sim::v1_open_session_frame(session, kNodeNonce, kHub, kNode, true, f, &h);
    ASSERT_TRUE(pt.has_value()) << "the node's keys open the hub's frame";
    EXPECT_TRUE(h.ackReq());
    EXPECT_EQ(h.port, macwire::kPortApp);
    HubAppPdu *app = hub_app_pdu__unpack(nullptr, pt->size(), pt->data());
    ASSERT_NE(app, nullptr);
    ASSERT_EQ(app->pdu_case, HUB_APP_PDU__PDU_OPERATION);
    EXPECT_FLOAT_EQ(app->operation->position, 0.75f);
    EXPECT_EQ(app->operation->cmd_id, P(hub.rol).ctl_cmd().generation);
    EXPECT_NE(app->operation->cmd_id, 0u);
    hub_app_pdu__free_unpacked(app, nullptr);
    EXPECT_TRUE(hub.rol.awaitingAck());

    // The MAC ACK: FLAGS.ACK + ACKED_FCNT = the command's FCNT, MacAck body.
    macwire::WireHdr ah = uplinkHdr(2, macwire::kPortMac0Mgmt, macwire::Auth::Session, macwire::kFlagAck);
    ah.acked_fcnt = h.fcnt;
    Bytes ack = proto_sim::v1_session_frame(session, kNodeNonce, kHub, kNode, false, ah, ackBody());
    hub.rol.set_response(ack.data(), ack.size());
    EXPECT_FALSE(hub.rol.awaitingAck()) << "the delivery service matched ACKED_FCNT";
}

TEST(MacWireV1Listener, AnAckNamingAnotherFcntCompletesNothing) {
    Hub hub;
    const uint32_t session = openSession(hub);
    ASSERT_TRUE(hub.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, 0.5f));
    const macwire::WireHdr h = hdrOf(lastDown(hub.radio));
    macwire::WireHdr ah = uplinkHdr(2, macwire::kPortMac0Mgmt, macwire::Auth::Session, macwire::kFlagAck);
    ah.acked_fcnt = h.fcnt + 100;
    Bytes ack = proto_sim::v1_session_frame(session, kNodeNonce, kHub, kNode, false, ah, ackBody());
    hub.rol.set_response(ack.data(), ack.size());
    EXPECT_TRUE(hub.rol.awaitingAck());
}

TEST(MacWireV1Listener, AnAuthenticUplinkPastTheFcntSpaceAsksForAFreshSession) {
    Hub hub;
    const uint32_t session = openSession(hub);
    hub.rol.clearFcntReloginForTest();
    // The node's counter is at the edge (the replay window admits the step).
    hub.rol.setCountersForTest(3, macwire::kFcntLimit - 1);
    macwire::WireHdr h = uplinkHdr(macwire::kFcntLimit + 5, macwire::kPortApp, macwire::Auth::Session);
    Bytes up = proto_sim::v1_session_frame(session, kNodeNonce, kHub, kNode, false, h, availBody());
    hub.rol.set_response(up.data(), up.size());
    EXPECT_TRUE(hub.rol.fcntReloginPendingForTest());
}

TEST(MacWireV1Listener, RegisterIsAcceptedOnlyUnderKAuth) {
    Hub hub;
    ClientRegister reg = CLIENT_REGISTER__INIT;
    reg.mac_addr = kMac;
    reg.needs_config = true;
    Bytes body(client_register__get_packed_size(&reg));
    client_register__pack(&reg, body.data());
    macwire::WireHdr h = uplinkHdr(1, macwire::kPortSession, macwire::Auth::KAuth);
    h.dst = macwire::kBroadcast;

    Bytes forged = proto_sim::v1_kauth_frame(false, h, body);
    forged[forged.size() - 2] ^= 0x10;
    hub.rol.set_response(forged.data(), forged.size());
    EXPECT_FALSE(hub.rol.registered_) << "a forged REGISTER";

    macwire::WireHdr plain = uplinkHdr(1, macwire::kPortSession, macwire::Auth::None);
    Bytes unauth = proto_sim::v1_plain_frame(plain, body);
    hub.rol.set_response(unauth.data(), unauth.size());
    EXPECT_FALSE(hub.rol.registered_) << "PORT 1 without K_AUTH";

    Bytes good = proto_sim::v1_kauth_frame(false, h, body);
    hub.rol.set_response(good.data(), good.size());
    EXPECT_TRUE(hub.rol.registered_);
}

// HB14: the 5 s rate limit stops a fast REGISTER replay but not one captured
// REGISTER replayed every 5 s. The node's register_seq (strictly increasing,
// persisted, covered by the K_AUTH tag) lets the hub refuse any value not above
// the highest it has seen for that MAC in its current boot.
namespace {
Bytes registerFrame(uint32_t register_seq, uint32_t fcnt = 1) {
    ClientRegister reg = CLIENT_REGISTER__INIT;
    reg.mac_addr = kMac;
    reg.needs_config = true;
    reg.register_seq = register_seq;
    Bytes body(client_register__get_packed_size(&reg));
    client_register__pack(&reg, body.data());
    macwire::WireHdr h = uplinkHdr(fcnt, macwire::kPortSession, macwire::Auth::KAuth);
    h.dst = macwire::kBroadcast;
    return proto_sim::v1_kauth_frame(false, h, body);
}
// A REGISTER the listener takes (true) or refuses, past the rate limit.
bool takesRegister(Hub &hub, Bytes f) {
    proto_sim_timer_advance_us(6'000'000);
    hub.rol.registered_ = false;
    hub.rol.set_response(f.data(), f.size());
    return hub.rol.registered_;
}
}  // namespace

TEST(MacWireV1Listener, AReplayedRegisterIsRefusedEvenPastTheRateLimit) {
    Hub hub;
    const Bytes first = registerFrame(5);
    EXPECT_TRUE(takesRegister(hub, first));
    EXPECT_FALSE(takesRegister(hub, first)) << "the same register_seq again is a replay";
    EXPECT_FALSE(takesRegister(hub, registerFrame(4))) << "an older register_seq is a replay";
    EXPECT_TRUE(takesRegister(hub, registerFrame(6))) << "the node's next REGISTER";
    EXPECT_TRUE(takesRegister(hub, registerFrame(100))) << "a gap is fine (lost frames)";
}

TEST(MacWireV1Listener, ALegacyRegisterWithoutASeqKeepsOnlyTheRateLimit) {
    Hub hub;
    Bytes legacy = registerFrame(0);
    EXPECT_TRUE(takesRegister(hub, legacy));
    EXPECT_TRUE(takesRegister(hub, legacy)) << "0 = a node that predates the field";
    proto_sim_timer_advance_us(1'000'000);
    hub.rol.registered_ = false;
    hub.rol.set_response(legacy.data(), legacy.size());
    proto_sim_timer_advance_us(1'000'000);
    hub.rol.registered_ = false;
    hub.rol.set_response(legacy.data(), legacy.size());
    EXPECT_FALSE(hub.rol.registered_) << "within 5 s of the last one: rate-limited";
}

TEST(MacWireV1Listener, ALegacyRegisterAfterASeqIsRefused) {
    // Once a node has shown it numbers its REGISTERs, an unnumbered one is an
    // old capture (from before its update), not the node.
    Hub hub;
    EXPECT_TRUE(takesRegister(hub, registerFrame(3)));
    EXPECT_FALSE(takesRegister(hub, registerFrame(0)));
    EXPECT_TRUE(takesRegister(hub, registerFrame(4)));
}

TEST(MacWireV1Listener, ARateLimitedRegisterStillRaisesTheHighestSeq) {
    // A genuine REGISTER dropped by the rate limit was still the node's; a
    // later replay of it must not get through.
    Hub hub;
    EXPECT_TRUE(takesRegister(hub, registerFrame(7)));
    Bytes limited = registerFrame(8);
    proto_sim_timer_advance_us(1'000'000);
    hub.rol.registered_ = false;
    hub.rol.set_response(limited.data(), limited.size());
    ASSERT_FALSE(hub.rol.registered_) << "rate-limited";
    EXPECT_FALSE(takesRegister(hub, limited)) << "its replay later";
    EXPECT_TRUE(takesRegister(hub, registerFrame(9)));
}

TEST(MacWireV1Listener, AForgedRegisterDoesNotMoveTheHighestSeq) {
    Hub hub;
    EXPECT_TRUE(takesRegister(hub, registerFrame(2)));
    Bytes forged = registerFrame(1000);
    forged[forged.size() - 2] ^= 0x10;
    EXPECT_FALSE(takesRegister(hub, forged));
    EXPECT_TRUE(takesRegister(hub, registerFrame(3))) << "the forgery's seq was never taken";
}

// Review "ota-hang" (node 1, 2026-10-31): a node that restored its counters after
// a soft reset (tx + 64, rx + 16 with the margin marked seen) and whose boot
// beacons were lost was deaf for 27 h: the hub advanced its downlink FCNT only on
// a reset beacon. An authenticated uplink whose FCNT jumps >= 64 past the last
// accepted one is that restore: the hub advances by 16 once (shared dedupe with
// the beacon path), never for a smaller gap.
namespace {
void sessionUplink(Hub &hub, uint32_t session, uint32_t fcnt) {
    macwire::WireHdr h = uplinkHdr(fcnt, macwire::kPortApp, macwire::Auth::Session);
    Bytes up = proto_sim::v1_session_frame(session, kNodeNonce, kHub, kNode, false, h, availBody());
    hub.rol.set_response(up.data(), up.size());
}
}  // namespace

TEST(MacWireV1Listener, AnUplinkJumpOfSixtyFourOrMoreAdvancesTheDownlinkCounterOnce) {
    Hub hub;
    proto_sim_timer_advance_us(100'000'000);
    const uint32_t session = openSession(hub);
    ASSERT_TRUE(hub.rol.session_confirmed());
    const uint32_t rx0 = hub.rol.sequencer().rxId();
    const uint32_t tx0 = hub.rol.sequencer().txId();

    sessionUplink(hub, session, rx0 + 63);
    ASSERT_EQ(hub.rol.sequencer().rxId(), rx0 + 63) << "precondition: accepted";
    EXPECT_EQ(hub.rol.sequencer().txId(), tx0) << "a gap of 63 is lost uplinks, not a reboot";

    sessionUplink(hub, session, rx0 + 63 + 64);
    ASSERT_EQ(hub.rol.sequencer().rxId(), rx0 + 127) << "precondition: accepted";
    EXPECT_EQ(hub.rol.sequencer().txId(), tx0 + 16) << "a jump of 64 is the node's restore";

    sessionUplink(hub, session, rx0 + 127 + 64);
    EXPECT_EQ(hub.rol.sequencer().txId(), tx0 + 16)
        << "a second jump right after (the same boot's next frame) advances nothing";

    proto_sim_timer_advance_us(30'000'000);
    sessionUplink(hub, session, rx0 + 191 + 64);
    EXPECT_EQ(hub.rol.sequencer().txId(), tx0 + 32) << "a later reboot advances again";
}

TEST(MacWireV1Listener, ARestoredNodeGetsItsClockBackWithoutABeacon) {
    // The node lost its RAM (wall clock, grid) and its reset beacon, whose
    // answer would have been the TimeSync: the FCNT jump has to send it.
    Hub hub;
    proto_sim_timer_advance_us(100'000'000);
    hub.time.set_now(1787000000, true);
    const uint32_t session = openSession(hub);
    hub.clock.tick(1000);   // the login's own TimeSync
    const int64_t first = hub.rol.last_timesync_sent_us_for_test();
    ASSERT_GT(first, 0) << "precondition: the login sent one";
    proto_sim_timer_advance_us(60'000'000);

    sessionUplink(hub, session, hub.rol.sequencer().rxId() + 66);
    hub.clock.tick(1000);
    EXPECT_GT(hub.rol.last_timesync_sent_us_for_test(), first)
        << "a node restored without a beacon gets the TimeSync the beacon would have earned";
}

TEST(MacWireV1Listener, AWakeFromACommandedSleepAdvancesButSendsNothingExtra) {
    // A deep-sleep wake restores the counters the same way. The advance is
    // harmless; the extra TimeSync is not (the node's beacon ladder drives it).
    Hub hub;
    proto_sim_timer_advance_us(100'000'000);
    hub.time.set_now(1787000000, true);
    const uint32_t session = openSession(hub);
    hub.clock.tick(1000);
    const int64_t first = hub.rol.last_timesync_sent_us_for_test();
    proto_sim_timer_advance_us(60'000'000);
    hub.rol.last_sleep_epoch_ = 1787000100;   // a SLEEP acked...
    hub.rol.last_heard_epoch_ = 1787000000;   // ...and the node not heard since
    const uint32_t tx0 = hub.rol.sequencer().txId();

    sessionUplink(hub, session, hub.rol.sequencer().rxId() + 66);
    EXPECT_EQ(hub.rol.sequencer().txId(), tx0 + 16) << "the counter is still advanced";
    hub.clock.tick(1000);
    EXPECT_EQ(hub.rol.last_timesync_sent_us_for_test(), first);
}

// Review rollout-3 D2: a node whose login is pending keeps transmitting (its
// RX windows follow each uplink) while the hub, holding no keys, drops every
// frame -- and a stale sleep record could stretch the next login retry by
// hours. A keyless uplink re-sends the LOGIN at once (rate-limited), without
// counting the node as heard (the frame is unauthenticated).
namespace {
size_t loginsOnAir(const proto_sim::SimRadio &r) {
    size_t n = 0;
    for (const auto &f : r.hub_to_node_frames()) {
        macwire::WireHdr h;
        size_t off = 0, blen = 0;
        if (macwire::decode(f.bytes.data(), f.bytes.size(), &h, &off, &blen) &&
            h.port == macwire::kPortSession)
            ++n;
    }
    return n;
}
}  // namespace

TEST(MacWireV1Listener, AKeylessUplinkDuringAPendingLoginResendsTheLoginOnce) {
    Hub hub;
    proto_sim_timer_advance_us(100'000'000);
    hub.time.set_now(1787000000, true);
    hub.rol.registered_    = true;
    hub.rol.config_synced_ = true;
    hub.rol.send_login();
    const Bytes login = lastDown(hub.radio);
    LoginMsg *lm = nullptr;
    {
        macwire::WireHdr h;
        size_t off = 0, blen = 0;
        ASSERT_TRUE(macwire::decode(login.data(), login.size(), &h, &off, &blen));
        lm = login_msg__unpack(nullptr, blen, login.data() + off);
    }
    ASSERT_NE(lm, nullptr);
    const uint32_t session = lm->nonce;
    login_msg__free_unpacked(lm, nullptr);
    ASSERT_TRUE(hub.rol.relogin_pending()) << "precondition: the login is pending";
    const size_t logins = loginsOnAir(hub.radio);
    const uint32_t heard = hub.rol.last_heard_epoch_;

    // The node did not hear the LOGIN: it still uses its old session (keys the
    // hub does not hold), not a session-opening frame.
    sessionUplink(hub, session, 50);
    hub.clock.tick(10);
    EXPECT_EQ(loginsOnAir(hub.radio), logins + 1) << "the LOGIN goes again, now";
    EXPECT_EQ(hub.rol.last_heard_epoch_, heard) << "an unauthenticated frame is not 'heard'";

    sessionUplink(hub, session, 51);
    hub.clock.tick(10);
    EXPECT_EQ(loginsOnAir(hub.radio), logins + 1) << "rate-limited: not again within 5 s";

    proto_sim_timer_advance_us(6'000'000);
    sessionUplink(hub, session, 52);
    hub.clock.tick(10);
    EXPECT_EQ(loginsOnAir(hub.radio), logins + 2) << "after the gap, again";
}

// Review rollout-3 F1: the LOGIN a keyless uplink triggers is aimed at where
// that node listens after it transmitted: its Class A RX1 (Mode C), or its own
// mark, recovered from the uplink's T0 (Mode B: the uplink leaves at the mark
// + the uplink offset). A Mode A node gets the burst (its window free-runs).
namespace {
// LOGIN pending; returns the session id the node would (not) be using.
uint32_t pendingLogin(Hub &hub) {
    proto_sim_timer_advance_us(100'000'000);
    hub.time.set_now(1787000000, true);
    hub.rol.registered_    = true;
    hub.rol.config_synced_ = true;
    hub.rol.send_login();
    const Bytes login = lastDown(hub.radio);
    macwire::WireHdr h;
    size_t off = 0, blen = 0;
    EXPECT_TRUE(macwire::decode(login.data(), login.size(), &h, &off, &blen));
    LoginMsg *lm = login_msg__unpack(nullptr, blen, login.data() + off);
    const uint32_t session = lm ? lm->nonce : 0;
    if (lm) login_msg__free_unpacked(lm, nullptr);
    return session;
}
}  // namespace

TEST(MacWireV1Listener, AKeylessUplinksLoginGoesIntoAClassANodesReceiveWindow) {
    Hub hub;
    const uint32_t session = pendingLogin(hub);
    hub.rol.node_mode_ = (uint32_t) NODE_MODE__MODE_AUTO;   // Mode C: RX1/RX2 after its uplink
    const int64_t t0 = esp_timer_get_time();
    hub.tracker.last_rx_t0_us_v = t0;
    sessionUplink(hub, session, 50);
    hub.clock.tick(10);
    EXPECT_EQ(hub.tracker.last_copies, 1) << "one copy, aimed";
    EXPECT_EQ(hub.tracker.last_earliest_us,
              loratiming::fireInstantUs(t0 + (int64_t) classa::kRx1DelayUs, 0))
        << "into RX1 of the uplink that showed the node is listening";
}

TEST(MacWireV1Listener, AKeylessUplinksLoginGoesOnAModeBNodesOwnMark) {
    Hub hub;
    const uint32_t session = pendingLogin(hub);
    hub.rol.enable_timed_mode(true);   // a Mode B node (the hub's grid may be newer than the node's)
    ASSERT_TRUE(hub.rol.timed_mode_enabled());
    const int64_t t0 = esp_timer_get_time();
    hub.tracker.last_rx_t0_us_v = t0;
    sessionUplink(hub, session, 50);
    hub.clock.tick(10);
    EXPECT_EQ(hub.tracker.last_copies, 1);
    const int64_t mark = t0 - 60'000;   // the node's mark (uplink offset 60 ms)
    const int64_t fire = hub.tracker.last_earliest_us;
    const int64_t since = loratiming::t0FromFireInstantUs(fire, 0) - mark;
    EXPECT_GT(since, 0);
    EXPECT_EQ(since % 1'500'000, 0) << "on one of the node's own marks, a whole number of rounds on";
}

// Round 5 (09:58:03): a keyless uplink's re-send had to wait for the onboarding
// gate (another node's login) and then went out as a plain burst. The aim
// survives the wait while the stamp is still fresh.
TEST(MacWireV1Listener, AKeylessUplinksLoginKeepsItsAimThroughAShortOnboardingWait) {
    Hub hub;
    const uint32_t session = pendingLogin(hub);
    hub.rol.enable_timed_mode(true);
    esphome::lora_tracker::LORAListener::reset_onboarding_gate_for_test();
    LORAClient other;   // another node, whose login holds the gate
    {
        other.set_name("other");
        other.set_short_address(19);
        other.set_subnet_address(0x02);
        other.set_address(kMac + 1);
        other.set_time(&hub.time);
        hub.tracker.register_client(&other);
        other.registered_    = true;
        other.config_synced_ = true;
        P(other).do_login_and_arm_retry_();
        const int64_t t0 = esp_timer_get_time();
        hub.tracker.last_rx_t0_us_v = t0;
        const size_t logins = loginsOnAir(hub.radio);
        sessionUplink(hub, session, 50);
        hub.clock.tick(10);
        ASSERT_EQ(loginsOnAir(hub.radio), logins) << "precondition: held by the gate";
        hub.clock.tick(1000);
        proto_sim_timer_advance_us(1'000'000);
    }
    esphome::lora_tracker::LORAListener::reset_onboarding_gate_for_test();   // its onboarding ends
    const size_t logins = loginsOnAir(hub.radio);
    for (int i = 0; i < 20 && loginsOnAir(hub.radio) == logins; ++i) hub.clock.tick(100);
    ASSERT_EQ(loginsOnAir(hub.radio), logins + 1);
    EXPECT_EQ(hub.tracker.last_copies, 1) << "still one copy on the node's mark";
}

namespace {
// The session id (nonce) of a LOGIN frame.
uint32_t pendingSessionOf(const Bytes &login) {
    macwire::WireHdr h;
    size_t off = 0, blen = 0;
    if (!macwire::decode(login.data(), login.size(), &h, &off, &blen) || h.port != macwire::kPortSession)
        return 0;
    LoginMsg *lm = login_msg__unpack(nullptr, blen, login.data() + off);
    const uint32_t s = lm ? lm->nonce : 0;
    if (lm) login_msg__free_unpacked(lm, nullptr);
    return s;
}
// The LOGIN frames the tracker took since `from`: bursts (copies != 1) and
// single copies.
void countLogins(const Hub &hub, size_t from, int *bursts, int *singles) {
    for (size_t k = from; k < hub.tracker.sent_raw.size(); ++k) {
        if (pendingSessionOf(hub.tracker.sent_raw[k]) == 0) continue;   // not a LOGIN
        if (hub.tracker.sent_copies[k] == 1) ++*singles; else ++*bursts;
    }
}
}  // namespace

// Review 2026-11-08 R4: every check-in uplink of a deaf node re-sent its LOGIN
// and RESTARTED the ladder (retry 5/24 -> 1/24), so the fast retries repeated
// every 15 min: 103 LoginMsgs to node 1 in 2 h. The ladder now continues.
TEST(MacWireV1Listener, ADeafNodesCheckInsDoNotRestartTheLoginLadder) {
    Hub hub;
    proto_sim_timer_advance_us(100'000'000);
    hub.time.set_now(1787000000, true);
    hub.rol.registered_    = true;
    hub.rol.config_synced_ = true;
    const size_t from = hub.tracker.sent_raw.size();
    P(hub.rol).do_login_and_arm_retry_();
    const uint32_t session = pendingSessionOf(lastDown(hub.radio));
    uint32_t fcnt = 50;
    for (int s = 1; s <= 7200; ++s) {   // two hours, a check-in every 15 min
        proto_sim_timer_advance_us(1'000'000);
        hub.clock.tick(1000);
        if (s % 900 == 0) sessionUplink(hub, session, fcnt++);
    }
    int bursts = 0, singles = 0;
    countLogins(hub, from, &bursts, &singles);
    EXPECT_LE(bursts, 30) << "LOGIN bursts in 2 h to a node that never answers (" << singles
                          << " single copies)";
    EXPECT_GE(hub.rol.login_retry_count(), 8u) << "the ladder went on, it was not restarted";
}

// R4: a node's uplink 2.7 s after a hub boot started a challenge, and the
// startup timer a second one 2.3 s later (one wasted burst per boot).
TEST(MacWireV1Listener, AnUplinkAtBootStartsOneLoginChallengeNotTwo) {
    Hub hub;
    proto_sim_timer_advance_us(100'000'000);
    hub.time.set_now(1787000000, true);
    hub.rol.registered_    = true;
    hub.rol.config_synced_ = true;
    P(hub.rol).schedule_startup_login_();   // "login challenge in 5 s"
    const size_t from = hub.tracker.sent_raw.size();
    for (int i = 0; i < 27; ++i) { proto_sim_timer_advance_us(100'000); hub.clock.tick(100); }
    hub.tracker.last_rx_t0_us_v = esp_timer_get_time() - 1000;
    sessionUplink(hub, 0x1234u, 5);          // a session the rebooted hub does not know
    for (int i = 0; i < 38; ++i) { proto_sim_timer_advance_us(100'000); hub.clock.tick(100); }
    int bursts = 0, singles = 0;
    countLogins(hub, from, &bursts, &singles);
    EXPECT_EQ(bursts + singles, 1) << "one challenge within 6.5 s of the boot";
}

// R4 / round 5: after a hub reboot a node's first uplink names a session the
// hub never held ("No base nonce"): its LOGIN goes on that node's mark too.
TEST(MacWireV1Listener, AnUplinkTheRebootedHubHoldsNoSessionForIsAnsweredOnTheNodesMark) {
    Hub hub;
    proto_sim_timer_advance_us(100'000'000);
    hub.time.set_now(1787000000, true);
    hub.rol.registered_    = true;
    hub.rol.config_synced_ = true;
    hub.rol.enable_timed_mode(true);
    const int64_t t0 = esp_timer_get_time();
    hub.tracker.last_rx_t0_us_v = t0;
    sessionUplink(hub, 0x1234u, 5);
    hub.clock.tick(10);
    EXPECT_EQ(hub.tracker.last_copies, 1) << "one copy, aimed";
    const int64_t since = loratiming::t0FromFireInstantUs(hub.tracker.last_earliest_us, 0) - (t0 - 60'000);
    EXPECT_GT(since, 0);
    EXPECT_EQ(since % 1'500'000, 0) << "on the node's own mark";
}

// Ported from the retired model scenario login_test (MaxLoginRetriesExhaustsAndStops,
// 2026-11-08): a node that never answers gets the first LOGIN plus
// kMaxLoginRetries - 1 retries, then the ladder gives up and stays quiet.
TEST(MacWireV1Listener, AnUnansweredLoginLadderGivesUpAfterItsRetryBudget) {
    Hub hub;
    proto_sim_timer_advance_us(100'000'000);
    hub.time.set_now(1787000000, true);
    hub.rol.registered_    = true;
    hub.rol.config_synced_ = true;
    const size_t from = loginsOnAir(hub.radio);
    P(hub.rol).do_login_and_arm_retry_();
    for (int s = 0; s < 30 * 3600 / 10; ++s) {   // 30 h in 10 s steps
        proto_sim_timer_advance_us(10'000'000);
        hub.clock.tick(10'000);
    }
    const size_t sent = loginsOnAir(hub.radio) - from;
    EXPECT_EQ(sent, (size_t) esphome::lora_tracker::HubSession::kMaxLoginRetries)
        << "the first LOGIN and kMaxLoginRetries - 1 retries";
    for (int s = 0; s < 3 * 3600 / 10; ++s) {
        proto_sim_timer_advance_us(10'000'000);
        hub.clock.tick(10'000);
    }
    EXPECT_EQ(loginsOnAir(hub.radio) - from, sent) << "and nothing after giving up";
}

TEST(MacWireV1Listener, AKeylessUplinksLoginToAModeANodeIsTheBurst) {
    Hub hub;
    const uint32_t session = pendingLogin(hub);
    hub.tracker.last_rx_t0_us_v = esp_timer_get_time();
    sessionUplink(hub, session, 50);
    hub.clock.tick(10);
    EXPECT_NE(hub.tracker.last_copies, 1) << "a free-running window is not aimed at";
}

// Rollout-4: the LOGIN that answers a REGISTER is the burst with copy 0 on the
// node's mark (the REGISTER's T0 minus the uplink offset, whole rounds on), and
// on the first such mark AFTER what the queue still holds.
TEST(MacWireV1Listener, TheLoginAnsweringARegisterIsPlacedOnTheNodesMarkAfterTheQueue) {
    Hub hub;
    proto_sim_timer_advance_us(100'000'000);
    const int64_t t0 = esp_timer_get_time();
    hub.tracker.last_rx_t0_us_v = t0;
    hub.tracker.tx_drain_us = 3'000'000;   // the queue is busy for another 3 s
    const size_t logins = loginsOnAir(hub.radio);
    Bytes f = registerFrame(1);
    hub.rol.set_response(f.data(), f.size());
    ASSERT_TRUE(hub.rol.registered_);
    for (int i = 0; i < 60 && loginsOnAir(hub.radio) == logins; ++i)
        hub.clock.tick(100);
    ASSERT_EQ(loginsOnAir(hub.radio), logins + 1);
    const int64_t fire = hub.tracker.last_earliest_us;
    EXPECT_GE(fire, t0 + 3'000'000) << "after what is queued";
    const int64_t since = loratiming::t0FromFireInstantUs(fire, 0) - (t0 - 60'000);
    EXPECT_EQ(since % 1'500'000, 0) << "on one of the node's own marks";
    EXPECT_NE(hub.tracker.last_copies, 1) << "and still the burst";
    EXPECT_FALSE(hub.tracker.last_on_mark) << "the node's mark, not the hub grid's";
}

// Hardware check 2026-11-05: node 1 missed placed bursts it should have
// caught. A placed LOGIN that is not acked is followed by the classic UNPLACED
// burst, and the ladder alternates: placed, unplaced, placed, ...
TEST(MacWireV1Listener, AnUnackedPlacedRegisterLoginAlternatesWithTheUnplacedBurst) {
    Hub hub;
    proto_sim_timer_advance_us(100'000'000);
    hub.tracker.last_rx_t0_us_v = esp_timer_get_time();
    Bytes f = registerFrame(1);
    hub.rol.set_response(f.data(), f.size());
    ASSERT_TRUE(hub.rol.registered_);
    std::vector<int64_t> earliest;
    std::vector<int> copies;
    size_t seen = loginsOnAir(hub.radio);
    for (int i = 0; i < 400 && earliest.size() < 4; ++i) {
        hub.clock.tick(100);
        proto_sim_timer_advance_us(100'000);
        if (loginsOnAir(hub.radio) > seen) {
            seen = loginsOnAir(hub.radio);
            earliest.push_back(hub.tracker.last_earliest_us);
            copies.push_back(hub.tracker.last_copies);
        }
    }
    ASSERT_EQ(earliest.size(), 4u) << "the first LOGIN and three retries, none acked";
    EXPECT_GT(earliest[0], 0) << "1st: placed on the node's mark";
    EXPECT_EQ(earliest[1], 0) << "2nd: the classic unplaced burst";
    EXPECT_GT(earliest[2], 0) << "3rd: placed again";
    EXPECT_EQ(earliest[3], 0) << "4th: unplaced again";
    for (int c : copies) EXPECT_NE(c, 1) << "every one a burst";

    // The node's next REGISTER starts a new challenge: placed first again, also
    // after an odd number of sends.
    hub.tracker.last_rx_t0_us_v = 0;
    for (int i = 0; i < 400 && loginsOnAir(hub.radio) == seen; ++i) {   // a 5th, unacked
        hub.clock.tick(100);
        proto_sim_timer_advance_us(100'000);
    }
    ASSERT_EQ(loginsOnAir(hub.radio), seen + 1);
    seen = loginsOnAir(hub.radio);
    proto_sim_timer_advance_us(6'000'000);   // past the REGISTER rate limit
    hub.tracker.last_rx_t0_us_v = esp_timer_get_time();
    Bytes g = registerFrame(2);
    hub.rol.set_response(g.data(), g.size());
    for (int i = 0; i < 100 && loginsOnAir(hub.radio) == seen; ++i) hub.clock.tick(100);
    ASSERT_EQ(loginsOnAir(hub.radio), seen + 1);
    EXPECT_GT(hub.tracker.last_earliest_us, 0) << "the new REGISTER's first LOGIN is placed";
}

// A session opened after a REGISTER ends that REGISTER's aim: the next plain
// LOGIN challenge is the phase sweep (its first burst as soon as the queue
// allows), not a placement from the old REGISTER nor the classic burst.
TEST(MacWireV1Listener, ALoginAfterARegistersSessionIsConfirmedIsThePhaseSweep) {
    Hub hub;
    proto_sim_timer_advance_us(100'000'000);
    hub.tracker.last_rx_t0_us_v = esp_timer_get_time() - 7'000;
    Bytes f = registerFrame(1);
    hub.rol.set_response(f.data(), f.size());
    ASSERT_TRUE(hub.rol.registered_);
    (void) openSession(hub);
    ASSERT_TRUE(hub.rol.session_confirmed());
    proto_sim_timer_advance_us(10'000'000);
    const int64_t now = esp_timer_get_time();
    hub.rol.send_login();
    EXPECT_EQ(hub.tracker.last_earliest_us, now + txqueue::kPrepareLeadUs) << "sweep burst 1: at once";
    EXPECT_NE(hub.tracker.last_copies, 1);
}

TEST(MacWireV1Listener, AKeylessUplinkWithNoLoginPendingSendsNoLogin) {
    Hub hub;
    proto_sim_timer_advance_us(100'000'000);
    const uint32_t session = openSession(hub);
    ASSERT_FALSE(hub.rol.relogin_pending());
    const size_t logins = loginsOnAir(hub.radio);
    // A frame under a session the hub does not hold keys for (a forgery, or an
    // old copy): no login is pending, so it is just dropped.
    sessionUplink(hub, session + 1, hub.rol.sequencer().rxId() + 1);
    hub.clock.tick(10);
    EXPECT_EQ(loginsOnAir(hub.radio), logins);
}

TEST(MacWireV1Listener, AJumpBeforeTheSessionIsConfirmedAdvancesNothing) {
    // The first authenticated uplink of a session the hub does not hold
    // confirmed (after a hub restart, during a login) jumps from whatever the
    // hub held: no evidence of a node reboot.
    Hub hub;
    proto_sim_timer_advance_us(100'000'000);
    const uint32_t session = openSession(hub);
    hub.rol.login_state_for_test().confirmed = false;
    const uint32_t tx0 = hub.rol.sequencer().txId();
    const uint32_t rx0 = hub.rol.sequencer().rxId();
    sessionUplink(hub, session, rx0 + 200);
    ASSERT_EQ(hub.rol.sequencer().rxId(), rx0 + 200) << "precondition: accepted";
    EXPECT_EQ(hub.rol.sequencer().txId(), tx0);
}

TEST(MacWireV1Listener, APlaintextUplinkBeforeTheSessionIsHeard) {
    Hub hub;
    const uint32_t before = hub.rol.last_heard_epoch_;
    hub.time.set_now(1000, true);
    Bytes up = proto_sim::v1_plain_frame(uplinkHdr(1, macwire::kPortApp, macwire::Auth::None), availBody());
    hub.rol.set_response(up.data(), up.size());
    EXPECT_FALSE(hub.rol.session_confirmed());
    (void) before;
}

namespace {
struct CaptureNode : esphome::lora_tracker::LORAClientNode {
    void on_app_indication(const esphome::lora_tracker::AppIndication &ind) override {
        ++count;
        last_case = ind.msg ? ind.msg->proto_case : hubframes::UL_NOT_SET;
        if (ind.msg && ind.msg->proto_case == hubframes::UL_POSITION)
            position = ind.msg->position->position;
        authentic = ind.authentic;
        src = ind.hdr.src;
    }
    int count{0};
    hubframes::UpCase last_case{hubframes::UL_NOT_SET};
    float position{-1};
    bool authentic{false};
    uint8_t src{0};
};

Bytes positionBody(float pos) {
    CoverPosition p = COVER_POSITION__INIT;
    p.position = pos;
    NodeAppPdu pdu = NODE_APP_PDU__INIT;
    pdu.pdu_case = NODE_APP_PDU__PDU_POSITION;
    pdu.position = &p;
    Bytes b(node_app_pdu__get_packed_size(&pdu));
    node_app_pdu__pack(&pdu, b.data());
    return b;
}
}  // namespace

TEST(MacWireV1Listener, AnAuthenticPositionReachesTheChildAsAnAppIndication) {
    Hub hub;
    CaptureNode child;
    hub.rol.register_lora_node(&child);
    const uint32_t session = openSession(hub);
    child.count = 0;
    macwire::WireHdr h = uplinkHdr(2, macwire::kPortApp, macwire::Auth::Session);
    Bytes up = proto_sim::v1_session_frame(session, kNodeNonce, kHub, kNode, false, h, positionBody(0.4f));
    hub.rol.set_response(up.data(), up.size());
    ASSERT_EQ(child.count, 1);
    EXPECT_EQ(child.last_case, hubframes::UL_POSITION);
    EXPECT_FLOAT_EQ(child.position, 0.4f);
    EXPECT_TRUE(child.authentic);
    EXPECT_EQ(child.src, kNode);

    // A MAC frame never reaches the application.
    macwire::WireHdr ah = uplinkHdr(3, macwire::kPortMac0Mgmt, macwire::Auth::Session, macwire::kFlagAck);
    ah.acked_fcnt = 77;
    Bytes ack = proto_sim::v1_session_frame(session, kNodeNonce, kHub, kNode, false, ah, ackBody());
    hub.rol.set_response(ack.data(), ack.size());
    EXPECT_EQ(child.count, 1);

    // A session frame on PORT 1 means nothing and is dropped after the tag.
    macwire::WireHdr sh = uplinkHdr(4, macwire::kPortSession, macwire::Auth::Session);
    Bytes s1 = proto_sim::v1_session_frame(session, kNodeNonce, kHub, kNode, false, sh, positionBody(0.9f));
    hub.rol.set_response(s1.data(), s1.size());
    EXPECT_EQ(child.count, 1);
}

TEST(MacWireV1Listener, ARetryResendsTheSameFcntAndCmdId) {
    Hub hub;
    const uint32_t session = openSession(hub);
    ASSERT_TRUE(hub.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, 0.3f));
    const Bytes first = lastDown(hub.radio);
    macwire::WireHdr h1;
    auto p1 = proto_sim::v1_open_session_frame(session, kNodeNonce, kHub, kNode, true, first, &h1);
    ASSERT_TRUE(p1);
    const size_t n_before = hub.radio.transcript().size();
    hub.clock.tick(6000);   // past the first ack wait: the delivery service retries
    // Other traffic (a TimeSync) may interleave; the retry is the frame that
    // carries the command's FCNT again.
    int retries = 0;
    for (size_t i = n_before; i < hub.radio.transcript().size(); ++i) {
        macwire::WireHdr h2;
        auto p2 = proto_sim::v1_open_session_frame(session, kNodeNonce, kHub, kNode, true,
                                                   hub.radio.transcript()[i].bytes, &h2);
        if (!p2 || h2.fcnt != h1.fcnt)
            continue;
        ++retries;
        EXPECT_EQ(*p2, *p1) << "pack once: same FCNT, same body (and so the same cmd_id)";
    }
    EXPECT_GE(retries, 1) << "a retry went out under the command's FCNT";
}

TEST(MacWireV1Listener, TwoControlCommandsNeverShareACmdId) {
    // The node executes a cmd_id once (it remembers the last one until a LOGIN
    // with hub_rebooted): a second, different command under the same cmd_id
    // would be acked and silently NOT executed.
    Hub hub;
    const uint32_t session = openSession(hub);
    auto cmdIdOfLast = [&](HubAppPdu__PduCase want) -> uint32_t {
        auto pt = proto_sim::v1_open_session_frame(session, kNodeNonce, kHub, kNode, true,
                                                   lastDown(hub.radio));
        if (!pt) return 0;
        HubAppPdu *app = hub_app_pdu__unpack(nullptr, pt->size(), pt->data());
        uint32_t id = 0;
        if (app && app->pdu_case == want)
            id = want == HUB_APP_PDU__PDU_SYSOP ? app->sysop->cmd_id : app->operation->cmd_id;
        if (app) hub_app_pdu__free_unpacked(app, nullptr);
        return id;
    };
    ASSERT_TRUE(hub.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, 0.1f));
    const uint32_t a = cmdIdOfLast(HUB_APP_PDU__PDU_OPERATION);
    macwire::WireHdr ah = uplinkHdr(2, macwire::kPortMac0Mgmt, macwire::Auth::Session, macwire::kFlagAck);
    ah.acked_fcnt = hdrOf(lastDown(hub.radio)).fcnt;
    Bytes ack = proto_sim::v1_session_frame(session, kNodeNonce, kHub, kNode, false, ah, ackBody());
    hub.rol.set_response(ack.data(), ack.size());
    ASSERT_FALSE(hub.rol.awaitingAck());
    hub.rol.triggerOTA();
    const uint32_t b = cmdIdOfLast(HUB_APP_PDU__PDU_SYSOP);
    EXPECT_NE(a, 0u);
    EXPECT_NE(b, 0u);
    EXPECT_NE(a, b) << "a different command, a different cmd_id";
}

TEST(MacWireV1Listener, AConfigPushAfterRegisterIsAV1AppFrame) {
    Hub hub;
    ClientRegister reg = CLIENT_REGISTER__INIT;
    reg.mac_addr = kMac;
    reg.needs_config = true;
    Bytes body(client_register__get_packed_size(&reg));
    client_register__pack(&reg, body.data());
    macwire::WireHdr h = uplinkHdr(1, macwire::kPortSession, macwire::Auth::KAuth);
    h.dst = macwire::kBroadcast;
    const size_t n_before = hub.radio.transcript().size();
    Bytes good = proto_sim::v1_kauth_frame(false, h, body);
    hub.rol.set_response(good.data(), good.size());
    ASSERT_GT(hub.radio.transcript().size(), n_before);
    bool saw_config = false;
    for (size_t i = n_before; i < hub.radio.transcript().size(); ++i) {
        const Bytes &f = hub.radio.transcript()[i].bytes;
        macwire::WireHdr fh;
        size_t off = 0, blen = 0;
        ASSERT_TRUE(macwire::decode(f.data(), f.size(), &fh, &off, &blen)) << "every downlink is v1";
        if (fh.port != macwire::kPortApp || fh.auth() != macwire::Auth::None)
            continue;
        HubAppPdu *app = hub_app_pdu__unpack(nullptr, blen, f.data() + off);
        ASSERT_NE(app, nullptr);
        saw_config |= app->pdu_case == HUB_APP_PDU__PDU_CLIENTCONFIG;
        EXPECT_FALSE(fh.ackReq()) << "a config push is Fire";
        hub_app_pdu__free_unpacked(app, nullptr);
    }
    EXPECT_TRUE(saw_config) << "unprovisioned: ClientConfig in the clear";
}

TEST(MacWireV1Listener, AnAuthenticV1FramesStampIsTheNodesUplinkOrigin) {
    // Spec 4.2: the fixed header has no varints and the tag covers the raw
    // bytes, so the on-air length is a T0 input as it stands (the MAC-1/MAC-2
    // gates on timing use are unchanged); there is no re-encode check to pass.
    Hub hub;
    const uint32_t session = openSession(hub);
    hub.tracker.last_rx_t0_us_v = 123'456;
    macwire::WireHdr h = uplinkHdr(2, macwire::kPortApp, macwire::Auth::Session);
    Bytes up = proto_sim::v1_session_frame(session, kNodeNonce, kHub, kNode, false, h, positionBody(0.2f));
    hub.rol.set_response(up.data(), up.size());
    EXPECT_EQ(hub.rol.link_timing().last_uplink_t0_us(), 123'456) << "the frame's T0 stamp is committed as is";
}

TEST(MacWireV1Listener, TheStartupDemoteIsAPlainBroadcastOnPortZero) {
    Hub hub;
    hub.rol.broadcast_grid_demote();
    const macwire::WireHdr h = hdrOf(lastDown(hub.radio));
    EXPECT_EQ(h.auth(), macwire::Auth::None);
    EXPECT_EQ(h.dst, macwire::kBroadcast);
    EXPECT_EQ(h.port, macwire::kPortMac0Mgmt);
    EXPECT_EQ(h.fcnt, 0u);
}

// The demote phase sweep: four bursts, the later three at the first one's phase
// + 22 / 44 / 66 ms (+ whole rounds), 2 s apart, so one of them meets a Mode B
// node whatever its mark (the table against the node's window: LoginSweep in
// seam_test). After a plain hub restart a node that hears it free-runs Mode A
// windows, which every LOGIN burst covers.
TEST(MacWireV1Listener, TheStartupDemoteSweepsTheRoundInFourBursts) {
    Hub hub;
    proto_sim_timer_advance_us(100'000'000);
    const size_t before = hub.radio.hub_to_node_frames().size();
    const int64_t now = esp_timer_get_time();
    hub.rol.broadcast_grid_demote();
    const int64_t base = hub.tracker.last_earliest_us;
    EXPECT_EQ(base, now + txqueue::kPrepareLeadUs) << "burst 1: at once";
    EXPECT_NE(hub.tracker.last_copies, 1) << "a burst, not a single shot";
    ASSERT_EQ(hub.radio.hub_to_node_frames().size(), before + 1);

    const int64_t offsets[] = {22'000, 44'000, 66'000};
    for (int k = 0; k < 3; ++k) {
        proto_sim_timer_advance_us(2'000'000);
        hub.clock.tick(2000);
        ASSERT_EQ(hub.radio.hub_to_node_frames().size(), before + 2 + (size_t) k) << "burst " << k + 2;
        const int64_t since = hub.tracker.last_earliest_us - base - offsets[k];
        EXPECT_GT(since, 0);
        EXPECT_EQ(since % 1'500'000, 0) << "burst " << k + 2 << " at the first one's phase + its offset";
        const macwire::WireHdr h = hdrOf(lastDown(hub.radio));
        EXPECT_EQ(h.dst, macwire::kBroadcast);
        EXPECT_EQ(h.auth(), macwire::Auth::None);
        EXPECT_EQ(h.port, macwire::kPortMac0Mgmt);
    }
    proto_sim_timer_advance_us(20'000'000);
    hub.clock.tick(20'000);
    EXPECT_EQ(hub.radio.hub_to_node_frames().size(), before + 4) << "four bursts and no more";
}

TEST(MacWireV1Listener, ASecondDemoteBroadcastStartsItsSweepAfresh) {
    Hub hub;
    proto_sim_timer_advance_us(100'000'000);
    const size_t before = hub.radio.hub_to_node_frames().size();
    hub.rol.broadcast_grid_demote();
    proto_sim_timer_advance_us(2'000'000);
    hub.clock.tick(2000);                       // burst 2 of the first sweep
    ASSERT_EQ(hub.radio.hub_to_node_frames().size(), before + 2);
    const int64_t now = esp_timer_get_time();
    hub.rol.broadcast_grid_demote();            // again: its own burst 1, at once
    EXPECT_EQ(hub.tracker.last_earliest_us, now + txqueue::kPrepareLeadUs);
    proto_sim_timer_advance_us(20'000'000);
    hub.clock.tick(20'000);
    EXPECT_EQ(hub.radio.hub_to_node_frames().size(), before + 2 + 4) << "the old sweep's rest was dropped";
}

// Review HB7: the session id and the key epoch used to be coupled only by call
// order (every caller cleared the keys before setting a new id). A new session
// id with the old keys still installed let a copy be tagged under (new id, old
// key), which the node rejects. Now a changed id moves the key epoch itself.
TEST(MacWireV1Seal, ANewSessionIdMakesEveryFrameSealedBeforeItStale) {
    VectorSession s;
    Hub hub;
    SealedFrame sf(hub.rol);
    ASSERT_EQ(sf.retag(), mac2::LinkSecurity::Retag::Ok) << "precondition";
    auto &st = mac2::LinkSecurity::hub().store();
    const uint32_t epoch = st.keyEpoch(mv::kNodeAddr);
    st.setSessionId(mv::kNodeAddr, mv::kSessionId);   // the same id: nothing moves
    EXPECT_EQ(st.keyEpoch(mv::kNodeAddr), epoch);
    st.setSessionId(mv::kNodeAddr, mv::kSessionId + 1);   // keys NOT cleared first
    EXPECT_NE(st.keyEpoch(mv::kNodeAddr), epoch);
    memset(sf.tag, 0xAA, sizeof(sf.tag));
    EXPECT_EQ(sf.retag(), mac2::LinkSecurity::Retag::Stale)
        << "a copy was tagged under the new session id with the old frame's binding";
    EXPECT_TRUE(sf.untouched());
}

// ===========================================================================
// Session diagnostics (SessionDiag.h) on the real listener: the "Session Stale"
// problem sensor, the "Session State" text and the counters behind the
// children's sensors. The predicate itself is pinned in session_diag_test.cpp;
// these pin that every event of the real REGISTER / LOGIN path reaches it.
// ===========================================================================
namespace {
// Protected members addressed through a probe that adds no state (the pattern
// of real_lora_client_test.cpp).
struct DiagProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::dlv_drop_session;
    using esphome::lora_tracker::LORAListener::session_;
};
DiagProbe &DP(Hub &h) { return static_cast<DiagProbe &>(h.rol); }

struct DiagRig : Hub {
    esphome::binary_sensor::BinarySensor stale;
    esphome::text_sensor::TextSensor     state;
    DiagRig() {
        rol.set_session_stale_binary_sensor(&stale);
        rol.set_session_state_text_sensor(&state);
    }
    // Both clocks: esp_timer (the tracker's) and the scheduler (the timeout).
    void pass(uint32_t ms) {
        proto_sim_timer_advance_us((int64_t) ms * 1000);
        clock.tick(ms);
    }
    const sessiondiag::Counters &c() { return rol.session_diag().counters(); }
};
}  // namespace

TEST(SessionDiagListener, ANodeHeardWithoutASessionTurnsStaleAfterThirtySecondsOnItsOwn) {
    DiagRig hub;
    const uint32_t session = pendingLogin(hub);
    EXPECT_EQ(hub.state.state, "login pending");
    EXPECT_FALSE(hub.stale.state);
    EXPECT_EQ(hub.c().logins_sent, 1u);

    sessionUplink(hub, session, 50);   // the node transmits; the hub holds no keys
    EXPECT_EQ(hub.c().keyless_uplinks, 1u);
    EXPECT_FALSE(hub.stale.state);

    hub.pass(sessiondiag::kStaleAfterMs - 1000);
    EXPECT_FALSE(hub.stale.state) << "29 s: not yet";
    EXPECT_EQ(hub.c().stale_periods, 0u);

    testing::internal::CaptureStderr();
    hub.pass(1100);                    // nothing is received: the timeout raises it
    const std::string log = testing::internal::GetCapturedStderr();
    EXPECT_TRUE(hub.stale.state);
    EXPECT_EQ(hub.state.state, "stale (heard, no session)");
    EXPECT_EQ(hub.c().stale_periods, 1u);
    EXPECT_NE(log.find("SESSION STALE"), std::string::npos) << log;

    hub.pass(60'000);
    EXPECT_TRUE(hub.stale.state);
    EXPECT_EQ(hub.c().stale_periods, 1u) << "one period, counted once";
}

TEST(SessionDiagListener, AConfirmedSessionEndsTheStalePeriodAndReportsTheRecoveryTime) {
    DiagRig hub;
    const uint32_t session = pendingLogin(hub);
    sessionUplink(hub, session, 50);
    hub.pass(sessiondiag::kStaleAfterMs + 5000);
    ASSERT_TRUE(hub.stale.state);

    testing::internal::CaptureStderr();
    openSession(hub);
    const std::string log = testing::internal::GetCapturedStderr();
    ASSERT_TRUE(hub.rol.session_confirmed());
    EXPECT_FALSE(hub.stale.state);
    EXPECT_EQ(hub.state.state, "confirmed");
    EXPECT_EQ(hub.c().recoveries, 1u);
    EXPECT_GE(hub.rol.session_diag().lastRecoveryMs(), sessiondiag::kStaleAfterMs + 5000);
    EXPECT_GE(hub.rol.session_diag().lastRecoveryLogins(), 2u) << "pendingLogin's and openSession's";
    EXPECT_NE(log.find("Session recovered in"), std::string::npos) << log;
}

TEST(SessionDiagListener, LoginsIntoSilenceAreCountedButNeverStale) {
    DiagRig hub;
    pendingLogin(hub);
    hub.pass(10 * sessiondiag::kStaleAfterMs);
    EXPECT_FALSE(hub.stale.state) << "nothing was heard: asleep or out of range, not this fault";
    EXPECT_EQ(hub.state.state, "login pending");
    EXPECT_EQ(hub.c().logins_sent, 1u);
    EXPECT_EQ(hub.c().stale_periods, 0u);
}

TEST(SessionDiagListener, AnAcceptedRegisterStartsTheClockAndARefusedOneIsCounted) {
    DiagRig hub;
    const Bytes first = registerFrame(5);
    ASSERT_TRUE(takesRegister(hub, first));
    EXPECT_EQ(hub.c().registers_accepted, 1u);
    EXPECT_EQ(hub.c().registers_refused, 0u);

    ASSERT_FALSE(takesRegister(hub, first));   // its replay
    EXPECT_EQ(hub.c().registers_refused, 1u);
    EXPECT_EQ(hub.rol.session_diag().lastRefusal(), sessiondiag::RegisterRefusal::Replayed);

    Bytes forged = registerFrame(9);
    forged[forged.size() - 2] ^= 0x10;
    ASSERT_FALSE(takesRegister(hub, forged));
    EXPECT_EQ(hub.c().registers_refused, 2u);
    EXPECT_EQ(hub.rol.session_diag().lastRefusal(), sessiondiag::RegisterRefusal::BadTag);

    EXPECT_EQ(hub.c().registers_accepted, 1u);

    // No LOGIN ever lands: 30 s after the accepted REGISTER the node is stale.
    hub.pass(sessiondiag::kStaleAfterMs);
    EXPECT_TRUE(hub.stale.state);
}

TEST(SessionDiagListener, ARateLimitedRegisterIsCountedAsRefused) {
    DiagRig hub;
    ASSERT_TRUE(takesRegister(hub, registerFrame(7)));
    Bytes limited = registerFrame(8);
    proto_sim_timer_advance_us(1'000'000);
    hub.rol.set_response(limited.data(), limited.size());
    EXPECT_EQ(hub.c().registers_accepted, 1u);
    EXPECT_EQ(hub.c().registers_refused, 1u);
    EXPECT_EQ(hub.rol.session_diag().lastRefusal(), sessiondiag::RegisterRefusal::RateLimited);
}

TEST(SessionDiagListener, AHealthySessionIsConfirmedAndNeverStale) {
    DiagRig hub;
    proto_sim_timer_advance_us(100'000'000);
    const uint32_t session = openSession(hub);
    ASSERT_TRUE(hub.rol.session_confirmed());
    EXPECT_EQ(hub.state.state, "confirmed");
    EXPECT_FALSE(hub.stale.state);
    const int publishes = hub.state.publishes;
    for (uint32_t fcnt = 2; fcnt < 6; ++fcnt)
        sessionUplink(hub, session, fcnt);
    hub.pass(10 * sessiondiag::kStaleAfterMs);
    EXPECT_FALSE(hub.stale.state);
    EXPECT_EQ(hub.c().keyless_uplinks, 0u);
    EXPECT_EQ(hub.c().recoveries, 1u) << "the login itself, and no further 'recovery' per uplink";
    EXPECT_EQ(hub.state.publishes, publishes) << "published on change only";
}

TEST(SessionDiagListener, ADroppedSessionIsCountedAndReadsAsNotConfirmed) {
    DiagRig hub;
    openSession(hub);
    ASSERT_EQ(hub.state.state, "confirmed");
    DP(hub).dlv_drop_session();
    EXPECT_EQ(hub.c().sessions_dropped, 1u);
    EXPECT_NE(hub.state.state, "confirmed");
    DP(hub).dlv_drop_session();
    EXPECT_EQ(hub.c().sessions_dropped, 1u) << "there was no session left to drop";
}

TEST(SessionDiagListener, SleepEndsAStalePeriod) {
    DiagRig hub;
    const uint32_t session = pendingLogin(hub);
    sessionUplink(hub, session, 50);
    hub.pass(sessiondiag::kStaleAfterMs + 1000);
    ASSERT_TRUE(hub.stale.state);
    DP(hub).session_.end_for_sleep();
    EXPECT_FALSE(hub.stale.state);
    hub.pass(10 * sessiondiag::kStaleAfterMs);
    EXPECT_FALSE(hub.stale.state);
    EXPECT_EQ(hub.c().stale_periods, 1u);
}

// ---- the session event log on the real listener ----------------------------

TEST(SessionDiagListener, TheEventLogRecordsARegisterItsLoginAndTheConfirmationInOrder) {
    DiagRig hub;
    proto_sim_timer_advance_us(100'000'000);
    hub.tracker.last_rx_t0_us_v = esp_timer_get_time() - 7'000;
    Bytes f = registerFrame(11);
    hub.rol.set_response(f.data(), f.size());
    ASSERT_TRUE(hub.rol.registered_);
    (void) openSession(hub);
    ASSERT_TRUE(hub.rol.session_confirmed());

    const sessiondiag::EventLog &log = DP(hub).session_.diag_events();
    ASSERT_EQ(log.size(), 3u);
    EXPECT_EQ(log.at(0).kind, sessiondiag::Event::RegisterAccepted);
    EXPECT_EQ(log.at(0).arg, 11u) << "the register_seq";
    EXPECT_EQ(log.at(1).kind, sessiondiag::Event::LoginSent);
    EXPECT_EQ(log.at(1).arg, 2u) << "placed on the REGISTER's mark";
    EXPECT_EQ(log.at(2).kind, sessiondiag::Event::Confirmed);

    // Later uplinks confirm again and again: they must not flood the log.
    const uint32_t session = 0;
    (void) session;
    DP(hub).session_.confirm();
    DP(hub).session_.confirm();
    EXPECT_EQ(log.size(), 3u);
    EXPECT_EQ(log.at(2).count, 1u);
}

TEST(SessionDiagListener, AStalePeriodDumpsTheEventLogWithWhatLedUpToIt) {
    DiagRig hub;
    const uint32_t session = pendingLogin(hub);
    for (uint32_t i = 0; i < 4; ++i) {
        sessionUplink(hub, session, 50 + i);
        hub.pass(6000);
    }
    testing::internal::CaptureStderr();
    hub.pass(sessiondiag::kStaleAfterMs);
    const std::string log = testing::internal::GetCapturedStderr();
    ASSERT_TRUE(hub.stale.state);
    EXPECT_NE(log.find("session log:"), std::string::npos) << log;
    EXPECT_NE(log.find("LOGIN sent"), std::string::npos) << log;
    EXPECT_NE(log.find("uplink without a session"), std::string::npos) << log;
    EXPECT_NE(log.find("STALE raised"), std::string::npos) << log;
}

TEST(SessionDiagListener, TheEventLogCanBeDumpedOnDemand) {
    DiagRig hub;
    proto_sim_timer_advance_us(100'000'000);
    (void) openSession(hub);
    DP(hub).dlv_drop_session();
    testing::internal::CaptureStderr();
    hub.rol.dump_session_events();
    const std::string log = testing::internal::GetCapturedStderr();
    EXPECT_NE(log.find("session log: 3 entries"), std::string::npos) << log;
    EXPECT_NE(log.find("session confirmed"), std::string::npos) << log;
    EXPECT_NE(log.find("session dropped"), std::string::npos) << log;
}
