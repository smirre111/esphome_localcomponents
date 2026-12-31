// Phase 3 — exercise the REAL production lora_client.cpp via host shims.
//
// The class under test is esphome::lora_tracker::LORAListener defined in
// local_components/lora_client/lora_client.h. Its scheduler and NVS calls
// route into the same SimClock + nvs_slot store the model-based tests use,
// so the assertions and timing logic transfer directly.
//
// This is the regression test for the IV-mismatch bug actually running
// AGAINST the production code, not a parallel model.

#include "esphome/components/lora_client/lora_client.h"
#include "esphome/components/lora_tracker/lora_tracker.h"
#include "esphome/components/homeassistant/time/homeassistant_time.h"
#include "esphome/components/loracover/cover/lora_cover.h"
#include "esphome/components/loracover/sensor/lora_sensor.h"
#include "esphome/components/sensor/sensor.h"

// The MAC tests build frames with the REAL generated stubs, so the bytes
// are exactly what goes on the air.
#include "blinds.pb-c.h"
#include "TimedGrid.h"
#include "ClassAWindows.h"
#include "MacHdrCodec.h"
#include "PortTable.h"
#include "LoraTiming.h"

#include "sim/sim_clock.h"
#include "sim/sim_radio.h"
#include "sim/wire_codec.h"
#include "sim/crypto.h"

#include <psa/crypto.h>

#include <gtest/gtest.h>
#include <chrono>
#include <map>
#include <memory>
#include <algorithm>
#include "esphome/components/switch/switch.h"
#include "esphome/components/binary_sensor/binary_sensor.h"

using esphome::lora_tracker::LORAClient;
using esphome::lora_tracker::LORATracker;
using esphome::time::RealTimeClock;

namespace {

constexpr uint64_t kMacRol2 = 0xE08CFE5F9EC4ULL;

// A v1 uplink built by hand, AUTH = NONE: node `src` -> hub on `port`.
std::vector<uint8_t> v1_uplink(uint32_t fcnt, uint8_t port, const std::vector<uint8_t> &body,
                               uint8_t flags = 0, uint32_t acked_fcnt = 0, uint8_t src = 18,
                               uint8_t subnet = 2) {
    macwire::WireHdr h;
    h.flags      = flags;
    h.dst        = (uint8_t) esphome::lora_tracker::kHubAddress;
    h.src        = src;
    h.subnet     = subnet;
    h.fcnt       = fcnt;
    h.port       = port;
    h.acked_fcnt = acked_fcnt;
    return proto_sim::v1_plain_frame(h, body);
}

// A packed body PDU.
std::vector<uint8_t> pack_pdu(const NodeMacPdu *p) {
    std::vector<uint8_t> b(node_mac_pdu__get_packed_size(p));
    node_mac_pdu__pack(p, b.data());
    return b;
}
std::vector<uint8_t> pack_pdu(const NodeAppPdu *p) {
    std::vector<uint8_t> b(node_app_pdu__get_packed_size(p));
    node_app_pdu__pack(p, b.data());
    return b;
}

// A hub downlink decoded natively from its v1 bytes: the fixed header and the
// PORT's body (HubMacPdu / HubAppPdu / LoginMsg), with the command case named
// as the hub names it (hubframes::DownCase). Owns the unpacked body.
struct RealDown {
    hubframes::Hdr      hdr{};
    hubframes::Hdr     *header{&hdr};
    hubframes::DownCase cmd_case{hubframes::DL_NOT_SET};
    HubMacPdu   *mac{nullptr};
    HubAppPdu   *app{nullptr};
    LoginMsg    *login{nullptr};
    MacControl  *maccontrol{nullptr};
    GridSync    *gridsync{nullptr};
    ModeTest    *modetest{nullptr};
    TimeSync    *timesync{nullptr};
    ~RealDown() {
        if (mac) hub_mac_pdu__free_unpacked(mac, nullptr);
        if (app) hub_app_pdu__free_unpacked(app, nullptr);
        if (login) login_msg__free_unpacked(login, nullptr);
    }
};

RealDown *real_down_body(const macwire::WireHdr &w, const uint8_t *body, size_t len) {
    RealDown *d = new RealDown;
    d->hdr.destaddress   = w.dst;
    d->hdr.destsubnet    = w.subnet;
    d->hdr.senderaddress = w.src;
    d->hdr.fcnt         = w.fcnt;
    d->hdr.burstindex    = w.burst_idx;
    d->hdr.burstcount    = w.burst_cnt;
    d->hdr.onmark        = w.onMark();
    if (w.port == macwire::kPortMac0Mgmt) {
        d->mac = hub_mac_pdu__unpack(nullptr, len, body);
        if (d->mac) {
            d->cmd_case   = (hubframes::DownCase) d->mac->pdu_case;   // field numbers are the cases
            d->maccontrol = d->mac->maccontrol;
            d->gridsync   = d->mac->gridsync;
            d->modetest   = d->mac->modetest;
        }
    } else if (w.port == macwire::kPortApp) {
        d->app = hub_app_pdu__unpack(nullptr, len, body);
        if (d->app) {
            d->cmd_case = (hubframes::DownCase) d->app->pdu_case;
            d->timesync = d->app->timesync;
        }
    } else if (w.port == macwire::kPortSession) {
        d->login = login_msg__unpack(nullptr, len, body);
        if (d->login) d->cmd_case = hubframes::DL_LOGIN;
    }
    if (!d->mac && !d->app && !d->login) { delete d; return nullptr; }
    return d;
}

// A plaintext (AUTH = NONE) downlink; nullptr for a sealed or undecodable one.
RealDown *real_down_plain(const std::vector<uint8_t> &f) {
    macwire::WireHdr w;
    size_t off = 0, blen = 0;
    if (!macwire::decode(f.data(), f.size(), &w, &off, &blen) || w.auth() != macwire::Auth::None)
        return nullptr;
    return real_down_body(w, f.data() + off, blen);
}

// A plaintext MacControl uplink (PORT 0), as the node's MAC-0 emits it.
std::vector<uint8_t> mac_control_uplink(MacControl &mc, uint32_t fcnt, uint8_t src) {
    NodeMacPdu pdu = NODE_MAC_PDU__INIT;
    pdu.pdu_case   = NODE_MAC_PDU__PDU_MACCONTROL;
    pdu.maccontrol = &mc;
    return v1_uplink(fcnt, macwire::kPortMac0Mgmt, pack_pdu(&pdu), 0, 0, src);
}

// Tier 3 (mac-separation-implementation-plan.md section 2(b)): the
// deterministic node_nonce every session-establishing helper in this file
// uses (attach_encrypted_login_ack, and anything built on drive_session()).
// A real node mints this with esp_random(); a fixed, known value is what a
// test needs to re-derive the same K_enc/K_mac later (e.g. decrypt_downlink
// verifying what the hub sent).
constexpr uint32_t kTestNodeNonce = 0xACE55001u;

// Production initialises PSA Crypto in LORAListener::setup(). These scenarios
// construct the listener directly and never call setup() (it would also restore
// NVS and schedule its own logins, which each scenario controls itself), so PSA
// must be initialised here or every key import silently fails — and that is the
// ONE branch in decrypt_payload_gcm that returns false without logging.
void ensure_psa_ready() { ASSERT_EQ(psa_crypto_init(), PSA_SUCCESS); }

// Review HB4 (2026-10-25): a plaintext uplink before a session exists is NOT
// authenticated, so it no longer moves MAC-1, the timing, or any MAC/beacon
// state. Tests whose subject is the MAC or the timing therefore give the node a
// confirmed session and feed the uplink SEALED, as a real node in session
// sends it.
constexpr uint32_t kTestSessionId = 0x5E55105Eu;
// The listener holds a confirmed session under (kTestSessionId,
// kTestNodeNonce), exactly the keys both ends derive.
void give_session(LORAClient &rol) {
    ASSERT_EQ(psa_crypto_init(), PSA_SUCCESS);
    rol.registered_ = true;
    ASSERT_TRUE(rol.deriveSessionKeysForTest(kTestSessionId, kTestNodeNonce));
    rol.login_state_for_test().confirmed = true;
}
// A plaintext v1 uplink re-framed as the node seals it in that session.
std::vector<uint8_t> sealed_like_node(const std::vector<uint8_t> &plain) {
    macwire::WireHdr h;
    size_t off = 0, blen = 0;
    if (!macwire::decode(plain.data(), plain.size(), &h, &off, &blen))
        return plain;
    h.flags = macwire::withAuth(h.flags, macwire::Auth::Session);
    const std::vector<uint8_t> body(plain.begin() + off, plain.begin() + off + blen);
    return proto_sim::v1_session_frame(kTestSessionId, kTestNodeNonce,
                                       (uint8_t) esphome::lora_tracker::kHubAddress, h.src,
                                       /*downlink=*/false, h, body);
}
// Feed an uplink: sealed when the listener holds a confirmed session (a real
// node in session never sends plaintext), as it is otherwise.
void feed_sealed(LORAClient &rol, const std::vector<uint8_t> &plain) {
    std::vector<uint8_t> f = rol.session_confirmed() ? sealed_like_node(plain) : plain;
    rol.set_response(f.data(), f.size());
}

// Answer every outgoing LoginMsg with a properly ENCRYPTED ClientAvailable,
// exactly as the node's CMD_LOGIN handler does (store the nonce, then
// sendAvailable()).  The hub sets login_acked_ ONLY inside the successful-
// decrypt branch — a successful decrypt is what proves the node holds the
// matching base nonce — so a plaintext reply does NOT acknowledge a challenge.
// See lora_client.cpp: "Only now do we treat login as acknowledged".
void attach_encrypted_login_ack(proto_sim::SimRadio& radio,
                                LORAClient& listener,
                                uint32_t node_addr,
                                uint32_t subnet) {
    radio.add_sink([&radio, &listener, node_addr, subnet](const proto_sim::AirFrame& f) {
        if (f.dir != proto_sim::AirFrame::Dir::HubToNode) return;
        auto m = proto_sim::as_op(f);
        if (!m || m->cmd != proto_sim::LoraClientOperationMessage::Cmd::Login) return;
        // Only the node the login is ADDRESSED to answers it. With two nodes on
        // one radio an unfiltered ack answers every login as every node.
        if (m->header.destAddress != node_addr) return;

        const uint32_t base_nonce = m->login.nonce;
        constexpr uint32_t kMsgId = 1;   // node's first post-login-reset tx
        // Tier 3: this IS the session-opening uplink for this test's
        // purposes (the real node's first post-login uplink is the wake
        // beacon, which this simplified ack stands in for) — it must carry
        // sessionNonce, or the hub never derives K_enc/K_mac and nothing
        // past this point can decrypt.
        proto_sim::LoraClientResponseMessage inner;
        inner.header.destAddress   = esphome::lora_tracker::kHubAddress;
        inner.header.destSubnet    = subnet;
        inner.header.senderAddress = node_addr;
        inner.header.msgId         = kMsgId;
        inner.header.sessionNonce  = kTestNodeNonce;
        inner.proto                = proto_sim::LoraClientResponseMessage::Proto::Avail;
        inner.avail.available      = true;

        // A v1 SESSION frame under the keys of (base_nonce, kTestNodeNonce),
        // SESSION_OPENING carrying the node nonce, exactly as the node sends it.
        auto ack_bytes = proto_sim::seal_resp(inner, base_nonce, kTestNodeNonce);
        listener.set_response(ack_bytes.data(), ack_bytes.size());
    });
}

// Phase 3 regression of scenario B2: the production send_login() must reuse
// the same pending base nonce on every retry within a challenge cycle.
// This is the bug shipped in this session's fix; rebuilding with the fix
// reverted causes this test to fail (verified manually).
TEST(RealLoraClient, SendLoginReusesPendingNonceAcrossRetries) {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;

    // Wire shim hooks so the production set_timeout/set_interval/send/NVS
    // routes through our test harness.
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);

    LORATracker tracker;
    LORAClient  rol_2;
    rol_2.set_name("rol_2");
    rol_2.set_short_address(18);
    rol_2.set_subnet_address(2);
    rol_2.set_sleep_duration(21600);
    rol_2.set_address(kMacRol2);

    RealTimeClock time;
    time.set_now(0, /*valid=*/false);  // suppress startup-login NTP path
    rol_2.set_time(&time);

    tracker.register_client(&rol_2);  // sets parent_; without this,
                                      // send_login()'s guard would bail

    // Force registered_=true (production normally sets this from REGISTER /
    // NVS restore). We don't want the REGISTER path's own login scheduling
    // here — we want to call send_login() directly and observe the nonce
    // reuse invariant in isolation.
    rol_2.registered_ = true;

    // First challenge.
    rol_2.send_login();
    const uint32_t pending_first = rol_2.pending_session_id();
    ASSERT_NE(pending_first, 0u);

    // Two more retries before any ACK.
    rol_2.send_login();
    rol_2.send_login();

    EXPECT_EQ(rol_2.pending_session_id(), pending_first)
        << "REAL LORAListener::send_login() must reuse pending nonce on "
           "every retry — this is the production-side guarantee that "
           "the harness model also enforces.";

    // Every LoginMsg on the wire carries the same nonce.
    uint32_t observed = 0;
    int count = 0;
    for (const auto& f : radio.hub_to_node_frames()) {
        auto m = proto_sim::as_op(f);
        if (!m || m->cmd != proto_sim::LoraClientOperationMessage::Cmd::Login) continue;
        if (count == 0) observed = m->login.nonce;
        else EXPECT_EQ(m->login.nonce, observed)
            << "Production wire LoginMsg #" << (count + 1)
            << " has a different nonce than the first — pending-nonce "
               "fix must be in place.";
        ++count;
    }
    EXPECT_EQ(count, 3) << "Expected three LoginMsgs on the wire";
    EXPECT_EQ(observed, pending_first);

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

// Regression test for the do_login_and_arm_retry_ ordering fragility:
// the reset of login_acked_/login_retry_count_ MUST happen BEFORE
// send_login(). With async radio this is harmless ordering; with sync
// radio (the test harness, or a hypothetical future driver swap) the
// post-call reset would clobber an already-arrived ACK and leave the hub
// thinking login was never acknowledged.
//
// We drive the real do_login_and_arm_retry_ via the REGISTER → 500 ms
// timer path and inject a synchronous ACK into the LoginMsg send. End
// state with the fix: login_acked_ stays true. End state without the
// fix: login_acked_ is clobbered to false by the post-call reset.
TEST(RealLoraClient, DoLoginAndArmRetryResetsBeforeSend) {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;

    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);

    ensure_psa_ready();

    LORATracker tracker;
    LORAClient  rol_2;
    rol_2.set_name("rol_2");
    rol_2.set_short_address(18);
    rol_2.set_subnet_address(2);
    rol_2.set_sleep_duration(21600);
    rol_2.set_address(kMacRol2);
    RealTimeClock time; time.set_now(0, /*valid=*/false);
    rol_2.set_time(&time);
    tracker.register_client(&rol_2);

    // Every outgoing LoginMsg gets a synchronous, correctly encrypted ACK fed
    // back through the real LORAListener::set_response.
    attach_encrypted_login_ack(radio, rol_2, /*node_addr=*/18, /*subnet=*/2);

    // Drive the production REGISTER path, which schedules the login challenge
    // kRegisterToLoginDelayMs after the REGISTER (4 s today — it was raised
    // from 500 ms so the LoginMsg is not queued on top of the config bursts).
    proto_sim::LoraClientResponseMessage reg_msg;
    reg_msg.proto        = proto_sim::LoraClientResponseMessage::Proto::Register;
    reg_msg.reg.mac_addr = kMacRol2;
    auto reg_bytes = proto_sim::serialize_resp(reg_msg);
    rol_2.set_response(reg_bytes.data(), reg_bytes.size());

    // Fire that timer → do_login_and_arm_retry_ → send_login →
    // (sync sink inside the radio dispatch) → LORAListener::set_response
    // processes the Available reply → login_acked_ flips to true.
    // Derived from the production constant so a future retune does not
    // silently turn this regression test into a no-op.
    clock.tick(esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 100);

    EXPECT_TRUE(rol_2.login_acked())
        << "do_login_and_arm_retry_ must reset login_acked_=false BEFORE "
           "calling send_login(). Otherwise a synchronous ACK arriving "
           "during send_login() is silently clobbered, and the hub "
           "spends the next 24 hours retrying an already-acknowledged "
           "challenge.";

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

// =============================================================================
// Additional real-code scenarios — port the model-side coverage onto the
// production LORAListener so the test transcript actually exercises
// production source lines.
// =============================================================================

namespace real_helpers {

inline std::vector<uint8_t> serialize_register(uint64_t mac,
                                              bool needs_config = false) {
    proto_sim::LoraClientResponseMessage m;
    m.proto            = proto_sim::LoraClientResponseMessage::Proto::Register;
    m.reg.mac_addr     = mac;
    m.reg.needs_config = needs_config;
    return proto_sim::serialize_resp(m);
}

inline std::vector<uint8_t> serialize_avail(uint8_t sender, uint32_t msg_id) {
    proto_sim::LoraClientResponseMessage m;
    m.header.senderAddress = sender;
    m.header.msgId         = msg_id;
    m.proto                = proto_sim::LoraClientResponseMessage::Proto::Avail;
    m.avail.available      = true;
    return proto_sim::serialize_resp(m);
}

struct RealHubHarness {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    LORATracker  tracker;
    LORAClient   rol;
    RealTimeClock time;

    explicit RealHubHarness(uint8_t addr, uint64_t mac) {
        esphome::shim_hooks::set_active_clock(&clock);
        esphome::shim_hooks::reset_nvs();
        esphome::lora_tracker::shim_hooks::set_active_radio(&radio);

        rol.set_name("rol");
        rol.set_short_address(addr);
        rol.set_subnet_address(2);
        rol.set_sleep_duration(21600);
        rol.set_address(mac);
        time.set_now(0, /*valid=*/true);  // NTP-synced from boot
        rol.set_time(&time);
        tracker.register_client(&rol);
    }
    ~RealHubHarness() {
        esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
        esphome::shim_hooks::set_active_clock(nullptr);
    }
};

} // namespace real_helpers

// ---------------------------------------------------------------------------
// A GridSync is re-published until the node confirms it. Measured 2026-09-15
// on node 2: the single GridSync sent after a login was lost and nothing re-sent
// it — the node sat in Mode A for 13 minutes with Timed Mode ON.
// ---------------------------------------------------------------------------

namespace {
// handle_command_ack_ is protected. A probe that adds no state, so the harness's
// listener can be addressed through it — the node's CommandAck reaches exactly
// this function in production (set_response -> handle_command_ack_).
struct AckProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::handle_command_ack_;
    using esphome::lora_tracker::LORAListener::cfg;
    using esphome::lora_tracker::LORAListener::mac;
    using esphome::lora_tracker::LORAListener::published_resync_max_s_;
    using esphome::lora_tracker::LORAListener::delivery_busy_;
    using esphome::lora_tracker::LORAListener::on_grid_sync_acked_;
    using esphome::lora_tracker::LORAListener::on_grid_sync_failed_;
    using esphome::lora_tracker::LORAListener::ctl;
    using esphome::lora_tracker::LORAListener::ctl_cmd_;
    using esphome::lora_tracker::LORAListener::ctl_request_;
    using esphome::lora_tracker::LORAListener::setup_queue_;
    // A Control-channel command "in flight" the way the glue would have left it:
    // sent under every id in `ids`, with the slot's command as it stands. No timer
    // is armed (the tests that need one send for real).
    void ctlInFlight(std::initializer_list<uint32_t> ids) {
        this->cancel_timeout("dlv_ctl");
        auto &s = this->dlv_slot_for_test(esphome::lora_tracker::CH_CONTROL);
        s.req = this->ctl_request_();
        s.acks.clear();
        for (uint32_t id : ids) s.acks.add(id, id);
        s.first_fcnt  = ids.size() ? *ids.begin() : 0;
        s.last_fcnt   = ids.size() ? *(ids.end() - 1) : 0;
        s.awaiting_ack = true;
    }
    // Put a ScheduleConfig push "in flight" the way the glue would have left it:
    // sent under `id`, which stands for schedule version `tag`, with `retries`
    // spent. No timer is armed (the tests that need one send for real).
    void pushInFlight(uint32_t id, uint8_t retries, uint32_t tag) {
        this->cancel_timeout("dlv_cfg");
        auto &s = this->dlv_slot_for_test(esphome::lora_tracker::CH_CONFIG);
        s.req = {};
        s.req.what   = "ScheduleConfig";
        s.req.policy = deliverypolicy::kSchedulePolicy;
        s.req.on_delivered = [this](const esphome::lora_tracker::DeliveryConfirm &c) {
            return this->on_schedule_acked_(c.tag);
        };
        s.acks.clear();
        s.acks.add(id, tag);
        s.awaiting_ack = true;
        s.retry_count  = retries;
    }
    // A GridSync "in flight" the way the glue would have left it: published under
    // every id in `ids` (each its own tag, as in production), no timer armed.
    void gridInFlight(std::initializer_list<uint32_t> ids) {
        this->cancel_timeout("dlv_mac");
        auto &s = this->dlv_slot_for_test(esphome::lora_tracker::CH_MAC);
        s.req = {};
        s.req.what    = "GridSync";
        s.req.policy  = deliverypolicy::kGridSyncPolicy;
        s.req.on_delivered = [this](const esphome::lora_tracker::DeliveryConfirm &c) {
            return this->on_grid_sync_acked_(c.log_id);
        };
        s.req.on_fail = [this]() { this->on_grid_sync_failed_(); };
        s.acks.clear();
        for (uint32_t id : ids) s.acks.add(id, id);
        s.awaiting_ack = true;
        s.retry_count  = 0;
    }
    // No GridSync on record at all.
    void noGrid() {
        this->cancel_timeout("dlv_mac");
        auto &s = this->dlv_slot_for_test(esphome::lora_tracker::CH_MAC);
        s.awaiting_ack = false;
        s.retry_count  = 0;
        s.acks.clear();
    }
    // No push on record at all (schedule, nor config).
    void noPush() {
        this->cancel_timeout("dlv_cfg");
        auto &s = this->dlv_slot_for_test(esphome::lora_tracker::CH_CONFIG);
        s.awaiting_ack = false;
        s.retry_count  = 0;
        s.acks.clear();
        this->cancel_timeout("dlv_set");
        this->dlv_slot_for_test(esphome::lora_tracker::CH_SETUP).awaiting_ack = false;
        this->setup_queue_.clear();
    }
};
void deliverAck(LORAClient &rol, uint32_t msgid) {
    static_cast<AckProbe &>(rol).handle_command_ack_(msgid);
}
AckProbe &AK(LORAClient &rol) { return static_cast<AckProbe &>(rol); }
// The node acks the ACKED config push (review rollout-3 D1): ClientConfig, then
// each CoverConfig, one at a time on the setup channel.
void ackConfigPushes(LORAClient &rol) {
    for (int i = 0; i < 8; ++i) {
        auto &s = rol.dlv_slot_for_test(esphome::lora_tracker::CH_SETUP);
        if (!s.awaiting_ack) break;
        deliverAck(rol, s.last_fcnt);
    }
}
}  // namespace

TEST(RealLoraClient, AnUnconfirmedGridSyncIsRepublishedUntilTheNodeAcksIt) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    ASSERT_TRUE(h.rol.gridSyncAwaitingAck());
    const uint32_t first = AK(h.rol).mac().acks.id[0];

    h.clock.tick(esphome::lora_tracker::LORAListener::kGridSyncRetryMs + 1);
    EXPECT_EQ(h.rol.gridSyncRepublishes(), 1u) << "no confirmation: published again";
    EXPECT_TRUE(h.rol.gridSyncAwaitingAck());

    deliverAck(h.rol, first);   // a late ack for the FIRST publish still counts
    EXPECT_FALSE(h.rol.gridSyncAwaitingAck());
    h.clock.tick(5 * esphome::lora_tracker::LORAListener::kGridSyncRetryMs);
    EXPECT_EQ(h.rol.gridSyncRepublishes(), 1u) << "confirmed: no more re-publishes";
}

TEST(RealLoraClient, AnAckForAnotherFrameDoesNotConfirmTheGrid) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    ASSERT_TRUE(h.rol.gridSyncAwaitingAck());
    deliverAck(h.rol, AK(h.rol).mac().acks.id[0] + 100);
    EXPECT_TRUE(h.rol.gridSyncAwaitingAck())
        << "only an ack naming a GridSync's own msgid confirms the grid";
}

TEST(RealLoraClient, GridSyncRepublishingIsBounded) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    for (int i = 0; i < 20; ++i)
        h.clock.tick(esphome::lora_tracker::LORAListener::kGridSyncRetryMs + 1);
    EXPECT_EQ(h.rol.gridSyncRepublishes(),
              esphome::lora_tracker::LORAListener::kGridSyncMaxRepublishes)
        << "a node that never answers must not cost a burst every 6 s forever";
    EXPECT_FALSE(h.rol.gridSyncAwaitingAck());
}

// ---------------------------------------------------------------------------
// Placement asks the INTERVAL question, not the high-water one.
//
// nextPlacementT0_ is the production path: every placed downlink comes through
// send_aligned_ into it. It used to call the two-argument
// nextClearT0ForSlotUs, which floors the search at the END of the latest
// reservation — so a short frame whose air was free BEFORE a later burst was
// pushed past that burst instead of being placed in the hole. Measured
// 2026-09-15: two of node 2's marks never sent around a beacon, two empty
// windows. At the time that was one short of demotion — three empty windows
// tripped kMaxMissedMarks and dropped the node to Mode A's three windows per
// round plus the promotion trial's one instead of Mode B's single window, so
// the hub was causing the very receive-duty cost Mode B exists to avoid. That
// demotion was retired on 2026-09-20; the fix now buys latency instead.
//
// The five-argument form was written to replace it and says so in its own
// comment; only the ModeTest mark scheduler had ever been converted.
// ---------------------------------------------------------------------------

// NO CLIENT-SIDE WITNESS HERE, deliberately (2026-09-20).
//
// A test was written at this point asserting that nextPlacementT0_ returns a
// free mark before a later reservation. It was UNFALSIFIABLE and has been
// removed: this file compiles against the SHIM tracker, whose five-argument
// nextClearT0ForSlotUs forwards straight to the two-argument one
// (shims/.../lora_tracker.cpp:113-116), discarding copies, len and
// expects_reply. Both forms therefore return the same answer here, so the test
// passed with the fix present OR absent — a mutant reverting the call site
// SURVIVED against it, which is how this was caught.
//
// The SEMANTICS are covered where the real LORATracker is compiled:
// RealTrackerDefer.AMarkBeforeAQueuedBeaconIsClear queues a beacon at a later
// mark and asserts the earlier mark is still chosen — "the air before the
// beacon is free; placing after its END skipped marks". That is exactly the
// interval-vs-high-water distinction, and it passes.
//
// What remains unverified by any test is the WIRING — that nextPlacementT0_
// passes the shape through rather than asking the two-argument question. The
// signature change makes that a compile-time property, and adding a call
// recorder to the shim to assert it would be more machinery than the one-line
// call site is worth.

// ---------------------------------------------------------------------------
// A node asks for its grid again. Measured 2026-09-15 on node 2 (fw 1.0.92): a
// demoted node that kept its grid came back 11 ms off its marks after ~17 minutes
// without a beacon.
// ---------------------------------------------------------------------------

namespace {
struct SyncRequestProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::handle_grid_sync_request_;
};
void deliverSyncRequest(LORAClient &rol) {
    GridSyncRequest r = GRID_SYNC_REQUEST__INIT;
    r.reason          = (uint32_t) timedmode::SyncRequestReason::AnchorStale;
    r.ssinceanchorfix = 1200;
    static_cast<SyncRequestProbe &>(rol).handle_grid_sync_request_(&r);
}
// Timed mode on and the first GridSync confirmed, as a node on its grid has it.
void confirmedGrid(real_helpers::RealHubHarness &h) {
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    ASSERT_TRUE(h.rol.gridSyncAwaitingAck());
    deliverAck(h.rol, AK(h.rol).mac().acks.id[0]);
    ASSERT_FALSE(h.rol.gridSyncAwaitingAck());
}
}  // namespace

// THE SWITCH MUST ACTUALLY REACH THE LADDER (2026-09-21).
//
// timed_mode_policy_test has four witnesses for optimistic single shot, and
// none of them can see this: they build a HubBelief by hand and call
// txRefusalFor directly, so they would pass unchanged if
// enable_optimistic_single_shot() wrote to a field nothing reads. That is the
// shape of the two fixes this session that a green suite certified and hardware
// proved inert.
//
// This drives the PRODUCTION path instead: setter -> optimistic_single_shot_ ->
// hubBeliefNow_()'s stamp -> txRefusalNow(). The preference is stamped in
// hubBeliefNow_() rather than stored in belief_ on purpose — belief_ holds only
// what the hub has OBSERVED, and an operator's choice is not an observation.
TEST(RealLoraClient, TheOptimisticSwitchChangesThisListenersOwnDecision) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    confirmedGrid(h);

    // The hub only knows a firmware version once a decrypted beacon has carried
    // one (hubBeliefNow_: firmware_known = node_fw_version_ != 0), and
    // FirmwareUnknown is tested BEFORE either staleness rung. Without this the
    // ladder stops at refusal 5 and the staleness rungs are never reached —
    // which is exactly what the precondition below caught on the first run.
    h.rol.node_fw_version_ = 10104;   // 1.1.4

    // A node that reported a good phase: every rung passes and single shot is
    // granted, which is the only starting point from which "stale" is the ONLY
    // thing that can later refuse it.
    h.rol.notePhaseReportForTest(/*rtc_slow_src=*/2, /*err_us=*/500,
                                 /*spread_us=*/800, /*samples=*/8,
                                 /*outside_guard=*/0, /*node_timed_rx=*/true);
    ASSERT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::None)
        << "precondition: a fresh, good phase report grants single shot";

    // Age it past the hub's own published bound. Now the ONLY failing rung is
    // the staleness one — asserted, not assumed, so a setup that lands on some
    // other rung fails here instead of passing for the wrong reason.
    proto_sim_timer_advance_us((int64_t) 24 * 60 * 60 * 1'000'000LL);
    ASSERT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::ConfirmationStale)
        << "precondition: staleness, and nothing else, is what now refuses";
    ASSERT_EQ(h.rol.txPolicyNow(), timedmode::TxPolicy::Burst);

    // THE ASSERTION: the switch, on the real listener, changes the real
    // decision. Default off, so this is also the proof the default was inert.
    ASSERT_FALSE(h.rol.optimistic_single_shot()) << "must default OFF";
    h.rol.enable_optimistic_single_shot(true);

    EXPECT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::None)
        << "the switch must reach hubBeliefNow_() and the ladder — if this "
           "still reads ConfirmationStale the setter is writing to a field "
           "nothing reads, which is a switch that toggles nothing";
    EXPECT_EQ(h.rol.txPolicyNow(), timedmode::TxPolicy::SingleShot);

    // ...and turning it back off restores the refusal, so the effect is the
    // switch's and not something latched once on the way through.
    h.rol.enable_optimistic_single_shot(false);
    EXPECT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::ConfirmationStale);
    EXPECT_EQ(h.rol.txPolicyNow(), timedmode::TxPolicy::Burst);
}

TEST(RealLoraClient, TheOptimisticSwitchStillBurstsOnPositiveEvidence) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    confirmedGrid(h);
    // FirmwareUnknown is tested before either staleness rung — see the sibling
    // test above. Without a version the ladder stops at refusal 5.
    h.rol.node_fw_version_ = 10104;   // 1.1.4
    h.rol.notePhaseReportForTest(2, 500, 800, 8, 0, true);
    proto_sim_timer_advance_us((int64_t) 24 * 60 * 60 * 1'000'000LL);
    h.rol.enable_optimistic_single_shot(true);
    ASSERT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::None)
        << "precondition: the switch has granted single shot on a stale belief";

    // Now withdraw the grid: positive evidence that the node is NOT on it. The
    // switch relaxes aged-out evidence only, never a fact the hub observed.
    h.rol.enable_timed_mode(false);
    EXPECT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::GridDisabled)
        << "optimism must never outrank something the hub actually knows";
    EXPECT_EQ(h.rol.txPolicyNow(), timedmode::TxPolicy::Burst);
}

namespace {
// handle_beacon_ is protected, like handle_command_ack_ and
// handle_grid_sync_request_ above. Same probe pattern, and for the same reason:
// the node's wake beacon reaches exactly this function in production, so a test
// that goes through it is testing the production path rather than a hook.
struct BeaconProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::handle_beacon_;
};

// One wake beacon carrying the PREVIOUS wake's Class A funnel.
//
// Only the fields the ledger reads are set; the rest stay at INIT defaults.
// prevbeaconfcnt is the wake's identity — the ledger keys on it so a wake
// reported twice is counted once.
void deliverBeaconWithWakeFunnel(LORAClient &rol, uint32_t prev_msgid,
                                 uint32_t windows, uint32_t hits,
                                 uint32_t detected, uint32_t crc) {
    NodeWakeBeacon b     = NODE_WAKE_BEACON__INIT;
    b.reason             = (WakeReason) WAKE_REASON__WAKE_TIMER_CHECKIN;
    b.mode               = NODE_MODE__MODE_AUTO;
    b.prevbeaconfcnt    = prev_msgid;
    b.prevwakewindows    = windows;
    b.prevwakehits       = hits;
    b.prevwakedetected   = detected;
    b.prevwakecrcvalid   = crc;
    static_cast<BeaconProbe &>(rol).handle_beacon_(&b);
}
}  // namespace

// MODE C's CLASS A LEDGER (2026-09-22).
//
// Both halves of this measurement already existed and were never added up: the
// hub places one reply into RX1 on every check-in, and the node reports that
// wake's funnel in its NEXT beacon. Without the pair, an empty Class A window
// is ambiguous between "nothing was aimed at it" and "aimed and missed" — which
// is exactly why no Class A FER could be quoted from the 2026-09-21 Mode C run
// (`windows 4 hits 1`, `windows 2 hits 1`).
//
// offered is counted at the PLACEMENT, so it answers the question the funnel
// alone cannot: did the hub aim a frame at a window it believed open.
TEST(RealLoraClient, TheClassALedgerCountsOnlyFramesActuallyPlaced) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    give_session(h.rol);

    ASSERT_EQ(h.rol.class_a_stats().offered, 0u) << "a fresh listener owes nothing";

    std::vector<uint8_t> payload{1, 2, 3, 4};

    // DECLINE 1 — the default. A node that has never said it is in AUTO is
    // MODE_INTERACTIVE and opens no Class A window at all.
    ASSERT_EQ(h.rol.node_mode_, (uint32_t) NODE_MODE__MODE_INTERACTIVE);
    ASSERT_EQ(h.rol.send_into_class_a_window_(payload.data(), payload.size()),
              LORAClient::ClassAPlacement::NotClassA);
    EXPECT_EQ(h.rol.class_a_stats().offered, 0u);

    // DECLINE 2 — Class A, but the hub has never heard an uplink from this node,
    // so there is no origin to hang the window off.
    //
    // THIS is the rung the first version of this test claimed to exercise. It
    // called send_timesync() on a node left at the INTERACTIVE default, so it
    // stopped at DECLINE 1 and never reached here — a mutant that counted a
    // NoUplinkStamp decline as an offer SURVIVED it, as did deleting the
    // increment outright. The mode check is what the order of the ladder makes
    // load-bearing.
    h.rol.node_mode_ = (uint32_t) NODE_MODE__MODE_AUTO;
    ASSERT_EQ(h.rol.link_timing().last_uplink_t0_us(), 0);
    ASSERT_EQ(h.rol.send_into_class_a_window_(payload.data(), payload.size()),
              LORAClient::ClassAPlacement::NoUplinkStamp);
    EXPECT_EQ(h.rol.class_a_stats().offered, 0u)
        << "a declined placement is not an offer: counting it would inflate the "
           "denominator with frames that never went into a window";

    // PLACED — the node's own uplink gives the window an origin. Without this
    // half the test is one-sided: it proves the counter does not over-count
    // while saying nothing about whether it counts at all.
    constexpr int64_t kT0 = 100'000;
    h.tracker.last_rx_t0_us_v  = kT0;
    h.tracker.rx_uncertainty_v = 250;
    auto from_self = real_helpers::serialize_avail(/*sender=*/18, /*msg_id=*/1);
    feed_sealed(h.rol, from_self);
    ASSERT_EQ(h.rol.link_timing().last_uplink_t0_us(), kT0)
        << "the node's OWN uplink is the origin — precondition, not the claim";

    ASSERT_EQ(h.rol.send_into_class_a_window_(payload.data(), payload.size()),
              LORAClient::ClassAPlacement::Placed);
    EXPECT_EQ(h.rol.class_a_stats().offered, 1u)
        << "the hit rate divides by this, so the increment has to be pinned: "
           "deleting it left the earlier version of this test green";

    // DECLINE 3 — both windows gone. The node is asleep, and this is the rung a
    // dense Mode C campaign hits most often, not a corner case: every check-in
    // the hub answers late lands here. A mutant that counted it as an offer
    // survived the three-stage version of this test, which is the whole reason
    // this stage exists — an inflated denominator makes Class A look worse than
    // it is, and the funnel is what the mode is being judged on.
    proto_sim_timer_advance_us(3 * 1'000'000);  // past RX2 at t0 + 2 s
    ASSERT_EQ(h.rol.send_into_class_a_window_(payload.data(), payload.size()),
              LORAClient::ClassAPlacement::WindowsPast);
    EXPECT_EQ(h.rol.class_a_stats().offered, 1u)
        << "a frame the hub declined to send because the node is asleep was "
           "never aimed at a window; counting it would inflate the denominator";
}

// Review HB13: send_into_class_a_window_ ignored mac0_send_'s result, so a frame
// the transmit pool refused still answered Placed and was counted as offered --
// a lost TimeSync reported as sent and an inflated Class A denominator.
TEST(RealLoraClient, AClassAReplyThePoolRefusesIsNeitherPlacedNorOffered) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    give_session(h.rol);
    h.rol.node_mode_ = (uint32_t) NODE_MODE__MODE_AUTO;
    h.tracker.last_rx_t0_us_v  = 100'000;
    h.tracker.rx_uncertainty_v = 250;
    auto from_self = real_helpers::serialize_avail(/*sender=*/18, /*msg_id=*/1);
    feed_sealed(h.rol, from_self);
    ASSERT_EQ(h.rol.link_timing().last_uplink_t0_us(), 100'000) << "precondition: an origin for the windows";

    std::vector<uint8_t> payload{1, 2, 3, 4};
    h.tracker.drop_next_sends = 1;
    EXPECT_EQ(h.rol.send_into_class_a_window_(payload.data(), payload.size()),
              LORAClient::ClassAPlacement::Dropped);
    EXPECT_EQ(h.rol.class_a_stats().offered, 0u) << "a refused frame was counted as offered";
    EXPECT_EQ(h.rol.send_into_class_a_window_(payload.data(), payload.size()),
              LORAClient::ClassAPlacement::Placed) << "and the next one is placed";
    EXPECT_EQ(h.rol.class_a_stats().offered, 1u);
}

// A v1 uplink's on-air length is a T0 input as it stands (fixed header, tag
// over the raw bytes): an admitted uplink becomes the node's Class A origin.
TEST(RealLoraClient, AnAdmittedUplinkBecomesTheClassAOrigin) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    give_session(h.rol);
    h.tracker.last_rx_t0_us_v = 100'000;
    auto f = real_helpers::serialize_avail(18, 1);
    feed_sealed(h.rol, f);
    EXPECT_EQ(h.rol.link_timing().last_uplink_t0_us(), 100'000);
}



TEST(RealLoraClient, TheClassALedgerAccumulatesTheNodesOwnFunnel) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;

    // Two wakes, each reporting the PREVIOUS wake's funnel, as the beacon does.
    deliverBeaconWithWakeFunnel(h.rol, /*prev_msgid=*/11,
                                /*windows=*/2, /*hits=*/1, /*detected=*/1, /*crc=*/1);
    deliverBeaconWithWakeFunnel(h.rol, /*prev_msgid=*/12,
                                /*windows=*/3, /*hits=*/2, /*detected=*/2, /*crc=*/2);

    const auto &s = h.rol.class_a_stats();
    EXPECT_EQ(s.windows,   5u);
    EXPECT_EQ(s.hits,      3u);
    EXPECT_EQ(s.detected,  3u);
    EXPECT_EQ(s.crc_valid, 3u) << "true FER is 1 - crcValid/detected, so both "
                                  "stages have to be carried, not just the total";
}

TEST(RealLoraClient, TheClassALedgerDoesNotDoubleCountOneWake) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;

    // THE GUARD THIS TEST EXISTS FOR. Each beacon reports the PREVIOUS wake, so
    // two beacons from one wake carry the SAME prevbeaconfcnt and the same
    // funnel. fw 1.1.2 and 1.1.3 both did exactly that — a MODE_CHANGED and a
    // TIMER_CHECKIN per wake — and the one-uplink fix in 1.1.4 is what stopped
    // it. The ledger must not depend on that fix holding.
    deliverBeaconWithWakeFunnel(h.rol, /*prev_msgid=*/21,
                                /*windows=*/2, /*hits=*/1, /*detected=*/1, /*crc=*/1);
    deliverBeaconWithWakeFunnel(h.rol, /*prev_msgid=*/21,
                                /*windows=*/2, /*hits=*/1, /*detected=*/1, /*crc=*/1);

    const auto &s = h.rol.class_a_stats();
    EXPECT_EQ(s.windows, 2u) << "the same wake, reported twice, is ONE wake — a "
                                "regression of the one-uplink fix must not "
                                "silently halve the apparent FER";
    EXPECT_EQ(s.hits,    1u);
}

TEST(RealLoraClient, ANodeAskingForItsGridIsSentItAgain) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    confirmedGrid(h);
    // esp_timer, not SimClock: the hub stamps a publish on esp_timer_get_time(), and
    // the gate counts whole seconds, so exactly 60 s after a 1 us stamp reads 59.
    proto_sim_timer_advance_us((int64_t) (timedmode::kHubSyncRequestMinIntervalS + 1) * 1'000'000);

    deliverSyncRequest(h.rol);
    EXPECT_TRUE(h.rol.gridSyncAwaitingAck())
        << "published again, and waiting for the node to confirm it like any GridSync";
    EXPECT_EQ(h.rol.gridSyncRequestsAnswered(), 1u);
}

TEST(RealLoraClient, ARequestWithinAMinuteOfAPublishIsNotAnswered) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    confirmedGrid(h);
    proto_sim_timer_advance_us((int64_t) (timedmode::kHubSyncRequestMinIntervalS - 1) * 1'000'000);

    deliverSyncRequest(h.rol);
    EXPECT_FALSE(h.rol.gridSyncAwaitingAck()) << "at most one burst a minute, however many ask";
    EXPECT_EQ(h.rol.gridSyncRequestsIgnored(), 1u);
}

TEST(RealLoraClient, ARequestWhileAGridSyncAwaitsItsAckIsNotAnswered) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    ASSERT_TRUE(h.rol.gridSyncAwaitingAck());
    const uint8_t republishes = h.rol.gridSyncRepublishes();

    deliverSyncRequest(h.rol);
    EXPECT_EQ(h.rol.gridSyncRequestsIgnored(), 1u)
        << "the re-publish is already doing the job";
    EXPECT_EQ(h.rol.gridSyncRepublishes(), republishes) << "and the request adds nothing to it";
}

// ---------------------------------------------------------------------------
// Review finding 1 (2026-09-15): a plaintext uplink was acted on while the session
// was confirmed. The header is in the clear on every frame, so the msgid an attacker
// needs is not a secret, and dispatch is not inert — one admitted frame retires a
// command, confirms a push, or sets the single-shot belief.
// ---------------------------------------------------------------------------

namespace {
struct TrackedOpProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::ctl;
    using esphome::lora_tracker::LORAListener::ctl_cmd_;
};

std::vector<uint8_t> plaintext_ack_frame(uint32_t msgid, uint32_t ack_msg_id,
                                         bool timed_rx_active) {
    PhaseReport pr       = PHASE_REPORT__INIT;
    pr.samples           = 12;
    pr.rtcslowsrc        = 2;          // crystal
    pr.timedrxactive     = timed_rx_active;

    MacAck ack           = MAC_ACK__INIT;
    ack.status           = ACK_STATUS__ACK_OK;
    ack.phase            = &pr;
    NodeMacPdu pdu       = NODE_MAC_PDU__INIT;
    pdu.pdu_case         = NODE_MAC_PDU__PDU_ACK;
    pdu.ack              = &ack;
    return v1_uplink(msgid, macwire::kPortMac0Mgmt, pack_pdu(&pdu), macwire::kFlagAck, ack_msg_id);
}
}  // namespace

TEST(RealLoraClient, AForgedPlaintextAckCannotRetireATrackedCommand) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_         = true;
    h.rol.login_state_for_test().confirmed = true;   // the node has proved it holds the key
    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                               COV_OPERATION__CMD_OPEN, 0.0f);
    auto &op = static_cast<TrackedOpProbe &>(h.rol);
    ASSERT_TRUE(op.ctl().awaiting_ack) << "precondition: a command is in flight";

    // Just above the hub's replay counter: inside the 1024-wide window, which is
    // what an attacker reading the plaintext header would choose.
    auto forged = plaintext_ack_frame(/*msgid=*/5, op.ctl().last_fcnt, false);
    h.rol.set_response(forged.data(), forged.size());

    EXPECT_TRUE(op.ctl().awaiting_ack)
        << "an unauthenticated ack must not retire a command the node may never have had";
    EXPECT_EQ(h.rol.plaintextRefused(), 1u);
}

TEST(RealLoraClient, AForgedPlaintextAckCannotEarnSingleShot) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_        = true;
    h.rol.login_state_for_test().confirmed = true;

    auto forged = plaintext_ack_frame(/*msgid=*/5, /*ack_msg_id=*/1, /*timed=*/true);
    h.rol.set_response(forged.data(), forged.size());

    EXPECT_FALSE(h.rol.hubBelief().phase_reported)
        << "the phase report is evidence only when the frame carrying it was authenticated";
    EXPECT_FALSE(h.rol.hubBelief().node_timed_rx);
    EXPECT_EQ(h.rol.txPolicyNow(), timedmode::TxPolicy::Burst);
}

TEST(RealLoraClient, PlaintextBeforeASessionIsAcceptedButNeverTrusted) {
    // Review HB4 / P5 (2026-10-25). Before a session there is nothing to
    // authenticate with, so a plaintext uplink is still ACCEPTED (refusing it
    // would silence the node's telemetry) -- but it is not trusted: it moves
    // neither the MAC-1 counter nor the timing, and its ack / PhaseReport are
    // not acted on.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;           // no session confirmed: the node holds no key
    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_OPEN, 0.0f);
    auto &op = static_cast<TrackedOpProbe &>(h.rol);
    ASSERT_TRUE(op.ctl().awaiting_ack) << "precondition: a command is in flight";
    h.tracker.last_rx_t0_us_v = 100'000;

    auto frame = plaintext_ack_frame(/*msgid=*/5, op.ctl().last_fcnt, /*timed=*/true);
    h.rol.set_response(frame.data(), frame.size());

    EXPECT_EQ(h.rol.plaintextRefused(), 0u) << "refusing here would close the bootstrap";
    EXPECT_EQ(h.rol.sequencer().rxId(), 0u) << "an unauthenticated FCNT moved the MAC-1 counter";
    EXPECT_EQ(h.rol.link_timing().last_uplink_t0_us(), 0) << "an unauthenticated frame moved the timing";
    EXPECT_TRUE(op.ctl().awaiting_ack) << "a plaintext ack retired a tracked command";
    EXPECT_FALSE(h.rol.hubBelief().phase_reported) << "a plaintext PhaseReport reached the belief";
}

TEST(RealLoraClient, AForgedPlaintextFcntCannotBlockTheSessionOpeningUplink) {
    // Review HB4: before the fix one forged AUTH=NONE frame at FCNT 1000 after a
    // LOGIN moved the hub's receive counter, and the node's real
    // session-opening uplink (FCNT 1) was then refused as "duplicate or old" --
    // repeatable after every login retry, a pre-authentication DoS.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    h.rol.registered_ = true;
    auto base = std::make_shared<uint32_t>(0);
    h.radio.add_sink([base](const proto_sim::AirFrame &f) {
        if (f.dir != proto_sim::AirFrame::Dir::HubToNode) return;
        auto m = proto_sim::as_op(f);
        if (m && m->cmd == proto_sim::LoraClientOperationMessage::Cmd::Login) *base = m->login.nonce;
    });
    h.rol.send_login();
    ASSERT_NE(*base, 0u) << "precondition: a LOGIN went out";

    // Between the LOGIN and the node's reply: one forged plaintext frame.
    auto forged = serialize_avail(/*sender=*/18, /*msg_id=*/1000);
    h.rol.set_response(forged.data(), forged.size());

    // The node's real session-opening uplink, FCNT 1, sealed under the new keys.
    proto_sim::LoraClientResponseMessage inner;
    inner.header.destAddress   = esphome::lora_tracker::kHubAddress;
    inner.header.destSubnet    = 2;
    inner.header.senderAddress = 18;
    inner.header.msgId         = 1;
    inner.header.sessionNonce  = kTestNodeNonce;
    inner.proto                = proto_sim::LoraClientResponseMessage::Proto::Avail;
    inner.avail.available      = true;
    auto reply = proto_sim::seal_resp(inner, *base, kTestNodeNonce);
    h.rol.set_response(reply.data(), reply.size());
    EXPECT_TRUE(h.rol.session_confirmed())
        << "the node's session-opening uplink was refused after a forged plaintext FCNT";
}


// Characterisation (CCN refactor of set_response): the branches no other test
// reaches -- undecodable bytes, the never-legitimate plaintext LOGIN uplink,
// and the fan-out of an admitted plaintext frame to the child nodes.
namespace {
// Records every application indication (S6) it is handed: the decoded header,
// the body case and the authentic flag; plus REGISTER notices.
struct RecordingNode : esphome::lora_tracker::LORAClientNode {
    struct Got {
        mac::MacHdr hdr;
        int proto_case;
        bool authentic;
        uint64_t beacon_epoch;   // NodeWakeBeacon.nodeepoch, 0 for anything else
    };
    std::vector<Got> got;
    int registers{0};
    void on_app_indication(const esphome::lora_tracker::AppIndication &ind) override {
        const bool beacon = ind.msg->proto_case == hubframes::UL_BEACON && ind.msg->beacon;
        got.push_back(Got{ind.hdr, (int) ind.msg->proto_case, ind.authentic,
                          beacon ? ind.msg->beacon->nodeepoch : 0});
    }
    void on_register() override { ++registers; }
};

// A LoginMsg body on PORT 1 without K_AUTH: no node ever sends one.
std::vector<uint8_t> plaintext_login_uplink(uint32_t msgid) {
    LoginMsg login       = LOGIN_MSG__INIT;
    login.nonce          = 0x1234;
    std::vector<uint8_t> body(login_msg__get_packed_size(&login));
    login_msg__pack(&login, body.data());
    return v1_uplink(msgid, macwire::kPortSession, body);
}
}  // namespace

TEST(RealLoraClient, UndecodableBytesAreDroppedWithoutAnyEffect) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    RecordingNode node;
    h.rol.register_lora_node(&node);
    const size_t tx_before = h.radio.transcript().size();
    uint8_t garbage[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x01, 0x02};
    h.rol.set_response(garbage, sizeof(garbage));
    EXPECT_EQ(h.rol.sequencer().rxId(), 0u);
    EXPECT_TRUE(node.got.empty());
    EXPECT_EQ(h.radio.transcript().size(), tx_before);
}

// Group addressing (docs/subnet-groupcast-concept.md): AUTH = GROUP is a
// hub-to-node authentication. The hub's uplink parser must refuse it, or a
// GROUP-flagged uplink would be read as a plaintext application frame.
TEST(RealLoraClient, AnUplinkCarryingAuthGroupIsRefusedLikeFleet) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;           // no session: plaintext application uplinks are the bootstrap
    RecordingNode a;
    h.rol.register_lora_node(&a);
    // Every frame gets its own FCNT: a repeated plaintext FCNT is dropped as a replay,
    // which would hide whether the AUTH value was the reason.
    auto position_frame = [](uint32_t msgid) {
        proto_sim::LoraClientResponseMessage m;
        m.header.destAddress   = esphome::lora_tracker::kHubAddress;
        m.header.destSubnet    = 2;
        m.header.senderAddress = 18;
        m.header.msgId         = msgid;
        m.proto                = proto_sim::LoraClientResponseMessage::Proto::Position;
        m.position.position    = 0.6f;
        return proto_sim::serialize_resp(m);
    };
    auto frame = position_frame(5);
    // Control: the frame as built (AUTH = NONE) is admitted and fanned out.
    h.rol.set_response(frame.data(), frame.size());
    ASSERT_EQ(a.got.size(), 1u) << "precondition: the plaintext frame is admitted";

    uint32_t msgid = 6;
    for (const macwire::Auth bad : {macwire::Auth::Group, macwire::Auth::Fleet}) {
        auto src = position_frame(msgid++);
        std::vector<uint8_t> f(src.begin(), src.end());
        f[macwire::kOffFlags] = macwire::withAuth(f[macwire::kOffFlags], bad);
        f.insert(f.end(), macwire::kTagBytes, 0xAA);      // room for the tag the AUTH value promises
        h.rol.set_response(f.data(), f.size());
        EXPECT_EQ(a.got.size(), 1u) << "an uplink with AUTH " << (int) bad << " reached the application";
    }
    // Closing control: the same stream still admits an ordinary plaintext frame, so
    // the refusals above were about AUTH, not about a closed gate or a replay limit.
    auto last = position_frame(msgid);
    h.rol.set_response(last.data(), last.size());
    EXPECT_EQ(a.got.size(), 2u) << "the gate must still admit a plain frame after the refusals";
}

TEST(RealLoraClient, AnUnauthenticatedLoginUplinkIsIgnoredAndTearsNothingDown) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_        = true;
    h.rol.login_state_for_test().confirmed = true;
    RecordingNode node;
    h.rol.register_lora_node(&node);
    const size_t tx_before = h.radio.transcript().size();
    auto frame = plaintext_login_uplink(/*msgid=*/5);
    h.rol.set_response(frame.data(), frame.size());
    EXPECT_TRUE(h.rol.session_confirmed()) << "a plaintext LOGIN must not tear a session down";
    EXPECT_EQ(h.radio.transcript().size(), tx_before) << "and must not provoke a LOGIN of ours";
    EXPECT_EQ(h.rol.plaintextRefused(), 0u) << "dropped before the plaintext gate";
    EXPECT_EQ(h.rol.sequencer().rxId(), 0u) << "the counter must not move";
    EXPECT_TRUE(node.got.empty());
}

// S6: since the port demux an admitted plaintext APPLICATION frame reaches every
// child as one decoded indication (it used to be the verbatim wire bytes, and
// every frame, a CommandAck included, was fanned out).
TEST(RealLoraClient, AnAdmittedPlaintextFrameIsFannedOutDecodedToTheChildNodes) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;           // no session: plaintext is the bootstrap
    RecordingNode a, b;
    h.rol.register_lora_node(&a);
    h.rol.register_lora_node(&b);
    auto position_frame = [](uint32_t msgid) {
        proto_sim::LoraClientResponseMessage m;
        m.header.destAddress   = esphome::lora_tracker::kHubAddress;
        m.header.destSubnet    = 2;
        m.header.senderAddress = 18;
        m.header.msgId         = msgid;
        m.proto                = proto_sim::LoraClientResponseMessage::Proto::Position;
        m.position.position    = 0.6f;
        return proto_sim::serialize_resp(m);
    };
    auto frame = position_frame(5);
    h.rol.set_response(frame.data(), frame.size());
    ASSERT_EQ(a.got.size(), 1u);
    ASSERT_EQ(b.got.size(), 1u);
    for (const RecordingNode *n : {&a, &b}) {
        EXPECT_EQ(n->got[0].proto_case, (int) hubframes::UL_POSITION);
        EXPECT_EQ(n->got[0].hdr.src, 18u);
        EXPECT_EQ(n->got[0].hdr.fcnt, 5u);
        EXPECT_FALSE(n->got[0].authentic);
    }

    // Once a session is confirmed the same frame is refused outright: no fan-out.
    h.rol.login_state_for_test().confirmed = true;
    auto again = position_frame(6);
    h.rol.set_response(again.data(), again.size());
    EXPECT_EQ(a.got.size(), 1u);
    EXPECT_EQ(b.got.size(), 1u);
    EXPECT_EQ(h.rol.plaintextRefused(), 1u);
}

TEST(RealLoraClient, ARequestWithTimedModeOffIsNotAnswered) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;

    deliverSyncRequest(h.rol);
    EXPECT_FALSE(h.rol.gridSyncAwaitingAck());
    EXPECT_EQ(h.rol.gridSyncRequestsIgnored(), 1u);
}

// Real-code A1: REGISTER → real LORAListener sends ClientConfig with the
// listener's address and the matching MAC, then schedules its 500 ms
// login_startup timer.
TEST(RealLoraClient, RegisterTriggersClientConfigAndLoginTimer) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};

    // An UNPROVISIONED node: it holds no session, so plaintext is the only way
    // to reach it and accepting it is the bootstrap. This is the one case where
    // the config goes out immediately, in the clear.
    auto reg = serialize_register(kMacRol2, /*needs_config=*/true);
    h.rol.set_response(reg.data(), reg.size());

    EXPECT_TRUE(h.rol.registered_)
        << "REGISTER must flip registered_ true in real code.";

    int cfg_count = 0;
    for (const auto& f : h.radio.hub_to_node_frames()) {
        auto m = proto_sim::as_op(f);
        if (!m) continue;
        if (m->cmd == proto_sim::LoraClientOperationMessage::Cmd::ClientConfig) {
            EXPECT_EQ(m->clientconfig.addr, 18u);
            EXPECT_EQ(m->clientconfig.mac_addr, kMacRol2);
            ++cfg_count;
        }
    }
    EXPECT_EQ(cfg_count, 1)
        << "Real send_remote_config must emit exactly one ClientConfig.";
}

// Real-code C1: enter_sleep emits CMD_SLEEP and arms the fallback timer.
TEST(RealLoraClient, EnterSleepEmitsSleepCmdAndArmsFallback) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;

    h.rol.enterSleep();

    int sleep_msgs = 0;
    for (const auto& f : h.radio.hub_to_node_frames()) {
        auto m = proto_sim::as_op(f);
        if (m && m->cmd == proto_sim::LoraClientOperationMessage::Cmd::Sysop &&
            m->sysop == proto_sim::ClientOperation::CMD_SLEEP) ++sleep_msgs;
    }
    EXPECT_EQ(sleep_msgs, 1)
        << "Real enterSleep() must transmit CMD_SLEEP exactly once.";
}


// Real-code: triggerOTA emits CMD_OTA.
TEST(RealLoraClient, TriggerOtaEmitsOtaSysop) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;

    h.rol.triggerOTA();

    int ota = 0;
    for (const auto& f : h.radio.hub_to_node_frames()) {
        auto m = proto_sim::as_op(f);
        if (m && m->cmd == proto_sim::LoraClientOperationMessage::Cmd::Sysop &&
            m->sysop == proto_sim::ClientOperation::CMD_OTA) ++ota;
    }
    EXPECT_EQ(ota, 1)
        << "Real triggerOTA() must transmit CMD_OTA exactly once.";
}

// Real-code C3: enter_sleep arms a fallback timer; if no REGISTER ever
// arrives, the fallback fires and produces a LoginMsg.
TEST(RealLoraClient, SleepFallbackFiresWhenRegisterLost) {
    using namespace real_helpers;
    // Use a short sleep_duration so the virtual tick stays reasonable.
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);

    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_sleep_duration(60);  // 60 s → 119 s fallback (60 + 5 + 18*3)
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(0, /*valid=*/true);
    rol.set_time(&time);
    tracker.register_client(&rol);
    rol.registered_ = true;

    rol.enterSleep();
    deliverAck(rol, static_cast<TrackedOpProbe &>(rol).ctl().last_fcnt);   // the effects (and the fallback) are the ACK's
    const int before = static_cast<int>(radio.transcript().size());

    constexpr uint32_t kExpected = 60u * 1000u + 5000u + 18u * 3000u;
    clock.tick(kExpected + 1000);

    int login_count = 0;
    for (size_t i = before; i < radio.transcript().size(); ++i) {
        auto m = proto_sim::as_op(radio.transcript()[i]);
        if (m && m->cmd == proto_sim::LoraClientOperationMessage::Cmd::Login)
            ++login_count;
    }
    EXPECT_GE(login_count, 1)
        << "Real enterSleep() fallback must fire a LoginMsg after the "
           "sleep+boot+stagger window if no REGISTER cancelled it.";

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

// Real-code C2: enter_sleep arms a fallback, REGISTER arrives during the
// wake window, fallback is cancelled, and only the REGISTER-path LoginMsg
// goes out (not the fallback one too).
TEST(RealLoraClient, EarlyRegisterCancelsSleepFallback) {
    using namespace real_helpers;
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);

    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_sleep_duration(60);
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(0, /*valid=*/true);
    rol.set_time(&time);
    tracker.register_client(&rol);
    rol.registered_ = true;

    // ACK the login challenge. Without an ACK the hub legitimately RETRIES on
    // its exponential backoff (kLoginRetryBaseMs = 5 s, doubling), which puts
    // extra LoginMsgs on the wire and masks what this test is actually about:
    // whether the stale enterSleep() fallback timer was cancelled.
    ensure_psa_ready();
    attach_encrypted_login_ack(radio, rol, /*node_addr=*/18, /*subnet=*/2);

    rol.enterSleep();
    deliverAck(rol, static_cast<TrackedOpProbe &>(rol).ctl().last_fcnt);   // the fallback timer is armed by the ACK
    const int before = static_cast<int>(radio.transcript().size());

    // Node wakes early at 50 s and sends REGISTER.
    clock.tick(50'000);
    auto reg = serialize_register(kMacRol2);
    rol.set_response(reg.data(), reg.size());

    // REGISTER schedules the login challenge kRegisterToLoginDelayMs later.
    clock.tick(esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 200);

    int login_after_register = 0;
    for (size_t i = before; i < radio.transcript().size(); ++i) {
        auto m = proto_sim::as_op(radio.transcript()[i]);
        if (m && m->cmd == proto_sim::LoraClientOperationMessage::Cmd::Login)
            ++login_after_register;
    }
    EXPECT_EQ(login_after_register, 1)
        << "REGISTER-path login fired once.";

    // Tick well past the original fallback time. NO second login.
    clock.tick(300'000);
    int login_total = 0;
    for (size_t i = before; i < radio.transcript().size(); ++i) {
        auto m = proto_sim::as_op(radio.transcript()[i]);
        if (m && m->cmd == proto_sim::LoraClientOperationMessage::Cmd::Login)
            ++login_total;
    }
    EXPECT_EQ(login_total, 1)
        << "Real enterSleep() fallback timer must have been cancelled by "
           "the REGISTER handler. If a second LoginMsg shows up here, the "
           "stale-interval race is live.";

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

// Real-code D2 sibling: cross-listener isolation. A reply from sender=18
// must NOT advance rx on rol_1 (short_address=17). Two real LORAListener
// instances share the same tracker/radio/nonces.
TEST(RealLoraClient, ReplyFromOtherNodeRejectedByListener) {
    using namespace real_helpers;
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);

    LORATracker tracker;
    LORAClient  rol_1, rol_2;
    rol_1.set_name("rol_1");
    rol_1.set_short_address(17);
    rol_1.set_subnet_address(2);
    rol_1.set_sleep_duration(21600);
    rol_1.set_address(0xE08CFE5FB7A4ULL);

    rol_2.set_name("rol_2");
    rol_2.set_short_address(18);
    rol_2.set_subnet_address(2);
    rol_2.set_sleep_duration(21600);
    rol_2.set_address(kMacRol2);

    RealTimeClock time; time.set_now(0, /*valid=*/false);
    rol_1.set_time(&time);
    rol_2.set_time(&time);
    tracker.register_client(&rol_1);
    tracker.register_client(&rol_2);
    give_session(rol_1);
    give_session(rol_2);

    // Synthesize a reply with sender=18. Inject into both listeners and
    // verify rol_1 ignores it (sender filter) while rol_2 acts on it.
    auto ack = serialize_avail(/*sender=*/18, /*msg_id=*/1);
    feed_sealed(rol_1, ack);
    feed_sealed(rol_2, ack);

    EXPECT_EQ(rol_1.sequencer().rxId(), 0u)
        << "rol_1 (short_address=17) must REJECT a reply from sender=18 — "
           "cross-listener filter is what keeps multi-node deployments "
           "from cross-talk.";
    EXPECT_EQ(rol_2.sequencer().rxId(), 1u)
        << "rol_2 must have accepted the reply matching its own address.";

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

// Real-code A2 sibling: REGISTER with wrong MAC is ignored — listener
// stays unregistered and emits no ClientConfig.
TEST(RealLoraClient, WrongMacRegisterIgnored) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};

    auto reg = serialize_register(0xAABBCCDDEEFFULL);  // wrong MAC
    h.rol.set_response(reg.data(), reg.size());

    EXPECT_FALSE(h.rol.registered_)
        << "Real REGISTER handler must reject non-matching MAC.";
    for (const auto& f : h.radio.hub_to_node_frames()) {
        auto m = proto_sim::as_op(f);
        EXPECT_TRUE(!m || m->cmd != proto_sim::LoraClientOperationMessage::Cmd::ClientConfig)
            << "Real code must not emit ClientConfig for unknown MAC.";
    }
}

} // namespace

// ---------------------------------------------------------------------------
// P1 — the hub pushes wall-clock time to the node once the encrypted session is
// confirmed. The node has no clock source of its own, so this is the only way
// it ever learns the time; everything the scheduler will later do rests on it.
// ---------------------------------------------------------------------------
namespace {

// Decrypt a hub->node frame that was encrypted for `node_addr` with
// `base_nonce`, and return the inner (payload-only) operation message.
std::optional<proto_sim::LoraClientOperationMessage>
decrypt_downlink(const proto_sim::AirFrame& f, uint32_t base_nonce) {
    if (f.dir != proto_sim::AirFrame::Dir::HubToNode) return std::nullopt;
    return proto_sim::open_op(f.bytes, base_nonce, kTestNodeNonce);
}

// An uplink sealed the way the node seals it, post-session-establishment
// (sessionNonce stays 0 -- only the session-OPENING uplink carries it, and
// every test using this has already gone through attach_encrypted_login_ack /
// drive_session for that). A test may flip a tag byte before payload().
struct NodeSeal {
    uint8_t tag[8]{};
    std::vector<uint8_t> ciphertext;
    proto_sim::EncryptedPayload sealed;
    proto_sim::EncryptedPayload payload() const {
        proto_sim::EncryptedPayload e = sealed;
        e.tag.assign(tag, tag + sizeof(tag));
        e.ciphertext = ciphertext;
        return e;
    }
};
NodeSeal node_seal(const proto_sim::EncryptedPayload &e) {
    NodeSeal n;
    n.sealed = e;
    std::copy(e.tag.begin(), e.tag.end(), n.tag);
    n.ciphertext = e.ciphertext;
    return n;
}
// An application body (NodeAppPdu, PORT 2) under `header`.
NodeSeal seal_uplink_like_node(uint32_t base_nonce, const proto_sim::LoraHeader &header,
                               const std::vector<uint8_t> &plain) {
    return node_seal(proto_sim::seal_resp_body(header, plain, macwire::kPortApp, base_nonce,
                                               kTestNodeNonce));
}
// Any uplink message (its own PORT; a MacAck with FLAGS.ACK + ACKED_FCNT).
NodeSeal seal_uplink_like_node(uint32_t base_nonce, const proto_sim::LoraClientResponseMessage &inner) {
    return node_seal(proto_sim::seal_resp_payload(inner, base_nonce, kTestNodeNonce));
}

// Drive REGISTER -> login -> encrypted ACK, leaving the session confirmed.
// Returns the base nonce the hub minted, so the caller can decrypt downlinks.
uint32_t drive_session(proto_sim::SimClock& clock, proto_sim::SimRadio& radio,
                       LORAClient& listener) {
    // Shared, not a reference to this frame: the sink outlives the call (every
    // later LOGIN, e.g. a relogin, runs it), and a captured local was written
    // after return -- found by ASan, 2026-10-19.
    auto captured_nonce = std::make_shared<uint32_t>(0);
    radio.add_sink([captured_nonce](const proto_sim::AirFrame& f) {
        if (f.dir != proto_sim::AirFrame::Dir::HubToNode) return;
        auto m = proto_sim::as_op(f);
        if (m && m->cmd == proto_sim::LoraClientOperationMessage::Cmd::Login)
            *captured_nonce = m->login.nonce;
    });
    attach_encrypted_login_ack(radio, listener, /*node_addr=*/18, /*subnet=*/2);

    auto reg = real_helpers::serialize_register(kMacRol2);
    listener.set_response(reg.data(), reg.size());
    clock.tick(esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 200);
    return *captured_nonce;
}

} // namespace

TEST(RealLoraClient, TimeSyncPushedAfterSessionConfirmed) {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    ensure_psa_ready();

    constexpr std::time_t kHubEpoch = 1787000000;
    esphome::ESPTime::set_timezone_offset(7200);   // CEST

    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_sleep_duration(21600);
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(kHubEpoch, /*valid=*/true);
    rol.set_time(&time);
    tracker.register_client(&rol);

    const uint32_t base = drive_session(clock, radio, rol);
    ASSERT_NE(base, 0u);
    ASSERT_TRUE(rol.login_acked()) << "session must be confirmed before TimeSync is due";

    const size_t before = radio.transcript().size();
    clock.tick(1000);   // past the 750 ms deferred push

    int found = 0;
    proto_sim::TimeSync got{};
    for (size_t i = before; i < radio.transcript().size(); ++i) {
        auto inner = decrypt_downlink(radio.transcript()[i], base);
        if (inner && inner->cmd == proto_sim::LoraClientOperationMessage::Cmd::TimeSync) {
            ++found;
            got = inner->timesync;
        }
    }

    ASSERT_EQ(found, 1) << "exactly one TimeSync must follow session confirmation";
    EXPECT_EQ(got.epoch,     static_cast<uint64_t>(kHubEpoch));
    EXPECT_EQ(got.utcOffset, 7200);

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

TEST(RealLoraClient, AProvisionedNodesConfigPushWaitsForEncryption) {
    // send_remote_config() packed raw, so ClientConfig ALWAYS went out in the
    // clear — including to a provisioned node, which refuses plaintext commands
    // because ClientConfig sets its address, subnet, name and sleep duration and
    // an unauthenticated frame must not be able to re-address a node. The hub
    // sent it anyway on the first REGISTER after every hub boot, set
    // config_synced_ = true regardless, and never retried: a config change
    // flashed into the hub was lost with nothing logged as a failure.
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    ensure_psa_ready();

    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_sleep_duration(21600);
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(1787000000, /*valid=*/true);
    rol.set_time(&time);
    tracker.register_client(&rol);

    // A PROVISIONED node re-registering after a hub reboot: needs_config false,
    // but this hub boot has not pushed yet.
    auto reg = real_helpers::serialize_register(kMacRol2, /*needs_config=*/false);
    rol.set_response(reg.data(), reg.size());

    auto count_plaintext_config = [&]() {
        int n = 0;
        for (const auto& f : radio.hub_to_node_frames()) {
            auto m = proto_sim::as_op(f);
            if (m && m->cmd == proto_sim::LoraClientOperationMessage::Cmd::ClientConfig)
                ++n;
        }
        return n;
    };
    EXPECT_EQ(count_plaintext_config(), 0)
        << "a provisioned node would drop this; sending it is wasted airtime "
           "and the config change is lost";
    EXPECT_FALSE(rol.config_synced_)
        << "a push that did not happen must not be recorded as one that did";

    // Now the session comes up. That is the first moment the config CAN be
    // encrypted, and it must go then.
    const uint32_t base = drive_session(clock, radio, rol);
    ASSERT_NE(base, 0u);
    ASSERT_TRUE(rol.session_confirmed());
    EXPECT_FALSE(rol.config_synced_) << "in sync only on the node's acks (review rollout-3 D1)";
    ackConfigPushes(rol);

    EXPECT_TRUE(rol.config_synced_)
        << "the deferred push must actually happen once the session exists";
    EXPECT_EQ(count_plaintext_config(), 0)
        << "and it must go out ENCRYPTED — a readable ClientConfig on the air "
           "is one the node refuses";

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

TEST(RealLoraClient, AProvisionedNodesCoverConfigIsEncryptedToo) {
    // The ClientConfig half of the deferred push was fixed to go through
    // s_pack_operation_message; the CoverConfig half was not. The deferred push
    // replays the stored REGISTER into every child node, LoraCoverComponent
    // answers a REGISTER with send_remote_config(), and that packed raw — so a
    // CoverConfig went out in the clear on a CONFIRMED session, and the node's
    // plaintext gate refused it ("Rejecting PLAINTEXT command (cmd_case=13)").
    // Measured 2026-09-26 on node 2 after a hub restart. The cover geometry
    // (durations, slack) never reached a node that had already provisioned, and
    // config_synced_ said it had.
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    ensure_psa_ready();

    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_sleep_duration(21600);
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(1787000000, /*valid=*/true);
    rol.set_time(&time);
    tracker.register_client(&rol);

    esphome::loracov::LoraCoverComponent cover;
    cover.set_name("rol_cover");
    cover.set_open_duration(60);
    cover.set_close_duration(61);
    cover.set_invert_position(false);
    cover.set_blind_height_mm(2000.0f);
    cover.set_axle_diameter_mm(60.0f);
    cover.set_blind_thickness_mm(8.0f);
    cover.setup();
    rol.register_lora_node(&cover);

    // A provisioned node re-registering after a hub reboot: no config wanted now.
    auto reg = real_helpers::serialize_register(kMacRol2, /*needs_config=*/false);
    rol.set_response(reg.data(), reg.size());

    const uint32_t base = drive_session(clock, radio, rol);
    ASSERT_NE(base, 0u);
    ASSERT_TRUE(rol.session_confirmed())
        << "the plaintext-on-a-confirmed-session case needs a confirmed session";
    ackConfigPushes(rol);
    ASSERT_TRUE(rol.config_synced_) << "the deferred push must have run (and been acked)";

    int plaintext_cover_config = 0;
    int encrypted_cover_config = 0;
    for (const auto& f : radio.hub_to_node_frames()) {
        auto plain = proto_sim::as_op(f);
        if (plain && plain->cmd == proto_sim::LoraClientOperationMessage::Cmd::CoverConfig)
            ++plaintext_cover_config;
        auto inner = decrypt_downlink(f, base);
        if (inner && inner->cmd == proto_sim::LoraClientOperationMessage::Cmd::CoverConfig) {
            ++encrypted_cover_config;
            EXPECT_EQ(inner->coverconfig.closeTime, 61u);
        }
    }
    EXPECT_EQ(plaintext_cover_config, 0)
        << "a CoverConfig readable on the air is one a provisioned node refuses";
    EXPECT_EQ(encrypted_cover_config, 1)
        << "and it must actually be delivered, encrypted, once the session exists";

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

TEST(RealLoraClient, ADecryptedBeaconIsWhatCarriesThePhaseReport) {
    // The wiring, end to end, with no test hook anywhere in it.
    //
    // Every other §4.6 test seeds the report through notePhaseReportForTest so
    // it can exercise the POLICY transitions concisely. That is only legitimate
    // if something pins that handle_beacon_ really calls the same entry point —
    // otherwise the policy is reachable from tests and from nothing else, which
    // is the exact failure this whole exercise has been about.
    //
    // It also pins the property that makes this evidence worth trusting: the
    // report arrives ENCRYPTED. handle_beacon_ runs only for a frame that
    // passed its GCM tag, so an attacker in radio range cannot hand the hub a
    // flattering phase report and talk it into single-shot.
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    ensure_psa_ready();

    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_sleep_duration(21600);
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(1787000000, /*valid=*/true);
    rol.set_time(&time);
    tracker.register_client(&rol);
    rol.registered_ = true;

    const uint32_t base = drive_session(clock, radio, rol);
    ASSERT_NE(base, 0u);
    ASSERT_TRUE(rol.session_confirmed());

    rol.enable_timed_mode(true);
    EXPECT_FALSE(rol.hubBelief().phase_reported)
        << "nothing has reported a phase yet";

    // A real beacon, encrypted the way the node sends one.
    proto_sim::LoraClientResponseMessage inner;
    inner.header.destAddress   = esphome::lora_tracker::kHubAddress;
    inner.header.destSubnet    = 2;
    inner.header.senderAddress = 18;
    inner.header.msgId         = rol.sequencer().rxId() + 1;
    inner.proto                = proto_sim::LoraClientResponseMessage::Proto::Beacon;
    inner.beacon.fwVersion     = 0x00010203;
    inner.beacon.phasePresent      = true;
    inner.beacon.phase.rtcSlowSrc   = 2;      // crystal
    inner.beacon.phase.errUs        = 120;
    inner.beacon.phase.spreadUs     = 300;
    inner.beacon.phase.samples      = timedmode::kPromotionPhaseSamples;
    inner.beacon.phase.outsideGuard = 0;
    inner.beacon.phase.timedRxActive = true;   // the node's own decision: in Mode B

    auto enc = seal_uplink_like_node(base, inner);
    proto_sim::LoraClientResponseMessage outer;
    outer.header               = inner.header;
    outer.proto                = proto_sim::LoraClientResponseMessage::Proto::Encrypted;
    outer.encrypted = enc.payload();
    auto frame = proto_sim::serialize_resp(outer);
    rol.set_response(frame.data(), frame.size());

    const auto b = rol.hubBelief();
    EXPECT_TRUE(b.phase_reported)
        << "handle_beacon_ must feed the phase report into the belief";
    EXPECT_EQ(b.phase_err_us, 120);
    EXPECT_EQ(b.phase_spread_us, 300);
    EXPECT_EQ(b.phase_samples, timedmode::kPromotionPhaseSamples);
    EXPECT_EQ(b.rtc_src, timedmode::RtcSlowSrc::Crystal);
    EXPECT_EQ(rol.txPolicyNow(),
              timedmode::TxPolicy::SingleShot)
        << "a healthy report from a real encrypted beacon must earn single-shot";

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

TEST(RealLoraClient, AForgedPlaintextUplinkMovesNeitherTheBeliefNorTheClassAOrigin) {
    // admit_frame_ checks the address and the replay window. Neither is
    // authentication, and both of C2's and section 4.6's inputs were taken
    // there — so anyone in radio range had two levers with no key at all:
    //
    //   * one out-of-slot frame per round resets in_slot_acks, denying the node
    //     single-shot for as long as the attacker keeps transmitting;
    //   * three frames timed AT the mark EARN single-shot, after which the hub
    //     sends one copy to a real node it has no evidence about.
    //
    // The measurement now hangs off the same rule as the replay counter: a
    // frame moves the hub's beliefs only once it has earned the right to.
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    ensure_psa_ready();

    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_sleep_duration(21600);
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(1787000000, /*valid=*/true);
    rol.set_time(&time);
    tracker.register_client(&rol);

    const uint32_t base = drive_session(clock, radio, rol);
    ASSERT_NE(base, 0u);
    ASSERT_TRUE(rol.session_confirmed());
    rol.node_fw_version_ = 0x00010203;
    rol.enable_timed_mode(true);
    ASSERT_TRUE(tracker.gridStarted());

    const int64_t origin_before = rol.link_timing().last_uplink_t0_us();
    uint32_t msgid = rol.sequencer().rxId();

    // Three PLAINTEXT uplinks placed perfectly at this node's mark — the exact
    // evidence section 4.6 promotes on, forged.
    for (int i = 0; i < 3; ++i) {
        const int64_t mark =
            tracker.nextT0ForSlotUs(rol.grid_slot(), tracker.gridAnchorUs());
        tracker.last_rx_t0_us_v = mark + (int64_t) LORAClient::kUplinkOffsetUs;
        auto forged = real_helpers::serialize_avail(/*sender=*/18, ++msgid);
        rol.set_response(forged.data(), forged.size());
    }

    EXPECT_EQ(rol.txPolicyNow(), timedmode::TxPolicy::Burst)
        << "unauthenticated frames must not earn a node single-shot";
    EXPECT_EQ(rol.link_timing().last_uplink_t0_us(), origin_before)
        << "and must not become this node's Class A window origin";

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

TEST(RealLoraClient, APlaintextFrameOnAConfirmedSessionCannotBeReplayedWithoutLimit) {
    // Duplicate rejection used to be a SIDE EFFECT of admit_frame_ assigning the
    // replay counter: the frame moved rx_fcnt, so the next copy failed the
    // "msgid > rx_message_id" window. Taking that assignment away — correctly,
    // so an unauthenticated frame cannot ratchet the counter — removed the
    // dedup with it and nothing replaced it. The SAME captured frame was then
    // admitted and dispatched without limit, and dispatch_payload_ is not
    // inert: a replayed CommandAck clears awaiting_ack every time,
    // suppressing the retry ladder while the hub reports the command delivered.
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    ensure_psa_ready();

    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_sleep_duration(21600);
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(1787000000, /*valid=*/true);
    rol.set_time(&time);
    tracker.register_client(&rol);

    const uint32_t base = drive_session(clock, radio, rol);
    ASSERT_NE(base, 0u);
    ASSERT_TRUE(rol.session_confirmed()) << "the replay only applies to a live session";

    const uint32_t rx = rol.sequencer().rxId();
    auto forged = real_helpers::serialize_avail(/*sender=*/18, rx + 5);

    // The first copy is admitted — this path stays open by design, because a
    // plaintext status frame from a live node is still worth acting on.
    rol.set_response(forged.data(), forged.size());
    const int64_t first_seen = rol.link_timing().last_uplink_t0_us();

    // Move the tracker's stamp so a SECOND admission would be visible.
    tracker.last_rx_t0_us_v = first_seen + 777'000;

    for (int i = 0; i < 5; ++i)
        rol.set_response(forged.data(), forged.size());

    EXPECT_EQ(rol.sequencer().rxId(), rx)
        << "still no ratchet — that fix must not regress";
    EXPECT_EQ(rol.link_timing().last_uplink_t0_us(), first_seen)
        << "a replayed plaintext frame must be dropped as a duplicate, not "
           "re-admitted without limit";

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

TEST(RealLoraClient, AForgedPlaintextUplinkCannotRatchetTheHubsReplayCounter) {
    // The hub's mirror of the node's counter ratchet.
    //
    // admit_frame_ accepts any forward jump inside (rx, rx + 1024] and used to
    // ASSIGN rx there, before a byte had been authenticated — and setRxFcnt
    // persists, so the damage outlived a reboot. Anyone in radio range can read
    // the plaintext LoraHeader off a real uplink and send one frame at
    // msgid + 1000 claiming to be the node. Every genuine uplink after that was
    // logged as "duplicate or old message ID" and dropped, so the hub saw the
    // node as silent: no acks, retries exhausted, session torn down. The forged
    // frame never had to be acted on.
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    ensure_psa_ready();

    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_sleep_duration(21600);
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(1787000000, /*valid=*/true);
    rol.set_time(&time);
    tracker.register_client(&rol);

    const uint32_t base = drive_session(clock, radio, rol);
    ASSERT_NE(base, 0u);
    ASSERT_TRUE(rol.session_confirmed()) << "the attack only applies to a live session";

    const uint32_t rx_after_login = rol.sequencer().rxId();

    // One forged plaintext frame, near the top of the acceptance window.
    auto forged = real_helpers::serialize_avail(/*sender=*/18,
                                                /*msg_id=*/rx_after_login + 1000);
    rol.set_response(forged.data(), forged.size());

    EXPECT_EQ(rol.sequencer().rxId(), rx_after_login)
        << "an unauthenticated uplink must not move the hub's replay counter";

    // And the node's next real frame — the very next msgid — is still accepted.
    proto_sim::LoraClientResponseMessage inner;
    inner.header.destAddress   = esphome::lora_tracker::kHubAddress;
    inner.header.destSubnet    = 2;
    inner.header.senderAddress = 18;
    inner.header.msgId         = rx_after_login + 1;
    inner.proto                = proto_sim::LoraClientResponseMessage::Proto::Avail;
    inner.avail.available      = true;

    auto enc = seal_uplink_like_node(base, inner);
    proto_sim::LoraClientResponseMessage outer;
    outer.header               = inner.header;
    outer.proto                = proto_sim::LoraClientResponseMessage::Proto::Encrypted;
    outer.encrypted = enc.payload();
    auto real_frame = proto_sim::serialize_resp(outer);
    rol.set_response(real_frame.data(), real_frame.size());

    EXPECT_EQ(rol.sequencer().rxId(), rx_after_login + 1)
        << "the node's genuine next uplink must still be accepted — the forged "
           "frame must not have wedged the link";

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

TEST(RealLoraClient, RX1IsAimedAtThisNodesOwnUplinkNotTheTrackersLastFrame) {
    // C2's hub half. The node's Class A windows hang off ITS OWN uplink, so the
    // hub's reply has to be placed from the stamp of that node's uplink — and
    // the tracker's stamp is global: one radio, one variable, overwritten by
    // every frame from every node. send_into_class_a_window_() read it 750 ms after the
    // uplink that triggered the reply, so on a 32-node fleet the common case was
    // aiming one copy — no burst to save it — at a window derived from someone
    // else's transmit.
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);

    LORATracker tracker;
    LORAClient  rol_1, rol_2;
    rol_1.set_name("rol_1"); rol_1.set_short_address(17); rol_1.set_subnet_address(2);
    rol_2.set_name("rol_2"); rol_2.set_short_address(18); rol_2.set_subnet_address(2);
    RealTimeClock time; time.set_now(0, /*valid=*/false);
    rol_1.set_time(&time); rol_2.set_time(&time);
    tracker.register_client(&rol_1);
    tracker.register_client(&rol_2);
    give_session(rol_1);
    give_session(rol_2);

    // Node 17 transmits. The tracker stamps it; both listeners see the frame,
    // only rol_1 admits it.
    constexpr int64_t kT0Node17 = 100'000;
    tracker.last_rx_t0_us_v = kT0Node17;
    tracker.rx_uncertainty_v = 250;
    auto from_17 = real_helpers::serialize_avail(/*sender=*/17, /*msg_id=*/1);
    feed_sealed(rol_1, from_17);
    feed_sealed(rol_2, from_17);

    // Node 18 transmits 300 ms later, inside the window before the hub replies
    // to node 17. This is the frame that used to decide where node 17's reply
    // went.
    constexpr int64_t kT0Node18 = 400'000;
    tracker.last_rx_t0_us_v = kT0Node18;
    auto from_18 = real_helpers::serialize_avail(/*sender=*/18, /*msg_id=*/1);
    feed_sealed(rol_1, from_18);
    feed_sealed(rol_2, from_18);

    EXPECT_EQ(rol_1.link_timing().last_uplink_t0_us(), kT0Node17)
        << "a frame from another node must not become this node's window origin";
    EXPECT_EQ(rol_2.link_timing().last_uplink_t0_us(), kT0Node18);

    // A node the hub has never heard from is MODE_INTERACTIVE, and an
    // interactive node opens no Class A window at all — it sweeps a free-running
    // one. Aiming a single copy at a window that is not there is strictly worse
    // than the burst it replaces, so the hub must DECLINE and let the caller
    // fall back.
    std::vector<uint8_t> payload{1, 2, 3, 4};
    EXPECT_EQ(rol_1.node_mode_, (uint32_t) NODE_MODE__MODE_INTERACTIVE)
        << "the safe default: a node that has not said otherwise is not Class A";
    EXPECT_EQ(rol_1.send_into_class_a_window_(payload.data(), payload.size()),
              LORAClient::ClassAPlacement::NotClassA)
        << "an interactive node has no RX1 to aim at; the caller must burst";

    // Now the node tells us, in a beacon, that it is in AUTO. It is on no grid,
    // so Class A is exactly the mode it is in.
    rol_1.node_mode_ = (uint32_t) NODE_MODE__MODE_AUTO;
    ASSERT_EQ(rol_1.send_into_class_a_window_(payload.data(), payload.size()),
              LORAClient::ClassAPlacement::Placed);
    EXPECT_EQ(tracker.last_copies, 1)
        << "a burst is the opposite construction to a single placed copy";

    // The contract is NOT "earliest_us equals the expression send_into_rx1_
    // computes" — restating the code's own arithmetic back at it proves
    // nothing. It is that the frame's T0 lands inside the window the NODE
    // opens, which the node builds with classa::rx1OpenUs/rx1CloseUs off its
    // own uplink. earliest_us is a FIRE instant, so the T0 the node sees is
    // kPreambleToT0Us later; a producer that forgets that conversion puts the
    // frame 3136 us late and this is the assertion that catches it.
    const int64_t fire      = tracker.last_earliest_us;
    const int64_t seen_t0   = fire + (int64_t) loratiming::kDownlinkPreambleToT0Us;
    const int64_t win_open  = classa::rx1OpenUs(kT0Node17);
    const int64_t win_close = classa::rx1CloseUs(kT0Node17);
    EXPECT_GE(seen_t0, win_open)
        << "frame arrives before node 17's RX1 window opens";
    EXPECT_LT(seen_t0, win_close)
        << "frame arrives after node 17's RX1 window has closed";
    EXPECT_EQ(seen_t0, kT0Node17 + (int64_t) classa::kRx1DelayUs)
        << "and it lands on the design point, guard G inside the open edge — "
           "placed from node 17's uplink, not from node 18's";
    EXPECT_FALSE(tracker.last_on_mark)
        << "placed on the node's UPLINK, not on its grid mark: read as a phase "
           "sample it is hundreds of ms of error and latches the node out of "
           "Mode B";

    // The margin the design promises, stated so a future edit that eats it
    // fails here rather than in the field. The guard is measured to the first
    // CHIRP, not to T0: the node must already be listening a full G before the
    // preamble starts, which is why the window opens kArmLeadUs (= T_pre + G)
    // ahead of the expected T0 rather than G ahead of it.
    EXPECT_EQ(fire - win_open, (int64_t) timedgrid::kGuardUs)
        << "the frame's first chirp must sit a full guard inside the window";
    EXPECT_EQ(seen_t0 - win_open, (int64_t) classa::kArmLeadUs);

    // And the late side: what is left between T0 and the window closing. This
    // is the budget the hub's own stamp uncertainty is spent against, so a
    // change that quietly halves it should fail here.
    EXPECT_EQ(win_close - seen_t0,
              (int64_t) timedgrid::kWindowUs - (int64_t) classa::kArmLeadUs);

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

// ---------------------------------------------------------------------------
// §4.6 — the hub's half: one copy instead of seventeen, once it has EVIDENCE
// ---------------------------------------------------------------------------
namespace {
namespace real_helpers {

// Feed the listener one uplink whose T0 lands exactly where the grid says this
// node transmits: its mark plus the uplink offset the hub itself publishes.
// The evidence §4.6 now promotes on: the node's own phase measurement, as it
// arrives from a decrypted beacon. Defaults are a healthy node.
void give_phase_report(RealHubHarness& h, int32_t err_us = 0,
                       int32_t spread_us = 0,
                       uint32_t samples = timedmode::kPromotionPhaseSamples,
                       uint32_t rtc = 2 /*crystal*/,
                       bool node_timed_rx = true /*the node reports it is in Mode B*/) {
    h.rol.notePhaseReportForTest(rtc, err_us, spread_us, samples, /*outside_guard=*/0,
                                 node_timed_rx);
}

void feed_in_slot_uplink(RealHubHarness& h, uint32_t msgid, int64_t err_us = 0) {
    const int64_t mark = h.tracker.nextT0ForSlotUs(h.rol.grid_slot(),
                                                   h.tracker.gridAnchorUs());
    h.tracker.last_rx_t0_us_v = mark + (int64_t) LORAClient::kUplinkOffsetUs + err_us;
    auto up = serialize_avail(/*sender=*/18, msgid);
    feed_sealed(h.rol, up);
}

}  // namespace real_helpers
}  // namespace

TEST(RealLoraClient, ARelogonMakesTheNodeEarnSingleShotFromScratch) {
    // §4.6's own rule: "a new session invalidates the hub's confidence... it
    // earns single-shot back from observation." send_login() set
    // session_changed and nothing else, but noteUplinkPlacement_ clears that
    // flag on the FIRST in-slot uplink — and in_slot_acks was still >=
    // kPromotionUplinks from the old session, so one lucky arrival restored
    // single-shot immediately. A node that just re-keyed after a reboot got a
    // one-copy command on the strength of evidence gathered before the reboot.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.node_fw_version_ = 0x00010203;
    h.rol.enable_timed_mode(true);
    ASSERT_TRUE(h.tracker.gridStarted());

    give_phase_report(h);
    ASSERT_EQ(h.rol.txPolicyNow(),
              timedmode::TxPolicy::SingleShot);

    h.rol.send_login();
    EXPECT_EQ(h.rol.txPolicyNow(), timedmode::TxPolicy::Burst)
        << "a new session must not inherit the old session's confidence";

    // A report from the old session is not evidence about the new one, so the
    // node has to send a fresh beacon before single-shot returns.
    give_phase_report(h);
    EXPECT_EQ(h.rol.txPolicyNow(),
              timedmode::TxPolicy::SingleShot)
        << "a fresh report on the new session earns it back";
}

TEST(RealLoraClient, ARegisterMeansTheNodeRebootedAndConfidenceIsGone) {
    // rebooted_since_confirm is a txPolicyFor guard implementing rule 3, "any
    // hub uncertainty means burst". It defaulted true and was cleared by the
    // first in-slot uplink — and NOTHING ever set it again, so after the first
    // confirmation the guard was false for the life of the hub process and the
    // rule never fired. A REGISTER is the hub's actual notification that the
    // node restarted, which is exactly the uncertainty the flag names.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.node_fw_version_ = 0x00010203;
    h.rol.enable_timed_mode(true);

    give_phase_report(h);
    ASSERT_EQ(h.rol.txPolicyNow(),
              timedmode::TxPolicy::SingleShot);

    auto reg = serialize_register(kMacRol2);
    h.rol.set_response(reg.data(), reg.size());

    EXPECT_EQ(h.rol.txPolicyNow(), timedmode::TxPolicy::Burst)
        << "a node that just told us it rebooted has lost its grid phase";
}

// ---------------------------------------------------------------------------
// RX2 — the second window, which the hub never used.
//
// The node opens BOTH windows: classa::nextAction returns OpenRx2 whenever RX1
// passed with NO DATA, and that is exactly the state the hub leaves it in when
// its reply is not ready in time. The hub logged "RX1 already past" and fell
// back to a 17-copy burst — 1408 ms of air aimed at a node whose 29.44 ms
// window it could place exactly. `grep kRx2` in the hub returned nothing.
// ---------------------------------------------------------------------------
namespace {

// A registered listener whose Class A predicate passes, with the harness clock
// and radio wired up. Returns the tracker by reference so a test can read what
// was actually placed.
struct ClassANode {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    LORATracker tracker;
    LORAClient  rol;

    ClassANode() {
        esphome::shim_hooks::set_active_clock(&clock);
        esphome::shim_hooks::reset_nvs();
        esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
        proto_sim_timer_reset();
        rol.set_name("rol");
        rol.set_short_address(17);
        rol.set_subnet_address(2);
        tracker.register_client(&rol);
        rol.registered_ = true;
        // What send_into_class_a_window_ requires: the node said AUTO in a
        // beacon we decrypted, and it is on no grid.
        rol.node_mode_ = (uint32_t) NODE_MODE__MODE_AUTO;
    }
    ~ClassANode() {
        esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
        esphome::shim_hooks::set_active_clock(nullptr);
    }
};

}  // namespace

TEST(RealLoraClient, AReplyTooLateForRx1GoesToRx2RatherThanToABurst) {
    ClassANode n;
    std::vector<uint8_t> payload{1, 2, 3, 4};

    constexpr int64_t kT0Uplink = 1'000'000;
    n.rol.link_timing().set_last_uplink_t0_for_test(kT0Uplink);

    // Now is past RX1's fire instant and well before RX2's. Before this change
    // that was the "falling back" branch.
    proto_sim_timer_set_now_us(kT0Uplink + (int64_t) classa::kRx1DelayUs + 50'000);

    ASSERT_EQ(n.rol.send_into_class_a_window_(payload.data(), payload.size()),
              LORAClient::ClassAPlacement::Placed)
        << "RX1 is gone, but RX2 is still ahead — that is a placeable window";
    EXPECT_EQ(n.tracker.last_copies, 1)
        << "a burst is the opposite construction to a single placed copy";

    // Same contract as the RX1 test: not "earliest_us equals the expression the
    // code computes", but "the T0 the NODE sees lands inside the window the
    // node opens", built from classa::rx2OpenUs/rx2CloseUs off its own uplink.
    const int64_t fire      = n.tracker.last_earliest_us;
    const int64_t seen_t0   = fire + (int64_t) loratiming::kDownlinkPreambleToT0Us;
    const int64_t win_open  = classa::rx2OpenUs(kT0Uplink);
    const int64_t win_close = classa::rx2CloseUs(kT0Uplink);
    EXPECT_GE(seen_t0, win_open)  << "frame arrives before RX2 opens";
    EXPECT_LT(seen_t0, win_close) << "frame arrives after RX2 has closed";
    EXPECT_EQ(seen_t0, kT0Uplink + (int64_t) classa::kRx2DelayUs)
        << "and on the design point, one RX2 delay after the node's own uplink";
    EXPECT_EQ(fire - win_open, (int64_t) timedgrid::kGuardUs)
        << "the first chirp must sit a full guard inside the window";
}

TEST(RealLoraClient, AWindowTooCloseToFireOnIsNotAWindow) {
    // popDue releases a placed frame kPrepareLeadUs early, so a target nearer
    // than that cannot be fired ON — asking for it puts the copy late by the
    // shortfall. RX1 half a millisecond away is unreachable, and the answer is
    // RX2 rather than the burst that used to be the only alternative.
    ClassANode n;
    std::vector<uint8_t> payload{1, 2, 3, 4};

    constexpr int64_t kT0Uplink = 1'000'000;
    n.rol.link_timing().set_last_uplink_t0_for_test(kT0Uplink);

    const int64_t rx1_fire =
        loratiming::fireInstantUs(kT0Uplink + (int64_t) classa::kRx1DelayUs, 0);
    proto_sim_timer_set_now_us(rx1_fire - txqueue::kPrepareLeadUs / 10);

    ASSERT_EQ(n.rol.send_into_class_a_window_(payload.data(), payload.size()),
              LORAClient::ClassAPlacement::Placed);
    const int64_t seen_t0 =
        n.tracker.last_earliest_us + (int64_t) loratiming::kDownlinkPreambleToT0Us;
    EXPECT_EQ(seen_t0, kT0Uplink + (int64_t) classa::kRx2DelayUs)
        << "an RX1 the queue cannot fire on must not be claimed as placed";
}

TEST(RealLoraClient, OnceBothWindowsArePastTheHubDeclines) {
    // What must not happen is a placed copy aimed at a window that has already
    // closed. The REASON matters as much as the refusal: this is a Class A
    // node the hub can place exactly, and the placement it computes is
    // "nowhere" — which is a different instruction to the caller than "I do
    // not know where this node listens".
    ClassANode n;
    std::vector<uint8_t> payload{1, 2, 3, 4};

    constexpr int64_t kT0Uplink = 1'000'000;
    n.rol.link_timing().set_last_uplink_t0_for_test(kT0Uplink);
    proto_sim_timer_set_now_us(kT0Uplink + (int64_t) classa::kRx2DelayUs + 1);

    EXPECT_EQ(n.rol.send_into_class_a_window_(payload.data(), payload.size()),
              LORAClient::ClassAPlacement::WindowsPast)
        << "both windows shut on a node the hub CAN place: it is asleep, and "
           "that must not be reported as an unplaceable node";
}

TEST(RealLoraClient, AnInteractiveNodeGetsNeitherWindow) {
    // The mode gate is checked before either window: an interactive node sweeps
    // a free-running window, so a single copy at a fixed offset hits it about
    // 6 % of the time while the 17-copy burst hits it every time. RX2 must not
    // become a second way to aim into silence.
    ClassANode n;
    n.rol.node_mode_ = (uint32_t) NODE_MODE__MODE_INTERACTIVE;
    std::vector<uint8_t> payload{1, 2, 3, 4};

    constexpr int64_t kT0Uplink = 1'000'000;
    n.rol.link_timing().set_last_uplink_t0_for_test(kT0Uplink);
    proto_sim_timer_set_now_us(kT0Uplink + (int64_t) classa::kRx1DelayUs + 50'000);

    EXPECT_EQ(n.rol.send_into_class_a_window_(payload.data(), payload.size()),
              LORAClient::ClassAPlacement::NotClassA);
}

TEST(RealLoraClient, ADecryptedAckIsTheCarrierThatKeepsTheReportFresh) {
    // The beacon is not the carrier that makes §4.6 work — the ACK is.
    //
    // A wake beacon reports what the node knew at wake, which is nothing:
    // phase::Stats is a plain member, zeroed on every deep-sleep wake, and the
    // beacon goes out before that wake has heard a grid-aligned frame. The ack
    // answers the very command single-shot is decided for, and every addressed
    // frame feeds the phase tracker, so a node acking a command has just taken
    // a sample against the frame it is acking.
    //
    // The alternative was a periodic per-node uplink, which is what §4.4 prices
    // and rejects: a unicast keepalive at 5.8 min is 3.4x worse than plain
    // burst at 32 nodes.
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    ensure_psa_ready();

    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_sleep_duration(21600);
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(1787000000, /*valid=*/true);
    rol.set_time(&time);
    tracker.register_client(&rol);
    rol.registered_ = true;

    const uint32_t base = drive_session(clock, radio, rol);
    ASSERT_NE(base, 0u);
    rol.enable_timed_mode(true);
    ASSERT_FALSE(rol.hubBelief().phase_reported);

    // First the wake beacon, exactly as a real one arrives: it carries the
    // firmware version the hub gates on, and a phase report of ZERO SAMPLES,
    // because phase::Stats is zeroed on every deep-sleep wake and the beacon
    // goes out before this wake has heard a grid-aligned frame. This is the
    // state §4.6 sat in: evidence that cannot arrive on the carrier that was
    // asked for it.
    {
        proto_sim::LoraClientResponseMessage bmsg;
        bmsg.header.destAddress   = esphome::lora_tracker::kHubAddress;
        bmsg.header.destSubnet    = 2;
        bmsg.header.senderAddress = 18;
        bmsg.header.msgId         = rol.sequencer().rxId() + 1;
        bmsg.proto                = proto_sim::LoraClientResponseMessage::Proto::Beacon;
        bmsg.beacon.fwVersion       = 0x00010203;
        bmsg.beacon.phasePresent    = true;
        bmsg.beacon.phase.rtcSlowSrc = 2;
        bmsg.beacon.phase.samples    = 0;      // nothing measured yet this wake

        auto benc = seal_uplink_like_node(base, bmsg);
        proto_sim::LoraClientResponseMessage bouter;
        bouter.header               = bmsg.header;
        bouter.proto                = proto_sim::LoraClientResponseMessage::Proto::Encrypted;
        bouter.encrypted = benc.payload();
        auto bframe = proto_sim::serialize_resp(bouter);
        rol.set_response(bframe.data(), bframe.size());
    }
    EXPECT_FALSE(rol.hubBelief().phase_reported)
        << "zero samples is not a report, and must not read as a perfect one";
    EXPECT_EQ(rol.txPolicyNow(), timedmode::TxPolicy::Burst)
        << "the wake beacon alone cannot promote — this is what was broken";

    // Then the ack, which is the carrier that can.
    proto_sim::LoraClientResponseMessage inner;
    inner.header.destAddress   = esphome::lora_tracker::kHubAddress;
    inner.header.destSubnet    = 2;
    inner.header.senderAddress = 18;
    inner.header.msgId         = rol.sequencer().rxId() + 1;
    inner.proto                = proto_sim::LoraClientResponseMessage::Proto::Ack;
    inner.ack.ack_msg_id       = 7;
    inner.ack.phasePresent      = true;
    inner.ack.phase.rtcSlowSrc   = 2;      // crystal
    inner.ack.phase.errUs        = 90;
    inner.ack.phase.spreadUs     = 250;
    inner.ack.phase.samples      = timedmode::kPromotionPhaseSamples;
    inner.ack.phase.outsideGuard = 0;
    inner.ack.phase.timedRxActive = true;   // the node's own decision: in Mode B

    auto enc = seal_uplink_like_node(base, inner);
    proto_sim::LoraClientResponseMessage outer;
    outer.header               = inner.header;
    outer.proto                = proto_sim::LoraClientResponseMessage::Proto::Encrypted;
    outer.encrypted = enc.payload();
    auto frame = proto_sim::serialize_resp(outer);
    rol.set_response(frame.data(), frame.size());

    const auto b = rol.hubBelief();
    EXPECT_TRUE(b.phase_reported)
        << "the ack's phase report must reach the belief, not just the beacon's";
    EXPECT_EQ(b.phase_err_us, 90);
    EXPECT_EQ(b.phase_spread_us, 250);
    EXPECT_EQ(b.phase_samples, timedmode::kPromotionPhaseSamples);
    EXPECT_EQ(b.rtc_src, timedmode::RtcSlowSrc::Crystal);
    EXPECT_EQ(rol.txPolicyNow(), timedmode::TxPolicy::SingleShot)
        << "a healthy report on a real encrypted ack must earn single-shot";

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

TEST(RealLoraClient, AnAckWithNoPhaseReportLeavesTheBeliefAlone) {
    // ABSENT IS NOT EMPTY — the same rule the pending mask is built on. A node
    // whose firmware predates the field sends an ack with no PhaseReport, and
    // treating that as a report of zeros would silently demote a node the hub
    // has good evidence for. Let confirmation_age_s expire it instead.
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    ensure_psa_ready();

    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_sleep_duration(21600);
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(1787000000, /*valid=*/true);
    rol.set_time(&time);
    tracker.register_client(&rol);
    rol.registered_ = true;

    const uint32_t base = drive_session(clock, radio, rol);
    ASSERT_NE(base, 0u);
    rol.enable_timed_mode(true);

    // Seed a good report, then send an ack that carries none.
    rol.notePhaseReportForTest(2, 100, 200, timedmode::kPromotionPhaseSamples);
    ASSERT_TRUE(rol.hubBelief().phase_reported);

    proto_sim::LoraClientResponseMessage inner;
    inner.header.destAddress   = esphome::lora_tracker::kHubAddress;
    inner.header.destSubnet    = 2;
    inner.header.senderAddress = 18;
    inner.header.msgId         = rol.sequencer().rxId() + 1;
    inner.proto                = proto_sim::LoraClientResponseMessage::Proto::Ack;
    inner.ack.ack_msg_id       = 9;
    inner.ack.phasePresent     = false;

    auto enc = seal_uplink_like_node(base, inner);
    proto_sim::LoraClientResponseMessage outer;
    outer.header               = inner.header;
    outer.proto                = proto_sim::LoraClientResponseMessage::Proto::Encrypted;
    outer.encrypted = enc.payload();
    auto frame = proto_sim::serialize_resp(outer);
    rol.set_response(frame.data(), frame.size());

    const auto b = rol.hubBelief();
    EXPECT_TRUE(b.phase_reported)   << "an absent report must not erase a good one";
    EXPECT_EQ(b.phase_err_us, 100);
    EXPECT_EQ(b.phase_samples, timedmode::kPromotionPhaseSamples);

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

TEST(RealLoraClient, APhaseReportEarnsASingleCopyDownlink) {
    // TimedModePolicy.h's txPolicyFor() and HubBelief had NO production caller.
    // The entire airtime saving of Mode B is in that function — 17 copies down
    // to 1 — so a hub that never asked it paid Mode A's cost for Mode B's
    // narrower window, which is the worst of both.
    //
    // It then had a caller and still could not fire: promotion required three
    // consecutive uplinks observed in slot, and the node's transmit path cannot
    // produce them (CAD, a burst-end deferral and a 29-290 ms random backoff
    // stand in front of every uplink). The evidence is now the node's own phase
    // report — see TimedModePolicy.h for why that answers the question better,
    // not merely more conveniently.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    // Learned from a beacon in production; the policy refuses single-shot to a
    // node whose firmware it does not know.
    h.rol.node_fw_version_ = 0x00010203;

    h.rol.enable_timed_mode(true);
    ASSERT_TRUE(h.tracker.gridStarted());

    // No report yet: a node that has told us nothing gets the burst.
    EXPECT_EQ(h.rol.txPolicyNow(),
              timedmode::TxPolicy::Burst);

    give_phase_report(h);
    ASSERT_EQ(h.rol.txPolicyNow(),
              timedmode::TxPolicy::SingleShot)
        << "phase inside the guard over enough samples, on the crystal, "
           "reported just now, firmware known";

    // And the belief has to reach the radio, which is the half that was missing.
    h.tracker.last_copies = 0;
    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                               COV_OPERATION__CMD_OPEN, 0.0f);
    EXPECT_EQ(h.tracker.last_copies, 1)
        << "the downlink must go out as ONE placed copy, not a 17-copy burst";
}

TEST(RealLoraClient, ASingleShotCommandHoldsOtherNodesBurstsUntilItsAck) {
    // 2026-11-01 23:00: the ack of a single placed copy is due ~1.7-2 s after
    // the mark. The listener tells the tracker, which holds every other node's
    // burst past that window; the ack (or giving up) releases it.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.node_fw_version_ = 0x00010203;
    h.rol.enable_timed_mode(true);
    give_phase_report(h);
    ASSERT_EQ(h.rol.txPolicyNow(), timedmode::TxPolicy::SingleShot) << "precondition";

    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                               COV_OPERATION__CMD_OPEN, 0.0f);
    ASSERT_EQ(h.tracker.last_copies, 1) << "precondition: one placed copy";
    ASSERT_EQ(h.tracker.listen_windows.count(18), 1u) << "the ack window is announced";
    const auto w = h.tracker.listen_windows[18];
    EXPECT_EQ(w.start_us, h.rol.link_timing().last_placed_t0_us()) << "from the mark";
    EXPECT_EQ(w.end_us - w.start_us,
              (int64_t) 3000 * 1000) << "the single-shot ack wait ceiling";

    deliverAck(h.rol, AK(h.rol).ctl().last_fcnt);
    ASSERT_FALSE(h.rol.awaitingAck()) << "precondition: acked";
    EXPECT_EQ(h.tracker.listen_windows.count(18), 0u) << "the ack releases the window";
}

TEST(RealLoraClient, ANodeThatSaysItIsNotInModeBKeepsTheHubOnBursts) {
    // Decided 2026-09-14: the node is the authority on its own promotion. It
    // applies the phase test itself (enough samples, all inside the guard,
    // spread inside the guard, crystal) and reports the DECISION; the hub
    // follows it rather than re-judging the numbers.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.node_fw_version_ = 0x00010203;
    h.rol.enable_timed_mode(true);

    give_phase_report(h);
    ASSERT_EQ(h.rol.txPolicyNow(),
              timedmode::TxPolicy::SingleShot);

    // The node says it is not in Mode B: its window will not be where a single
    // copy is aimed.
    give_phase_report(h, 0, 0, timedmode::kPromotionPhaseSamples, /*rtc=*/2,
                      /*node_timed_rx=*/false);
    EXPECT_EQ(h.rol.txPolicyNow(), timedmode::TxPolicy::Burst)
        << "a node that reports it is not arming timed windows must get bursts";
    EXPECT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::NodeNotTimed)
        << "and the published reason says it was the node's own decision";

    // Numbers the hub would once have refused no longer override the node:
    // the node applied its own test before it armed, and says it passed.
    give_phase_report(h, /*err_us=*/(int32_t) timedgrid::kGuardUs + 1000, 0,
                      timedmode::kPromotionPhaseSamples, /*rtc=*/2, /*node_timed_rx=*/true);
    EXPECT_EQ(h.rol.txPolicyNow(), timedmode::TxPolicy::SingleShot)
        << "the hub follows the node's decision, not a re-judgement of its numbers";

    give_phase_report(h, 0, 0, timedmode::kPromotionPhaseSamples, /*rtc=*/2,
                      /*node_timed_rx=*/false);
    h.tracker.last_copies = 1;
    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                               COV_OPERATION__CMD_OPEN, 0.0f);
    EXPECT_NE(h.tracker.last_copies, 1)
        << "and the radio must be back on bursts, not merely the belief";
}

TEST(RealLoraClient, TimeSyncIsEncrypted) {
    // The node only trusts an authenticated downlink once it has a session, so
    // a plaintext TimeSync would be both droppable and spoofable — a spoofed
    // clock is the one input that can make a scheduled node sleep through
    // every event, or wake at the wrong time indefinitely.
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    ensure_psa_ready();
    esphome::ESPTime::set_timezone_offset(7200);

    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(1787000000, /*valid=*/true);
    rol.set_time(&time);
    tracker.register_client(&rol);

    drive_session(clock, radio, rol);
    const size_t before = radio.transcript().size();
    clock.tick(1000);

    for (size_t i = before; i < radio.transcript().size(); ++i) {
        auto m = proto_sim::as_op(radio.transcript()[i]);
        if (!m) continue;
        EXPECT_NE(m->cmd, proto_sim::LoraClientOperationMessage::Cmd::TimeSync)
            << "TimeSync appeared in PLAINTEXT on the wire";
    }

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

TEST(RealLoraClient, NoTimeSyncWhenHubClockInvalid) {
    // Hub booted but Home Assistant time has not arrived yet. Sending epoch 0
    // would be worse than sending nothing: the node would burn awake radio time
    // receiving a frame it must discard. The next login retries the push.
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    ensure_psa_ready();

    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(0, /*valid=*/false);
    rol.set_time(&time);
    tracker.register_client(&rol);

    const uint32_t base = drive_session(clock, radio, rol);
    const size_t before = radio.transcript().size();
    clock.tick(1000);

    for (size_t i = before; i < radio.transcript().size(); ++i) {
        auto inner = decrypt_downlink(radio.transcript()[i], base);
        if (!inner) continue;
        EXPECT_NE(inner->cmd, proto_sim::LoraClientOperationMessage::Cmd::TimeSync)
            << "hub sent TimeSync despite having no valid clock";
    }

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

// ---------------------------------------------------------------------------
// P2 — wake beacon handling on the hub. The beacon is how the node's clock
// becomes observable without a serial cable, which is what keeps the
// "no sleep cap" decision honest over time.
// ---------------------------------------------------------------------------
namespace {

// Send an ENCRYPTED uplink from the simulated node into the real listener.
void send_encrypted_uplink(LORAClient& listener, uint32_t base_nonce,
                           uint32_t msgid, uint32_t node_addr, uint32_t subnet,
                           proto_sim::LoraClientResponseMessage inner) {
    inner.header.destAddress   = esphome::lora_tracker::kHubAddress;
    inner.header.destSubnet    = subnet;
    inner.header.senderAddress = node_addr;
    inner.header.msgId         = msgid;

    auto enc = seal_uplink_like_node(base_nonce, inner);

    proto_sim::LoraClientResponseMessage outer;
    outer.header               = inner.header;
    outer.proto                = proto_sim::LoraClientResponseMessage::Proto::Encrypted;
    outer.encrypted = enc.payload();

    auto bytes = proto_sim::serialize_resp(outer);
    listener.set_response(bytes.data(), bytes.size());
}

proto_sim::LoraClientResponseMessage make_beacon(uint64_t node_epoch, bool clock_valid) {
    proto_sim::LoraClientResponseMessage m;
    m.proto = proto_sim::LoraClientResponseMessage::Proto::Beacon;
    m.beacon.reason        = proto_sim::WakeReason::WAKE_TIMER_CHECKIN;
    m.beacon.nodeEpoch     = node_epoch;
    m.beacon.mode          = proto_sim::NodeMode::MODE_INTERACTIVE;
    m.beacon.voltage       = 11.4f;
    m.beacon.position      = 0.5f;
    m.beacon.sessionResume = true;
    m.beacon.clockValid    = clock_valid;
    m.beacon.fwVersion     = 10013;
    return m;
}

struct BeaconRig {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    LORATracker tracker;
    LORAClient  rol;
    RealTimeClock time;
    uint32_t base{0};

    void start(std::time_t hub_epoch) {
        esphome::shim_hooks::set_active_clock(&clock);
        esphome::shim_hooks::reset_nvs();
        esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
        ensure_psa_ready();
        rol.set_name("rol");
        rol.set_short_address(18);
        rol.set_subnet_address(2);
        rol.set_address(kMacRol2);
        time.set_now(hub_epoch, /*valid=*/true);
        rol.set_time(&time);
        tracker.register_client(&rol);
        base = drive_session(clock, radio, rol);
    }
    ~BeaconRig() {
        esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
        esphome::shim_hooks::set_active_clock(nullptr);
    }
};

} // namespace

// ---------------------------------------------------------------------------
// The HA auto-mode switch must not be reverted by a stale beacon.
//
// The beacon carries the mode the node was in when it woke. If our mode change
// has not reached it yet, that is simply out of date — and publishing it
// overwrites the request with the state the user just changed away from.
//
// Observed live: auto mode switched OFF while the node slept; the next beacon
// arrived 2 s BEFORE the push carrying INTERACTIVE went out, and the switch
// snapped back to ON. The change was still delivered and the node did go
// interactive, so the command was not lost — but the UI showed the wrong mode
// until the following beacon, which on the configured 6 h check-in is six
// hours of lying about what the blind is doing.
//
// schedule_pending() is exactly "the node is not on our version yet", which
// separates an undelivered change from a node that legitimately chose a
// different mode (a button press changes no version, so it still wins).
// ---------------------------------------------------------------------------

TEST(RealLoraClient, StaleBeaconDoesNotRevertARequestedModeChange) {
    constexpr std::time_t kHubEpoch = 1787000000;
    BeaconRig rig;
    rig.start(kHubEpoch);
    ASSERT_NE(rig.base, 0u);

    esphome::switch_::Switch sw;
    rig.rol.set_auto_mode_switch(&sw);

    // The user switches auto mode OFF while the node is asleep; HA now shows
    // OFF. This marks the schedule dirty, so the node is behind our version.
    rig.rol.set_auto_mode(false);
    sw.publish_state(false);
    ASSERT_TRUE(rig.rol.schedule_pending())
        << "precondition: the change is undelivered";

    // The node wakes and beacons the mode AND version it had BEFORE our change.
    auto b = make_beacon(kHubEpoch, /*clock_valid=*/true);
    b.beacon.mode         = proto_sim::NodeMode::MODE_AUTO;
    b.beacon.schedVersion = 0;              // never received our push
    send_encrypted_uplink(rig.rol, rig.base, /*msgid=*/2, 18, 2, b);

    EXPECT_FALSE(sw.state)
        << "a beacon predating our change must not flip the switch back to the "
           "state the user just changed away from";
}

TEST(RealLoraClient, BeaconStillCorrectsTheSwitchOnceTheNodeIsInSync) {
    // The case the correction exists for, which must keep working: the node is
    // on our version and reports a mode we did not ask for — a button press at
    // the blind, or auto mode refused for want of a clock. That is the node's
    // real state and HA must show it.
    constexpr std::time_t kHubEpoch = 1787000000;
    BeaconRig rig;
    rig.start(kHubEpoch);

    esphome::switch_::Switch sw;
    sw.publish_state(true);                 // HA shows AUTO
    rig.rol.set_auto_mode_switch(&sw);

    // "In sync" means the BEACON reports our version — handle_beacon_ takes
    // node_sched_version_ from the beacon, which is the node telling us where
    // it actually is.
    auto b = make_beacon(kHubEpoch, /*clock_valid=*/true);
    b.beacon.mode         = proto_sim::NodeMode::MODE_INTERACTIVE;  // button press
    b.beacon.schedVersion = rig.rol.schedule_version();
    send_encrypted_uplink(rig.rol, rig.base, /*msgid=*/2, 18, 2, b);

    ASSERT_TRUE(rig.rol.clock_offset_valid_)
        << "precondition: the beacon must actually have been processed";
    ASSERT_FALSE(rig.rol.schedule_pending())
        << "precondition: the node reported our version, so nothing is pending";
    EXPECT_FALSE(sw.state)
        << "an in-sync node reporting INTERACTIVE is telling us its real state; "
           "HA must not keep showing AUTO for a blind that is not in auto mode";
}

TEST(RealLoraClient, AModeChangeBeaconIsNamedNotRenderedAsAQuestionMark) {
    // WAKE_MODE_CHANGED = 5, appended 2026-09-21. The hub's reason table is
    // POSITIONAL — the index is the wire value — and its bound was a hardcoded
    // `<= 4`. A new value that reached the hub without both being extended
    // would log "?" for the one beacon that exists to tell the hub something
    // new, and the operator would see nothing wrong with the node.
    //
    // Pinned here because the table and the enum live in different repos and
    // are kept in step by hand.
    constexpr std::time_t kHubEpoch = 1787000000;
    BeaconRig rig;
    rig.start(kHubEpoch);
    ASSERT_NE(rig.base, 0u);

    auto b = make_beacon(kHubEpoch, /*clock_valid=*/true);
    b.beacon.reason = proto_sim::WakeReason::WAKE_MODE_CHANGED;
    send_encrypted_uplink(rig.rol, rig.base, /*msgid=*/2, 18, 2, b);

    EXPECT_EQ(rig.rol.last_beacon_reason_, 5u)
        << "the wire value must survive to the hub unchanged";
    // The PhaseReport is what the beacon exists to carry: a mode-change beacon
    // that did not refresh the belief would be an uplink spent for nothing.
    EXPECT_TRUE(rig.rol.clock_offset_valid_)
        << "it is a normal beacon in every other respect";
}

TEST(RealLoraClient, BeaconClockOffsetIsNodeMinusHub) {
    constexpr std::time_t kHubEpoch = 1787000000;
    BeaconRig rig;
    rig.start(kHubEpoch);
    ASSERT_NE(rig.base, 0u);

    // Node runs 7 s AHEAD of the hub.
    send_encrypted_uplink(rig.rol, rig.base, /*msgid=*/2, 18, 2,
                          make_beacon(kHubEpoch + 7, /*clock_valid=*/true));

    EXPECT_TRUE(rig.rol.clock_offset_valid_);
    EXPECT_EQ(rig.rol.clock_offset_s_, 7)
        << "offset must be node_epoch - hub_epoch; a sign flip would make a "
           "fast node look slow and send drift correction the wrong way";
    EXPECT_EQ(rig.rol.node_fw_version_, 10013u);
    EXPECT_TRUE(rig.rol.node_session_resume_);
}

TEST(RealLoraClient, BeaconClockOffsetIsNegativeWhenNodeLags) {
    constexpr std::time_t kHubEpoch = 1787000000;
    BeaconRig rig;
    rig.start(kHubEpoch);

    send_encrypted_uplink(rig.rol, rig.base, /*msgid=*/2, 18, 2,
                          make_beacon(kHubEpoch - 12, /*clock_valid=*/true));

    EXPECT_TRUE(rig.rol.clock_offset_valid_);
    EXPECT_EQ(rig.rol.clock_offset_s_, -12);
}

TEST(RealLoraClient, BeaconWithInvalidClockPublishesNoOffset) {
    // I8's case: a node that has never received a TimeSync reports clockValid
    // = false. Publishing an offset computed from epoch 0 would show a ~56-year
    // drift in Home Assistant and make the sensor useless.
    constexpr std::time_t kHubEpoch = 1787000000;
    BeaconRig rig;
    rig.start(kHubEpoch);

    send_encrypted_uplink(rig.rol, rig.base, /*msgid=*/2, 18, 2,
                          make_beacon(0, /*clock_valid=*/false));

    EXPECT_FALSE(rig.rol.clock_offset_valid_)
        << "a clockless node must not produce a bogus offset reading";
}

// ---------------------------------------------------------------------------
// B-1: the transmit policy belongs to the FRAME, not to the tracker.
//
// setBurstCopies() was a mutable field on LORATracker, set by the caller at
// enqueue and read by sendTask at dequeue. Those are different moments on
// different tasks, so for the whole 300 s of a drift test EVERY frame the hub
// sent inherited copies=1 — including an ordinary blind command a user pressed
// in Home Assistant, delivered at roughly 5.8 % against a node in the normal
// three-window mode. The old code's comment worried only about leaving the
// field set afterwards, which is the smaller half of the bug.
// ---------------------------------------------------------------------------

TEST(TxPolicy, DefaultsToTheFullBurst) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    uint8_t frame[8] = {1, 2, 3, 4, 5, 6, 7, 8};

    h.tracker.send(frame, sizeof(frame));

    ASSERT_EQ(h.tracker.sent_copies.size(), 1u);
    EXPECT_EQ(h.tracker.sent_copies[0], 0) << "0 means txSlotsPerRound";
}

TEST(TxPolicy, SingleCopyIsPerFrameAndDoesNotPersist) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    uint8_t frame[8] = {1, 2, 3, 4, 5, 6, 7, 8};

    h.tracker.send(frame, sizeof(frame), {/*copies=*/1, /*stride_ms=*/0});
    h.tracker.send(frame, sizeof(frame));

    ASSERT_EQ(h.tracker.sent_copies.size(), 2u);
    EXPECT_EQ(h.tracker.sent_copies[0], 1);
    EXPECT_EQ(h.tracker.sent_copies[1], 0)
        << "a single-copy frame must not change how the NEXT frame is sent";
}

// ---------------------------------------------------------------------------
// M1, hub half — MAC-0 ping and echo (mac-layer.md sections 5 and 6).
//
// Stage 0 of the frame funnel is the hub's alone: only the sender knows what it
// offered. That is why pings_offered lives here and the node never computes its
// own frame-error rate — it cannot know what it did not hear.
// ---------------------------------------------------------------------------

TEST(MacPing, StartsAndStopsCleanly) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    ensure_psa_ready();

    EXPECT_FALSE(h.rol.mac_ping_active());
    h.rol.start_mac_ping(/*duration_s=*/300, /*grid_ms=*/1100);
    EXPECT_TRUE(h.rol.mac_ping_active());
    h.rol.stop_mac_ping();
    EXPECT_FALSE(h.rol.mac_ping_active());
}

TEST(MacPing, StartIsIdempotentAndDoesNotResetStatsMidRun) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    ensure_psa_ready();

    h.rol.start_mac_ping(300, 1100);
    // A second start must not silently restart the accumulator: the run would
    // then only ever reflect its final segment, which is the shape of bug the
    // drift test already had to fix once.
    h.rol.start_mac_ping(300, 1100);
    EXPECT_TRUE(h.rol.mac_ping_active());
    h.rol.stop_mac_ping();
}

TEST(MacPing, IsPlacedOnTheNodesMarkAsASingleCopy) {
    // 2026-09-21. The ping went out through parent_->send() BARE: no
    // earliest_us, so it left whenever the queue drained. Against a Mode B node
    // — one 29.44 ms window per 1500 ms round — a single unplaced copy lands
    // about 2 % of the time, so a run measured the SEND path and reported it as
    // reception loss.
    //
    // The four MacPing tests above are lifecycle-only: none of them looks at
    // the send SHAPE, so nothing here would have caught it, and nothing would
    // catch a revert either. This is that witness.
    //
    // on_mark matters as much as the placement: it is the node's only licence
    // to read the arrival as a phase sample, so a placed ping both measures
    // reception AND feeds promotion.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);   // startGrid() + set_grid_aligned(true)
    ASSERT_TRUE(h.tracker.gridStarted())
        << "precondition: send_aligned_ only places on a running, aligned grid";

    h.rol.start_mac_ping(/*duration_s=*/300, /*grid_ms=*/1100);
    const size_t before = h.tracker.sent_earliest_us.size();

    proto_sim_timer_fire_all();   // the periodic ping timer

    ASSERT_EQ(h.tracker.sent_earliest_us.size(), before + 1)
        << "exactly one frame — if another timer also sent, the assertions "
           "below would be describing the wrong frame";
    EXPECT_EQ(h.tracker.last_copies, 1)
        << "ONE copy: copies is set explicitly, so §4.6's single-shot decision "
           "does not get to turn a ping into a burst";
    EXPECT_GT(h.tracker.last_earliest_us, 0)
        << "PLACED: an earliest_us of 0 is the bare send this replaced";
    EXPECT_TRUE(h.tracker.last_on_mark)
        << "on the node's own mark, and saying so — without this the node "
           "cannot read the arrival as a phase sample";
    EXPECT_EQ(h.rol.mac_stats().pings_offered, 1u)
        << "counted once it actually entered the queue";

    h.rol.stop_mac_ping();
}

// Review HB2 (2026-10-25): the MAC ping timer placed its frame through
// send_aligned_, which writes last_placed_t0_us_ / last_placed_single_shot_ /
// last_placed_optimistic_ -- loop-owned state that place_ctl_ reads right after
// its own placement to record a tracked command's shape and mark. A ping tick
// in between handed the command another frame's mark.
namespace {
struct PlacementProbe : LORAClient {
};
}  // namespace

TEST(MacPing, APingTickLeavesTheLoopsPlacementStateAlone) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    ASSERT_TRUE(h.tracker.gridStarted()) << "precondition: placement needs a running grid";
    auto &probe = static_cast<PlacementProbe &>(h.rol);
    const int64_t before = probe.link_timing().last_placed_t0_us();

    h.rol.start_mac_ping(/*duration_s=*/300, /*grid_ms=*/1100);
    h.rol.mac_ping_tick_for_test();
    h.rol.mac_ping_tick_for_test();
    ASSERT_GT(h.tracker.last_earliest_us, 0) << "precondition: the ping was placed";
    ASSERT_TRUE(h.tracker.last_on_mark);

    EXPECT_EQ(probe.link_timing().last_placed_t0_us(), before)
        << "a ping placed from the esp_timer task wrote the loop's last placed mark";
    EXPECT_FALSE(probe.link_timing().last_placed_single_shot());
    h.rol.stop_mac_ping();
}

TEST(MacPing, ConsecutivePingsGoToConsecutiveMarksNotTheSameOne) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    ASSERT_TRUE(h.tracker.gridStarted());
    h.rol.start_mac_ping(300, 1100);
    h.rol.mac_ping_tick_for_test();
    const int64_t first = h.tracker.last_earliest_us;
    h.rol.mac_ping_tick_for_test();
    EXPECT_GT(h.tracker.last_earliest_us, first) << "two pings aimed at one mark";
    h.rol.stop_mac_ping();
}

TEST(MacPing, WithoutAGridThePingIsUnplacedRatherThanRefused) {
    // The other half of the contract, so the fallback is a decision rather than
    // an accident. send_aligned_ declines to place when the grid is not running
    // or this node is not aligned, and falls through to an ordinary send. That
    // is right for a Mode A node — it sweeps a free-running window and has no
    // mark to aim at — but it silently turns a Mode B run into the 2 % lottery,
    // which is why start_mac_ping warns when it sees this state.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    h.rol.registered_ = true;
    ASSERT_FALSE(h.tracker.gridStarted()) << "precondition: no grid";

    h.rol.start_mac_ping(/*duration_s=*/300, /*grid_ms=*/1100);
    const size_t before = h.tracker.sent_earliest_us.size();

    proto_sim_timer_fire_all();

    ASSERT_EQ(h.tracker.sent_earliest_us.size(), before + 1);
    EXPECT_EQ(h.tracker.last_copies, 1) << "still one copy, never a burst";
    EXPECT_EQ(h.tracker.last_earliest_us, 0) << "unplaced: nothing to aim at";
    EXPECT_FALSE(h.tracker.last_on_mark)
        << "and it must NOT claim a mark it never occupied — that flag is what "
           "the node trusts to take a phase sample";

    h.rol.stop_mac_ping();
}

TEST(MacPing, EchoIsCountedAndConsumedNotForwarded) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    ensure_psa_ready();
    // Was passing on uninitialized-memory luck (registered_ had no default
    // initializer) until the LORAListener layout shifted and it started
    // reading false — see lora_client.h's fix. Set it explicitly, same as
    // the placement tests above.
    give_session(h.rol);

    h.rol.start_mac_ping(300, 1100);
    ASSERT_EQ(h.rol.mac_stats().echoes_rx, 0u);

    // Feed a plaintext MAC echo in, exactly as the node's MAC-0 emits it.
    ::MacControl echo = MAC_CONTROL__INIT;
    echo.kind = MAC_CONTROL__KIND__MAC_ECHO;
    echo.seq  = 1;
    std::vector<uint8_t> bytes = mac_control_uplink(echo, /*fcnt=*/500, /*src=*/2);
    feed_sealed(h.rol, bytes);

    EXPECT_EQ(h.rol.mac_stats().echoes_rx, 1u);
    EXPECT_EQ(h.rol.mac_stats().last_seq_echoed, 1u);
    h.rol.stop_mac_ping();
}

TEST(MacPing, MissingMarksAreCountedAsGapsBySeq) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    ensure_psa_ready();
    give_session(h.rol);
    h.rol.start_mac_ping(300, 1100);

    auto feed_echo = [&](uint32_t seq, uint32_t msgid) {
        ::MacControl e = MAC_CONTROL__INIT;
        e.kind = MAC_CONTROL__KIND__MAC_ECHO;
        e.seq  = seq;
        std::vector<uint8_t> b = mac_control_uplink(e, msgid, /*src=*/2);
        feed_sealed(h.rol, b);
    };

    // Marks 1 and 4 come back; 2 and 3 were lost. A lost frame must leave a
    // HOLE rather than shifting every later sample — which is exactly why seq
    // is carried separately from msgid.
    feed_echo(1, 600);
    feed_echo(4, 601);

    EXPECT_EQ(h.rol.mac_stats().echoes_rx, 2u);
    EXPECT_EQ(h.rol.mac_stats().echo_seq_gaps, 2u);
    EXPECT_EQ(h.rol.mac_stats().last_seq_echoed, 4u);
    h.rol.stop_mac_ping();
}

TEST(MacPing, FirstEchoIsNotAGapEvenIfItsSeqIsHigh) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    ensure_psa_ready();
    give_session(h.rol);
    h.rol.start_mac_ping(300, 1100);

    ::MacControl e = MAC_CONTROL__INIT;
    e.kind = MAC_CONTROL__KIND__MAC_ECHO;
    e.seq  = 9;
    std::vector<uint8_t> b = mac_control_uplink(e, /*fcnt=*/700, /*src=*/2);
    feed_sealed(h.rol, b);

    // Without the have_echo guard this would report eight phantom losses on the
    // very first echo of every run.
    EXPECT_EQ(h.rol.mac_stats().echoes_rx, 1u);
    EXPECT_EQ(h.rol.mac_stats().echo_seq_gaps, 0u);
    h.rol.stop_mac_ping();
}

TEST(MacPing, APingIsNeverAnsweredByTheHub) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    ensure_psa_ready();
    h.rol.start_mac_ping(300, 1100);

    ::MacControl ping = MAC_CONTROL__INIT;
    ping.kind = MAC_CONTROL__KIND__MAC_PING;   // wrong direction on purpose
    ping.seq = 1;
    ping.wantecho = true;
    std::vector<uint8_t> b = mac_control_uplink(ping, /*fcnt=*/800, /*src=*/2);

    const size_t before = h.tracker.sent_copies.size();
    h.rol.set_response(b.data(), b.size());

    // Neither counted as an echo nor answered. If the hub replied to a ping and
    // the node replied to an echo, the two would trade frames forever.
    EXPECT_EQ(h.rol.mac_stats().echoes_rx, 0u);
    EXPECT_EQ(h.tracker.sent_copies.size(), before);
    h.rol.stop_mac_ping();
}

// Review P1 (2026-10-25). An encrypted MAC-ping run reserves a block of the
// session's FCNTs on the loop and spends them from the esp_timer task. A
// re-LOGIN restarts the hub's TX count at 0 and installs new keys while the
// run keeps going, so without invalidation the remaining reserved FCNTs were
// sealed under the NEW session's K_enc while the new session's own traffic
// counted up through the same numbers: two plaintexts under one CTR block,
// and the ping body is known plaintext.
namespace {
// Every AUTH=SESSION frame to `dst` from transcript index `from` on, keyed by
// FCNT. A retry resends the same bytes, which is fine; different bytes under
// one FCNT within one session is keystream reuse.
int count_fcnt_collisions(const std::vector<proto_sim::AirFrame> &t, size_t from, uint8_t dst,
                          int *sealed_out) {
    std::map<uint32_t, std::vector<uint8_t>> by_fcnt;
    int collisions = 0, sealed = 0;
    for (size_t i = from; i < t.size(); ++i) {
        const auto &f = t[i];
        if (f.dir != proto_sim::AirFrame::Dir::HubToNode) continue;
        macwire::WireHdr hd;
        size_t off = 0, blen = 0;
        if (!macwire::decode(f.bytes.data(), f.bytes.size(), &hd, &off, &blen)) continue;
        if (hd.auth() != macwire::Auth::Session || hd.dst != dst) continue;
        ++sealed;
        auto it = by_fcnt.find(hd.fcnt);
        if (it == by_fcnt.end())
            by_fcnt.emplace(hd.fcnt, f.bytes);
        else if (it->second != f.bytes)
            ++collisions;
    }
    *sealed_out = sealed;
    return collisions;
}
}  // namespace

TEST(MacPing, AReservedFcntIsNeverSealedUnderTheNextSessionsKeys) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    auto nonces = std::make_shared<std::vector<uint32_t>>();
    h.radio.add_sink([nonces](const proto_sim::AirFrame &f) {
        if (f.dir != proto_sim::AirFrame::Dir::HubToNode) return;
        auto m = proto_sim::as_op(f);
        if (m && m->cmd == proto_sim::LoraClientOperationMessage::Cmd::Login)
            nonces->push_back(m->login.nonce);
    });
    const uint32_t base1 = drive_session(h.clock, h.radio, h.rol);
    ASSERT_NE(base1, 0u);
    ASSERT_TRUE(h.rol.session_confirmed()) << "precondition: session 1 confirmed";

    h.rol.start_mac_ping(/*duration_s=*/300, /*grid_ms=*/1100, /*want_echo=*/false,
                         /*pad_bytes=*/0, /*crypto=*/true);
    proto_sim_timer_fire_all();   // encrypted pings under session 1

    // A re-LOGIN: the attached login responder answers it at once, so session 2
    // is confirmed while the ping run is still going.
    const size_t relogin_at = h.radio.transcript().size();
    h.rol.send_login();
    ASSERT_TRUE(h.rol.session_confirmed()) << "precondition: session 2 confirmed";
    ASSERT_GE(nonces->size(), 2u);
    ASSERT_NE(nonces->back(), base1) << "precondition: a NEW session id";

    // Session 2's own traffic counts up from 1 while the ping timer keeps firing.
    for (int i = 0; i < 16; ++i) {
        h.rol.send_timesync();
        proto_sim_timer_fire_all();
        h.clock.tick(50);
    }

    int sealed = 0;
    const int collisions = count_fcnt_collisions(h.radio.transcript(), relogin_at, 18, &sealed);
    EXPECT_GE(sealed, 16) << "precondition: session 2's TimeSyncs were sealed";
    EXPECT_EQ(collisions, 0)
        << "an FCNT reserved under session 1 was sealed under session 2's keys "
           "while session 2's own frames used it too: CTR keystream reuse";
    h.rol.stop_mac_ping();
}

// Review HB1 (2026-10-25). ModeTest marks and drift ticks are built on the
// esp_timer task. They used to take each FCNT from the Sequencer there, and
// with a persist margin of 1 every allocation called save_state_ ->
// ESPHome preferences off the loop task (unsynchronised with the loop's own
// saves). Now the run's FCNTs are reserved once on the loop.
namespace {
std::vector<uint32_t> sealed_fcnts_from(const LORATracker &t, size_t from) {
    std::vector<uint32_t> out;
    for (size_t i = from; i < t.sent_raw.size(); ++i) {
        macwire::WireHdr hd;
        size_t off = 0, blen = 0;
        if (macwire::decode(t.sent_raw[i].data(), t.sent_raw[i].size(), &hd, &off, &blen))
            out.push_back(hd.fcnt);
    }
    return out;
}
}  // namespace

TEST(TestStreamFcnts, ATimerBuiltModeTestMarkNeverTouchesTheSequencer) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    drive_session(h.clock, h.radio, h.rol);
    ASSERT_TRUE(h.rol.session_confirmed()) << "precondition";

    h.rol.start_mode_test(/*duration_s=*/60, /*grid_ms=*/1500, /*mode=*/1, 1, true, false,
                          false, false);
    h.clock.tick(3100);   // the grid arm builds the first mark (loop)
    const uint32_t tx_after_reserve = h.rol.sequencer().txId();
    const size_t from = h.tracker.sent_raw.size();
    for (int i = 0; i < 6; ++i)
        h.rol.mode_test_tick_for_test();   // each tick sends a mark and builds the next
    const auto fcnts = sealed_fcnts_from(h.tracker, from);
    ASSERT_GE(fcnts.size(), 6u) << "precondition: the marks went out";

    EXPECT_EQ(h.rol.sequencer().txId(), tx_after_reserve)
        << "a mark built on the esp_timer task allocated from the Sequencer (and persisted)";
    for (size_t i = 0; i < fcnts.size(); ++i) {
        EXPECT_LE(fcnts[i], tx_after_reserve) << "a mark's FCNT lies outside the reserved block";
        if (i) EXPECT_GT(fcnts[i], fcnts[i - 1]) << "marks reuse or reorder FCNTs";
    }
    h.rol.stop_mode_test();
}

// P1's rule for these blocks too: a re-LOGIN mid-run drops the block, so no
// mark FCNT is ever sealed under the next session's keys.
TEST(TestStreamFcnts, AReloginMidRunNeverSealsAMarkUnderTheNextSession) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    drive_session(h.clock, h.radio, h.rol);
    ASSERT_TRUE(h.rol.session_confirmed()) << "precondition";
    h.rol.start_mode_test(300, 1500, /*mode=*/1, 1, true, false, false, false);
    h.clock.tick(3100);
    h.rol.mode_test_tick_for_test();

    const size_t relogin_at = h.radio.transcript().size();
    h.rol.send_login();
    ASSERT_TRUE(h.rol.session_confirmed()) << "precondition: session 2 confirmed";
    for (int i = 0; i < 16; ++i) {
        h.rol.send_timesync();
        h.rol.mode_test_tick_for_test();
        h.clock.tick(50);
    }
    int sealed = 0;
    EXPECT_EQ(count_fcnt_collisions(h.radio.transcript(), relogin_at, 18, &sealed), 0);
    EXPECT_GE(sealed, 16) << "precondition: session 2's TimeSyncs were sealed";
    h.rol.stop_mode_test();
}

// The reservation itself, as a unit: bound to the key epoch it was granted
// under, dropped by invalidate(), and never revived.
TEST(FcntReservation, HandsOutItsRangeOnceThenNothing) {
    mac1::FcntReservation r;
    EXPECT_EQ(r.take(7), 0u) << "never granted";
    r.grant(10, 12, 7);
    EXPECT_EQ(r.remaining(), 3u);
    EXPECT_EQ(r.take(7), 10u);
    EXPECT_EQ(r.take(7), 11u);
    EXPECT_EQ(r.take(7), 12u);
    EXPECT_EQ(r.take(7), 0u) << "exhausted";
    EXPECT_FALSE(r.valid());
}

TEST(FcntReservation, AMovedKeyEpochEndsTheBlockForGood) {
    mac1::FcntReservation r;
    r.grant(10, 20, 7);
    EXPECT_EQ(r.take(8), 0u) << "the keys moved since the grant";
    EXPECT_EQ(r.take(7), 0u) << "and an old epoch coming back does not revive it";
    EXPECT_FALSE(r.valid());
}

TEST(FcntReservation, InvalidateDropsTheRest) {
    mac1::FcntReservation r;
    r.grant(10, 20, 7);
    EXPECT_EQ(r.take(7), 10u);
    r.invalidate();
    EXPECT_EQ(r.take(7), 0u);
    EXPECT_EQ(r.remaining(), 0u);
}

TEST(FcntReservation, AnEmptyOrInvertedRangeIsNoReservation) {
    mac1::FcntReservation r;
    r.grant(0, 5, 1);
    EXPECT_FALSE(r.valid()) << "FCNT 0 is never handed out";
    r.grant(9, 8, 1);
    EXPECT_FALSE(r.valid());
    r.grant(5, 5, 1);
    EXPECT_EQ(r.take(1), 5u) << "a one-FCNT block";
    EXPECT_EQ(r.take(1), 0u);
}

// ---------------------------------------------------------------------------
// B1 — the grid anchor (implementation-plan.md 4.2).
//
// A is set once and never moved. That is what lets a node hold a phase across
// hours, and it is why a hub restart invalidates every node's phase at once.
// ---------------------------------------------------------------------------

TEST(GridAnchor, StartsOnceAndNeverMoves) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};

    h.tracker.startGrid();
    ASSERT_TRUE(h.tracker.gridStarted());
    const int64_t a = h.tracker.gridAnchorUs();

    h.tracker.startGrid();   // a second call must be a no-op
    EXPECT_EQ(h.tracker.gridAnchorUs(), a);
}

TEST(GridAnchor, SlotsAreOnePitchApartWithinARound) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    h.tracker.startGrid();
    const int64_t a = h.tracker.gridAnchorUs();

    for (uint8_t k = 0; k + 1 < timedgrid::kSlotCount; ++k) {
        const int64_t t0 = h.tracker.nextT0ForSlotUs(k, a);
        const int64_t t1 = h.tracker.nextT0ForSlotUs(k + 1, a);
        EXPECT_EQ(t1 - t0, (int64_t) timedgrid::kSlotPitchUs) << "slots " << (int) k;
    }
}

TEST(GridAnchor, NextT0IsNeverInThePast) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    h.tracker.startGrid();
    const int64_t a = h.tracker.gridAnchorUs();

    // Sweep a whole round in 1 ms steps, for a slot in the middle of the grid.
    for (int64_t off = 0; off < (int64_t) timedgrid::kRoundUs; off += 1000) {
        const int64_t now = a + off;
        const int64_t t0  = h.tracker.nextT0ForSlotUs(7, now);
        EXPECT_GE(t0, now) << "offset " << off;
        EXPECT_LT(t0 - now, (int64_t) timedgrid::kRoundUs) << "offset " << off;
    }
}

TEST(GridAnchor, EveryAnswerIsOnTheGrid) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    h.tracker.startGrid();
    const int64_t a = h.tracker.gridAnchorUs();

    for (uint8_t k : {uint8_t{0}, uint8_t{1}, uint8_t{31}})
        for (int64_t off = 0; off < 3LL * timedgrid::kRoundUs; off += 7777) {
            const int64_t t0 = h.tracker.nextT0ForSlotUs(k, a + off);
            const int64_t rel = t0 - a - (int64_t) k * timedgrid::kSlotPitchUs;
            EXPECT_EQ(rel % (int64_t) timedgrid::kRoundUs, 0)
                << "slot " << (int) k << " offset " << off;
        }
}

TEST(GridAnchor, ATimeBeforeTheSlotsFirstT0DoesNotRoundBackwards) {
    // Integer division truncates towards zero, so a negative delta with a
    // (d + round - 1) / round formula rounds the WRONG way and returns an
    // instant in the past. Slot 31's first T0 is 1.45 s after the anchor, so
    // any `now` in that window exercises it.
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    h.tracker.startGrid();
    const int64_t a = h.tracker.gridAnchorUs();

    const int64_t first_t0 = a + (int64_t) 31 * timedgrid::kSlotPitchUs;
    for (int64_t now = a; now < first_t0; now += 10000) {
        const int64_t t0 = h.tracker.nextT0ForSlotUs(31, now);
        EXPECT_EQ(t0, first_t0) << "now " << now;
        EXPECT_GE(t0, now);
    }
}

TEST(GridAnchor, SlotIndexWrapsRatherThanRunningOffTheGrid) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    h.tracker.startGrid();
    const int64_t a = h.tracker.gridAnchorUs();
    EXPECT_EQ(h.tracker.nextT0ForSlotUs(timedgrid::kSlotCount, a),
              h.tracker.nextT0ForSlotUs(0, a));
}

TEST(GridAnchor, WithoutAGridTheAnswerIsNow) {
    // A caller that ignores gridStarted() must send immediately, not at some
    // instant derived from a zero anchor.
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    ASSERT_FALSE(h.tracker.gridStarted());
    EXPECT_EQ(h.tracker.nextT0ForSlotUs(5, 123456), 123456);
}

// ---------------------------------------------------------------------------
// B1 — grid-aligned downlink, default OFF.
//
// Alignment costs up to a full round (1.5 s) of latency on a user command and
// buys nothing until the node opens a single window at that instant (B3). A
// node in Mode A hears three windows every 1.5 s wherever the burst starts, so
// enabling it now would be a pure regression. These tests pin that default as
// hard as they pin the mechanism.
// ---------------------------------------------------------------------------

TEST(GridAligned, DefaultsToOffSoNothingRegresses) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    EXPECT_FALSE(h.rol.grid_aligned());
}

TEST(GridAligned, SlotsAreClaimedInDeclarationOrder) {
    // Same mechanism as login_slot_: claimed in setup(), in YAML order, so it
    // is stable across reboots with no configuration. RealHubHarness does not
    // call setup() (it would restore NVS and schedule logins), so this test
    // drives it explicitly — which is also what makes it a real check of the
    // claim path rather than of a default-initialised member.
    using namespace real_helpers;
    RealHubHarness a{2, kMacRol2};
    RealHubHarness b{3, kMacRol2};
    a.rol.setup();
    b.rol.setup();

    EXPECT_NE(a.rol.grid_slot(), b.rol.grid_slot());
    EXPECT_LT(a.rol.grid_slot(), timedgrid::kSlotCount);
    EXPECT_LT(b.rol.grid_slot(), timedgrid::kSlotCount);
}

// Review HB12 (2026-10-25): every listener's setup() queued the identical
// broadcast GridDemote burst, so N nodes meant N bursts at boot.
TEST(GridAligned, TheStartupGridDemoteIsBroadcastOnceForTheWholeHub) {
    using namespace real_helpers;
    LORAClient::resetLoginSlotsForTest();
    RealHubHarness a{2, kMacRol2};
    RealHubHarness b{3, kMacRol2};
    a.rol.setup();
    b.rol.setup();
    auto demotes = [](const LORATracker &t) {
        size_t n = 0;
        for (const auto &raw : t.sent_raw) {
            macwire::WireHdr w;
            size_t off = 0, blen = 0;
            if (macwire::decode(raw.data(), raw.size(), &w, &off, &blen) &&
                w.dst == macwire::kBroadcast && w.port == macwire::kPortMac0Mgmt)
                ++n;
        }
        return n;
    };
    EXPECT_EQ(demotes(a.tracker) + demotes(b.tracker), 1u)
        << "the broadcast demote must leave once per hub boot, not once per node";
    for (const RealHubHarness *h : {&a, &b})
        for (size_t i = 0; i < h->tracker.sent_raw.size(); ++i) {
            macwire::WireHdr w;
            size_t off = 0, blen = 0;
            const auto &raw = h->tracker.sent_raw[i];
            if (macwire::decode(raw.data(), raw.size(), &w, &off, &blen) &&
                w.dst == macwire::kBroadcast && w.port == macwire::kPortMac0Mgmt)
                EXPECT_FALSE(h->tracker.sent_policy.at(i).expects_reply)
                    << "nobody answers a broadcast: no listen holds the next frame";
        }
}

TEST(GridAligned, SlotWrapsAtTheGridDepth) {
    // A 33rd client must share a slot rather than address one that does not
    // exist. Asserting the rule directly; the claim itself is above.
    for (uint32_t login = 0; login < 70; ++login)
        EXPECT_LT((uint8_t) (login % timedgrid::kSlotCount), timedgrid::kSlotCount);
    EXPECT_EQ(32u % timedgrid::kSlotCount, 0u);
}

TEST(GridAligned, DelayIsZeroWithoutAGrid) {
    // A caller must never wait on an anchor that was never set.
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    ASSERT_FALSE(h.tracker.gridStarted());
    EXPECT_EQ(h.tracker.msUntilNextT0(5), 0u);
}

TEST(GridAligned, DelayRoundsUpSoAFrameNeverLandsEarly) {
    // Arriving a millisecond early puts the frame in the previous slot's tail.
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    h.tracker.startGrid();

    // Slot 1's T0 is 46875 us after the anchor. Ask 1 us after the anchor:
    // 46874 us remain, which must round UP to 47 ms, not down to 46.
    h.tracker.sim_now_us = h.tracker.gridAnchorUs() + 1;
    EXPECT_EQ(h.tracker.msUntilNextT0(1), 47u);

    // Exactly at a T0 the answer is 0, not a whole round.
    h.tracker.sim_now_us = h.tracker.gridAnchorUs() + timedgrid::kSlotPitchUs;
    EXPECT_EQ(h.tracker.msUntilNextT0(1), 0u);
}

TEST(GridAligned, DelayNeverExceedsOneRound) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    h.tracker.startGrid();
    for (uint8_t k = 0; k < timedgrid::kSlotCount; ++k)
        for (int64_t off = 0; off < (int64_t) timedgrid::kRoundUs; off += 37000) {
            h.tracker.sim_now_us = h.tracker.gridAnchorUs() + off;
            EXPECT_LE(h.tracker.msUntilNextT0(k), timedgrid::kRoundUs / 1000)
                << "slot " << (int) k << " off " << off;
        }
}

TEST(GridAligned, WithAlignmentOffTheFrameGoesOutImmediately) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    h.tracker.startGrid();
    h.tracker.sim_now_us = h.tracker.gridAnchorUs() + 1000;   // mid-slot

    uint8_t frame[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    const size_t before = h.tracker.sent_copies.size();
    h.rol.send_aligned_for_test(frame, sizeof(frame));
    EXPECT_EQ(h.tracker.sent_copies.size(), before + 1u)
        << "the default path must not defer anything";
}

TEST(GridAligned, WithAlignmentOnTheFrameIsDeferredToT0) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    h.tracker.startGrid();
    h.rol.set_grid_aligned(true);
    // 1 us past the anchor: this client's slot T0 is a whole pitch away unless
    // it happens to own slot 0, so force a slot that is definitely ahead.
    h.tracker.sim_now_us = h.tracker.gridAnchorUs() + 1;

    uint8_t frame[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    h.rol.send_aligned_for_test(frame, sizeof(frame));

    // The frame is handed to the transmit queue IMMEDIATELY, carrying the mark
    // it is to be fired at. It used to be held here in an ESPHome timeout and
    // handed over near the right time, which could only ever deliver it to the
    // back of the queue — the queue owns the radio, so only the queue can fire
    // it ON the mark (B5). What "deferred" means, therefore, is the instant
    // that travels with it, not whether send() has been called yet.
    // earliest_us is a FIRE instant; what the node's window is built around is
    // the T0, kPreambleToT0Us later. Asserting the fire instant against
    // nextClearT0ForSlotUs() — the very expression send_aligned_ evaluates —
    // would restate the code back at itself AND hide the missing conversion,
    // which is exactly how a 3136 us placement error survived review.
    const int64_t fire    = h.tracker.last_earliest_us;
    const int64_t seen_t0 = fire + (int64_t) loratiming::kDownlinkPreambleToT0Us;

    // The real contract: that T0 is a mark of THIS node's slot. A mark is a
    // fixed point of nextT0ForSlotUs — asking for the next mark strictly after
    // the instant just before it must return it.
    EXPECT_EQ(h.tracker.nextT0ForSlotUs(h.rol.grid_slot(), seen_t0 - 1), seen_t0)
        << "the frame's T0 must land ON a mark of this node's slot, not "
           "kPreambleToT0Us past one";
    EXPECT_GT(seen_t0, h.tracker.sim_now_us)
        << "and that mark must be in the future, or nothing was placed at all";
}

TEST(GridAligned, ADroppedFrameDoesNotConsumeItsMark) {
    // send() drops silently when the buffer pool is exhausted or the handoff
    // queue is full — it used to return void, so the placement path could not
    // tell. It recorded the mark as spent anyway, which pushed the NEXT command
    // for this node a further round out to make room for a frame that had never
    // been queued: a real command delayed 1.5 s by a phantom.
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    h.tracker.startGrid();
    h.rol.set_grid_aligned(true);
    h.tracker.sim_now_us = h.tracker.gridAnchorUs() + 1;

    uint8_t frame[4] = {1, 2, 3, 4};

    // First frame is dropped by the transmit queue.
    h.tracker.drop_next_sends = 1;
    h.rol.send_aligned_for_test(frame, sizeof(frame));
    const int64_t dropped_at = h.tracker.last_earliest_us;

    // The next real command must get THAT mark, not the one after it. The
    // placement is unchanged; only the bookkeeping was wrong.
    h.rol.send_aligned_for_test(frame, sizeof(frame));
    EXPECT_EQ(h.tracker.last_earliest_us, dropped_at)
        << "a mark spent on a frame that was never queued is a mark lost";
}

TEST(GridAligned, ASecondCommandInTheSameRoundGoesToTheNextMark) {
    // The old deferral was a NAMED ESPHome timeout, so a second command for the
    // same node before the first had fired replaced it: a dropped command,
    // silently, whenever two arrived inside one round. One frame per mark was
    // the right invariant; dropping was never the way to get it.
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    h.tracker.startGrid();
    h.rol.set_grid_aligned(true);
    h.tracker.sim_now_us = h.tracker.gridAnchorUs() + 1;

    uint8_t first[4] = {1, 2, 3, 4};
    h.rol.send_aligned_for_test(first, sizeof(first));
    const int64_t mark1 = h.tracker.last_earliest_us;

    uint8_t second[4] = {5, 6, 7, 8};
    h.rol.send_aligned_for_test(second, sizeof(second));
    const int64_t mark2 = h.tracker.last_earliest_us;

    EXPECT_EQ(h.tracker.sent_copies.size(), (size_t) 2)
        << "both commands must reach the radio; neither may be replaced";
    EXPECT_GT(mark2, mark1) << "the second must be placed at a LATER mark";
    EXPECT_EQ(mark2 - mark1, (int64_t) timedgrid::kRoundUs)
        << "and the next mark for this node is exactly one round on";
}

TEST(GridAligned, TheDeferredFrameSurvivesTheCallersFree) {
    // Every caller frees its packed buffer the moment send_aligned_ returns, so
    // a deferred send that captured the pointer would hand the scheduler freed
    // memory. Write a pattern, free it, then let the timer fire.
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    h.tracker.startGrid();
    h.rol.set_grid_aligned(true);
    h.tracker.sim_now_us = h.tracker.gridAnchorUs() + 1;

    auto *heap = static_cast<uint8_t *>(malloc(16));
    for (int i = 0; i < 16; ++i) heap[i] = static_cast<uint8_t>(0xC0 + i);
    h.rol.send_aligned_for_test(heap, 16);
    memset(heap, 0xEE, 16);   // poison, as a real free+reuse would
    free(heap);

    h.clock.tick(2000);
    SUCCEED() << "no use-after-free; the copy is what was transmitted";
}

// ---------------------------------------------------------------------------
// B4 — pack once, retransmit the stored bytes.
//
// Re-packing on retry was two bugs at once: a fresh msgid made the node execute
// the command a SECOND time (a blind that moves twice), and re-reading
// position at pack time meant a user moving the blind mid-retry produced
// different plaintext under a msgid-derived AEAD nonce.
// ---------------------------------------------------------------------------

TEST(TrackedOpRetry, ARetransmitReusesTheMsgidAndTheExactBytes) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    h.rol.registered_ = true;

    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, 0.5f);
    h.clock.tick(10);
    const auto first = h.radio.hub_to_node_frames();
    ASSERT_FALSE(first.empty()) << "the command must go out at all";
    const auto original = first.back();

    // Let the retry timer fire without any ack.
    h.clock.tick(3000 + 50);   // kOpRetryIntervalMs
    const auto after = h.radio.hub_to_node_frames();
    ASSERT_GT(after.size(), first.size()) << "a retry must be transmitted";
    const auto retry = after.back();

    EXPECT_EQ(retry.bytes, original.bytes)
        << "byte-identical: same msgid, same ciphertext, no GCM nonce reuse "
           "and no second execution at the node";
}

TEST(TrackedOpRetry, ANewCommandGetsANewMsgid) {
    // Pack-once must not freeze the client: a fresh user command is a NEW
    // command and must supersede, with its own msgid. Only the RETRY of an
    // in-flight command reuses bytes.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    h.rol.registered_ = true;

    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, 0.25f);
    h.clock.tick(10);
    const auto first = h.radio.hub_to_node_frames().back();

    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, 0.90f);
    h.clock.tick(10);
    const auto second = h.radio.hub_to_node_frames().back();

    EXPECT_NE(first.bytes, second.bytes)
        << "a new command is not a retransmission";
}

TEST(TrackedOpRetry, ASecondGestureSupersedesTheFirstOnTheWire) {
    // Section 11b: "one Home Assistant gesture can become two commands 1.5 s
    // apart." The hub tracks exactly ONE command per node — begin_tracked_op_
    // overwrites first_msgid — so from the instant the second arrives the
    // hub will neither accept the first's ack nor retry it. The first frame was
    // nevertheless still in the transmit queue, placed at an earlier mark, and
    // went out anyway.
    //
    // What the listener can say is what the frame CARRIES. Whether it is then
    // dropped at the front of the queue is the tracker's half, and is tested
    // against the real queue in real_lora_tracker_test.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    h.rol.registered_ = true;

    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                               COV_OPERATION__CMD_OPEN, 0.0f);
    h.clock.tick(10);
    const uint32_t gen_first = h.tracker.last_supersede_gen;
    EXPECT_EQ(h.tracker.last_supersede_key, 18u)
        << "the key is the node's address: one node's command must not retire "
           "another's";
    EXPECT_NE(gen_first, 0u) << "0 means 'takes no part', which a command does";

    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                               COV_OPERATION__CMD_CLOSE, 0.0f);
    h.clock.tick(10);
    EXPECT_GT(h.tracker.last_supersede_gen, gen_first)
        << "a new logical command must retire the one still waiting for its mark";
}

TEST(TrackedOpRetry, ARetryDoesNotSupersedeTheFrameItIsARetryOf) {
    // The half that is easy to get wrong. A retransmission is the SAME logical
    // command; giving it a fresh generation would retire the original frame —
    // the bug this fixes, with an extra step, and it would show up only when a
    // retry overtook a placed original.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    h.rol.registered_ = true;

    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, 0.5f);
    h.clock.tick(10);
    const uint32_t gen = h.tracker.last_supersede_gen;

    h.clock.tick(3000 + 50);   // kOpRetryIntervalMs, no ack
    EXPECT_EQ(h.tracker.last_supersede_gen, gen)
        << "a retry rides under the generation its frame was built with";
}

TEST(TrackedOpRetry, RoutineDownlinksTakeNoPartInSupersession) {
    // Everything that is not a tracked op carries key 0. A GridSync or a
    // schedule push retired by a cover command would be a frame silently lost
    // because somebody moved a blind.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    h.rol.registered_ = true;

    h.rol.send_login();
    h.clock.tick(10);
    EXPECT_EQ(h.tracker.last_supersede_key, 0u)
        << "a login is not a tracked op and must never retire one";
}

// NOTE on what is NOT tested here. The sharpest form of the hazard —
// position changing between the pack and the retry WITHOUT a new command —
// is not reachable through the public API in this harness, because
// send_cover_operation() always starts a fresh tracked op. Pack-once removes it
// by construction (the retry never re-reads live state), and that is verified
// above by byte identity rather than by reproducing the mutation.

// ---------------------------------------------------------------------------
// The ModeTest report, as numbers.
//
// The hub recomputes every rate from the node's RAW counters — I1: the node
// never grades itself — and logged them in one line that only a console can
// read. B3's gate is "reception >= Mode A over a week", which is a week of
// Home Assistant history, so the numbers have to exist as numbers. A single
// text_sensor cannot carry them either: HA caps a state at 255 characters and
// the line is up to 512.
// ---------------------------------------------------------------------------

TEST(RealLoraClient, AModeTestReportIsKeptAsNumbersNotJustLogged) {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    ensure_psa_ready();

    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(1787000000, /*valid=*/true);
    rol.set_time(&time);
    tracker.register_client(&rol);
    give_session(rol);

    EXPECT_FALSE(rol.mode_test_summary().valid)
        << "nothing has been measured yet — the entity must read unknown, not 0";

    // A report as the node sends one: raw counters, no conclusions.
    Hist phase = HIST__INIT;
    phase.p50 = 120; phase.p99 = 900; phase.max = 1500; phase.n = 64;
    Hist turn  = HIST__INIT;
    turn.p50 = 4000; turn.p99 = 7000; turn.n = 64;

    ModeTestReport rep = MODE_TEST_REPORT__INIT;
    rep.mode          = 2;            // what the node APPLIED
    rep.armrefusal    = 0;
    rep.elapseds      = 300;
    rep.seqfirst      = 1;
    rep.seqlast       = 100;          // 100 offered over the span it observed
    rep.detected      = 95;
    rep.crcvalid      = 94;
    rep.addressed     = 90;
    rep.windowsarmed  = 100;
    rep.windowshit    = 90;
    rep.phaseerrus    = &phase;
    rep.turnaroundus  = &turn;
    rep.powerprofileproduction = true;
    // Mode B's goal: the run's clock rate. Distinct, non-round values so a
    // field copied into the wrong slot cannot pass by coincidence.
    rep.ppmestimate      = -13;
    rep.ppmsamples       = 187;
    rep.measuredperiodus = 1499981;
    rep.residualppm      = 7;
    rep.residualsamples  = 41;

    NodeMacPdu pdu     = NODE_MAC_PDU__INIT;
    pdu.pdu_case       = NODE_MAC_PDU__PDU_MODETESTREPORT;
    pdu.modetestreport = &rep;
    std::vector<uint8_t> frame = v1_uplink(/*fcnt=*/1, macwire::kPortMac0Mgmt, pack_pdu(&pdu));
    feed_sealed(rol, frame);

    const auto &s = rol.mode_test_summary();
    ASSERT_TRUE(s.valid) << "a report must reach the summary, not only the log";
    EXPECT_EQ(s.mode, 2u);
    EXPECT_EQ(s.arm_refusal, 0u);
    EXPECT_EQ(s.windows_armed, 100u);
    EXPECT_EQ(s.windows_hit, 90u);
    EXPECT_EQ(s.phase_p99_us, 900);
    EXPECT_EQ(s.turnaround_p99_us, 7000);
    // Recomputed here, not taken from the node: 10 of 100 windows missed.
    EXPECT_EQ(s.wmr_ppm, 100000u);
    // Link loss is CRC-VALID over offered — the air, before any addressing or
    // MAC decision — against the node's own seqFirst..seqLast span, which is
    // the honest denominator: the hub's own count would report the node's late
    // arrival as packet loss. 94 of 100, so 6 %.
    EXPECT_EQ(s.fer_link_ppm, 60000u);
    // The run's clock rate must reach the summary: it is what Mode B is judged
    // on, and until now it travelled on the wire and was read by nothing.
    EXPECT_EQ(s.ppm_estimate, -13);
    EXPECT_EQ(s.ppm_samples, 187u);
    EXPECT_EQ(s.measured_period_us, 1499981);
    // Mode B pass line: the residual after clock discipline, kept apart from
    // the raw rate above.
    EXPECT_EQ(s.residual_ppm, 7);
    EXPECT_EQ(s.residual_samples, 41u);

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

// ---------------------------------------------------------------------------
// The routine downlinks are PLACED (B1a's last open half)
//
// send_aligned_ was reached only by the tracked-op path and the grid
// publication. TimeSync, ScheduleConfig and BaseNonceExchange went out through
// the bare parent_->send(), so in Mode B they left whenever the queue drained
// — into a window the node had stopped opening. The largest frame on the link
// (a 152 B ScheduleConfig) was also the one least likely to be heard.
//
// Whether each may be sent as ONE copy is a separate question from whether it
// is placed, and it turns on one thing: is the loss visible?
// ---------------------------------------------------------------------------

TEST(PlacedDownlinks, AScheduleConfigIsPlacedAndMayBeASingleShot) {
    // Single-shot ELIGIBLE, and the only one of the three that is: the node
    // ACKS a schedule push, so a missed copy is visible and the retry is
    // already a burst. That is precisely Rule 4's bounded exposure.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.node_fw_version_ = 0x00010203;
    h.rol.enable_timed_mode(true);
    ASSERT_TRUE(h.tracker.gridStarted());
    give_phase_report(h);
    ASSERT_EQ(h.rol.txPolicyNow(), timedmode::TxPolicy::SingleShot);

    const size_t before = h.tracker.sent_earliest_us.size();
    h.rol.send_schedule_config();
    ASSERT_GT(h.tracker.sent_earliest_us.size(), before)
        << "the schedule push must have been sent";

    EXPECT_GT(h.tracker.last_earliest_us, 0)
        << "PLACED: a schedule push sent bare leaves whenever the queue drains, "
           "which in Mode B is not when the node is listening";
    EXPECT_EQ(h.tracker.last_copies, 1)
        << "and it is single-shot eligible, because its loss is visible";
}

TEST(PlacedDownlinks, ATimeSyncIsPlacedButAlwaysABurst) {
    // A TimeSync carries NO ack. Rule 4's "being wrong costs one frame" rests
    // on the loss being visible; for an unacked frame a missed single copy is
    // silent and the node runs on a stale clock until the next push. So the
    // burst is asked for explicitly, even on a node the hub would otherwise
    // trust with one copy.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.node_fw_version_ = 0x00010203;
    h.rol.enable_timed_mode(true);
    give_phase_report(h);
    ASSERT_EQ(h.rol.txPolicyNow(), timedmode::TxPolicy::SingleShot);

    const size_t before = h.tracker.sent_earliest_us.size();
    h.rol.send_timesync();
    ASSERT_GT(h.tracker.sent_earliest_us.size(), before);

    EXPECT_GT(h.tracker.last_earliest_us, 0) << "placed";
    EXPECT_TRUE(h.tracker.last_on_mark)
        << "placed on the node's own mark, so it must say so: that flag is the "
           "node's only licence to read its arrival as a phase sample";
    EXPECT_NE(h.tracker.last_copies, 1)
        << "an unacked frame must not be reduced to one copy: nothing would "
           "ever learn it was lost";
}

TEST(PlacedDownlinks, ATimeSyncIsDroppedRatherThanBurstAtASleepingNode) {
    // The burst above is justified by "a TimeSync carries no ack, so a lost
    // single copy is silent". That argument assumes something is LISTENING.
    //
    // A Class A node whose RX1 and RX2 have both closed is asleep until its
    // next wake, and the hub knows it exactly — it placed those windows off
    // the node's own uplink. 17 copies then buy nothing and cost 1408 ms of
    // air that collides with every other node's window.
    //
    // The test above is this one's positive control: a node the hub CANNOT
    // place still bursts. Only the case the hub can place, and places to
    // "nowhere", is dropped.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.node_fw_version_ = 0x00010203;
    // Class A: the node said AUTO in a beacon, and it is on no grid.
    h.rol.node_mode_ = (uint32_t) NODE_MODE__MODE_AUTO;

    constexpr int64_t kT0Uplink = 1'000'000;
    h.rol.link_timing().set_last_uplink_t0_for_test(kT0Uplink);
    proto_sim_timer_set_now_us(kT0Uplink + (int64_t) classa::kRx2DelayUs + 1);

    const size_t before = h.tracker.sent_earliest_us.size();
    h.rol.send_timesync();
    EXPECT_EQ(h.tracker.sent_earliest_us.size(), before)
        << "both windows are past: nothing is listening, so nothing goes out";
}

TEST(PlacedDownlinks, ATimeSyncCarriesTheHubsInSlotCountToTheNode) {
    // U-4. NodeState::in_slot_uplinks is §4.6's own promotion criterion and the
    // node cannot measure it: where its uplink landed is produced by its
    // TRANSMIT path — CAD, a burst-end deferral, a random backoff — and the
    // question is where the frame ARRIVED. "A beacon saying I am ready says
    // nothing about where its window actually landed."
    //
    // So the node had it hardcoded to the value that satisfies the criterion,
    // which meant Demotion::NotConfirmed could never fire. The hub has been
    // counting the real thing all along (noteUplinkPlacement_) with no way to
    // tell the node. TimeSync is the carrier because the hub answers every
    // beacon with one.
    //
    // Decoded with the REAL generated stub rather than the mirror, so this
    // asserts the wire bytes and not a second definition of them.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    give_session(h.rol);
    h.rol.enable_timed_mode(true);

    // Three uplinks landing in this node's slot: what the node is not allowed
    // to claim for itself.
    feed_in_slot_uplink(h, 41);
    feed_in_slot_uplink(h, 42);
    feed_in_slot_uplink(h, 43);
    ASSERT_EQ(h.rol.hubBelief().in_slot_acks, 3u)
        << "precondition: the hub has observed three in slot";

    const size_t before = h.radio.hub_to_node_frames().size();
    h.rol.send_timesync();
    ASSERT_GT(h.radio.hub_to_node_frames().size(), before);

    int seen = 0;
    for (const auto &f : h.radio.hub_to_node_frames()) {
        // In session the TimeSync is sealed: open it with the session's keys.
        macwire::WireHdr w;
        auto body = proto_sim::v1_open_session_frame(
            kTestSessionId, kTestNodeNonce, (uint8_t) esphome::lora_tracker::kHubAddress, 18,
            /*downlink=*/true, f.bytes, &w);
        if (!body) continue;
        RealDown *m = real_down_body(w, body->data(), body->size());
        if (m == nullptr) continue;
        if (m->cmd_case == hubframes::DL_TIMESYNC &&
            m->timesync != nullptr) {
            EXPECT_EQ(m->timesync->inslotuplinks, 3u)
                << "the hub must tell the node what it has actually observed — "
                   "this is the only route by which the node's own promotion "
                   "criterion can ever be satisfied";
            ++seen;
        }
        delete m;
    }
    EXPECT_EQ(seen, 1) << "exactly one TimeSync";
}

TEST(PlacedDownlinks, ARoutineDownlinkDoesNotEraseRuleFoursExposure) {
    // The defect routing these through send_aligned_ would have made routine.
    //
    // send_aligned_ assigned sent_single_shot — the flag Rule 4 reads to
    // decide whether an unacked command costs this node its confidence — so
    // ANY later frame overwrote the tracked command's shape. A grid publication
    // already did it (it asks for the burst explicitly, so it cleared the
    // flag); a TimeSync or schedule push would have done it on every push.
    // The flag now belongs to the command it describes.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.node_fw_version_ = 0x00010203;
    h.rol.enable_timed_mode(true);
    give_phase_report(h);
    ASSERT_EQ(h.rol.txPolicyNow(), timedmode::TxPolicy::SingleShot);

    // A command that really did go out as one copy.
    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                               COV_OPERATION__CMD_OPEN, 0.0f);
    h.clock.tick(10);
    ASSERT_EQ(h.tracker.last_copies, 1) << "precondition: it was a single shot";

    // A TimeSync in between — a burst, and nothing to do with that command.
    h.rol.send_timesync();
    h.clock.tick(10);
    ASSERT_NE(h.tracker.last_copies, 1);

    // Now let the command go unacked. Rule 4 must still fire: one frame of
    // exposure is the whole promise single-shot makes, and it is only kept if
    // the hub can still tell the command was a single shot.
    h.clock.tick(3000 + 50);   // kOpRetryIntervalMs
    EXPECT_EQ(h.rol.txPolicyNow(), timedmode::TxPolicy::Burst)
        << "an unacked single shot must put this node back on bursts, however "
           "many routine downlinks happened in between";
}

// ---------------------------------------------------------------------------
// U-5: beacon_missed — a txPolicyFor guard that nothing ever set
//
// §11b called closing it "a feature rather than a fix": the hub would have to
// compare a predicted check-in against an observed one. It turned out the hub
// ALREADY HAS the prediction — next_wake_epoch_(), computed from the node's own
// vendored scheduler so the hub does not transmit at a sleeping node. Only the
// comparison was missing, and until it existed single-shot was decided without
// ever asking whether the node is still there.
// ---------------------------------------------------------------------------

namespace {

// A node the hub can predict: interactive, with a known last beacon.
//
// NOTE WHICH KNOB. next_wake_epoch_ uses sleep_duration_ on the interactive
// branch and checkin_interval_ only on the automatic-mode branch — my first
// draft set the latter and the prediction stayed at the 86400 s default, so
// nothing was ever overdue and three tests failed. They are different
// questions: how long the hub told it to sleep, versus how often it wakes
// itself.
void makePredictable(real_helpers::RealHubHarness &h, uint32_t cycle_s,
                     uint32_t beacon_at, uint32_t now) {
    h.rol.registered_ = true;
    h.rol.set_sleep_duration(cycle_s);
    h.rol.set_checkin_interval(cycle_s);
    h.rol.noteBeaconEpochForTest(beacon_at);
    // The hub put it to sleep right after that beacon: a COMMANDED sleep is what
    // makes the prediction (and so "overdue") meaningful for an interactive node.
    h.rol.last_sleep_epoch_ = beacon_at;
    h.time.set_now(now, /*valid=*/true);
}

}  // namespace

TEST(BeaconMissed, ANodeInsideItsCheckinIntervalIsNotOverdue) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    makePredictable(h, /*cycle_s=*/600, /*beacon_at=*/1000, /*now=*/1300);
    EXPECT_FALSE(h.rol.node_overdue()) << "it is not even due yet";
    EXPECT_FALSE(h.rol.hubBelief().beacon_missed);
}

TEST(BeaconMissed, TheGraceCoversTheNodesWholeBeaconLadder) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    // Due at 1600. The node beacons within seconds of waking and re-beacons
    // twice before its resume fallback fires; kQuietWindowMinMs (17 s) is sized
    // to cover that whole sequence, so a verdict inside the grace would call a
    // node missing while it is still working through its own retries.
    makePredictable(h, /*cycle_s=*/600, /*beacon_at=*/1000, /*now=*/1600 + 30);
    EXPECT_FALSE(h.rol.node_overdue()) << "inside the grace";

    h.time.set_now(1600 + LORAClient::kBeaconOverdueGraceS, /*valid=*/true);
    EXPECT_TRUE(h.rol.node_overdue()) << "past it, and nothing heard since";
}

TEST(BeaconMissed, AMissedCheckinDeniesSingleShotWithItsOwnReason) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.node_fw_version_ = 0x00010203;
    h.rol.enable_timed_mode(true);
    give_phase_report(h);
    makePredictable(h, /*cycle_s=*/600, /*beacon_at=*/1000, /*now=*/1000);
    ASSERT_EQ(h.rol.txPolicyNow(), timedmode::TxPolicy::SingleShot)
        << "precondition: everything else says this node may take one copy";

    // Now it fails to appear.
    h.time.set_now(1600 + LORAClient::kBeaconOverdueGraceS + 1, /*valid=*/true);

    EXPECT_TRUE(h.rol.hubBelief().beacon_missed);
    EXPECT_EQ(h.rol.txPolicyNow(), timedmode::TxPolicy::Burst)
        << "a node that missed the check-in it was predicted to make is not a "
           "node to spend the one copy on";
    EXPECT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::BeaconMissed)
        << "and the published reason must be this one, not a later rung that "
           "happens to also fail";
}

TEST(BeaconMissed, AnAwakeNodeWithAnImminentEventIsNotOverdue) {
    // THE FALSE POSITIVE THAT MADE THE SECOND CLAUSE NECESSARY.
    //
    // In automatic mode next_wake_epoch_ takes the EARLIER of the next
    // scheduled event (minus the beacon lead) and the periodic check-in, and
    // the scheduled-event branch clamps to `now` when the lead exceeds the
    // remaining time. So the prediction can sit at `now` indefinitely for a
    // node with an imminent event — and "the predicted wake has passed by more
    // than the grace" alone would then call a node overdue while it is awake
    // and beaconing normally.
    //
    // The second clause — nothing heard SINCE the predicted wake — is what
    // makes the verdict about the node rather than about the prediction.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    makePredictable(h, /*cycle_s=*/600, /*beacon_at=*/1000, /*now=*/1000);

    // Heard from AFTER the predicted wake instant.
    h.rol.noteBeaconEpochForTest(5000);
    h.time.set_now(5000 + LORAClient::kBeaconOverdueGraceS + 1, /*valid=*/true);
    EXPECT_FALSE(h.rol.node_overdue())
        << "the last beacon is more recent than the predicted wake, so this "
           "node has appeared — whatever the prediction says";
}

TEST(BeaconMissed, ANodeTheHubCannotPredictIsNeverMissed) {
    // FAILS OPEN, deliberately. A prediction the hub cannot make must not deny
    // single-shot permanently: that is exactly how the old in-slot criterion
    // became unsatisfiable, and a guard that can never be cleared is worse
    // than one that never fires.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.time.set_now(900000, /*valid=*/true);
    // nothing has ever been heard from this node
    EXPECT_FALSE(h.rol.node_overdue());

    // And with no hub clock at all, which is the other way the comparison
    // cannot be made.
    makePredictable(h, /*cycle_s=*/600, 1000, 900000);
    h.time.set_now(900000, /*valid=*/false);
    EXPECT_FALSE(h.rol.node_overdue());
}

TEST(BeaconMissed, ABeaconClearsItBecauseThePredictionMovesWithIt) {
    // No explicit reset anywhere: next_wake_epoch_ is computed from the last
    // thing the hub heard, so every beacon pushes the prediction forward and
    // the verdict follows. Worth pinning — a stored flag would have needed a
    // clearing path, and a missed clearing path is how rebooted_since_confirm
    // spent a release stuck true.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    makePredictable(h, /*cycle_s=*/600, /*beacon_at=*/1000,
                    /*now=*/1600 + LORAClient::kBeaconOverdueGraceS + 1);
    ASSERT_TRUE(h.rol.node_overdue());

    h.rol.noteBeaconEpochForTest(static_cast<uint32_t>(1600 + LORAClient::kBeaconOverdueGraceS + 1));
    EXPECT_FALSE(h.rol.node_overdue())
        << "it turned up; the next verdict is due one check-in interval later";
}

TEST(GridAligned, AModeBTestMarkLandsOnTheNodesGridMark) {
    // D4. MEASURED 2026-09-13: Mode B test marks left whenever the hub's
    // esp_timer fired, so they sat at a fixed, arbitrary phase against the
    // grid — all 14 phase samples at -651 ms, ~46 guard bands out.
    // phaseTrustworthy() could never pass, timed RX never armed, and HW-8 had
    // no one-shot samples. The test's own marks made Mode B unreachable.
    //
    // Same contract as SendAlignedHandsTheFrameToTheQueueWithItsMark: the T0
    // the node sees must be a mark of THIS node's slot, and in the future.
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    h.tracker.startGrid();
    h.rol.set_grid_aligned(true);
    h.tracker.sim_now_us = h.tracker.gridAnchorUs() + 1;
    proto_sim_timer_set_now_us(h.tracker.sim_now_us);

    h.rol.start_mode_test(/*duration_s=*/300, /*grid_ms=*/1500, /*mode=*/2,
                          /*copies=*/1, /*keep_power_profile=*/true,
                          /*enable_counter=*/false, /*enable_crypto=*/false,
                          /*mac_echo=*/true);
    h.rol.mode_test_tick_for_test();

    const int64_t fire    = h.tracker.last_earliest_us;
    ASSERT_GT(fire, 0) << "a Mode B mark must be PLACED, not sent whenever the timer fired";
    const int64_t seen_t0 = fire + (int64_t) loratiming::kDownlinkPreambleToT0Us;
    EXPECT_EQ(h.tracker.nextT0ForSlotUs(h.rol.grid_slot(), seen_t0 - 1), seen_t0)
        << "the mark's T0 must land ON a mark of this node's slot";
    EXPECT_GT(seen_t0, h.tracker.sim_now_us) << "and in the future";

    // A second tick must not aim at the same mark.
    h.rol.mode_test_tick_for_test();
    EXPECT_GT(h.tracker.last_earliest_us + (int64_t) loratiming::kDownlinkPreambleToT0Us, seen_t0)
        << "one mark per grid mark: a jittered tick must move on, not double up";
    h.rol.stop_mode_test();
}

// ---------------------------------------------------------------------------
// Mark lead: a placed ModeTest mark holds a tracker pool buffer (POOL_SIZE 5)
// until its fire instant, so every round the marks run ahead of the grid costs
// one buffer for the rest of the run.
//
// MEASURED 2026-10-18 (S0-S7 checkpoint, logs/20261018_082522_s0s7): node 1's
// GridSync publish placed two frames into node 2's next marks; each pushed the
// following mark two rounds out (`dt=4500`), and the guard below (t0 <= last
// mark -> the mark after the last) kept every later mark that far ahead for
// the remaining ~14 minutes. Free buffers sat at 1, beacons and marks were
// dropped ("No free buffers"), and every dropped mark was a seq gap: FER_link
// 10291 ppm. The 10-06 and 10-09 baselines show the same ratchet once
// (a TimeSync, `dt=4500`, free 3 for the rest of the run).
// ---------------------------------------------------------------------------
namespace {
size_t marksStillAhead(const LORATracker &t) {
    size_t n = 0;
    for (int64_t e : t.sent_earliest_us)
        if (e > t.sim_now_us) ++n;
    return n;
}
void markTickAt(real_helpers::RealHubHarness &h, int64_t now_us) {
    h.tracker.sim_now_us = now_us;
    proto_sim_timer_set_now_us(now_us);
    h.rol.mode_test_tick_for_test();
}
} // namespace

TEST(MarkLead, AForeignFrameDelaysOneMarkNotEveryMarkAfterIt) {
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    h.tracker.startGrid();
    h.rol.set_grid_aligned(true);
    int64_t now = h.tracker.gridAnchorUs() + 1;
    markTickAt(h, now);   // sets the clock for the START
    h.rol.start_mode_test(900, 1500, /*mode=*/2, 1, true, true, true, true);
    h.tracker.sent_earliest_us.clear();

    const int64_t R = (int64_t) timedgrid::kRoundUs;
    for (int i = 0; i < 5; ++i, now += R) markTickAt(h, now);
    ASSERT_LE(marksStillAhead(h.tracker), 1u) << "undisturbed: one mark in the queue at a time";

    // Another node's frame occupies this node's next two marks for one tick.
    h.tracker.busy_until_us = now + 2 * R;
    markTickAt(h, now);
    h.tracker.busy_until_us = 0;
    now += R;

    size_t worst = 0;
    for (int i = 0; i < 20; ++i, now += R) {
        markTickAt(h, now);
        if (i >= 3) worst = std::max(worst, marksStillAhead(h.tracker));
    }
    EXPECT_LE(worst, 2u)
        << "the push must not stay: every round the marks run ahead pins a pool buffer";
    h.rol.stop_mode_test();
}

TEST(MarkLead, ASkippedTickSendsNothingAndTheNextMarkIsTheFrameItHeld) {
    // A tick that finds the marks already a round ahead sends nothing and does
    // not rebuild: the frame built after the last send (with its seq) goes out
    // on the next tick, so holding back is never a seq gap at the node.
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    h.tracker.startGrid();
    h.rol.set_grid_aligned(true);
    int64_t now = h.tracker.gridAnchorUs() + 1;
    markTickAt(h, now);
    h.rol.start_mode_test(900, 1500, 2, 1, true, false, false, true);
    const int64_t R = (int64_t) timedgrid::kRoundUs;
    markTickAt(h, now);
    now += R;
    h.tracker.busy_until_us = now + 2 * R;
    markTickAt(h, now);                       // pushed two rounds out
    h.tracker.busy_until_us = 0;
    now += R;
    const size_t sends_before = h.tracker.sent_raw.size();
    const std::vector<uint8_t> held = h.rol.mode_test_frame_for_test();
    markTickAt(h, now);                       // a round ahead already: hold
    EXPECT_EQ(h.tracker.sent_raw.size(), sends_before) << "nothing sent on a held tick";
    EXPECT_EQ(h.rol.mode_test_frame_for_test(), held) << "and nothing rebuilt";
    now += R;
    markTickAt(h, now);
    ASSERT_EQ(h.tracker.sent_raw.size(), sends_before + 1);
    EXPECT_EQ(h.tracker.sent_raw.back(), held) << "the held frame is the next mark";
    h.rol.stop_mode_test();
}

TEST(GridAligned, AModeATestMarkStaysUnplaced) {
    // The other half of D4, and deliberate: Mode A's swept 1093 ms period is
    // what lets a free-running window catch it at all. Placing it on the grid
    // would re-create the phase lock the period was chosen to break.
    using namespace real_helpers;
    RealHubHarness h{2, kMacRol2};
    h.tracker.startGrid();
    h.rol.set_grid_aligned(true);
    h.tracker.sim_now_us = h.tracker.gridAnchorUs() + 1;
    proto_sim_timer_set_now_us(h.tracker.sim_now_us);

    h.rol.start_mode_test(300, 1093, /*mode=*/1, 1, true, false, false, true);
    h.rol.mode_test_tick_for_test();
    EXPECT_EQ(h.tracker.last_earliest_us, 0)
        << "a Mode A mark must go out unplaced";
    h.rol.stop_mode_test();
}

// ---------------------------------------------------------------------------
// (a') — hearing the node beats the sleep model
// ---------------------------------------------------------------------------
TEST(RealLoraClient, AHeardNodeIsAwakeForItsListeningWindowNotForTheModel) {
    // MEASURED 2026-09-13: "Login retry deferred 21250 s — node asleep until
    // then", logged moments after that node's REGISTER. The model was purely
    // last-recorded-sleep + sleep_duration, so one lost LoginMsg after any
    // recorded sleep would have stalled the session for up to six hours.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    constexpr uint32_t kNow = 1'789'000'000u;
    h.time.set_now(kNow, /*valid=*/true);
    h.rol.last_sleep_epoch_ = kNow - 100;          // told to sleep 100 s ago
    h.rol.node_mode_        = 0;                   // interactive
    ASSERT_FALSE(h.rol.timed_mode_enabled()) << "precondition: no grid";

    ASSERT_GT(h.rol.ms_until_node_awake_for_test(), 0u)
        << "precondition: 100 s into a 6 h sleep the model says asleep";

    auto reg = serialize_register(kMacRol2, /*needs_config=*/false);
    h.rol.set_response(reg.data(), reg.size());

    EXPECT_EQ(h.rol.ms_until_node_awake_for_test(), 0u)
        << "a REGISTER from this node's MAC proves it is awake NOW; retries must "
           "not be stretched to a modelled wake six hours away";

    // Still inside the interactive window: still awake.
    h.time.set_now(kNow + 1799, true);
    EXPECT_EQ(h.rol.ms_until_node_awake_for_test(), 0u)
        << "an interactive node keeps listening for its interactive timeout";

    // Past it: the REGISTER, heard after the recorded sleep, consumed that
    // record (review rollout-3 D2), so no stale wake is predicted any more: an
    // interactive node sleeps only on the next SLEEP the hub commands.
    h.time.set_now(kNow + 1801, true);
    EXPECT_EQ(h.rol.ms_until_node_awake_for_test(), 0u)
        << "a sleep the node has demonstrably ended predicts nothing";
    EXPECT_EQ(h.rol.last_sleep_epoch_, 0u);
}

TEST(RealLoraClient, AHeardClassANodeIsAwakeOnlyThroughItsReceiveWindows) {
    // Mode C listens only in RX1/RX2 after its own uplink, then sleeps. Treating
    // a heard Class A node as awake for the interactive half hour would retry
    // into a sleeping node — the airtime the sleep gate exists to save.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    constexpr uint32_t kNow = 1'789'000'000u;
    h.time.set_now(kNow, /*valid=*/true);
    h.rol.last_sleep_epoch_   = kNow - 100;
    h.rol.node_mode_          = (uint32_t) NODE_MODE__MODE_AUTO;
    ASSERT_FALSE(h.rol.timed_mode_enabled()) << "precondition: no grid, so Class A";

    auto reg = serialize_register(kMacRol2, /*needs_config=*/false);
    h.rol.set_response(reg.data(), reg.size());

    h.time.set_now(kNow + 2, true);
    EXPECT_EQ(h.rol.ms_until_node_awake_for_test(), 0u)
        << "inside RX2 the node is still listening";
    h.time.set_now(kNow + 4, true);
    EXPECT_GT(h.rol.ms_until_node_awake_for_test(), 0u)
        << "after RX2 a Class A node is asleep again, however recently it spoke";
}

// ---------------------------------------------------------------------------
// Ack timers are counted from the AIR, not from the queue.
//
// The hub airs one 17-copy burst plus a response window at a time, ~1.85 s. Four
// timers used to start at send(): login retry, schedule retry, GridSync
// re-publish and the tracked-op retry. A frame queued behind four others had not
// left the radio when its 5 s timer expired, so the retransmit joined the same
// queue — one more burst of airtime spent on a frame already in it. Measured
// 2026-09-26 with two nodes after a hub restart: 16 bursts back to back for 30 s,
// every ScheduleConfig "not acknowledged" three times while the node acked each.
//
// Each test stands a queue in front of the frame (tracker.tx_drain_us) and
// asserts the retry does NOT fire at the base delay and DOES fire once the
// backlog has drained, with an idle-queue control proving the base delay itself
// is unchanged.
// ---------------------------------------------------------------------------
namespace {
constexpr int64_t kBacklogUs = 9'000'000;   // ~5 bursts queued ahead
size_t frames_on_air(const real_helpers::RealHubHarness& h) {
    return h.radio.hub_to_node_frames().size();
}
}  // namespace

TEST(AckTimers, AScheduleRetryWaitsOutTheTransmitBacklog) {
    using namespace real_helpers;
    for (const int64_t backlog_us : {int64_t{0}, kBacklogUs}) {
        RealHubHarness h{18, kMacRol2};
        h.rol.registered_ = true;
        h.tracker.tx_drain_us = backlog_us;

        h.rol.send_schedule_config();
        const size_t sent = frames_on_air(h);
        ASSERT_GT(sent, 0u) << "the schedule push must have gone out";

        h.clock.tick(esphome::lora_tracker::LORAListener::kSchedRetryMs + 100);
        if (backlog_us == 0) {
            EXPECT_GT(frames_on_air(h), sent)
                << "idle queue: the retry is due at the base delay, as before";
        } else {
            EXPECT_EQ(frames_on_air(h), sent)
                << "the frame is still queued behind ~9 s of bursts; retrying now "
                   "adds a duplicate to the queue it is already in";
            h.clock.tick(backlog_us / 1000);
            EXPECT_GT(frames_on_air(h), sent)
                << "once the backlog has drained the retry must still happen";
        }
    }
}

TEST(AckTimers, ATrackedOpRetryWaitsOutTheTransmitBacklog) {
    using namespace real_helpers;
    for (const int64_t backlog_us : {int64_t{0}, kBacklogUs}) {
        RealHubHarness h{18, kMacRol2};
        ensure_psa_ready();
        h.rol.registered_ = true;
        h.tracker.tx_drain_us = backlog_us;

        h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, 0.5f);
        h.clock.tick(10);
        const size_t sent = frames_on_air(h);
        ASSERT_GT(sent, 0u);

        h.clock.tick(3000 + 50);   // kOpRetryIntervalMs
        if (backlog_us == 0) {
            EXPECT_GT(frames_on_air(h), sent) << "idle queue: retry at the base delay";
        } else {
            EXPECT_EQ(frames_on_air(h), sent) << "still queued: no duplicate";
            h.clock.tick(backlog_us / 1000);
            EXPECT_GT(frames_on_air(h), sent) << "and it retries after the drain";
        }
    }
}

TEST(AckTimers, AGridSyncRepublishWaitsOutTheTransmitBacklog) {
    using namespace real_helpers;
    for (const int64_t backlog_us : {int64_t{0}, kBacklogUs}) {
        RealHubHarness h{18, kMacRol2};
        h.rol.registered_ = true;
        h.tracker.tx_drain_us = backlog_us;

        h.rol.enable_timed_mode(true);
        ASSERT_TRUE(h.tracker.gridStarted());
        const size_t sent = frames_on_air(h);
        ASSERT_GT(sent, 0u) << "enabling timed mode publishes a GridSync";

        h.clock.tick(esphome::lora_tracker::LORAListener::kGridSyncRetryMs + 100);
        if (backlog_us == 0) {
            EXPECT_GT(frames_on_air(h), sent) << "idle queue: republish at the base delay";
        } else {
            EXPECT_EQ(frames_on_air(h), sent) << "still queued: no duplicate GridSync";
            h.clock.tick(backlog_us / 1000);
            EXPECT_GT(frames_on_air(h), sent) << "and it republishes after the drain";
        }
    }
}

TEST(AckTimers, ALoginRetryWaitsOutTheTransmitBacklog) {
    using namespace real_helpers;
    for (const int64_t backlog_us : {int64_t{0}, kBacklogUs}) {
        RealHubHarness h{18, kMacRol2};
        h.tracker.tx_drain_us = backlog_us;

        auto reg = serialize_register(kMacRol2);
        h.rol.set_response(reg.data(), reg.size());
        h.clock.tick(esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 100);
        const size_t sent = frames_on_air(h);
        ASSERT_GT(sent, 0u) << "the login challenge must have fired";

        h.clock.tick(esphome::lora_tracker::LORAListener::kLoginRetryBaseMs + 100);
        if (backlog_us == 0) {
            EXPECT_GT(frames_on_air(h), sent) << "idle queue: first retry at the base delay";
        } else {
            EXPECT_EQ(frames_on_air(h), sent) << "the login is still queued: no retry yet";
            h.clock.tick(backlog_us / 1000);
            EXPECT_GT(frames_on_air(h), sent) << "and it retries after the drain";
        }
    }
}

// ---------------------------------------------------------------------------
// Two nodes, one downlink queue: one node's onboarding at a time.
//
// Measured 2026-09-26 after a hub restart with nodes 17 and 18: the second
// login went out 3 s after the first and the two handshakes interleaved for
// 30 s — 16 bursts back to back, every ScheduleConfig timed out while the node
// acked it, and a CoverConfig went out in the clear onto a confirmed session.
// The startup stagger (slot x 3 s) separated only the FIRST login of each node;
// a whole onboarding is ~8 frames and ~15 s of airtime.
// ---------------------------------------------------------------------------
namespace {

constexpr uint64_t kMacRol1 = 0xA4B75FFE8CE0ULL;

struct TwoNodeHub {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    LORATracker tracker;
    LORAClient  rol_1;
    LORAClient  rol_2;
    RealTimeClock time;

    // `answer_1` / `answer_2`: does that node respond to its login with an
    // encrypted ClientAvailable, as the real node does?
    TwoNodeHub(bool answer_1, bool answer_2) {
        esphome::lora_tracker::LORAListener::reset_onboarding_gate_for_test();
        esphome::shim_hooks::set_active_clock(&clock);
        esphome::shim_hooks::reset_nvs();
        esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
        ensure_psa_ready();

        rol_1.set_name("rol_1"); rol_1.set_short_address(17); rol_1.set_address(kMacRol1);
        rol_2.set_name("rol_2"); rol_2.set_short_address(18); rol_2.set_address(kMacRol2);
        for (LORAClient* r : {&rol_1, &rol_2}) {
            r->set_subnet_address(2);
            r->set_sleep_duration(21600);
            r->set_time(&time);
            tracker.register_client(r);
        }
        time.set_now(1787000000, /*valid=*/true);
        if (answer_1) attach_encrypted_login_ack(radio, rol_1, 17, 2);
        if (answer_2) attach_encrypted_login_ack(radio, rol_2, 18, 2);
    }
    ~TwoNodeHub() {
        esphome::lora_tracker::LORAListener::reset_onboarding_gate_for_test();
        esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
        esphome::shim_hooks::set_active_clock(nullptr);
    }

    // Both nodes announce themselves to the hub in the same instant, as they do
    // after a hub restart.
    void bothRegister() {
        auto r1 = real_helpers::serialize_register(kMacRol1, /*needs_config=*/false);
        auto r2 = real_helpers::serialize_register(kMacRol2, /*needs_config=*/false);
        rol_1.set_response(r1.data(), r1.size());
        rol_2.set_response(r2.data(), r2.size());
    }

    int loginsTo(uint32_t addr) const {
        int n = 0;
        for (const auto& f : radio.hub_to_node_frames()) {
            auto m = proto_sim::as_op(f);
            if (m && m->cmd == proto_sim::LoraClientOperationMessage::Cmd::Login &&
                m->header.destAddress == addr) ++n;
        }
        return n;
    }
};

}  // namespace

TEST(OnboardingGateHub, TheSecondNodeDoesNotStartItsLoginWhileTheFirstIsBeingBroughtUp) {
    TwoNodeHub h(/*answer_1=*/true, /*answer_2=*/true);
    h.bothRegister();

    // Just past the REGISTER->login delay: the first node's login is out.
    h.clock.tick(esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 200);
    EXPECT_EQ(h.loginsTo(17), 1) << "the node that registered first goes first";
    EXPECT_EQ(h.loginsTo(18), 0)
        << "node 18's login must WAIT: started now it queues behind node 17's "
           "config, time and schedule pushes and every ack timer in both runs "
           "on frames that have not left the radio";
    EXPECT_TRUE(h.rol_1.onboarding_held_for_test());
    EXPECT_FALSE(h.rol_2.onboarding_held_for_test());

    // It does start once node 17 is settled, and not before.
    bool second_started = false;
    bool first_was_settled_by_then = false;
    for (int i = 0; i < 400 && !second_started; ++i) {
        h.clock.tick(100);
        if (h.loginsTo(18) > 0) {
            second_started = true;
            first_was_settled_by_then = h.rol_1.session_confirmed() &&
                                        !h.rol_1.onboarding_held_for_test();
        }
    }
    ASSERT_TRUE(second_started) << "the second node must not be starved";
    EXPECT_TRUE(first_was_settled_by_then)
        << "node 17 had to have confirmed its session and released the gate";
    EXPECT_TRUE(h.rol_2.onboarding_held_for_test() || h.rol_2.session_confirmed());

    // ...and both end up with a confirmed session.
    h.clock.tick(30000);
    EXPECT_TRUE(h.rol_1.session_confirmed());
    EXPECT_TRUE(h.rol_2.session_confirmed());
    EXPECT_FALSE(h.rol_1.onboarding_held_for_test());
    EXPECT_FALSE(h.rol_2.onboarding_held_for_test());
}

TEST(OnboardingGateHub, ANodeThatNeverAnswersDoesNotHoldTheOtherNodeHostage) {
    // Node 17 is unplugged. It registered (or the hub restored its state), the
    // hub logs in to it, and nothing comes back. Node 18 must not wait for a
    // handshake that is never going to finish.
    TwoNodeHub h(/*answer_1=*/false, /*answer_2=*/true);
    h.bothRegister();

    h.clock.tick(esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 200);
    ASSERT_EQ(h.loginsTo(17), 1);
    ASSERT_EQ(h.loginsTo(18), 0);

    // Not before the node has been given its chance to answer...
    h.clock.tick(onboarding::kSilentAfterMs / 2);
    EXPECT_EQ(h.loginsTo(18), 0) << "silence is judged after a fair wait, not at once";

    // ...but well inside the hold cap.
    h.clock.tick(onboarding::kSilentAfterMs + 4000);
    EXPECT_GE(h.loginsTo(18), 1)
        << "node 17 never answered, so node 18 must have been let through";
    h.clock.tick(30000);
    EXPECT_TRUE(h.rol_2.session_confirmed());
    EXPECT_FALSE(h.rol_1.session_confirmed());
}

TEST(OnboardingGateHub, ALoneNodeIsNotDelayedByTheGate) {
    // The gate must cost a single node nothing: same login, same moment.
    TwoNodeHub h(/*answer_1=*/false, /*answer_2=*/true);
    auto r2 = real_helpers::serialize_register(kMacRol2, /*needs_config=*/false);
    h.rol_2.set_response(r2.data(), r2.size());
    h.clock.tick(esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 200);
    EXPECT_EQ(h.loginsTo(18), 1) << "no other node is onboarding: no wait";
    EXPECT_TRUE(h.rol_2.session_confirmed());
}

namespace {
// login_retry_step_ is what the retry timer runs. A probe adds no state; it
// only lets a test run the step at a moment of its choosing.
struct RetryProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::login_retry_step_;
};
}  // namespace

TEST(OnboardingGateHub, ALoginRetryIsNotSentIntoAnotherNodesOnboarding) {
    // A retry is a login challenge like any other. Node 17 is mid-onboarding and
    // holds the gate; node 18's backoff timer fires. Sending it now puts a login
    // into the very queue the gate protects.
    TwoNodeHub h(/*answer_1=*/true, /*answer_2=*/false);
    auto r1 = real_helpers::serialize_register(kMacRol1, /*needs_config=*/false);
    h.rol_1.set_response(r1.data(), r1.size());
    h.clock.tick(esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 200);
    ASSERT_TRUE(h.rol_1.onboarding_held_for_test()) << "precondition: node 17 holds the gate";

    h.rol_2.registered_ = true;
    const int before = h.loginsTo(18);
    static_cast<RetryProbe&>(h.rol_2).login_retry_step_();
    EXPECT_EQ(h.loginsTo(18), before)
        << "no login to 18 while 17 is being brought up";
    EXPECT_EQ(h.rol_2.login_retry_count(), 0u)
        << "and the retry that did not happen must not be counted against 18's ladder";

    // Once 17 is done the same step goes through.
    h.clock.tick(60000);
    ASSERT_FALSE(h.rol_1.onboarding_held_for_test());
    h.rol_2.login_state_for_test().login_acked = false;
    static_cast<RetryProbe&>(h.rol_2).login_retry_step_();
    EXPECT_GT(h.loginsTo(18), before) << "a free gate lets the retry through";
}

TEST(OnboardingGateHub, ANodeThatHasBeenHeardKeepsTheGateUntilTheCapNotTheSilenceLimit) {
    // Node 17 answered its REGISTER but its login is not being acknowledged (a
    // slow link, not an absent node). It is worth waiting for longer than a node
    // that never spoke — but not for ever.
    TwoNodeHub h(/*answer_1=*/false, /*answer_2=*/true);
    h.bothRegister();
    h.clock.tick(esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 200);
    ASSERT_EQ(h.loginsTo(17), 1);

    // Any frame from node 17 after its login went out. A second REGISTER is one
    // the hub's own handler already treats as proof the node is awake.
    h.clock.tick(2000);
    auto r1 = real_helpers::serialize_register(kMacRol1, /*needs_config=*/false);
    h.rol_1.set_response(r1.data(), r1.size());

    h.clock.tick(onboarding::kSilentAfterMs + 3000);
    EXPECT_EQ(h.loginsTo(18), 0)
        << "node 17 has been heard since its login; past the silence limit it "
           "still holds the gate";
    h.clock.tick(onboarding::kMaxHoldMs);
    EXPECT_GE(h.loginsTo(18), 1) << "but the cap releases it";
}

TEST(OnboardingGateHub, AnUnacknowledgedSchedulePushDoesNotHoldTheGate) {
    // Review 2026-11-08 R3/R6: a deaf node 1 answered its login and then never
    // acked its ScheduleConfig; it held the gate 40-51 s for it while node 2
    // waited. The schedule is acked and retried on its own channel.
    TwoNodeHub h(/*answer_1=*/true, /*answer_2=*/true);
    h.bothRegister();
    h.clock.tick(esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 200);
    h.clock.tick(onboarding::kSettleAfterConfirmMs + 2500);
    ASSERT_TRUE(h.rol_1.session_confirmed());
    ASSERT_NE(h.rol_1.schedulePushFcnt(), 0u) << "precondition: a ScheduleConfig is outstanding";
    EXPECT_FALSE(h.rol_1.onboarding_held_for_test()) << "node 17 is up: login confirmed, no grid to wait for";
    h.clock.tick(3000);
    EXPECT_GE(h.loginsTo(18), 1) << "node 18 goes next";
}

TEST(OnboardingGateHub, ATimedModeNodeHoldsTheGateForItsGridSyncAckButNotForEver) {
    TwoNodeHub h(/*answer_1=*/true, /*answer_2=*/true);
    h.tracker.startGrid();
    h.rol_1.enable_timed_mode(true);
    h.bothRegister();
    h.clock.tick(esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 200);
    h.clock.tick(onboarding::kSettleAfterConfirmMs + 2500);
    ASSERT_TRUE(h.rol_1.session_confirmed());
    ASSERT_TRUE(h.rol_1.gridSyncAwaitingAck()) << "precondition: the grid was published";
    EXPECT_TRUE(h.rol_1.onboarding_held_for_test()) << "waiting for the grid";
    h.clock.tick(onboarding::kGridSyncWaitMaxMs);
    EXPECT_FALSE(h.rol_1.onboarding_held_for_test()) << "not for ever";
}

TEST(OnboardingGateHub, ANodeSilentOnItsLastTurnHoldsTheNextOnlyBrieflyWhileAnotherWaits) {
    // Review 2026-11-08 R3: both deaf; each LOGIN retry of node 17 took the gate
    // for another 15 s, and node 18's sweep bursts were spread over the turns.
    TwoNodeHub h(/*answer_1=*/false, /*answer_2=*/false);
    h.bothRegister();
    std::vector<uint32_t> holds;   // node 17's hold lengths, ms
    uint32_t held_ms = 0;
    for (int i = 0; i < 1200; ++i) {   // 120 s in 100 ms steps
        h.clock.tick(100);
        if (h.rol_1.onboarding_held_for_test()) {
            held_ms += 100;
        } else if (held_ms > 0) {
            holds.push_back(held_ms);
            held_ms = 0;
        }
    }
    ASSERT_GE(holds.size(), 2u) << "node 17 took the gate more than once";
    EXPECT_GE(holds[0], onboarding::kSilentAfterMs) << "its first turn: the full wait";
    for (size_t t = 1; t < holds.size(); ++t)
        EXPECT_LT(holds[t], onboarding::kSilentAfterMs) << "turn " << t << ": one burst, then node 18";
}

TEST(OnboardingGateHub, TheGateIsNotReleasedWhileTheNodesOwnFramesAreStillQueued) {
    // Confirmed, settled by the clock, schedule acked - but the hub's queue still
    // holds this node's pushes. Freeing the gate now lets the next node's login
    // land behind them, which is exactly the pile-up.
    TwoNodeHub h(/*answer_1=*/true, /*answer_2=*/true);
    h.bothRegister();
    h.clock.tick(esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 200);
    h.tracker.tx_drain_us = 20'000'000;   // its pushes are queued from the confirmation on
    h.clock.tick(onboarding::kSettleAfterConfirmMs + 2500);
    ASSERT_TRUE(h.rol_1.session_confirmed());
    h.clock.tick(10000);
    EXPECT_TRUE(h.rol_1.onboarding_held_for_test())
        << "20 s of its own frames are still queued";
    EXPECT_EQ(h.loginsTo(18), 0);

    h.tracker.tx_drain_us = 0;
    h.clock.tick(2 * onboarding::kPollMs + 100);
    EXPECT_FALSE(h.rol_1.onboarding_held_for_test()) << "and it frees once they have gone";
}

// ---------------------------------------------------------------------------
// While the session is being rebuilt, housekeeping pushes wait.
//
// Measured 2026-09-26, node 2 reset with the hub running: the node's beacon made
// the hub queue a TimeSync and a ScheduleConfig, its REGISTER arrived 0.2 s
// later, and the hub's login started before either had been sent. They went
// out anyway - the TimeSync under the old session (the rebooted node could not
// decrypt it) and the ScheduleConfig in the CLEAR, because send_login() had
// already un-confirmed the session (the node refused it: "Rejecting PLAINTEXT
// command (cmd_case=17) ... this node holds a session"). Three wasted bursts,
// and the login itself sat 3 s behind them. confirm_session_ pushes all three
// again once the node has proved the key, so nothing is lost by waiting.
// ---------------------------------------------------------------------------
TEST(SessionRebuild, HousekeepingPushesWaitForTheSessionInsteadOfGoingOutInTheClear) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();

    uint32_t base = 0;
    h.radio.add_sink([&base](const proto_sim::AirFrame& f) {
        if (f.dir != proto_sim::AirFrame::Dir::HubToNode) return;
        auto m = proto_sim::as_op(f);
        if (m && m->cmd == proto_sim::LoraClientOperationMessage::Cmd::Login)
            base = m->login.nonce;
    });
    attach_encrypted_login_ack(h.radio, h.rol, /*node_addr=*/18, /*subnet=*/2);

    // The node has rebooted: its REGISTER starts the hub's login, 4 s from now.
    auto reg = serialize_register(kMacRol2, /*needs_config=*/false);
    h.rol.set_response(reg.data(), reg.size());
    const size_t baseline = h.radio.hub_to_node_frames().size();

    // The pushes a beacon had queued, firing inside that window.
    h.rol.send_schedule_config();
    h.rol.send_timesync();
    h.rol.enable_timed_mode(true);
    EXPECT_EQ(h.radio.hub_to_node_frames().size(), baseline)
        << "nothing may leave between the REGISTER and a confirmed session: the "
           "node just restarted, so an old-session frame cannot be decrypted and "
           "a plaintext one is refused. Each is a burst of airtime spent to be dropped";

    // Bring the session up. The pushes now go, encrypted.
    h.clock.tick(esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 200);
    ASSERT_TRUE(h.rol.session_confirmed());
    ASSERT_NE(base, 0u);
    h.clock.tick(4000);

    int plain_schedule = 0, plain_timesync = 0, enc_schedule = 0, enc_timesync = 0;
    for (const auto& f : h.radio.hub_to_node_frames()) {
        auto plain = proto_sim::as_op(f);
        if (plain && plain->cmd == proto_sim::LoraClientOperationMessage::Cmd::Schedule) ++plain_schedule;
        if (plain && plain->cmd == proto_sim::LoraClientOperationMessage::Cmd::TimeSync) ++plain_timesync;
        auto inner = decrypt_downlink(f, base);
        if (inner && inner->cmd == proto_sim::LoraClientOperationMessage::Cmd::Schedule) ++enc_schedule;
        if (inner && inner->cmd == proto_sim::LoraClientOperationMessage::Cmd::TimeSync) ++enc_timesync;
    }
    EXPECT_EQ(plain_schedule, 0) << "a ScheduleConfig in the clear is refused by a node that holds a session";
    EXPECT_EQ(plain_timesync, 0) << "and so is a TimeSync";
    EXPECT_GE(enc_schedule, 1) << "the schedule must still be delivered, once the session exists";
    EXPECT_GE(enc_timesync, 1) << "and the time";
}

TEST(SessionRebuild, ALoginTheHubStartsItselfHoldsThePushesBackToo) {
    // No REGISTER here: a hub restart makes the hub log in to every node on its
    // own. send_login() un-confirms the session, so a push sent now would be in
    // the clear. The flag has to be raised by the login itself, not only by a
    // REGISTER, or this path is unguarded.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    h.rol.registered_ = true;

    h.rol.send_login();
    const size_t baseline = h.radio.hub_to_node_frames().size();
    ASSERT_GT(baseline, 0u) << "the login itself must have gone out";

    h.rol.send_schedule_config();
    h.rol.send_timesync();
    h.rol.enable_timed_mode(true);
    EXPECT_EQ(h.radio.hub_to_node_frames().size(), baseline)
        << "pushes wait for the node to prove the new key";
}

TEST(SessionRebuild, WithdrawingTheGridIsNotDeferredBecauseItIsTheSafeDirection) {
    // Only a PUBLISH needs the session (it carries the fleet key). Taking a node
    // off the grid is the safe direction, needs no key, and must not be held
    // behind a login that may never complete.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);

    auto reg = serialize_register(kMacRol2, /*needs_config=*/false);
    h.rol.set_response(reg.data(), reg.size());
    const size_t baseline = h.radio.hub_to_node_frames().size();

    h.rol.enable_timed_mode(false);
    EXPECT_GT(h.radio.hub_to_node_frames().size(), baseline)
        << "a withdrawn grid must reach the node even while its session is rebuilt";
}

// —————————————————————————————————————-
// MAC-2's cost can only be attributed via turnaround if the ping the hub
// SENDS is actually encrypted when the operator asks for it. Before this,
// start_mac_ping had no crypto option at all — build_mac_ping_frame_ packed
// raw, unconditionally — so a "MAC-1 + MAC-2" turnaround run would have
// measured MAC-0 no matter what the node's sublayer switches said.
//
// The msgid for an encrypted ping cannot be the dedicated ping counter: the
// AAD/IV are derived from the OUTER header's msgid under this node's base
// nonce, and reusing a value already used for an ordinary command would be a
// GCM nonce reuse. So the reserved-block mechanism is tested directly.
//
// Uses the REAL protobuf-c structs (as seam_test.cpp and the TimeSync check
// above do), not the proto_sim:: hand mirror — that mirror's Cmd enum has no
// MacControl case at all.
// —————————————————————————————————————-
namespace {
struct TxIdProbe : LORAClient {
    uint32_t txId() const { return this->sequencer().txId(); }
};

// Open a hub->node SESSION frame with `base_nonce` (tag first) and decode it
// natively. nullptr if the frame is not sealed or the tag does not verify.
RealDown *decrypt_downlink_real(const std::vector<uint8_t> &bytes, uint32_t base_nonce,
                                uint32_t *out_msgid = nullptr) {
    macwire::WireHdr w;
    auto pt = proto_sim::v1_open_session_frame(base_nonce, kTestNodeNonce,
                                               esphome::lora_tracker::kHubAddress,
                                               bytes.size() > 2 ? bytes[2] : 0, /*downlink=*/true,
                                               bytes, &w);
    if (!pt) return nullptr;
    if (out_msgid != nullptr) *out_msgid = w.fcnt;
    return real_down_body(w, pt->data(), pt->size());
}
}  // namespace

TEST(MacPingCrypto, AnEncryptedPingReachesTheNodeAndCarriesItsOwnSeq) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    h.rol.registered_ = true;
    const uint32_t base = drive_session(h.clock, h.radio, h.rol);
    ASSERT_NE(base, 0u);
    ASSERT_TRUE(h.rol.session_confirmed());

    h.rol.start_mac_ping(/*duration_s=*/5, /*grid_ms=*/1000, /*want_echo=*/true,
                         /*pad_bytes=*/0, /*crypto=*/true);
    h.rol.mac_ping_tick_for_test();

    int plaintext_pings = 0, encrypted_pings = 0;
    uint32_t seq_seen = 0;
    for (const auto &f : h.radio.hub_to_node_frames()) {
        RealDown *plain = real_down_plain(f.bytes);
        if (plain != nullptr) {
            if (plain->cmd_case == hubframes::DL_MACCONTROL)
                ++plaintext_pings;
            delete plain;
        }
        RealDown *inner = decrypt_downlink_real(f.bytes, base);
        if (inner != nullptr) {
            if (inner->cmd_case == hubframes::DL_MACCONTROL &&
                inner->maccontrol != nullptr) {
                ++encrypted_pings;
                seq_seen = inner->maccontrol->seq;
            }
            delete inner;
        }
    }
    EXPECT_EQ(plaintext_pings, 0) << "with crypto requested, the ping must not go out in the clear";
    EXPECT_EQ(encrypted_pings, 1) << "and it must actually be delivered, encrypted";
    EXPECT_EQ(seq_seen, 1u) << "the ping's own seq is unaffected by which msgid space it borrows";
}

TEST(MacPingCrypto, WithoutASessionCryptoFallsBackToPlaintextLikeEveryOtherDownlink) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    ASSERT_FALSE(h.rol.session_confirmed());
    const uint32_t txid_before = static_cast<TxIdProbe &>(h.rol).txId();

    h.rol.start_mac_ping(/*duration_s=*/5, /*grid_ms=*/1000, /*want_echo=*/true,
                         /*pad_bytes=*/0, /*crypto=*/true);
    EXPECT_EQ(static_cast<TxIdProbe &>(h.rol).txId(), txid_before)
        << "no session means nothing will ever be encrypted this run, so no "
           "msgid block may be reserved (and no NVS write made) for it";
    h.rol.mac_ping_tick_for_test();

    int plaintext_pings = 0;
    for (const auto &f : h.radio.hub_to_node_frames()) {
        RealDown *m = real_down_plain(f.bytes);
        if (m != nullptr) {
            if (m->cmd_case == hubframes::DL_MACCONTROL)
                ++plaintext_pings;
            delete m;
        }
    }
    EXPECT_EQ(plaintext_pings, 1)
        << "no base nonce exists without a session, so this cannot be sealed — "
           "plaintext is the safe fallback, not a stall";
}

TEST(MacPingCrypto, TheReservedMsgidRangeNeverCollidesWithAnOrdinaryCommand) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    h.rol.registered_ = true;
    const uint32_t base = drive_session(h.clock, h.radio, h.rol);
    ASSERT_NE(base, 0u);
    const uint32_t txid_before_reserve = static_cast<TxIdProbe &>(h.rol).txId();

    // A short run at a fast grid: few frames, so the reserved block is small
    // and easy to reason about, but still nonzero.
    h.rol.start_mac_ping(/*duration_s=*/2, /*grid_ms=*/500, /*want_echo=*/false,
                         /*pad_bytes=*/0, /*crypto=*/true);
    const uint32_t txid_after_reserve = static_cast<TxIdProbe &>(h.rol).txId();
    EXPECT_GT(txid_after_reserve, txid_before_reserve)
        << "the WHOLE run's msgids must be reserved at start_mac_ping, before the "
           "esp_timer callback ever runs — not incrementally per frame, which "
           "would be an NVS write per frame from that task";

    for (int i = 0; i < 4; ++i)
        h.rol.mac_ping_tick_for_test();

    // An ORDINARY command, through the normal encrypted path, right after.
    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, 0.5f);
    const uint32_t ordinary_msgid = static_cast<TxIdProbe &>(h.rol).txId();
    EXPECT_GT(ordinary_msgid, txid_after_reserve)
        << "an ordinary command sent during (or after) the ping run must land "
           "STRICTLY past the reserved block — inside it would be the exact "
           "nonce reuse the reservation exists to prevent";

    // And every ping actually sent decrypts distinctly under the one base
    // nonce, USING a msgid from the reserved block — not the dedicated ping
    // counter (which would also start small and decrypt "successfully" against
    // itself, since encryption and decryption both read whatever msgid the
    // header actually carries; only comparing it against the reservation
    // catches the wrong counter being used).
    int pings_decrypted = 0;
    for (const auto &f : h.radio.hub_to_node_frames()) {
        uint32_t msgid = 0;
        RealDown *inner = decrypt_downlink_real(f.bytes, base, &msgid);
        if (inner != nullptr) {
            if (inner->cmd_case == hubframes::DL_MACCONTROL) {
                ++pings_decrypted;
                EXPECT_GT(msgid, txid_before_reserve)
                    << "an encrypted ping's msgid must come from the RESERVED block, "
                       "not the dedicated ping counter (which starts at 1 regardless)";
                EXPECT_LE(msgid, txid_after_reserve);
            }
            delete inner;
        }
    }
    EXPECT_EQ(pings_decrypted, 4) << "four distinct pings, all decrypting under the one base nonce";
}

TEST(MacPingCrypto, EndingAnUnfinishedCryptoRunDoesNotLeakItsRangeIntoTheNextOne) {
    // A crypto run stopped early (or one whose estimate overshot) leaves its
    // reserved range PARTLY unused. A later plaintext run must not be able to
    // read as "still encrypting" from that leftover state.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    h.rol.registered_ = true;
    const uint32_t base = drive_session(h.clock, h.radio, h.rol);
    ASSERT_NE(base, 0u);

    h.rol.start_mac_ping(/*duration_s=*/5, /*grid_ms=*/1000, /*want_echo=*/false,
                         /*pad_bytes=*/0, /*crypto=*/true);
    h.rol.mac_ping_tick_for_test();   // one of several reserved frames used
    h.rol.stop_mac_ping();

    // hub_to_node_frames() returns BY VALUE: snapshot it once rather than
    // indexing repeated calls, which would index into a fresh temporary each
    // time and read a dangling reference.
    const size_t before = h.radio.hub_to_node_frames().size();
    h.rol.start_mac_ping(/*duration_s=*/5, /*grid_ms=*/1000, /*want_echo=*/false,
                         /*pad_bytes=*/0, /*crypto=*/false);
    h.rol.mac_ping_tick_for_test();
    const auto frames = h.radio.hub_to_node_frames();

    int plaintext = 0, encrypted = 0;
    for (size_t i = before; i < frames.size(); ++i) {
        const auto &f = frames[i];
        RealDown *m = real_down_plain(f.bytes);
        if (m != nullptr) {
            if (m->cmd_case == hubframes::DL_MACCONTROL) ++plaintext;
            delete m;
        }
        RealDown *inner = decrypt_downlink_real(f.bytes, base);
        if (inner != nullptr) {
            if (inner->cmd_case == hubframes::DL_MACCONTROL) ++encrypted;
            delete inner;
        }
    }
    EXPECT_EQ(plaintext, 1) << "the second run asked for plaintext";
    EXPECT_EQ(encrypted, 0)
        << "the first run's unused reserved msgids must not leak into a run "
           "that never asked to be encrypted";
}

TEST(RealLoraClient, AnAutomaticNodesTimeSyncIsThrottledToOnceAWeek) {
    // power-rf-review-2026-09-27.md finding 1, narrowed to Mode C only per user
    // decision: Mode B and plain interactive nodes keep today's unthrottled
    // per-wake TimeSync unchanged; only an automatic-mode node's resync moves
    // to once a week.
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    ensure_psa_ready();
    proto_sim_timer_set_now_us(1'000'000);

    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_sleep_duration(21600);
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(1787000000, /*valid=*/true);
    rol.set_time(&time);
    tracker.register_client(&rol);
    rol.set_auto_mode_default(true);

    const uint32_t base = drive_session(clock, radio, rol);
    ASSERT_NE(base, 0u);
    clock.tick(1000);   // past the 750 ms deferred push

    auto count_timesync = [&]() {
        int n = 0;
        for (const auto& f : radio.hub_to_node_frames()) {
            auto inner = decrypt_downlink(f, base);
            if (inner && inner->cmd == proto_sim::LoraClientOperationMessage::Cmd::TimeSync) ++n;
        }
        return n;
    };
    ASSERT_EQ(count_timesync(), 1) << "the first TimeSync for a node must always go through";
    ASSERT_GT(rol.last_timesync_sent_us_for_test(), 0);

    // A second wake, well short of a week: no new TimeSync.
    proto_sim_timer_advance_us(3600LL * 1'000'000);   // 1 hour
    rol.send_timesync();
    EXPECT_EQ(count_timesync(), 1) << "an automatic node's resync is not due for a week";

    // Past a week: due again.
    proto_sim_timer_advance_us(timesyncpolicy::kAutoModeIntervalUs);
    rol.send_timesync();
    EXPECT_EQ(count_timesync(), 2) << "a week later the resync is due";
}

TEST(RealLoraClient, ModeBAndPlainInteractiveTimeSyncIsUnthrottled) {
    // The user's explicit instruction: leave Mode B (and everything that is
    // not automatic mode) exactly as it was.
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    ensure_psa_ready();
    proto_sim_timer_set_now_us(1'000'000);

    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_sleep_duration(21600);
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(1787000000, /*valid=*/true);
    rol.set_time(&time);
    tracker.register_client(&rol);
    ASSERT_FALSE(rol.get_auto_mode());   // precondition: not automatic

    const uint32_t base = drive_session(clock, radio, rol);
    ASSERT_NE(base, 0u);
    clock.tick(1000);   // past the 750 ms deferred push

    auto count_timesync = [&]() {
        int n = 0;
        for (const auto& f : radio.hub_to_node_frames()) {
            auto inner = decrypt_downlink(f, base);
            if (inner && inner->cmd == proto_sim::LoraClientOperationMessage::Cmd::TimeSync) ++n;
        }
        return n;
    };
    ASSERT_EQ(count_timesync(), 1);

    proto_sim_timer_advance_us(1000);   // a fraction of a second later
    rol.send_timesync();
    EXPECT_EQ(count_timesync(), 2)
        << "unchanged behaviour: no throttling outside automatic mode, however soon it repeats";
}

// ---------------------------------------------------------------------------
// A hub reboot must not force a REGISTER round trip for a node whose config
// has not changed (power-rf-review-2026-09-27.md finding 2, user decision:
// "if a register can be avoided let's avoid").
//
// config_synced_ used to be plain in-RAM state, reset to false by every hub
// process restart regardless of whether anything about the node's config had
// actually changed -- so send_login()'s request_register = !config_synced_
// fired on every node, every hub boot. It is now cross-checked against a hash
// of what ClientConfig actually carries, persisted alongside the rest of this
// node's NVS-restored state (LORAClientRestoreState, bumped to v3).
//
// Two SEPARATE LORAListener objects, deliberately NOT going through
// RealHubHarness (its constructor calls reset_nvs()) -- the whole point here
// is that NVS is NOT reset between them, exactly as it is not reset by an
// esphome process restart on real hardware.
// ---------------------------------------------------------------------------

TEST(ConfigHashPersistence, AnUnchangedConfigSkipsRegisterAcrossAHubReboot) {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();   // the one reset: node 2's FIRST ever boot
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);

    // Session 1 ("before the reboot"): the node registers, the hub confirms a
    // session and pushes config, which is what really sets config_synced_ and
    // saves the hash in production. Reproduced directly here, since driving
    // the full REGISTER/LOGIN exchange twice is not what this test is about.
    {
        LORATracker tracker1;
        LORAClient  rol1;
        rol1.set_name("rol");
        rol1.set_short_address(18);
        rol1.set_subnet_address(2);
        rol1.set_sleep_duration(21600);
        rol1.set_battery_update_interval(3600);
        rol1.set_address(kMacRol2);
        tracker1.register_client(&rol1);
        rol1.setup();
        ASSERT_FALSE(rol1.config_synced_) << "precondition: nothing persisted yet";

        rol1.registered_    = true;
        rol1.config_synced_ = true;   // what a real confirmed config push sets
        rol1.config_hash_acked_ = true;
        rol1.save_state_for_test();
    }

    // Session 2 ("after the reboot"): a fresh object, same NVS backing, same
    // config. It must NOT have to wait for REGISTER to know it is in sync.
    {
        LORATracker tracker2;
        LORAClient  rol2;
        rol2.set_name("rol");
        rol2.set_short_address(18);
        rol2.set_subnet_address(2);
        rol2.set_sleep_duration(21600);
        rol2.set_battery_update_interval(3600);
        rol2.set_address(kMacRol2);
        tracker2.register_client(&rol2);
        rol2.setup();

        EXPECT_TRUE(rol2.config_synced_)
            << "an unchanged config must be recognised from the persisted hash alone";
    }

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

// Review HB5 (2026-10-25): after a hub reboot a node restored as registered
// holds its NVS session, but the hub has no keys until its first LOGIN, which
// is delayed (5 s + stagger + onboarding gate, or the node's modelled wake).
// relogin_pending_ defaulted to false, so a cover op in that window was packed
// PLAINTEXT, refused by the node, and ended in FailRelogin after ~15 s.
// Review rollout-3 D2: the sleep record survives a hub restart, so its wake
// must be predicted with the sleep duration the node was actually given, not
// the hub's current YAML (bench 600 s, then a production build at 21600 s
// stretched the login retry by 4.9 h).
namespace {
struct SleepRecProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::stamp_sleep_epoch_;
};
}  // namespace

TEST(ConfigHashPersistence, AWakeIsPredictedWithTheSleepDurationTheNodeWasGiven) {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    RealTimeClock t;
    constexpr uint32_t kSleptAt = 1'789'000'000u;
    {
        LORATracker tracker1;
        SleepRecProbe rol1;
        rol1.set_name("rol"); rol1.set_short_address(18); rol1.set_subnet_address(2);
        rol1.set_sleep_duration(600);   // the bench build
        rol1.set_address(kMacRol2);
        t.set_now(kSleptAt, true);
        rol1.set_time(&t);
        tracker1.register_client(&rol1);
        rol1.setup();
        rol1.registered_ = true;
        rol1.stamp_sleep_epoch_();      // the node acknowledged a SLEEP (600 s)
        rol1.save_state_for_test();
    }
    {
        LORATracker tracker2;
        LORAClient  rol2;
        rol2.set_name("rol"); rol2.set_short_address(18); rol2.set_subnet_address(2);
        rol2.set_sleep_duration(21600); // the production build after the restart
        rol2.set_address(kMacRol2);
        t.set_now(kSleptAt + 700, true);
        rol2.set_time(&t);
        tracker2.register_client(&rol2);
        rol2.setup();
        ASSERT_EQ(rol2.last_sleep_epoch_, kSleptAt) << "precondition: the record survived";
        EXPECT_EQ(rol2.ms_until_node_awake_for_test(), 0u)
            << "the node was told 600 s: 700 s later it is awake, not 5.8 h away";
    }
    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

TEST(ConfigHashPersistence, HearingTheNodeAfterItsSleepConsumesTheRecord) {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    RealTimeClock t;
    constexpr uint32_t kSleptAt = 1'789'000'000u;
    {
        LORATracker tracker1;
        SleepRecProbe rol1;
        rol1.set_name("rol"); rol1.set_short_address(18); rol1.set_subnet_address(2);
        rol1.set_sleep_duration(21600);
        rol1.set_address(kMacRol2);
        t.set_now(kSleptAt, true);
        rol1.set_time(&t);
        tracker1.register_client(&rol1);
        rol1.setup();
        rol1.registered_ = true;
        rol1.stamp_sleep_epoch_();
        rol1.save_state_for_test();

        t.set_now(kSleptAt + 100, true);   // the node is back (a REGISTER: heard)
        auto reg = real_helpers::serialize_register(kMacRol2, /*needs_config=*/false);
        rol1.set_response(reg.data(), reg.size());
        EXPECT_EQ(rol1.last_sleep_epoch_, 0u) << "the sleep is over: the record is spent";
    }
    {
        LORATracker tracker2;
        LORAClient  rol2;
        rol2.set_name("rol"); rol2.set_short_address(18); rol2.set_subnet_address(2);
        rol2.set_sleep_duration(21600);
        rol2.set_address(kMacRol2);
        t.set_now(kSleptAt + 200, true);
        rol2.set_time(&t);
        tracker2.register_client(&rol2);
        rol2.setup();
        EXPECT_EQ(rol2.last_sleep_epoch_, 0u) << "and a hub restart does not bring it back";
        EXPECT_EQ(rol2.ms_until_node_awake_for_test(), 0u);
    }
    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

// Review rollout-3 D1: the persisted config hash is the one the node
// ACKNOWLEDGED. Saving the current hash on every NVS write (any FCNT persist)
// made one lost ClientConfig a permanent desync: the next hub boot read
// "Config unchanged" and never pushed again.
TEST(ConfigHashPersistence, AnUnacknowledgedConfigChangeIsStillPushedAfterAReboot) {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    auto boot = [](LORATracker &tr, LORAClient &r, uint64_t sleep_s) {
        r.set_name("rol"); r.set_short_address(18); r.set_subnet_address(2);
        r.set_sleep_duration(sleep_s);
        r.set_battery_update_interval(3600);
        r.set_address(kMacRol2);
        tr.register_client(&r);
        r.setup();
    };
    {
        LORATracker tracker1; LORAClient rol1;
        boot(tracker1, rol1, 600);
        rol1.registered_ = true;
        rol1.config_synced_ = true;     // config 600 acknowledged
        rol1.config_hash_acked_ = true;
        rol1.save_state_for_test();
    }
    {
        LORATracker tracker2; LORAClient rol2;
        boot(tracker2, rol2, 21600);    // a new YAML: not yet delivered
        ASSERT_FALSE(rol2.config_synced_) << "precondition: the change is seen";
        rol2.save_state_for_test();     // an FCNT persist before the push lands
    }
    {
        LORATracker tracker3; LORAClient rol3;
        boot(tracker3, rol3, 21600);
        EXPECT_FALSE(rol3.config_synced_)
            << "the node never acknowledged 21600: it must still be pushed";
    }
    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

TEST(ConfigHashPersistence, ACommandAfterAHubRebootWaitsForTheSessionInsteadOfGoingPlaintext) {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    {
        LORATracker tracker1;
        LORAClient  rol1;
        rol1.set_name("rol");
        rol1.set_short_address(18);
        rol1.set_subnet_address(2);
        rol1.set_address(kMacRol2);
        tracker1.register_client(&rol1);
        rol1.setup();
        rol1.registered_ = true;
        rol1.save_state_for_test();
    }
    {
        LORATracker tracker2;
        LORAClient  rol2;
        rol2.set_name("rol");
        rol2.set_short_address(18);
        rol2.set_subnet_address(2);
        rol2.set_address(kMacRol2);
        tracker2.register_client(&rol2);
        rol2.setup();
        ASSERT_TRUE(rol2.registered_) << "precondition: restored as registered";
        ASSERT_FALSE(rol2.session_confirmed()) << "precondition: no keys after the reboot";

        const size_t before = tracker2.sent_raw.size();
        rol2.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_OPEN, 0.0f);
        size_t plaintext_ops = 0;
        for (size_t i = before; i < tracker2.sent_raw.size(); ++i) {
            macwire::WireHdr w;
            size_t off = 0, blen = 0;
            if (macwire::decode(tracker2.sent_raw[i].data(), tracker2.sent_raw[i].size(), &w, &off,
                                &blen) &&
                w.auth() == macwire::Auth::None && w.port == macwire::kPortApp)
                ++plaintext_ops;
        }
        EXPECT_EQ(plaintext_ops, 0u)
            << "a command for a node that still holds its session went out plaintext";
        EXPECT_TRUE(static_cast<TrackedOpProbe &>(static_cast<LORAClient &>(rol2)).ctl_cmd().deferred_until_login)
            << "it waits for the session instead";
    }
    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

TEST(ConfigHashPersistence, AConfigEditIsStillDetectedAndStillPushed) {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);

    {
        LORATracker tracker1;
        LORAClient  rol1;
        rol1.set_name("rol");
        rol1.set_short_address(18);
        rol1.set_subnet_address(2);
        rol1.set_sleep_duration(21600);
        rol1.set_address(kMacRol2);
        tracker1.register_client(&rol1);
        rol1.setup();
        rol1.registered_    = true;
        rol1.config_synced_ = true;
        rol1.save_state_for_test();
    }

    // Same node, but the YAML now asks for a different sleep duration -- a
    // real config edit between the two boots.
    {
        LORATracker tracker2;
        LORAClient  rol2;
        rol2.set_name("rol");
        rol2.set_short_address(18);
        rol2.set_subnet_address(2);
        rol2.set_sleep_duration(43200);   // changed
        rol2.set_address(kMacRol2);
        tracker2.register_client(&rol2);
        rol2.setup();

        EXPECT_FALSE(rol2.config_synced_)
            << "a real config change must still force the REGISTER round trip";
    }

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

TEST(ConfigHashPersistence, AChangedAddressIsAlsoDetected) {
    // sleep_duration_ above; every other ClientConfig field gets the same
    // one-field-changed check so none of them is silently left out of the hash.
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);

    {
        LORATracker tracker1;
        LORAClient  rol1;
        rol1.set_name("rol");
        rol1.set_short_address(18);
        rol1.set_subnet_address(2);
        rol1.set_sleep_duration(21600);
        rol1.set_address(kMacRol2);
        tracker1.register_client(&rol1);
        rol1.setup();
        rol1.registered_    = true;
        rol1.config_synced_ = true;
        rol1.save_state_for_test();
    }
    {
        LORATracker tracker2;
        LORAClient  rol2;
        rol2.set_name("rol");
        rol2.set_short_address(19);   // changed
        rol2.set_subnet_address(2);
        rol2.set_sleep_duration(21600);
        rol2.set_address(kMacRol2);
        tracker2.register_client(&rol2);
        rol2.setup();

        EXPECT_FALSE(rol2.config_synced_) << "an address change must also be detected";
    }

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

TEST(ConfigHashPersistence, ANodeWithNothingPersistedIsUnaffected) {
    // The ordinary first-boot-ever path: restore_state_() fails outright, and
    // config_synced_ must stay exactly what it always defaulted to.
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);

    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_sleep_duration(21600);
    rol.set_address(kMacRol2);
    tracker.register_client(&rol);
    rol.setup();

    EXPECT_FALSE(rol.config_synced_);

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

// ===========================================================================
// 2026-10-06 hub cleanup: K_root pin + the msgid / CTR-space guard
// (framecrypto::kFcntCtrLimit), mirror of the node's guard.
// ===========================================================================

namespace {

std::string hex16(const uint8_t *b) {
    static const char *d = "0123456789abcdef";
    std::string s;
    for (int i = 0; i < 16; ++i) { s += d[b[i] >> 4]; s += d[b[i] & 15]; }
    return s;
}

size_t count_logins_since(proto_sim::SimRadio &radio, size_t from) {
    size_t n = 0;
    for (size_t i = from; i < radio.transcript().size(); ++i) {
        const auto &f = radio.transcript()[i];
        if (f.dir != proto_sim::AirFrame::Dir::HubToNode) continue;
        auto m = proto_sim::as_op(f);
        if (m && m->cmd == proto_sim::LoraClientOperationMessage::Cmd::Login) ++n;
    }
    return n;
}

// An encrypted uplink carrying `msgid`, sealed under `base` like the real node.
// `corrupt_tag` flips one tag bit so it fails the CMAC.
std::vector<uint8_t> hand_sealed_uplink(uint32_t base, uint32_t msgid, bool corrupt_tag) {
    proto_sim::LoraClientResponseMessage inner;
    inner.header.destAddress   = esphome::lora_tracker::kHubAddress;
    inner.header.destSubnet    = 2;
    inner.header.senderAddress = 18;
    inner.header.msgId         = msgid;
    inner.proto                = proto_sim::LoraClientResponseMessage::Proto::Avail;
    inner.avail.available      = true;
    auto enc = seal_uplink_like_node(base, inner);
    proto_sim::LoraClientResponseMessage outer;
    outer.header               = inner.header;
    outer.proto                = proto_sim::LoraClientResponseMessage::Proto::Encrypted;
    outer.encrypted = enc.payload();
    if (corrupt_tag) outer.encrypted.tag[0] ^= 0x01;
    return proto_sim::serialize_resp(outer);
}

struct MsgidGuardFixture {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    LORATracker tracker;
    LORAClient  rol;
    RealTimeClock time;
    uint32_t base{0};
    MsgidGuardFixture() {
        esphome::shim_hooks::set_active_clock(&clock);
        esphome::shim_hooks::reset_nvs();
        esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
        ensure_psa_ready();
        rol.set_name("rol");
        rol.set_short_address(18);
        rol.set_subnet_address(2);
        rol.set_sleep_duration(21600);
        rol.set_address(kMacRol2);
        time.set_now(1787000000, /*valid=*/true);
        rol.set_time(&time);
        tracker.register_client(&rol);
        base = drive_session(clock, radio, rol);
    }
    ~MsgidGuardFixture() {
        esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
        esphome::shim_hooks::set_active_clock(nullptr);
    }
};

}  // namespace

TEST(HubRootKey, IsSha256OfTheFleetKeyPhraseTruncatedTo16Bytes) {
    ensure_psa_ready();
    // The real_lora_client target is compiled with LORA_FLEET_KEY=
    // "ProtoSimTestKeyNotReal": SHA-256 of that phrase, first 16 bytes.
    uint8_t got[16] = {0};
    ASSERT_TRUE(LORAClient::deriveRootKeyForTest(got));
    EXPECT_EQ(hex16(got), "abfdd27c60308b655495436cef9f7c5f");

    // And the production dev literal's derivation, pinned independently of the
    // hub code: K_root = SHA-256("LoRaHome")[0:16]. (Computed with sha256sum.)
    const char *phrase = "LoRaHome";
    uint8_t hash[32];
    size_t  hash_len = 0;
    ASSERT_EQ(psa_hash_compute(PSA_ALG_SHA_256, reinterpret_cast<const uint8_t *>(phrase),
                               strlen(phrase), hash, sizeof(hash), &hash_len), PSA_SUCCESS);
    EXPECT_EQ(hex16(hash), "16efc5cc9770cb2cb8e84a8c9feff412");
}

TEST(MsgidGuard, TheTxCounterNeverHandsOutAMsgidBeyondTheCtrSpace) {
    MsgidGuardFixture f;
    ASSERT_NE(f.base, 0u);
    ASSERT_TRUE(f.rol.session_confirmed());

    f.rol.setCountersForTest(0x7FFFFFFDu, f.rol.sequencer().rxId());
    EXPECT_EQ(f.rol.incrTxFcnt(), 0x7FFFFFFEu);
    EXPECT_EQ(f.rol.incrTxFcnt(), 0x7FFFFFFFu) << "2^31-1 is the last usable id";
    EXPECT_FALSE(f.rol.fcntReloginPendingForTest());

    const size_t before = f.radio.transcript().size();
    const uint32_t got = f.rol.incrTxFcnt();
    EXPECT_EQ(got, framecrypto::kFcntCtrLimit) << "the out-of-space marker";
    EXPECT_FALSE(framecrypto::fcntFitsCtr(got));
    EXPECT_EQ(f.rol.sequencer().txId(), 0x7FFFFFFFu) << "the counter must not wrap or advance";
    EXPECT_TRUE(f.rol.fcntReloginPendingForTest());

    // A second refusal asks for nothing more, and the id is still refused.
    EXPECT_EQ(f.rol.incrTxFcnt(), framecrypto::kFcntCtrLimit);
    EXPECT_EQ(f.rol.fcntReloginRequestsForTest(), 1u) << "a repeat refusal must not ask again";

    // The relogin goes out on the next tick: one LOGIN, counters restarted,
    // flag cleared (the exhaustion is over).
    EXPECT_EQ(count_logins_since(f.radio, before), 0u) << "deferred, not inline";
    f.clock.tick(200);
    EXPECT_EQ(count_logins_since(f.radio, before), 1u);
    EXPECT_FALSE(f.rol.fcntReloginPendingForTest());
    EXPECT_LT(f.rol.sequencer().txId(), 0x100u) << "msgids start over";
}

// The seal-point / retag-point refusals of the v0 sealer (packOperationForTest,
// retagLikeLastFrameForTest) are ported to MacWireV1Seal.* in mac_wire_v1_test
// (S8 / W5). What stays here: a v1 copy of a sealed frame, built by hand, and
// the frame's own copy sealer looked up from what the listener last handed the
// tracker -- exactly what MAC-0 does per copy.
namespace {
struct RetagCase {
    hubframes::Hdr hdr{};
    uint8_t ct[5] = {9, 8, 7, 6, 5};
    size_t  ct_len = sizeof(ct);
    uint8_t tag[8] = {0};
    RetagCase() {
        hdr.destaddress = 18; hdr.destsubnet = 2;
        hdr.senderaddress = esphome::lora_tracker::kHubAddress;
        hdr.fcnt = 999; hdr.burstindex = 3; hdr.burstcount = 17;
        hdr.onmark = true; hdr.firestamped = true;
        hdr.fireround = 0x1234; hdr.fireoffsetus = 4567;
    }
    // The copy's bytes up to (not including) the tag.
    std::vector<uint8_t> bytes() const {
        macwire::WireHdr w;
        uint8_t flags = 0;
        if (hdr.onmark) flags |= macwire::kFlagOnMark;
        if (hdr.firestamped) {
            flags |= macwire::kFlagStamped;
            w.fire_round = hdr.fireround;
            w.fire_offset_us = hdr.fireoffsetus;
        }
        w.flags = macwire::withAuth(flags, macwire::Auth::Session);
        w.dst = (uint8_t) hdr.destaddress; w.src = (uint8_t) hdr.senderaddress;
        w.subnet = (uint8_t) hdr.destsubnet; w.fcnt = hdr.fcnt; w.port = macwire::kPortApp;
        w.burst_idx = (uint8_t) hdr.burstindex; w.burst_cnt = (uint8_t) hdr.burstcount;
        std::vector<uint8_t> f(macwire::headerLen(w) + ct_len + macwire::kTagBytes);
        macwire::encodeHeader(w, f.data(), f.size());
        std::copy(ct, ct + ct_len, f.begin() + macwire::headerLen(w));
        f.resize(f.size() - macwire::kTagBytes);
        return f;
    }
    mac::MacHdr mac() const {
        mac::MacHdr m;
        m.dst = (uint8_t) hdr.destaddress;
        m.fcnt = hdr.fcnt;
        m.burst_idx = (uint8_t) hdr.burstindex;
        m.burst_cnt = (uint8_t) hdr.burstcount;
        return m;
    }
    // The independent oracle: CMAC-8 under K_mac over "BW1" || dir || id || bytes.
    void oracle(uint32_t session_id, uint8_t out[8]) const {
        uint8_t k_enc[16], k_mac[16];
        proto_sim::v1_session_keys(session_id, kTestNodeNonce, esphome::lora_tracker::kHubAddress,
                                   (uint8_t) hdr.destaddress, k_enc, k_mac);
        const auto b = bytes();
        proto_sim::v1_tag(k_mac, /*downlink=*/true, session_id, b.data(), b.size(), out);
    }
};

// The binding of the last sealed frame the listener for `peer` handed MAC-0.
uint64_t lastBinding(const LORATracker &t, uint8_t peer) {
    for (auto it = t.sent_policy.rbegin(); it != t.sent_policy.rend(); ++it) {
        const mac2::FrameSeal b = mac2::FrameSeal::fromBinding(it->seal_binding);
        if (b.sealed && b.peer == peer) return it->seal_binding;
    }
    return 0;
}

// MAC-0's per-copy call for a copy of that frame: the frame's own sealer.
bool retagLikeLast(const LORATracker &t, uint8_t peer, RetagCase &c) {
    uint64_t binding = lastBinding(t, peer);
    const auto b = c.bytes();
    return mac2::LinkSecurity::copySealerV1(&binding, c.mac(), b.data(), b.size(), c.tag);
}
}  // namespace

TEST(MsgidGuard, AnAuthenticUplinkBeyondTheCtrSpaceIsRefusedAndStartsAFreshSession) {
    MsgidGuardFixture f;
    ASSERT_TRUE(f.rol.login_acked());
    f.rol.setCountersForTest(f.rol.sequencer().txId(), 0x7FFFFFF0u);

    // CONTROL: an ordinary authentic uplink is accepted and asks for nothing.
    auto ok = hand_sealed_uplink(f.base, 0x7FFFFFF1u, false);
    f.rol.set_response(ok.data(), ok.size());
    ASSERT_EQ(f.rol.sequencer().rxId(), 0x7FFFFFF1u) << "precondition: the control frame was accepted";
    ASSERT_FALSE(f.rol.fcntReloginPendingForTest());

    // A FORGED frame (one tag bit flipped) with a huge msgid is dropped on the
    // tag, before the msgid guard can act on a value an attacker chose.
    auto forged = hand_sealed_uplink(f.base, 0x80000003u, true);
    f.rol.set_response(forged.data(), forged.size());
    EXPECT_FALSE(f.rol.fcntReloginPendingForTest()) << "an unauthenticated frame must not trigger a relogin";
    EXPECT_EQ(f.rol.sequencer().rxId(), 0x7FFFFFF1u);

    // The authentic one: refused, replay counter untouched, fresh session asked for.
    const size_t before = f.radio.transcript().size();
    auto bad = hand_sealed_uplink(f.base, 0x80000003u, false);
    f.rol.set_response(bad.data(), bad.size());
    EXPECT_EQ(f.rol.sequencer().rxId(), 0x7FFFFFF1u) << "must not advance the replay counter";
    EXPECT_TRUE(f.rol.fcntReloginPendingForTest());

    // A second one before the login goes out does not queue a second login.
    auto bad2 = hand_sealed_uplink(f.base, 0x80000004u, false);
    f.rol.set_response(bad2.data(), bad2.size());

    EXPECT_EQ(f.rol.fcntReloginRequestsForTest(), 1u) << "once per exhaustion, not once per refused frame";
    f.clock.tick(200);
    EXPECT_EQ(count_logins_since(f.radio, before), 1u) << "once per exhaustion";
    EXPECT_FALSE(f.rol.fcntReloginPendingForTest());
}

// ===========================================================================
// OPTIMISTIC SINGLE SHOT, END TO END (2026-10-06)
//
// The switch (loradevices.yml, default OFF) lets the hub spend ONE copy on a
// node whose only refusal is an aged-out confirmation. These tests pin the
// half that makes a wrong guess cheap: the FIRST ack wait is short, measured
// from the placed mark; the burst fallback still happens; and the miss is not
// charged against the retry budget that ends in a session teardown.
// ===========================================================================

namespace {

// The listener's tracked-op bookkeeping is protected; same probe pattern as
// AckProbe above, adding no state.
struct OptProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::ctl;
    using esphome::lora_tracker::LORAListener::ctl_cmd_;
    using esphome::lora_tracker::LORAListener::last_timesync_sent_us_;
};
OptProbe &P(real_helpers::RealHubHarness &h) { return static_cast<OptProbe &>(h.rol); }

// Grid confirmed, a good phase report, then 24 h of silence: the ONLY thing
// refusing single shot is ConfirmationStale — asserted, not assumed.
void staleButOtherwiseGood(real_helpers::RealHubHarness &h) {
    confirmedGrid(h);
    h.rol.node_fw_version_ = 10104;
    h.rol.notePhaseReportForTest(/*rtc_slow_src=*/2, /*err_us=*/500,
                                 /*spread_us=*/800, /*samples=*/8,
                                 /*outside_guard=*/0, /*node_timed_rx=*/true);
    proto_sim_timer_advance_us((int64_t) 24 * 60 * 60 * 1'000'000LL);
    ASSERT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::ConfirmationStale)
        << "precondition: staleness, and nothing else, is what refuses";
}

void sendOpen(real_helpers::RealHubHarness &h) {
    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION,
                               COV_OPERATION__CMD_OPEN, 0.0f);
}

// Microseconds from now to the mark the last command was placed on.
int64_t usToPlacedMark(real_helpers::RealHubHarness &h) {
    return P(h).link_timing().last_placed_t0_us() - esp_timer_get_time();
}

uint32_t nowMs() { return (uint32_t) (esp_timer_get_time() / 1000); }

// The first-ack wait the listener will arm for the command just sent, as the
// pure policy computes it from this node's own history (tx drain is 0 in the
// shim unless a test sets it).
uint32_t expectedWaitMs(real_helpers::RealHubHarness &h) {
    return singleshotwait::firstAckWaitMs(usToPlacedMark(h), 0,
                                          h.rol.ack_latency_for_test().tailMs(nowMs()));
}

// Give THIS node `n` clean mark->ack samples of `delay_ms`.
void seedLatency(real_helpers::RealHubHarness &h, uint32_t delay_ms, unsigned n = 3) {
    for (unsigned i = 0; i < n; ++i)
        h.rol.ack_latency_for_test().note(nowMs(), delay_ms);
}

// Ms from now until a fallback burst leaves (10 ms steps, bounded).
int msUntilBurst(real_helpers::RealHubHarness &h, int limit_ms = 12000) {
    const size_t sends = h.tracker.sent_copies.size();
    for (int t = 0; t < limit_ms; t += 10) {
        h.clock.tick(10);
        if (h.tracker.sent_copies.size() != sends) return t + 10;
    }
    return -1;
}

}  // namespace

TEST(OptimisticShot, OnAndStaleSendsOneCopyAndRemembersTheGuessWasOptimistic) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    staleButOtherwiseGood(h);
    h.rol.enable_optimistic_single_shot(true);
    ASSERT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::None);

    sendOpen(h);
    ASSERT_TRUE(h.rol.awaitingAck());
    EXPECT_EQ(h.tracker.last_copies, 1) << "one placed copy, not a 17-copy burst";
    EXPECT_TRUE(h.rol.op_sent_optimistic_for_test())
        << "the bypass was what made it a single shot";
    EXPECT_LE(P(h).ctl().frame.bytes.size(), singleshotwait::kLargestTrackedOpBytes)
        << "the tail budget assumes a tracked op this small";
    EXPECT_EQ((uint32_t) LORAClient::kUplinkOffsetUs, singleshotwait::kNodeReplyOffsetUs)
        << "SingleShotAckWait.h restates the node's reply offset";
}

TEST(OptimisticShot, SwitchOffBurstsAsBeforeAndWaitsTheFullInterval) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    staleButOtherwiseGood(h);
    ASSERT_FALSE(h.rol.optimistic_single_shot());

    sendOpen(h);
    EXPECT_NE(h.tracker.last_copies, 1) << "switch off: the burst it always was";
    EXPECT_FALSE(h.rol.op_sent_optimistic_for_test());

    const size_t sends = h.tracker.sent_copies.size();
    h.clock.tick(2000);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends) << "no early retransmit";
    EXPECT_EQ(h.rol.opRetryCount(), 0u);
    h.clock.tick(1000 + 50);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends + 1) << "the normal 3 s retry";
    EXPECT_EQ(h.rol.opRetryCount(), 1u);
}

TEST(OptimisticShot, AMissedFirstShotBurstsAfterTheShortWaitNotAfterThreeSeconds) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    staleButOtherwiseGood(h);
    h.rol.enable_optimistic_single_shot(true);
    sendOpen(h);
    ASSERT_EQ(h.tracker.last_copies, 1);

    const uint32_t wait_ms = expectedWaitMs(h);
    ASSERT_GE(wait_ms, singleshotwait::kFloorTailMs);

    const size_t sends = h.tracker.sent_copies.size();
    h.clock.tick(wait_ms - 30);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends) << "not before the wait has run out";
    EXPECT_FALSE(h.rol.hubBelief().single_shot_unacked);

    h.clock.tick(60);
    ASSERT_EQ(h.tracker.sent_copies.size(), sends + 1) << "the burst fallback went out";
    EXPECT_NE(h.tracker.last_copies, 1) << "and it is a BURST";
    EXPECT_TRUE(h.rol.hubBelief().single_shot_unacked) << "Rule 4 fired";
    EXPECT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::SingleShotUnacked);
    EXPECT_TRUE(h.rol.op_short_wait_spent_for_test());
    EXPECT_TRUE(h.rol.awaitingAck()) << "still waiting for the node";

    // The ack for the ORIGINAL msgid (the retry is the same command) lands.
    deliverAck(h.rol, P(h).ctl().first_fcnt);
    EXPECT_FALSE(h.rol.awaitingAck());
    EXPECT_FALSE(h.rol.commandFailed());
}

TEST(OptimisticShot, TheWaitIsMeasuredFromThePlacedMarkNotFromPlacement) {
    // A placed frame can be a whole round from the air. A flat 500 ms would
    // expire before the frame was ever sent and burst on top of it.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    staleButOtherwiseGood(h);
    h.rol.enable_optimistic_single_shot(true);

    // Put "now" about 1.2 s before one of this node's marks.
    const int64_t mark = h.tracker.nextT0ForSlotUs(h.rol.grid_slot(),
                                                   esp_timer_get_time() + 2'000'000);
    proto_sim_timer_set_now_us(mark - 1'200'000);

    seedLatency(h, 1700);   // tail 2125 ms
    sendOpen(h);
    ASSERT_EQ(h.tracker.last_copies, 1);
    const int64_t to_mark_us = usToPlacedMark(h);
    ASSERT_GT(to_mark_us, 900'000) << "precondition: the mark is genuinely far off";

    const size_t sends = h.tracker.sent_copies.size();
    h.clock.tick(h.rol.op_first_tail_ms_for_test() + 200);   // where a mark-less tail would have fired
    EXPECT_EQ(h.tracker.sent_copies.size(), sends)
        << "the frame is still waiting for its mark; bursting now would collide with it";
    EXPECT_FALSE(h.rol.hubBelief().single_shot_unacked);

    h.clock.tick(singleshotwait::firstAckWaitMs(to_mark_us, 0, 2125) - h.rol.op_first_tail_ms_for_test() - 200 + 50);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends + 1) << "after the mark plus the tail";
}

TEST(OptimisticShot, ACancelledWaitDoesNothing) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    staleButOtherwiseGood(h);
    h.rol.enable_optimistic_single_shot(true);
    sendOpen(h);
    ASSERT_EQ(h.tracker.last_copies, 1);

    const size_t sends = h.tracker.sent_copies.size();
    h.clock.tick(100);
    deliverAck(h.rol, P(h).ctl().first_fcnt);   // the guess was RIGHT
    h.clock.tick(5000);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends) << "an acked single shot is not followed by a burst";
    EXPECT_FALSE(h.rol.hubBelief().single_shot_unacked) << "and Rule 4 stays quiet";
    EXPECT_FALSE(h.rol.commandFailed());
}

TEST(OptimisticShot, TheMissIsNotChargedAgainstTheRetryBudget) {
    // A wrong guess is what optimism accepts. If it counted, one miss would
    // leave 3 retries instead of 4 before "command failed after retries —
    // clearing session, forcing re-login" tears down a healthy session.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    staleButOtherwiseGood(h);
    h.rol.enable_optimistic_single_shot(true);
    sendOpen(h);
    ASSERT_EQ(h.tracker.last_copies, 1);
    h.clock.tick(expectedWaitMs(h) + 50);
    ASSERT_TRUE(h.rol.op_short_wait_spent_for_test());
    ASSERT_EQ(h.rol.opRetryCount(), 0u) << "the fallback burst is not a counted retry";

    // The four normal retries are all still available...
    for (uint32_t i = 1; i <= 4; ++i) {
        h.clock.tick(3000 + 50);
        EXPECT_EQ(h.rol.opRetryCount(), i);
        EXPECT_FALSE(h.rol.commandFailed()) << "retry " << i << " of 4 is within budget";
    }
    // ...and only the fifth timeout is the failure.
    h.clock.tick(3000 + 50);
    EXPECT_TRUE(h.rol.commandFailed());
}

TEST(OptimisticShot, TheShortWaitIsPerCommandNotPerSession) {
    // A second optimistic command, after the first one's miss, earns the short
    // wait again: the "spent" flag belongs to the command, not the listener.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    staleButOtherwiseGood(h);
    h.rol.enable_optimistic_single_shot(true);

    sendOpen(h);
    ASSERT_EQ(h.tracker.last_copies, 1);
    h.clock.tick(expectedWaitMs(h) + 50);
    ASSERT_TRUE(h.rol.op_short_wait_spent_for_test());
    deliverAck(h.rol, P(h).ctl().first_fcnt);   // the burst got through
    ASSERT_FALSE(h.rol.awaitingAck());

    // The node answers a beacon again (fresh report), then it is stale again.
    h.rol.notePhaseReportForTest(2, 500, 800, 8, 0, true);
    proto_sim_timer_advance_us((int64_t) 24 * 60 * 60 * 1'000'000LL);
    ASSERT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::None)
        << "Rule 4 cleared by the fresh report, staleness bypassed by the switch";

    sendOpen(h);
    ASSERT_EQ(h.tracker.last_copies, 1) << "optimistic again";
    EXPECT_FALSE(h.rol.op_short_wait_spent_for_test()) << "a new command starts unspent";
    const size_t sends = h.tracker.sent_copies.size();
    h.clock.tick(expectedWaitMs(h) + 50);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends + 1) << "the short wait applies again";
}

TEST(OptimisticShot, ASingleShotTheHubWasEntitledToKeepsTheNormalWait) {
    // Fresh evidence, switch on: still a single shot, but not an OPTIMISTIC one,
    // so the short wait does not apply.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    confirmedGrid(h);
    h.rol.node_fw_version_ = 10104;
    h.rol.notePhaseReportForTest(2, 500, 800, 8, 0, true);   // fresh
    h.rol.enable_optimistic_single_shot(true);
    ASSERT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::None);

    sendOpen(h);
    ASSERT_EQ(h.tracker.last_copies, 1);
    EXPECT_FALSE(h.rol.op_sent_optimistic_for_test())
        << "the bypass was not used, so this is not the optimistic case";

    const size_t sends = h.tracker.sent_copies.size();
    h.clock.tick(2500);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends) << "the normal 3 s wait";
    h.clock.tick(500 + 50);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends + 1);
    EXPECT_EQ(h.rol.opRetryCount(), 1u) << "and this one IS a counted retry";
}

TEST(OptimisticShot, ASessionChangeStillBurstsAndKeepsTheNormalWait) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    staleButOtherwiseGood(h);
    h.rol.enable_optimistic_single_shot(true);
    ASSERT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::None);

    h.rol.send_login();   // a new session: positive evidence the node moved
    ASSERT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::SessionChanged)
        << "optimism must not outrank a session change";

    P(h).login_state_for_test().relogin_pending = false;
    sendOpen(h);
    EXPECT_NE(h.tracker.last_copies, 1) << "a burst";
    EXPECT_FALSE(h.rol.op_sent_optimistic_for_test());
    const size_t sends = h.tracker.sent_copies.size();
    h.clock.tick(1500);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends) << "normal wait: nothing at 1.5 s";
    h.clock.tick(1500);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends + 1);
}

TEST(OptimisticShot, ARebootStillBurstsAndKeepsTheNormalWait) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    staleButOtherwiseGood(h);
    h.rol.enable_optimistic_single_shot(true);
    ASSERT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::None);

    auto reg = serialize_register(kMacRol2);   // the node's own notice that it restarted
    h.rol.set_response(reg.data(), reg.size());
    ASSERT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::RebootedSinceConfirm);

    P(h).login_state_for_test().relogin_pending = false;
    sendOpen(h);
    EXPECT_NE(h.tracker.last_copies, 1);
    EXPECT_FALSE(h.rol.op_sent_optimistic_for_test());
    const size_t sends = h.tracker.sent_copies.size();
    h.clock.tick(1500);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends);
    h.clock.tick(1500);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends + 1);
}

// ---------------------------------------------------------------------------
// The adaptive first-ack deadline (SingleShotAckWait.h, 2026-10-08).
//
// Field fact: the ack of a placed single copy reaches the hub 1.6 - 2.2 s AFTER
// THE MARK. A 500 ms tail burst 17 copies on top of 4 of 8 commands that were
// about to be answered.
// ---------------------------------------------------------------------------

TEST(AdaptiveAckWait, AnAckAtTheMeasuredFieldLatencyDoesNotBurst) {
    // The exact 19:21:39 case: mark 556 ms out, ack 1.7 s after the mark. With
    // no history the deadline is the normal one; with history it is the node's.
    using namespace real_helpers;
    for (int with_history = 0; with_history < 2; ++with_history) {
        RealHubHarness h{18, kMacRol2};
        staleButOtherwiseGood(h);
        h.rol.enable_optimistic_single_shot(true);
        if (with_history) seedLatency(h, 2100);
        sendOpen(h);
        ASSERT_EQ(h.tracker.last_copies, 1);
        const int64_t mark = P(h).link_timing().last_placed_t0_us();
        const size_t sends = h.tracker.sent_copies.size();

        // The old deadline (to mark + 500 ms, plus the double-counted drain)
        // would have fired here, ~1.0 - 2.0 s after the command.
        proto_sim_timer_set_now_us(mark + 1'700'000 - 1);
        h.clock.tick(1);
        ASSERT_EQ(h.tracker.sent_copies.size(), sends) << "no premature burst";
        EXPECT_FALSE(h.rol.op_short_wait_spent_for_test());
        deliverAck(h.rol, P(h).ctl().first_fcnt);
        h.clock.tick(6000);
        EXPECT_EQ(h.tracker.sent_copies.size(), sends) << "an answered command is never followed by a burst";
        EXPECT_FALSE(h.rol.hubBelief().single_shot_unacked);
        EXPECT_FALSE(h.rol.commandFailed());
        // And the clean ack taught the node's history its real latency.
        EXPECT_NEAR((double) h.rol.ack_latency_for_test().maxDelayMs(nowMs()),
                    with_history ? 2100.0 : 1700.0, 1.0);
    }
}

TEST(AdaptiveAckWait, ATrulyMissingAckBurstsAtTheAdaptiveDeadlineNotBefore) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    staleButOtherwiseGood(h);
    h.rol.enable_optimistic_single_shot(true);
    seedLatency(h, 1800);                       // tail = 1800 + 450 = 2250
    ASSERT_EQ(h.rol.ack_latency_for_test().tailMs(nowMs()), 2250u);
    sendOpen(h);
    ASSERT_EQ(h.tracker.last_copies, 1);
    EXPECT_EQ(h.rol.op_first_tail_ms_for_test(), 2250u);
    const uint32_t wait_ms = expectedWaitMs(h);
    const size_t sends = h.tracker.sent_copies.size();

    h.clock.tick(wait_ms - 40);
    ASSERT_EQ(h.tracker.sent_copies.size(), sends) << "not before the deadline";
    h.clock.tick(80);
    ASSERT_EQ(h.tracker.sent_copies.size(), sends + 1) << "the fallback burst";
    EXPECT_NE(h.tracker.last_copies, 1);
    EXPECT_TRUE(h.rol.op_short_wait_spent_for_test());
    EXPECT_EQ(h.rol.opRetryCount(), 0u) << "a miss is not a counted retry";
    // The proven-too-short tail is remembered: the NEXT deadline is longer.
    EXPECT_EQ(h.rol.ack_latency_for_test().maxDelayMs(nowMs()), 2250u);
    EXPECT_GT(h.rol.ack_latency_for_test().tailMs(nowMs()), 2250u);
}

TEST(AdaptiveAckWait, ANodeWithSlowHistoryWaitsLongerThanOneWithFastHistory) {
    using namespace real_helpers;
    int fast_ms = 0, slow_ms = 0;
    uint32_t fast_tail = 0, slow_tail = 0;
    for (int slow = 0; slow < 2; ++slow) {
        RealHubHarness h{18, kMacRol2};
        staleButOtherwiseGood(h);
        h.rol.enable_optimistic_single_shot(true);
        seedLatency(h, slow ? 2300 : 1100);
        // Same placement for both: the mark may differ, so compare ms after it.
        sendOpen(h);
        ASSERT_EQ(h.tracker.last_copies, 1);
        (slow ? slow_tail : fast_tail) = h.rol.op_first_tail_ms_for_test();
        const int to_mark_ms = (int) (usToPlacedMark(h) / 1000);
        const int burst_ms = msUntilBurst(h);
        ASSERT_GT(burst_ms, 0) << "the burst must come";
        (slow ? slow_ms : fast_ms) = burst_ms - to_mark_ms;   // ms AFTER the mark
    }
    EXPECT_LT(fast_tail, slow_tail);
    EXPECT_LT(fast_ms, slow_ms) << "the slow node is given longer before a burst";
    EXPECT_GE(fast_ms, (int) fast_tail) << "never earlier than the observed latency";
    EXPECT_GE(slow_ms, (int) slow_tail);
}

TEST(AdaptiveAckWait, TheDeadlineNeverUndercutsTheObservedLatency) {
    // For several latencies: an ack at exactly the slowest sample seen is in time.
    using namespace real_helpers;
    for (uint32_t lat : {900u, 1700u, 2200u, 2800u}) {
        RealHubHarness h{18, kMacRol2};
        staleButOtherwiseGood(h);
        h.rol.enable_optimistic_single_shot(true);
        seedLatency(h, lat);
        sendOpen(h);
        ASSERT_EQ(h.tracker.last_copies, 1);
        const size_t sends = h.tracker.sent_copies.size();
        proto_sim_timer_set_now_us(P(h).link_timing().last_placed_t0_us() + (int64_t) lat * 1000);
        h.clock.tick(1);
        EXPECT_EQ(h.tracker.sent_copies.size(), sends) << "latency " << lat;
        EXPECT_FALSE(h.rol.op_short_wait_spent_for_test()) << "latency " << lat;
    }
}

TEST(AdaptiveAckWait, OnlyACleanSinglePlacedCopyFeedsTheHistory) {
    using namespace real_helpers;
    {   // a burst command (a session change refuses single shot): not a placed
        // copy, so even though an OLD mark exists it is not this command's
        RealHubHarness h{18, kMacRol2};
        confirmedGrid(h);
        h.rol.node_fw_version_ = 10104;
        h.rol.notePhaseReportForTest(2, 500, 800, 8, 0, true);
        h.rol.send_login();
        P(h).login_state_for_test().relogin_pending = false;
        sendOpen(h);
        ASSERT_NE(h.tracker.last_copies, 1);
        h.clock.tick(500);
        proto_sim_timer_advance_us(2'500'000);   // esp_timer is separate from the scheduler clock
        deliverAck(h.rol, P(h).ctl().first_fcnt);
        EXPECT_EQ(h.rol.ack_latency_for_test().count(nowMs()), 0u);
    }
    {   // an optimistic shot that missed and was answered after the fallback burst
        RealHubHarness h{18, kMacRol2};
        staleButOtherwiseGood(h);
        h.rol.enable_optimistic_single_shot(true);
        sendOpen(h);
        h.clock.tick(expectedWaitMs(h) + 50);
        ASSERT_TRUE(h.rol.op_short_wait_spent_for_test());
        const unsigned before = h.rol.ack_latency_for_test().count(nowMs());
        proto_sim_timer_advance_us(3'100'000);   // a positive, plausible mark->ack delay
        deliverAck(h.rol, P(h).ctl().first_fcnt);
        EXPECT_EQ(h.rol.ack_latency_for_test().count(nowMs()), before)
            << "an ack after a burst says nothing about the single-shot path";
    }
    {   // a single shot the hub was ENTITLED to (not optimistic) feeds it too,
        // so the history exists before the switch is ever turned on
        RealHubHarness h{18, kMacRol2};
        confirmedGrid(h);
        h.rol.node_fw_version_ = 10104;
        h.rol.notePhaseReportForTest(2, 500, 800, 8, 0, true);
        h.rol.enable_optimistic_single_shot(true);
        sendOpen(h);
        ASSERT_EQ(h.tracker.last_copies, 1);
        ASSERT_FALSE(h.rol.op_sent_optimistic_for_test());
        proto_sim_timer_set_now_us(P(h).link_timing().last_placed_t0_us() + 1'650'000);
        deliverAck(h.rol, P(h).ctl().first_fcnt);
        EXPECT_EQ(h.rol.ack_latency_for_test().count(nowMs()), 1u);
        EXPECT_EQ(h.rol.ack_latency_for_test().maxDelayMs(nowMs()), 1650u);
    }
}

TEST(AdaptiveAckWait, TheQueueDrainAndTheMarkAreNotCountedTwice) {
    // The first version ran the wait through ack_wait_ms_(), which ADDS the
    // drain, while the drain already contains the time to the mark. A deep
    // queue (3 s here) must give "later of the two + tail", not a sum.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    staleButOtherwiseGood(h);
    h.rol.enable_optimistic_single_shot(true);
    seedLatency(h, 1700);                       // tail 2125
    h.tracker.tx_drain_us = 3'000'000;
    sendOpen(h);
    ASSERT_EQ(h.tracker.last_copies, 1);
    const int burst_ms = msUntilBurst(h);
    EXPECT_NEAR(burst_ms, 3000 + 2125, 60) << "drain (the later of drain and mark) + tail, once";
}

TEST(AdaptiveAckWait, EachListenerKeepsItsOwnHistory) {
    using namespace real_helpers;
    RealHubHarness a{18, kMacRol2};
    RealHubHarness b{18, kMacRol2};
    seedLatency(a, 2400);
    EXPECT_EQ(a.rol.ack_latency_for_test().count(nowMs()), 3u);
    EXPECT_EQ(b.rol.ack_latency_for_test().count(nowMs()), 0u) << "no sharing between nodes";
    EXPECT_EQ(b.rol.ack_latency_for_test().tailMs(nowMs()), singleshotwait::kDefaultTailMs);
}

// ---------------------------------------------------------------------------
// The quiet-interactive-node gap in beacon_overdue_ (found 2026-10-06)
// ---------------------------------------------------------------------------

TEST(BeaconMissed, AnAwakeQuietInteractiveNodeIsNotMissedAfterItsSleepCycle) {
    // An interactive node beacons on wake, boot, relogin and mode change —
    // never while idle. After it has woken (beacon newer than the hub's last
    // CMD_SLEEP) nothing predicts another sleep, so 6 h of silence is not a
    // missed check-in. It used to read as BeaconMissed, a rung the optimistic
    // switch cannot bypass, so the node bursted forever.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.node_fw_version_ = 0x00010203;
    h.rol.enable_timed_mode(true);
    h.rol.registered_ = true;
    h.rol.set_sleep_duration(21600);
    h.rol.last_sleep_epoch_ = 1000;            // hub put it to sleep at 1000
    h.rol.noteBeaconEpochForTest(1100);        // ...and a button woke it early
    h.time.set_now(1000 + 21600 + LORAClient::kBeaconOverdueGraceS + 5, /*valid=*/true);
    EXPECT_FALSE(h.rol.node_overdue())
        << "it woke after the sleep that predicted it; nothing says it should beacon again";
    EXPECT_FALSE(h.rol.hubBelief().beacon_missed);

    // Never put to sleep by the hub at all: same answer, however long it is quiet.
    h.rol.last_sleep_epoch_ = 0;
    h.rol.noteBeaconEpochForTest(1000);
    h.time.set_now(1000 + 7 * 3600, /*valid=*/true);
    EXPECT_FALSE(h.rol.node_overdue()) << "awake for 7 h with no sleep on record";
}

TEST(BeaconMissed, AnInteractiveNodeTheHubPutToSleepAndNeverHeardAgainIsStillMissed) {
    // The fix must not blunt the check it sits in: a COMMANDED sleep that the
    // node does not wake from is exactly what U-5 exists to see.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.set_sleep_duration(600);
    h.rol.noteBeaconEpochForTest(900);
    h.rol.last_sleep_epoch_ = 1000;            // commanded to sleep AFTER its last beacon
    h.time.set_now(1000 + 600 + LORAClient::kBeaconOverdueGraceS + 1, /*valid=*/true);
    EXPECT_TRUE(h.rol.node_overdue());
}

TEST(BeaconMissed, AnAutoModeNodeIsStillJudgedByItsCheckinInterval) {
    // Auto-mode nodes DO check in periodically; the clause must not touch them.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.set_auto_mode_default(true);
    h.rol.set_checkin_interval(600);
    h.rol.noteBeaconEpochForTest(1000);        // last_sleep_epoch_ == 0 < beacon
    h.time.set_now(1000 + 600 + LORAClient::kBeaconOverdueGraceS + 1, /*valid=*/true);
    EXPECT_TRUE(h.rol.node_overdue());
}

TEST(OptimisticShot, AQuietInteractiveNodeKeepsQualifyingForSingleShotPastSixHours) {
    // The consequence the gap had, end to end through the ladder.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.set_sleep_duration(21600);
    confirmedGrid(h);
    h.rol.node_fw_version_ = 10104;
    h.time.set_now(1000, /*valid=*/true);
    h.rol.noteBeaconEpochForTest(1000);
    h.rol.notePhaseReportForTest(2, 500, 800, 8, 0, true);
    h.rol.enable_optimistic_single_shot(true);
    ASSERT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::None);

    h.time.set_now(1000 + 7 * 3600, /*valid=*/true);
    proto_sim_timer_advance_us((int64_t) 7 * 3600 * 1'000'000LL);
    EXPECT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::None)
        << "7 h quiet: still single-shot eligible (stale confirmation bypassed, "
           "and no spurious BeaconMissed)";
}

// ---------------------------------------------------------------------------
// handle_command_ack_ characterisation (CCN refactor): which of the three
// things an ack can confirm wins, what each one clears, and when the ack
// latency history is fed.
// ---------------------------------------------------------------------------
namespace {
struct AckPathProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::ctl;
    using esphome::lora_tracker::LORAListener::ctl_cmd_;
    using esphome::lora_tracker::LORAListener::command_failed_;
};
AckPathProbe &AP(real_helpers::RealHubHarness &h) { return static_cast<AckPathProbe &>(h.rol); }
}  // namespace

TEST(AckPath, AScheduleAckClearsThePushAndTellsHomeAssistant) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    esphome::binary_sensor::BinarySensor bs;
    h.rol.set_schedule_pending_binary_sensor(&bs);
    bs.publish_state(true);
    AK(h.rol).pushInFlight(9, 2, h.rol.schedule_version());
    h.rol.node_sched_version_ = h.rol.schedule_version() ^ 1u;

    deliverAck(h.rol, 8);   // not ours
    EXPECT_EQ(h.rol.schedulePushFcnt(), 9u);
    EXPECT_EQ(AK(h.rol).cfg().retry_count, 2);
    EXPECT_TRUE(bs.state);
    EXPECT_NE(h.rol.node_sched_version_, h.rol.schedule_version());

    deliverAck(h.rol, 9);
    EXPECT_EQ(h.rol.schedulePushFcnt(), 0u);
    EXPECT_EQ(AK(h.rol).cfg().retry_count, 0);
    EXPECT_FALSE(AK(h.rol).cfg().awaiting_ack);
    EXPECT_EQ(h.rol.node_sched_version_, h.rol.schedule_version());
    EXPECT_FALSE(bs.state) << "Schedule Pending clears without waiting for the next beacon";

    // No binary sensor wired: the same ack must not touch a null pointer.
    h.rol.set_schedule_pending_binary_sensor(nullptr);
    AK(h.rol).pushInFlight(9, 0, h.rol.schedule_version());
    h.rol.node_sched_version_ = h.rol.schedule_version() ^ 1u;
    deliverAck(h.rol, 9);
    EXPECT_EQ(h.rol.node_sched_version_, h.rol.schedule_version());

    // msgid 0 means "no push in flight": an ack naming 0 confirms nothing.
    AK(h.rol).noPush();
    h.rol.node_sched_version_ = h.rol.schedule_version() ^ 1u;
    deliverAck(h.rol, 0);
    EXPECT_NE(h.rol.node_sched_version_, h.rol.schedule_version());
}

TEST(AckPath, AGridSyncAckIsConsumedBeforeAScheduleAckWithTheSameId) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    AK(h.rol).gridInFlight({9});
    AK(h.rol).pushInFlight(9, 0, h.rol.schedule_version());
    h.rol.node_sched_version_   = h.rol.schedule_version() ^ 1u;
    deliverAck(h.rol, 9);
    EXPECT_FALSE(h.rol.gridSyncAwaitingAck()) << "the GridSync takes it";
    EXPECT_EQ(h.rol.schedulePushFcnt(), 9u) << "and the schedule push is left waiting";
    EXPECT_NE(h.rol.node_sched_version_, h.rol.schedule_version());

    // The second of several published GridSync ids matches too.
    AK(h.rol).gridInFlight({4, 5});
    deliverAck(h.rol, 6);
    EXPECT_TRUE(h.rol.gridSyncAwaitingAck()) << "an id outside the list changes nothing";
    deliverAck(h.rol, 5);
    EXPECT_FALSE(h.rol.gridSyncAwaitingAck());
}

TEST(AckPath, ATrackedOpIsAckedByAnyMsgidItWasSentUnderAndOnlyWhileAwaiting) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    auto arm = [&]() {
        AK(h.rol).ctlInFlight({10, 11, 12});
        AP(h).command_failed_  = true;
    };
    arm();
    deliverAck(h.rol, 9);
    EXPECT_TRUE(AP(h).ctl().awaiting_ack) << "below the range";
    deliverAck(h.rol, 13);
    EXPECT_TRUE(AP(h).ctl().awaiting_ack) << "above the range";
    EXPECT_TRUE(AP(h).command_failed_);
    for (uint32_t id : {10u, 11u, 12u}) {
        arm();
        deliverAck(h.rol, id);
        EXPECT_FALSE(AP(h).ctl().awaiting_ack) << "id " << id;
        EXPECT_FALSE(AP(h).command_failed_) << "an ack clears 'command failed'";
    }
    // Nothing awaiting (acked or given up): a late ack is not an event.
    arm();
    AP(h).dlv_slot_for_test(esphome::lora_tracker::CH_CONTROL).awaiting_ack = false;
    AP(h).dlv_slot_for_test(esphome::lora_tracker::CH_CONTROL).acks.clear();
    deliverAck(h.rol, 11);
    EXPECT_TRUE(AP(h).command_failed_) << "must not be touched when nothing is awaiting";
}

TEST(AckPath, OnlyACleanSingleShotAckFeedsTheLatencyHistory) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    proto_sim_timer_set_now_us(500'000'000);
    auto count = [&]() { return h.rol.ack_latency_for_test().count((uint32_t) (esp_timer_get_time() / 1000)); };
    auto maxd  = [&]() { return h.rol.ack_latency_for_test().maxDelayMs((uint32_t) (esp_timer_get_time() / 1000)); };
    auto arm = [&](int64_t mark_us, uint8_t retries, bool short_spent) {
        AK(h.rol).ctlInFlight({10});
        AP(h).dlv_slot_for_test(esphome::lora_tracker::CH_CONTROL).mark_us      = mark_us;
        AP(h).dlv_slot_for_test(esphome::lora_tracker::CH_CONTROL).retry_count  = retries;
        AP(h).dlv_slot_for_test(esphome::lora_tracker::CH_CONTROL).short_wait_spent = short_spent;
    };
    ASSERT_EQ(count(), 0u);

    arm(esp_timer_get_time() - 40'000, 0, false);
    deliverAck(h.rol, 10);
    EXPECT_EQ(count(), 1u) << "a clean single shot is recorded";
    EXPECT_EQ(maxd(), 40u);

    arm(esp_timer_get_time(), 0, false);          // acked in the same millisecond: delay 0
    deliverAck(h.rol, 10);
    EXPECT_EQ(count(), 2u) << "a zero delay is a valid sample";

    arm(esp_timer_get_time() - 90'000, 1, false);
    deliverAck(h.rol, 10);
    EXPECT_EQ(count(), 2u) << "after a retry it is not";
    arm(esp_timer_get_time() - 90'000, 0, true);
    deliverAck(h.rol, 10);
    EXPECT_EQ(count(), 2u) << "after the burst fallback it is not";
    arm(esp_timer_get_time() + 90'000, 0, false);
    deliverAck(h.rol, 10);
    EXPECT_EQ(count(), 2u) << "a mark still ahead gives a negative delay: not recorded";
    arm(0, 0, false);
    deliverAck(h.rol, 10);
    EXPECT_EQ(count(), 2u) << "no mark (a burst first shot): nothing to measure";
    EXPECT_FALSE(AP(h).ctl().awaiting_ack) << "but the ack itself is still accepted";
}

// ---------------------------------------------------------------------------
// schedule_op_retry_ characterisation (CCN refactor): the queue-drain clamp in
// both waits, a timer that fires with nothing left to retry, a retry that falls
// inside a relogin, and the exhaustion path.
// ---------------------------------------------------------------------------
namespace {
struct ReArmProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::arm_dlv_timer_;
};
}  // namespace

TEST(OpRetry, TheShortWaitClampsTheQueueDrainToZeroAndToTheBacklogCeiling) {
    using namespace real_helpers;
    struct Case { int64_t drain_us; uint32_t drain_ms; };
    const Case cases[] = {
        {-5'000'000, 0}, {0, 0}, {2'000'000, 2000}, {200'000'000, LORAClient::kMaxAckBacklogMs}};
    for (const Case &c : cases) {
        RealHubHarness h{18, kMacRol2};
        staleButOtherwiseGood(h);
        h.rol.enable_optimistic_single_shot(true);
        h.tracker.tx_drain_us = c.drain_us;
        sendOpen(h);
        ASSERT_EQ(h.tracker.last_copies, 1) << "drain " << c.drain_us;
        const uint32_t want = singleshotwait::firstAckWaitMs(
            usToPlacedMark(h), c.drain_ms, h.rol.op_first_tail_ms_for_test());
        const int got = msUntilBurst(h, 140000);
        ASSERT_GT(got, 0) << "the burst fallback must leave (drain " << c.drain_us << ")";
        EXPECT_NEAR(got, (int) want, 20) << "drain " << c.drain_us;
    }
}

TEST(OpRetry, TheNormalWaitAddsTheClampedQueueDrain) {
    using namespace real_helpers;
    struct Case { int64_t drain_us; uint32_t drain_ms; };
    const Case cases[] = {{-5'000'000, 0}, {2'000'000, 2000},
                          {200'000'000, LORAClient::kMaxAckBacklogMs}};
    for (const Case &c : cases) {
        RealHubHarness h{18, kMacRol2};
        staleButOtherwiseGood(h);
        h.tracker.tx_drain_us = c.drain_us;
        sendOpen(h);
        ASSERT_NE(h.tracker.last_copies, 1);
        const uint32_t want = 3000u + c.drain_ms;   // kOpRetryIntervalMs
        const size_t sends = h.tracker.sent_copies.size();
        h.clock.tick(want - 100);
        EXPECT_EQ(h.tracker.sent_copies.size(), sends) << "drain " << c.drain_us;
        h.clock.tick(200);
        EXPECT_EQ(h.tracker.sent_copies.size(), sends + 1) << "drain " << c.drain_us;
    }
}

TEST(OpRetry, ATimerThatFiresAfterTheOpIsNoLongerAwaitedDoesNothingAndDoesNotRearm) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    staleButOtherwiseGood(h);
    sendOpen(h);
    ASSERT_TRUE(h.rol.awaitingAck());
    AP(h).dlv_slot_for_test(esphome::lora_tracker::CH_CONTROL).awaiting_ack = false;     // not via an ack: the timer is still armed
    const size_t sends = h.tracker.sent_copies.size();
    h.clock.tick(40'000);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends);
    EXPECT_EQ(h.rol.opRetryCount(), 0u);
    EXPECT_FALSE(h.rol.commandFailed());
}

TEST(OpRetry, ARetryThatFallsInsideARelogin_DefersWithoutSpendingTheBudget) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    staleButOtherwiseGood(h);
    sendOpen(h);
    ASSERT_TRUE(h.rol.awaitingAck());
    const size_t sends = h.tracker.sent_copies.size();
    P(h).login_state_for_test().relogin_pending = true;
    h.clock.tick(30'000);                         // ten intervals' worth
    EXPECT_EQ(h.tracker.sent_copies.size(), sends) << "nothing is sent into a session that does not exist";
    EXPECT_EQ(h.rol.opRetryCount(), 0u) << "and no retry is charged";
    EXPECT_FALSE(h.rol.commandFailed());
    EXPECT_TRUE(h.rol.awaitingAck());

    P(h).login_state_for_test().relogin_pending = false;                // the deferral re-armed itself
    h.clock.tick(4'000);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends + 1) << "the retry resumes";
    EXPECT_EQ(h.rol.opRetryCount(), 1u);
}

TEST(OpRetry, ExhaustingTheRetriesFailsTheCommandAndForcesAFreshSession) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    staleButOtherwiseGood(h);
    h.rol.login_state_for_test().confirmed = true;
    sendOpen(h);
    ASSERT_TRUE(h.rol.awaitingAck());
    for (uint32_t i = 1; i <= 4; ++i) {
        h.clock.tick(3000 + 50);
        EXPECT_EQ(h.rol.opRetryCount(), i);
        EXPECT_TRUE(h.rol.awaitingAck());
        EXPECT_TRUE(h.rol.session_confirmed());
    }
    const size_t sends = h.tracker.sent_copies.size();
    h.clock.tick(3000 + 50);
    EXPECT_TRUE(h.rol.commandFailed());
    EXPECT_FALSE(h.rol.awaitingAck());
    EXPECT_FALSE(h.rol.session_confirmed()) << "the session is presumed dead";
    EXPECT_EQ(h.tracker.sent_copies.size(), sends + 1)
        << "exactly one frame leaves: the fresh LoginMsg, not another op retransmit";
    h.clock.tick(60'000);
    EXPECT_FALSE(h.rol.awaitingAck());
}

TEST(OpRetry, ANormalRetryOfASingleShotPutsTheNodeBackOnBursts) {
    // Rule 4: a single shot the hub was entitled to, left unacked, ends the
    // node's single-shot standing at the retry -- not only at the next uplink.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    confirmedGrid(h);
    h.rol.node_fw_version_ = 10104;
    h.rol.notePhaseReportForTest(2, 500, 800, 8, 0, true);   // fresh evidence
    ASSERT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::None);
    sendOpen(h);
    ASSERT_EQ(h.tracker.last_copies, 1);
    ASSERT_FALSE(h.rol.hubBelief().single_shot_unacked);
    h.clock.tick(3000 + 50);
    EXPECT_EQ(h.rol.opRetryCount(), 1u);
    EXPECT_NE(h.tracker.last_copies, 1) << "the retry is a burst";
    EXPECT_TRUE(h.rol.hubBelief().single_shot_unacked);
    EXPECT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::SingleShotUnacked);
}

TEST(OpRetry, AMissedGuessRemembersTheTailThatProvedTooShort) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    staleButOtherwiseGood(h);
    h.rol.enable_optimistic_single_shot(true);
    seedLatency(h, 300, 3);
    sendOpen(h);
    ASSERT_EQ(h.tracker.last_copies, 1);
    const uint32_t tail = h.rol.op_first_tail_ms_for_test();
    ASSERT_GT(tail, 0u);
    const unsigned before = h.rol.ack_latency_for_test().count(nowMs());
    h.clock.tick(expectedWaitMs(h) + 50);
    ASSERT_TRUE(h.rol.op_short_wait_spent_for_test());
    EXPECT_EQ(h.rol.ack_latency_for_test().count(nowMs()), before + 1)
        << "the tail that was too short is itself a sample (a lower bound)";
    EXPECT_GE(h.rol.ack_latency_for_test().maxDelayMs(nowMs()), tail);
}

TEST(OpRetry, TheShortWaitIsMeasuredFromTheOpMarkWhenThereIsOneElseFromTheLastPlacedMark) {
    using namespace real_helpers;
    for (int have_op_mark = 0; have_op_mark < 2; ++have_op_mark) {
        RealHubHarness h{18, kMacRol2};
        staleButOtherwiseGood(h);
        h.rol.enable_optimistic_single_shot(true);
        sendOpen(h);
        ASSERT_EQ(h.tracker.last_copies, 1);
        const int64_t now = esp_timer_get_time();
        P(h).link_timing().set_last_placed_t0_for_test(now + 900'000);
        AP(h).dlv_slot_for_test(esphome::lora_tracker::CH_CONTROL).mark_us       = have_op_mark ? now + 400'000 : 0;
        static_cast<ReArmProbe &>(h.rol).arm_dlv_timer_(esphome::lora_tracker::CH_CONTROL);   // re-arm the first wait
        const int64_t to_mark_us = have_op_mark ? 400'000 : 900'000;
        const uint32_t want = singleshotwait::firstAckWaitMs(to_mark_us, 0, h.rol.op_first_tail_ms_for_test());
        const int got = msUntilBurst(h);
        ASSERT_GT(got, 0);
        EXPECT_NEAR(got, (int) want, 20) << "op mark present: " << have_op_mark;
    }
}

// ---------------------------------------------------------------------------
// handle_encrypted_ characterisation (CCN refactor): the receive/authenticate/
// confirm pipeline, branch by branch, in the order it must run.
// ---------------------------------------------------------------------------
namespace {

std::vector<uint8_t> sealed_uplink_bytes(uint32_t base, uint32_t msgid,
                                         const std::vector<uint8_t> &plain,
                                         uint32_t session_nonce = 0,
                                         bool corrupt_tag = false,
                                         uint32_t sender = 18) {
    proto_sim::LoraHeader h;
    h.destAddress   = esphome::lora_tracker::kHubAddress;
    h.destSubnet    = 2;
    h.senderAddress = sender;
    h.msgId         = msgid;
    h.sessionNonce  = session_nonce;
    auto enc = seal_uplink_like_node(base, h, plain);
    if (corrupt_tag) enc.tag[0] ^= 0x01;
    proto_sim::LoraClientResponseMessage outer;
    outer.header               = h;
    outer.proto                = proto_sim::LoraClientResponseMessage::Proto::Encrypted;
    outer.encrypted = enc.payload();
    return proto_sim::serialize_resp(outer);
}

std::vector<uint8_t> avail_payload() {
    proto_sim::LoraClientResponseMessage inner;
    inner.proto           = proto_sim::LoraClientResponseMessage::Proto::Avail;
    inner.avail.available = true;
    return proto_sim::serialize_resp_payload(inner);
}

// Since S2 the installed session id lives in the hub's SessionKeyStore.
uint32_t installedSessionId(uint8_t peer) { return mac2::LinkSecurity::hub().store().installedSessionId(peer); }
struct EncProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::clearSessionKeys_;
    using esphome::lora_tracker::LORAListener::last_heard_us_;
};
EncProbe &EP(LORAClient &c) { return static_cast<EncProbe &>(c); }

}  // namespace

TEST(EncUplink, NoBaseNonceForTheSenderStartsAFreshLoginAndDiscardsTheFrame) {
    using namespace real_helpers;
    RealHubHarness h{201, kMacRol2};
    ensure_psa_ready();
    h.rol.registered_ = true;
    RecordingNode node;
    h.rol.register_lora_node(&node);
    const size_t before = count_logins_since(h.radio, 0);
    auto bytes = sealed_uplink_bytes(/*base=*/0x1111, /*msgid=*/2, avail_payload(), 0, false, /*sender=*/201);
    h.rol.set_response(bytes.data(), bytes.size());
    h.clock.tick(60'000);
    EXPECT_GE(count_logins_since(h.radio, 0), before + 1) << "re-provisioning goes through a LOGIN";
    EXPECT_TRUE(node.got.empty()) << "and the frame itself is discarded, never forwarded";
    EXPECT_EQ(h.rol.sequencer().rxId(), 0u) << "the replay counter does not move";
    EXPECT_FALSE(h.rol.session_confirmed());
}

TEST(EncUplink, WithoutDerivedKeysAndNoSessionNonceTheFrameIsDroppedUntouched) {
    MsgidGuardFixture f;
    RecordingNode node;
    f.rol.register_lora_node(&node);
    ASSERT_TRUE(f.rol.session_confirmed());
    EP(f.rol).clearSessionKeys_();               // base nonce stays, keys go
    proto_sim_timer_set_now_us(900'000'000);
    const uint32_t rx_before   = f.rol.sequencer().rxId();
    const int64_t  heard_before = EP(f.rol).last_heard_us_;
    auto bytes = sealed_uplink_bytes(f.base, rx_before + 1, avail_payload());
    f.rol.set_response(bytes.data(), bytes.size());
    EXPECT_EQ(f.rol.sequencer().rxId(), rx_before) << "no msgid committed";
    EXPECT_EQ(EP(f.rol).last_heard_us_, heard_before) << "an unauthenticated frame proves nothing alive";
    EXPECT_TRUE(node.got.empty());
}

TEST(EncUplink, AForgedSessionOpeningFrameLeavesTheLiveSessionExactlyAsItWas) {
    MsgidGuardFixture f;
    RecordingNode node;
    f.rol.register_lora_node(&node);
    const uint32_t gen = f.rol.sessionGenerationForTest();
    const uint32_t installed = installedSessionId(18);
    const uint32_t rx_before = f.rol.sequencer().rxId();
    ASSERT_EQ(installed, f.base);

    // A session-opening frame (sessionNonce != 0) carrying a bad tag: a candidate
    // is derived, fails the CMAC, and must be thrown away -- never installed.
    auto bad = sealed_uplink_bytes(f.base, rx_before + 1, avail_payload(),
                                   /*session_nonce=*/0xBADC0DE5u, /*corrupt_tag=*/true);
    f.rol.set_response(bad.data(), bad.size());
    EXPECT_EQ(f.rol.sessionGenerationForTest(), gen);
    EXPECT_EQ(installedSessionId(18), installed);
    EXPECT_EQ(f.rol.sequencer().rxId(), rx_before);
    EXPECT_TRUE(node.got.empty());

    // The live keys still verify the next genuine frame.
    auto good = sealed_uplink_bytes(f.base, rx_before + 2, avail_payload());
    f.rol.set_response(good.data(), good.size());
    EXPECT_EQ(f.rol.sequencer().rxId(), rx_before + 2);
    EXPECT_EQ(f.rol.sessionGenerationForTest(), gen) << "no new generation for an ordinary frame";
}

TEST(EncUplink, ADuplicateSessionOpeningCopyOfTheInstalledSessionUsesTheLiveKeys) {
    MsgidGuardFixture f;
    const uint32_t gen = f.rol.sessionGenerationForTest();
    ASSERT_EQ(installedSessionId(18), f.base);
    const uint32_t rx_before = f.rol.sequencer().rxId();
    // Same session id, sessionNonce present again (another burst copy of the
    // opening uplink): verified under the live keys, no new import, no bump.
    auto dup = sealed_uplink_bytes(f.base, rx_before + 1, avail_payload(), /*session_nonce=*/kTestNodeNonce);
    f.rol.set_response(dup.data(), dup.size());
    EXPECT_EQ(f.rol.sequencer().rxId(), rx_before + 1) << "accepted";
    EXPECT_EQ(f.rol.sessionGenerationForTest(), gen) << "no new generation";
}

TEST(EncUplink, AVerifiedFrameWhosePayloadIsNotAMessageStillCommitsAndConfirmsButForwardsNothing) {
    MsgidGuardFixture f;
    RecordingNode node;
    f.rol.register_lora_node(&node);
    f.rol.login_state_for_test().confirmed = false;            // let the confirm step show itself
    proto_sim_timer_set_now_us(900'000'000);
    const uint32_t rx_before = f.rol.sequencer().rxId();
    const int64_t  heard_before = EP(f.rol).last_heard_us_;
    std::vector<uint8_t> garbage = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x01};
    auto bytes = sealed_uplink_bytes(f.base, rx_before + 1, garbage);
    f.rol.set_response(bytes.data(), bytes.size());
    EXPECT_EQ(f.rol.sequencer().rxId(), rx_before + 1) << "the tag verified: the msgid is real";
    EXPECT_NE(EP(f.rol).last_heard_us_, heard_before) << "and the node is proven awake";
    EXPECT_TRUE(f.rol.session_confirmed()) << "the session is confirmed by the verified frame";
    EXPECT_TRUE(node.got.empty()) << "but there is nothing to dispatch or forward";
}

TEST(EncUplink, AnAuthenticBeaconReachesTheChildNodesWithTheOuterHeaderDecoded) {
    MsgidGuardFixture f;
    RecordingNode node;
    f.rol.register_lora_node(&node);
    constexpr std::time_t kHubEpoch = 1787000000;
    const uint32_t rx_before = f.rol.sequencer().rxId();
    send_encrypted_uplink(f.rol, f.base, rx_before + 1, 18, 2,
                          make_beacon(kHubEpoch + 7, /*clock_valid=*/true));
    ASSERT_EQ(node.got.size(), 1u);
    // S6: a decoded indication, the outer header as a MacHdr -- no re-packed
    // wire frame any more.
    EXPECT_EQ(node.got[0].hdr.src, 18u);
    EXPECT_EQ(node.got[0].hdr.dst, (uint32_t) esphome::lora_tracker::kHubAddress);
    EXPECT_EQ(node.got[0].hdr.fcnt, rx_before + 1);
    EXPECT_TRUE(node.got[0].authentic);
    EXPECT_EQ(node.got[0].proto_case, (int) hubframes::UL_BEACON);
    EXPECT_EQ(node.got[0].beacon_epoch, (uint64_t) (kHubEpoch + 7));
    // The hub itself also acted on the inner payload (dispatch_payload_).
    EXPECT_TRUE(f.rol.clock_offset_valid_);
    EXPECT_EQ(f.rol.clock_offset_s_, 7);
}

TEST(EncUplink, AFramePastTheTagCheckIsStillRefusedWhenItsMsgidBreaksTheReplayWindow) {
    MsgidGuardFixture f;
    RecordingNode node;
    f.rol.register_lora_node(&node);
    const uint32_t rx_before = f.rol.sequencer().rxId();
    auto replay = sealed_uplink_bytes(f.base, rx_before, avail_payload());   // not above the high-water mark
    f.rol.set_response(replay.data(), replay.size());
    EXPECT_EQ(f.rol.sequencer().rxId(), rx_before);
    EXPECT_TRUE(node.got.empty());
}

TEST(EncUplink, ASessionOpeningUplinkWhoseSessionDiffersFromTheInstalledOneReplacesTheLiveKeys) {
    // The installed session id drifting from the session the peer is on (a re-login
    // whose old keys were never cleared): the session-opening uplink must derive
    // a candidate and, once it verifies, install it -- not ride the stale keys.
    MsgidGuardFixture f;
    const uint32_t gen = f.rol.sessionGenerationForTest();
    ASSERT_EQ(installedSessionId(18), f.base);
    mac2::LinkSecurity::hub().store().setInstalledSessionIdForTest(18, f.base ^ 0x5A5A5A5Au);
    const uint32_t rx_before = f.rol.sequencer().rxId();
    auto open = sealed_uplink_bytes(f.base, rx_before + 1, avail_payload(), /*session_nonce=*/kTestNodeNonce);
    f.rol.set_response(open.data(), open.size());
    EXPECT_EQ(f.rol.sequencer().rxId(), rx_before + 1);
    EXPECT_EQ(f.rol.sessionGenerationForTest(), gen + 1) << "a fresh candidate was installed";
    EXPECT_EQ(installedSessionId(18), f.base);
}

TEST(EncUplink, EveryTimingFieldOfTheOuterHeaderIsUnderTheUplinkCmac) {
    // Node uplinks never burst, so these are 0 on the wire in practice -- but the
    // hub must still verify over what the header CARRIES: a tag sealed over
    // non-zero fields is accepted, and a header altered after sealing is refused.
    MsgidGuardFixture f;
    auto build = [&](uint32_t msgid, bool tamper_after_seal) {
        proto_sim::LoraHeader h;
        h.destAddress   = esphome::lora_tracker::kHubAddress;
        h.destSubnet    = 2;
        h.senderAddress = 18;
        h.msgId         = msgid;
        if (!tamper_after_seal) {
            h.burstIndex = 3; h.burstCount = 17; h.fireRound = 0x1234; h.fireOffsetUs = 777;
        }
        auto enc = seal_uplink_like_node(f.base, h, avail_payload());
        if (tamper_after_seal) {
            h.burstIndex = 3; h.burstCount = 17; h.fireRound = 0x1234; h.fireOffsetUs = 777;
        }
        proto_sim::LoraClientResponseMessage outer;
        outer.header               = h;
        outer.proto                = proto_sim::LoraClientResponseMessage::Proto::Encrypted;
        outer.encrypted = enc.payload();
        return proto_sim::serialize_resp(outer);
    };
    const uint32_t rx_before = f.rol.sequencer().rxId();
    auto tampered = build(rx_before + 1, /*tamper_after_seal=*/true);
    f.rol.set_response(tampered.data(), tampered.size());
    EXPECT_EQ(f.rol.sequencer().rxId(), rx_before) << "a header changed after sealing is refused";

    auto honest = build(rx_before + 1, /*tamper_after_seal=*/false);
    f.rol.set_response(honest.data(), honest.size());
    EXPECT_EQ(f.rol.sequencer().rxId(), rx_before + 1)
        << "the same fields sealed in are accepted";
}

// ---------------------------------------------------------------------------
// ModeBSupervisor through the REAL listener (policy: ModeBSupervisor.h, tested
// in mode_b_supervisor_test.cpp). A node whose Timed Mode switch is ON must be
// put back into Mode B after sleep, reboot and hub reboot, by a short ModeTest B
// warm-up, serialised hub-wide, without ever fighting a cover op.
//
// Time: SimClock drives the listener's timers, esp_timer drives the ack-age and
// uptime arithmetic, so secs() advances both together.
// ---------------------------------------------------------------------------
namespace {

constexpr std::time_t kModeBNow = 1787000000;

struct ModeBProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::mode_test_;
    using esphome::lora_tracker::LORAListener::command_failed_;
    using esphome::lora_tracker::LORAListener::is_node_awake_;
};
ModeBProbe &P(LORAClient &c) { return static_cast<ModeBProbe &>(c); }

struct ModeBRig : real_helpers::RealHubHarness {
    uint32_t base{0};

    ModeBRig() : real_helpers::RealHubHarness(18, kMacRol2) {
        proto_sim_timer_reset();
        LORAClient::resetModeBArbiterForTest();
        time.set_now(kModeBNow, /*valid=*/true);
    }

    void secs(uint32_t s) {
        for (uint32_t i = 0; i < s; ++i) {
            proto_sim_timer_advance_us(1'000'000);
            clock.tick(1000);
        }
    }

    // REGISTER -> login -> encrypted ack: a confirmed session.
    void session() {
        base = drive_session(clock, radio, rol);
        proto_sim_timer_advance_us(
            (int64_t) (esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 200) * 1000);
        secs(3);
    }

    void ackGrid() {
        ASSERT_TRUE(rol.gridSyncAwaitingAck()) << "a GridSync is outstanding";
        proto_sim_timer_advance_us(2000);   // the node answers after the frame was sent
        deliverAck(rol, AK(rol).mac().acks.id[0]);
        ASSERT_FALSE(rol.gridSyncAwaitingAck());
    }

    // Seconds until a supervised warm-up is on the air, or -1.
    int untilWarmup(uint32_t limit_s) {
        for (uint32_t i = 0; i < limit_s; ++i) {
            if (rol.mode_test_active() && rol.mbs_owns_test_)
                return (int) i;
            secs(1);
        }
        return (rol.mode_test_active() && rol.mbs_owns_test_) ? (int) limit_s : -1;
    }

    // Run until the supervisor has counted `n` consecutive failures.
    bool untilFailures(uint32_t n, uint32_t limit_s) {
        for (uint32_t i = 0; i < limit_s; ++i) {
            if (rol.modeBSupervisor().failures() >= n)
                return true;
            secs(1);
        }
        return false;
    }
};

}  // namespace

// SWITCH ON -> the node is logged in -> exactly one warm-up, after the settle.
TEST(ModeBListener, SwitchOnThenLoginWarmsTheNodeUpExactlyOnce) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();

    r.secs(modebsup::kGridSettleS - 2);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u) << "never into a grid that has not settled";
    EXPECT_FALSE(r.rol.mode_test_active());

    ASSERT_GE(r.untilWarmup(modebsup::kJitterMaxS + 3 * modebsup::kTickS), 0);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 1u);
    // The primitive: the bench's "Mode Test B - timed windows" ModeTest, shortened.
    EXPECT_EQ(P(r.rol).mode_test_.mode(), 2u);
    EXPECT_EQ(P(r.rol).mode_test_.duration_s(), modebsup::kWarmupS);
    EXPECT_EQ(P(r.rol).mode_test_.grid_ms(), 1500u);
    EXPECT_EQ(P(r.rol).mode_test_.copies(), 1u) << "single-copy placed marks, not bursts";
    EXPECT_TRUE(P(r.rol).mode_test_.keep_power_profile());
    EXPECT_TRUE(P(r.rol).mode_test_.mac_echo());
    EXPECT_FALSE(P(r.rol).mode_test_.enable_counter());
    EXPECT_EQ(r.rol.modeBSupervisor().phase(), modebsup::Phase::Warming);

    // It ends by itself (the hub's stop timer: duration + 5 s) ...
    r.secs(modebsup::kWarmupS + 6);
    EXPECT_FALSE(r.rol.mode_test_active());
    EXPECT_EQ(r.rol.modeBSupervisor().phase(), modebsup::Phase::Verifying);

    // ... and the node's own announcement that it is promoted ends the story.
    r.rol.notePhaseReportForTest(/*crystal*/ 2, 100, 200, 12, 0, /*node_timed_rx=*/true);
    r.secs(2 * modebsup::kTickS);
    EXPECT_EQ(r.rol.modeBSupervisor().phase(), modebsup::Phase::Idle);
    EXPECT_EQ(r.rol.modeBSupervisor().failures(), 0u);

    r.secs(1200);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 1u) << "a promoted node is not warmed up again";
}

TEST(ModeBListener, ANodeThatIsAlreadyPromotedIsNeverWarmedUp) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    // The GridSync ack carries the node's PhaseReport (dispatch_payload_).
    r.rol.notePhaseReportForTest(2, 100, 200, 12, 0, /*node_timed_rx=*/true);
    r.secs(400);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u);
    EXPECT_FALSE(r.rol.mode_test_active());
}

// NODE REBOOT / RELOGIN -> warm-up again, with the backoff reset
TEST(ModeBListener, ANodeRebootAfterAFailedWarmupDropsTheBackoffAndWarmsUpAgain) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    ASSERT_TRUE(r.untilFailures(1, modebsup::kWarmupS + modebsup::kVerifyGraceS + 30))
        << "the node never reported Mode B: the attempt fails";
    ASSERT_EQ(r.rol.mbs_warmups_started_, 1u);

    // The node reboots: a fresh REGISTER, then login.
    auto reg = real_helpers::serialize_register(kMacRol2);
    r.rol.set_response(reg.data(), reg.size());
    // The session is confirmed ~800 ms later, and the grid is published 1250 ms
    // after that. In between, the OLD acknowledgement must not count: the node
    // has rebooted and holds no grid.
    proto_sim_timer_advance_us(900 * 1000);
    r.clock.tick(900);
    EXPECT_FALSE(r.rol.gridSyncAwaitingAck()) << "precondition: before the D1 publish";
    EXPECT_FALSE(r.rol.mbs_grid_acked_()) << "a reboot voids the grid acknowledgement";
    r.secs(4);
    EXPECT_EQ(r.rol.modeBSupervisor().failures(), 0u)
        << "the login that follows the REGISTER forgets the backoff";
    // The D1 path re-publishes the grid at the confirmed session; ack it.
    ASSERT_TRUE(r.rol.gridSyncAwaitingAck());
    r.ackGrid();
    // Well inside the 2-minute backoff the failed attempt would have imposed.
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 2u);
}

// HUB REBOOT: the switch restores ON before the radio is up.
TEST(ModeBListener, ARestoredSwitchSendsNothingUntilTheNodeHasASessionThenWarmsItUp) {
    ensure_psa_ready();
    ModeBRig r;
    // Component order: the template switches (798) run before the listener's
    // setup() (600) and the tracker's (300).
    r.tracker.setup_done = false;
    r.rol.enable_optimistic_single_shot(true);
    r.rol.enable_timed_mode(true);
    EXPECT_TRUE(r.rol.timed_mode_enabled());
    EXPECT_TRUE(r.rol.grid_aligned());
    EXPECT_FALSE(r.rol.gridSyncAwaitingAck()) << "no plaintext GridSync into a radio that is not up";
    EXPECT_EQ(r.radio.hub_to_node_frames().size(), 0u);

    r.rol.setup();      // sends the startup broadcast demote
    EXPECT_TRUE(r.rol.timed_mode_enabled()) << "setup() must not undo what the switch restored";
    EXPECT_TRUE(r.rol.optimistic_single_shot());
    r.tracker.startGrid();      // LORATracker::setup() does this ...
    r.tracker.setup_done = true;   // ... and finishes before any node can log in

    r.session();        // the node logs in
    EXPECT_TRUE(r.rol.gridSyncAwaitingAck()) << "the grid is published at the first confirmed session";
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0)
        << "and the supervisor then puts the node back into Mode B";
    EXPECT_EQ(r.rol.mbs_warmups_started_, 1u);
}

// A FAILED WARM-UP -> 2, 5, 15 min
TEST(ModeBListener, FailedWarmupsAreRetriedOnTheBackoffSchedule) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    ASSERT_TRUE(r.untilFailures(1, 200));

    r.secs(110);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 1u) << "inside the 2-minute backoff";
    ASSERT_GE(r.untilWarmup(30), 0);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 2u) << "after it";

    ASSERT_TRUE(r.untilFailures(2, 200));
    r.secs(290);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 2u) << "inside the 5-minute backoff";
    ASSERT_GE(r.untilWarmup(30), 0);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 3u);
}

// COVER OP PENDING -> the warm-up yields
TEST(ModeBListener, ANodeWithACoverOpInFlightIsNotWarmedUp) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    auto &op = static_cast<TrackedOpProbe &>(r.rol);
    op.dlv_slot_for_test(esphome::lora_tracker::CH_CONTROL).awaiting_ack = true;                 // a command nobody has acked yet
    r.secs(modebsup::kGridSettleS + modebsup::kJitterMaxS + 30);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u) << "the cover op owns the node";
    op.dlv_slot_for_test(esphome::lora_tracker::CH_CONTROL).awaiting_ack = false;                // acked
    ASSERT_GE(r.untilWarmup(modebsup::kJitterMaxS + 20), 0);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 1u);
}

TEST(ModeBListener, ACoverOpIssuedDuringTheWarmupAbortsItAndIsStillSent) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    r.secs(5);
    ASSERT_TRUE(r.rol.mode_test_active());

    const size_t frames_before = r.radio.hub_to_node_frames().size();
    r.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_OPEN, 0.0f);
    auto &op = static_cast<TrackedOpProbe &>(r.rol);
    EXPECT_TRUE(op.ctl().awaiting_ack) << "the cover op went out as always";
    EXPECT_GT(r.radio.hub_to_node_frames().size(), frames_before);
    EXPECT_FALSE(r.rol.mode_test_active()) << "the marks stopped the moment the op was issued";
    EXPECT_EQ(r.rol.modeBSupervisor().failures(), 0u) << "yielding is not a failed warm-up";
    EXPECT_EQ(r.rol.modeBSupervisor().phase(), modebsup::Phase::Idle);

    deliverAck(r.rol, op.ctl().last_fcnt);
    EXPECT_FALSE(op.ctl().awaiting_ack);
    EXPECT_FALSE(P(r.rol).command_failed_) << "the warm-up never costs a command";

    // It tries again after the yield delay.
    r.secs(modebsup::kYieldRetryS - 6);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 1u);
    ASSERT_GE(r.untilWarmup(modebsup::kJitterMaxS + 20), 0);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 2u);
}

// THE MODETEST REPORT ALONE (the node's mode-change announcement lost or late)
TEST(ModeBListener, AReportShowingModeBWindowsEndsTheVerification) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    r.secs(modebsup::kWarmupS + 6);
    ASSERT_EQ(r.rol.modeBSupervisor().phase(), modebsup::Phase::Verifying);

    // An OLD report (from before this warm-up) must not count ...
    EXPECT_FALSE(r.rol.mbs_report_fresh_());
    // ... the warm-up's own must.
    auto &sum = P(r.rol).mode_test_.summary_for_test();
    sum.valid = true; sum.mode = 2; sum.elapsed_s = 60; sum.windows_armed = 38; sum.windows_hit = 38;
    EXPECT_TRUE(r.rol.mbs_report_fresh_());
    r.secs(2 * modebsup::kTickS);
    EXPECT_EQ(r.rol.modeBSupervisor().phase(), modebsup::Phase::Idle);
    EXPECT_EQ(r.rol.modeBSupervisor().failures(), 0u);
}

TEST(ModeBListener, AReportFromAModeARunDoesNotCount) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    auto &sum = P(r.rol).mode_test_.summary_for_test();
    sum.valid = true; sum.mode = 1; sum.elapsed_s = 60; sum.windows_armed = 0; sum.windows_hit = 0;
    EXPECT_FALSE(r.rol.mbs_report_fresh_()) << "mode=2 windows 0/0 and Mode A runs are not promotions";
    sum.mode = 2;
    EXPECT_FALSE(r.rol.mbs_report_fresh_()) << "timed RX enabled but never active (windows 0/0)";
}

// SWITCH OFF AGAIN: supervision ends at once
TEST(ModeBListener, SwitchingTimedModeOffEndsTheSupervision) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    r.secs(20);
    r.rol.enable_timed_mode(false);
    r.secs(900);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u);
    EXPECT_FALSE(r.rol.mode_test_active());
    EXPECT_EQ(r.rol.modeBSupervisor().phase(), modebsup::Phase::Idle);
}

TEST(ModeBListener, SwitchingOffDuringAWarmupStopsTheMarksAtOnce) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    r.rol.enable_timed_mode(false);
    EXPECT_FALSE(r.rol.mode_test_active());
    EXPECT_EQ(r.rol.modeBSupervisor().phase(), modebsup::Phase::Idle);
}

// MODE A / AUTO MODE / SWITCH OFF: untouched
TEST(ModeBListener, ANodeWithTimedModeOffIsNeverTouched) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.secs(900);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u);
    EXPECT_FALSE(r.rol.mode_test_active());
    EXPECT_EQ(r.rol.modeBSupervisor().phase(), modebsup::Phase::Idle);
}

TEST(ModeBListener, AnAutoModeNodeIsNeverTouchedEvenWithTimedModeOn) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    r.rol.node_mode_ = (uint32_t) NODE_MODE__MODE_AUTO;   // it reports it runs on a schedule
    r.secs(900);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u);
    EXPECT_FALSE(r.rol.mode_test_active());
}

TEST(ModeBListener, ASleepingNodeIsNotWarmedUp) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    // Told to sleep AFTER it was last heard: the 23:00 nightly sleep.
    r.rol.last_sleep_epoch_ = kModeBNow + 10;
    r.rol.last_heard_epoch_ = kModeBNow;
    ASSERT_FALSE(P(r.rol).is_node_awake_());
    r.secs(900);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u);
}

// A MANUAL TEST on the node is somebody's measurement: left alone
TEST(ModeBListener, AManualModeTestIsNeverStartedOverOrTakenOver) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    r.rol.start_mode_test(900, 1500, 2, 1, true, true, false, true);   // the operator's button
    ASSERT_TRUE(r.rol.mode_test_active());
    ASSERT_FALSE(r.rol.mbs_owns_test_) << "a manual start is not the supervisor's";
    r.secs(400);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u);
    EXPECT_TRUE(r.rol.mode_test_active()) << "and the operator's test runs on";
}

TEST(ModeBListener, AnAutoModeFlaggedNodeIsNeverTouchedEvenIfItAnnouncesNothing) {
    ensure_psa_ready();
    ModeBRig r;
    r.rol.set_auto_mode_default(true);   // the YAML seed: no sysop is sent (set_auto_mode would send one)
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    r.rol.last_sleep_epoch_ = 0;
    r.rol.last_heard_epoch_ = kModeBNow;
    ASSERT_TRUE(P(r.rol).is_node_awake_()) << "precondition: only the auto-mode flag rules it out";
    ASSERT_TRUE(r.rol.get_auto_mode());
    r.secs(900);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u);
}

TEST(ModeBListener, AMacPingOnTheNodeIsNeverStartedOver) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    r.rol.start_mac_ping(900, 1100, true, 0);
    ASSERT_TRUE(r.rol.mac_ping_active());
    r.secs(300);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u) << "a MAC ping is somebody else's measurement";
    r.rol.stop_mac_ping();
}

TEST(ModeBListener, ANodeWithoutAConfirmedSessionIsNotWarmedUp) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    r.rol.login_state_for_test().confirmed = false;     // e.g. a login challenge in flight
    r.secs(900);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u);
}

// After a reboot the PREVIOUS report must not be believed.
TEST(ModeBListener, AStalePromotedFlagFromBeforeTheRebootIsNotBelieved) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    r.rol.notePhaseReportForTest(2, 100, 200, 12, 0, /*node_timed_rx=*/true);   // it WAS in Mode B
    ASSERT_TRUE(r.rol.hubBelief().node_timed_rx);

    auto reg = real_helpers::serialize_register(kMacRol2);   // ... and rebooted
    r.rol.set_response(reg.data(), reg.size());
    proto_sim_timer_advance_us(
        (int64_t) (esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 200) * 1000);
    r.clock.tick(esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 200);
    r.secs(3);
    ASSERT_TRUE(r.rol.gridSyncAwaitingAck());
    r.ackGrid();
    EXPECT_TRUE(r.rol.hubBelief().node_timed_rx) << "the flag itself survives a login ...";
    EXPECT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0)
        << "... but without a report since the reboot the node is not known to be promoted";
}

// THE COVER OP'S ABORT IS QUIET: no STOP burst in front of the command.
TEST(ModeBListener, TheWarmupAbortSendsNoStopFrameAheadOfTheCommandButOneAfterIt) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    r.secs(5);
    const size_t before = r.radio.hub_to_node_frames().size();
    r.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_OPEN, 0.0f);
    auto &op = static_cast<TrackedOpProbe &>(r.rol);
    const size_t after_op = r.radio.hub_to_node_frames().size();
    EXPECT_EQ(after_op - before, 1u) << "only the command itself: the stop is not in front of it";
    deliverAck(r.rol, op.ctl().last_fcnt);
    r.secs(5);
    EXPECT_EQ(r.radio.hub_to_node_frames().size() - after_op, 1u)
        << "the node is told to end its test, after the command had its turn";
}

// A SYSOP (OTA, sleep, ...) is a tracked op like a cover op: the warm-up gives way to it too.
TEST(ModeBListener, ASysopIssuedDuringTheWarmupAbortsItToo) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    r.rol.triggerOTA();
    EXPECT_FALSE(r.rol.mode_test_active()) << "the marks stopped the moment the sysop was issued";
    EXPECT_EQ(r.rol.modeBSupervisor().failures(), 0u);
    EXPECT_EQ(r.rol.modeBSupervisor().phase(), modebsup::Phase::Idle);
}

TEST(ModeBListener, TheDelayedStopIsNotSentIntoAnOperatorsTest) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    r.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_OPEN, 0.0f);
    auto &op = static_cast<TrackedOpProbe &>(r.rol);
    deliverAck(r.rol, op.ctl().last_fcnt);
    r.rol.start_mode_test(900, 1500, 2, 1, true, true, false, true);   // the operator, at once
    const size_t before = r.radio.hub_to_node_frames().size();
    r.secs(5);
    EXPECT_TRUE(r.rol.mode_test_active()) << "the operator's test is untouched";
    EXPECT_EQ(r.radio.hub_to_node_frames().size(), before) << "and no stop frame was aimed into it";
}

// ANY node's cover op briefly holds off the NEXT warm-up grant.
TEST(ModeBListener, AnOpOnOneNodeHoldsOffTheTokenForEveryone) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.secs(modebsup::kLoginHoldOffS);   // past the session's own LOGIN hold-off
    r.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_OPEN, 0.0f);
    auto &arb = LORAClient::mbs_arbiter_();
    const uint32_t now_s = r.rol.mbs_now_s_();
    ASSERT_TRUE(arb.request(77));
    EXPECT_FALSE(arb.granted(77, now_s)) << "a command was just issued";
    EXPECT_FALSE(arb.granted(77, now_s + modebsup::kOpHoldOffS - 1));
    EXPECT_TRUE(arb.granted(77, now_s + modebsup::kOpHoldOffS));
}

// Hardware check 2026-11-05 (flash d): node 2's Mode B warm-up started 1 s after
// node 1's onboarding gate was released as "node silent", while node 1's LOGIN
// challenge was still running; 60 s of marks every round leave no clear span for
// a placed LOGIN burst. Every LOGIN sent holds the next warm-up grant off.
TEST(ModeBListener, ALoginOnAnyNodeHoldsOffTheNextWarmupGrant) {
    ensure_psa_ready();
    ModeBRig r;
    r.rol.send_login();
    auto &arb = LORAClient::mbs_arbiter_();
    const uint32_t now_s = r.rol.mbs_now_s_();
    ASSERT_TRUE(arb.request(77));
    EXPECT_FALSE(arb.granted(77, now_s)) << "a LOGIN was just sent";
    EXPECT_FALSE(arb.granted(77, now_s + modebsup::kLoginHoldOffS - 1));
    EXPECT_TRUE(arb.granted(77, now_s + modebsup::kLoginHoldOffS));
}

TEST(ModeBListener, AHubWhoseGridAlignmentIsOffDoesNotRunMarks) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    r.rol.set_grid_aligned(false);
    r.secs(300);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u);
    r.rol.set_grid_aligned(true);
    EXPECT_GE(r.untilWarmup(modebsup::kJitterMaxS + 10), 0) << "and starts once the grid is back";
}

TEST(ModeBListener, ARepublishedGridVoidsTheAcknowledgement) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_TRUE(r.rol.mbs_grid_acked_());
    r.secs(10);
    r.rol.send_grid_sync(true);                 // e.g. the node asked for its grid again
    EXPECT_FALSE(r.rol.mbs_grid_acked_()) << "the node has not heard THIS one yet";
    r.ackGrid();
    EXPECT_TRUE(r.rol.mbs_grid_acked_());
}

TEST(ModeBListener, ANodeThatFallsAsleepMidWarmupHasItsMarksStopped) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    r.secs(5);
    ASSERT_TRUE(r.rol.mode_test_active());
    r.rol.last_sleep_epoch_ = kModeBNow + 10;   // told to sleep after it was last heard
    r.rol.last_heard_epoch_ = kModeBNow;
    ASSERT_FALSE(P(r.rol).is_node_awake_());
    r.secs(2 * modebsup::kTickS);
    EXPECT_FALSE(r.rol.mode_test_active()) << "no marks into a sleeping node";
    EXPECT_FALSE(LORAClient::mbs_arbiter_().held()) << "and the token is free";
    EXPECT_EQ(r.rol.modeBSupervisor().failures(), 0u);
}

TEST(ModeBListener, AnOperatorTakingOverMidWarmupEndsOurClaimAtOnce) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    ASSERT_TRUE(LORAClient::mbs_arbiter_().held());
    r.rol.start_mode_test(900, 1500, 2, 1, true, true, false, true);   // the operator's button
    r.secs(2 * modebsup::kTickS);
    EXPECT_EQ(r.rol.modeBSupervisor().phase(), modebsup::Phase::Verifying);
    EXPECT_FALSE(LORAClient::mbs_arbiter_().held()) << "the token is not held for somebody else's test";
}

// A report that was already there when the warm-up started is not evidence.
TEST(ModeBListener, AnOlderModeBReportDoesNotCountForThisWarmup) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    auto &sum = P(r.rol).mode_test_.summary_for_test();     // an operator's earlier run, Mode B and good
    sum.valid = true; sum.mode = 2; sum.elapsed_s = 300; sum.windows_armed = 190; sum.windows_hit = 190;
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    EXPECT_FALSE(r.rol.mbs_report_fresh_())
        << "the report that was already there must not end the verification";
    r.secs(modebsup::kWarmupS + 6);
    r.secs(2 * modebsup::kTickS);
    EXPECT_EQ(r.rol.modeBSupervisor().phase(), modebsup::Phase::Verifying)
        << "still waiting for THIS warm-up's own report";
    sum.elapsed_s = 60; sum.windows_armed = 38; sum.windows_hit = 37;       // the new one
    r.secs(2 * modebsup::kTickS);
    EXPECT_EQ(r.rol.modeBSupervisor().phase(), modebsup::Phase::Idle);
}

// TWO NODES WAKING TOGETHER: serialised, never overlapping
namespace {
struct SecondNode {
    LORAClient rol2;
    explicit SecondNode(ModeBRig &r) {
        rol2.set_name("rol2");
        rol2.set_short_address(19);
        rol2.set_subnet_address(2);
        rol2.set_sleep_duration(21600);
        rol2.set_address(0xE08CFE5F9EC5ULL);
        rol2.set_time(&r.time);
        r.tracker.register_client(&rol2);
        rol2.registered_ = true;
        rol2.enable_timed_mode(true);          // plaintext GridSync is fine for this test
        proto_sim_timer_advance_us(2000);
        deliverAck(rol2, AK(rol2).mac().acks.id[0]);
        rol2.login_state_for_test().confirmed = true;
        rol2.login_state_for_test().login_acked = true;
        rol2.note_node_heard_();
    }
};
}  // namespace

TEST(ModeBListener, TwoNodesThatWakeTogetherAreWarmedUpOneAfterTheOther) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    SecondNode b(r);
    ASSERT_TRUE(b.rol2.timed_mode_enabled());

    uint32_t overlap_s = 0;
    // 300 s: both warm-ups done, and inside the 2-minute backoff of the first
    // (nobody reports Mode B here, so the first would otherwise try again).
    for (uint32_t t = 0; t < 300; ++t) {
        if (r.rol.mode_test_active() && b.rol2.mode_test_active())
            ++overlap_s;
        r.secs(1);
    }
    EXPECT_EQ(overlap_s, 0u) << "never two warm-ups on the air at once";
    EXPECT_EQ(r.rol.mbs_warmups_started_, 1u);
    EXPECT_EQ(b.rol2.mbs_warmups_started_, 1u) << "the second node got its turn";
}

// OPTIMISTIC SINGLE SHOT: the switch's restore action is just this setter; it must
// take effect and survive setup().
TEST(ModeBListener, TheOptimisticSwitchRestoredBeforeSetupSurvivesSetup) {
    ensure_psa_ready();
    ModeBRig r;
    r.tracker.setup_done = false;
    r.rol.enable_optimistic_single_shot(true);       // template switch restore, priority 798
    ASSERT_TRUE(r.rol.optimistic_single_shot());
    r.rol.setup();                                   // listener setup, priority 600
    EXPECT_TRUE(r.rol.optimistic_single_shot()) << "setup() must not reset it";
    EXPECT_TRUE(r.rol.hubBelief().optimistic_single_shot) << "and it reaches the decision ladder";
    r.rol.enable_optimistic_single_shot(false);
    EXPECT_FALSE(r.rol.hubBelief().optimistic_single_shot);
}

// A hub reboot empties the learned ack-latency history; the 3 s default tail
// must be what a node with no history gets.
TEST(ModeBListener, WithNoAckLatencyHistoryTheWaitIsTheSafeDefault) {
    ensure_psa_ready();
    ModeBRig r;
    r.rol.enable_optimistic_single_shot(true);
    EXPECT_EQ(r.rol.ack_latency_for_test().count(0), 0u) << "RAM only: a hub reboot empties it";
    EXPECT_EQ(r.rol.ack_latency_for_test().tailMs(0), singleshotwait::kDefaultTailMs)
        << "no history -> the normal 3 s wait: nothing gained, nothing risked";
    EXPECT_EQ(singleshotwait::kDefaultTailMs, 3000u);
}

// ---------------------------------------------------------------------------
// The nightly sleep is a TRACKED sysop whose hub-side effects happen on the ACK
// (2026-10-11). Before: one raw unacked frame, state torn down before it was
// heard — on 2026-10-07 the nodes were back in 1.8 s / 3 min, and with Timed Mode
// ON the unaligned one-shot was missed by a node that listens only in its slot.
// ---------------------------------------------------------------------------
namespace {

struct SleepProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::ctl;
    using esphome::lora_tracker::LORAListener::ctl_cmd_;
    using esphome::lora_tracker::LORAListener::note_node_heard_;
    using esphome::lora_tracker::LORAListener::rtc_;
    using esphome::lora_tracker::LORAListener::login_slot_;
    using esphome::lora_tracker::LORAListener::confirm_session_;
    using esphome::lora_tracker::LORAListener::do_login_and_arm_retry_;
};
SleepProbe &SP(LORAClient &c) { return static_cast<SleepProbe &>(c); }

int countSleepFrames(real_helpers::RealHubHarness &h) {
    int n = 0;
    for (const auto &f : h.radio.hub_to_node_frames()) {
        auto m = proto_sim::as_op(f);
        if (m && m->cmd == proto_sim::LoraClientOperationMessage::Cmd::Sysop &&
            m->sysop == proto_sim::ClientOperation::CMD_SLEEP) ++n;
    }
    return n;
}

int countLoginFrames(real_helpers::RealHubHarness &h) {
    int n = 0;
    for (const auto &f : h.radio.hub_to_node_frames()) {
        auto m = proto_sim::as_op(f);
        if (m && m->cmd == proto_sim::LoraClientOperationMessage::Cmd::Login) ++n;
    }
    return n;
}

// A registered, logged-in, plaintext-session node at a known wall-clock time.
void sleepReady(real_helpers::RealHubHarness &h) {
    h.rol.registered_ = true;
    h.time.set_now(kModeBNow, /*valid=*/true);
    h.rol.login_state_for_test().login_acked = true;
    h.rol.login_state_for_test().pending_session_id = 0x1234;
}

// The node's CommandAck for the sleep in flight.
void ackSleep(real_helpers::RealHubHarness &h) {
    SP(h.rol).note_node_heard_();   // the ack is an uplink: uplink_accept_ notes it first
    deliverAck(h.rol, SP(h.rol).ctl().last_fcnt);
}

// Run the whole retry budget out: the first wait, then kOpMaxRetries more.
void exhaustRetries(real_helpers::RealHubHarness &h) {
    for (int i = 0; i < 6; ++i) h.clock.tick(3050);
}

}  // namespace

TEST(NightlySleep, GoesOutAsATrackedOpAndMutatesNothingUntilTheAck) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    std::vector<uint8_t> nvs;
    SP(h.rol).rtc_ = esphome::ESPPreferenceObject(&nvs);
    const size_t sends0 = h.tracker.sent_copies.size();

    h.rol.enterSleep();

    EXPECT_TRUE(h.rol.awaitingAck()) << "a tracked op, not a raw frame";
    EXPECT_EQ(SP(h.rol).ctl_cmd().sysop, (int32_t) CLIENT_OPERATION__CMD_SLEEP);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends0 + 1);
    EXPECT_EQ(countSleepFrames(h), 1);
    // ...and the hub's picture of the node is exactly what it was.
    EXPECT_EQ(h.rol.last_sleep_epoch_, 0u) << "no sleep is recorded before the node says so";
    EXPECT_TRUE(h.rol.login_acked()) << "the session is still live";
    EXPECT_EQ(h.rol.pending_session_id(), 0x1234u);
    esphome::lora_tracker::LORAClientRestoreState before{};
    ASSERT_TRUE(SP(h.rol).rtc_.load(&before));
    EXPECT_EQ(before.last_sleep_epoch, 0u) << "and nothing was persisted either";

    ackSleep(h);

    EXPECT_FALSE(h.rol.awaitingAck());
    EXPECT_FALSE(h.rol.commandFailed());
    EXPECT_EQ(h.rol.last_sleep_epoch_, (uint32_t) kModeBNow + 1)
        << "stamped at the ack, one second past the uplink that carried it";
    EXPECT_FALSE(h.rol.login_acked());
    EXPECT_EQ(h.rol.pending_session_id(), 0u);
    esphome::lora_tracker::LORAClientRestoreState after{};
    ASSERT_TRUE(SP(h.rol).rtc_.load(&after));
    EXPECT_EQ(after.last_sleep_epoch, (uint32_t) kModeBNow + 1) << "persisted on the ack";
}

TEST(NightlySleep, AnUnackedSleepIsRetransmittedWithTheSameMsgidAndStillRecordsNothing) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    h.rol.enterSleep();
    const uint32_t id    = SP(h.rol).ctl().last_fcnt;
    const size_t   sends = h.tracker.sent_copies.size();

    h.clock.tick(2000);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends) << "not before the ack deadline";
    h.clock.tick(1050);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends + 1) << "the 3 s retry";
    EXPECT_EQ(h.rol.opRetryCount(), 1u);
    EXPECT_EQ(SP(h.rol).ctl().last_fcnt, id) << "the retry IS the original command";
    EXPECT_EQ(h.rol.last_sleep_epoch_, 0u);
    EXPECT_TRUE(h.rol.login_acked());

    ackSleep(h);   // a late ack for the original still counts
    EXPECT_FALSE(h.rol.awaitingAck());
    EXPECT_EQ(h.rol.last_sleep_epoch_, (uint32_t) kModeBNow + 1);
}

// The same adaptive deadline and Rule 4 burst fallback as every other sysop.
TEST(NightlySleep, UsesTheAdaptiveFirstAckDeadlineAndTheBurstFallback) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.time.set_now(kModeBNow, /*valid=*/true);
    staleButOtherwiseGood(h);
    h.rol.enable_optimistic_single_shot(true);
    seedLatency(h, 1700);

    h.rol.enterSleep();
    ASSERT_EQ(h.tracker.last_copies, 1) << "one placed copy, like any other optimistic sysop";
    ASSERT_TRUE(h.rol.op_sent_optimistic_for_test());
    const uint32_t wait_ms = expectedWaitMs(h);
    ASSERT_GE(wait_ms, singleshotwait::kFloorTailMs);
    ASSERT_NE(wait_ms, 3000u) << "an ADAPTIVE deadline, not the flat 3 s";

    const size_t sends = h.tracker.sent_copies.size();
    h.clock.tick(wait_ms - 30);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends);
    EXPECT_EQ(h.rol.last_sleep_epoch_, 0u);
    h.clock.tick(60);
    ASSERT_EQ(h.tracker.sent_copies.size(), sends + 1) << "the burst fallback went out";
    EXPECT_NE(h.tracker.last_copies, 1);
    EXPECT_TRUE(h.rol.hubBelief().single_shot_unacked);
    EXPECT_EQ(h.rol.last_sleep_epoch_, 0u) << "a missed guess is not a sleep";

    ackSleep(h);
    EXPECT_NE(h.rol.last_sleep_epoch_, 0u);
}

// A promoted node, entitled to single shot, is addressed in its slot.
TEST(NightlySleep, ATimedModeNodeGetsTheSleepOnItsGridMarkNotAsAnUnalignedBurst) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.time.set_now(kModeBNow, /*valid=*/true);
    confirmedGrid(h);
    h.rol.node_fw_version_ = 10104;
    h.rol.notePhaseReportForTest(2, 500, 800, 8, 0, /*node_timed_rx=*/true);
    ASSERT_EQ(h.rol.txRefusalNow(), timedmode::TxRefusal::None);

    h.rol.enterSleep();

    EXPECT_EQ(h.tracker.last_copies, 1) << "single placed copy";
    EXPECT_GE(usToPlacedMark(h), 0) << "placed on the node's own mark";
    EXPECT_TRUE(h.rol.awaitingAck());
    EXPECT_EQ(countSleepFrames(h), 1);
}

TEST(NightlySleep, TheAckArmsTheLoginFallbackFromTheAckNotFromTheRequest) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    h.rol.set_sleep_duration(60);
    SP(h.rol).login_slot_ = 3;               // a node that is not first in YAML order
    h.rol.enterSleep();
    h.clock.tick(5000);                       // the ack takes a while
    ASSERT_EQ(countLoginFrames(h), 0);
    ackSleep(h);
    const int logins0 = countLoginFrames(h);

    const uint32_t delay_ms = 60u * 1000u + 5000u + (uint32_t) SP(h.rol).login_slot_ * 3000u;
    h.clock.tick(delay_ms - 1);
    EXPECT_EQ(countLoginFrames(h), logins0) << "one ms shy of sleep + boot margin + stagger";
    h.clock.tick(2);
    EXPECT_EQ(countLoginFrames(h), logins0 + 1) << "the fallback login, exactly then";
}

TEST(NightlySleep, WithoutAnAckNoLoginFallbackIsEverArmed) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    h.rol.set_sleep_duration(60);
    h.rol.login_state_for_test().confirmed = true;
    h.rol.enterSleep();
    exhaustRetries(h);
    const int logins = countLoginFrames(h);
    h.clock.tick(200'000);
    EXPECT_EQ(countLoginFrames(h), logins) << "no sleep happened as far as the hub knows";
}

// RETRIES EXHAUSTED: the unconfirmed-sleep decision.
TEST(NightlySleep, ExhaustedRetriesKeepTheSessionAndRecordNoSleep) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    h.rol.login_state_for_test().confirmed = true;
    h.rol.enterSleep();
    const int logins0 = countLoginFrames(h);
    exhaustRetries(h);

    EXPECT_FALSE(h.rol.awaitingAck()) << "the budget is spent";
    EXPECT_TRUE(h.rol.commandFailed()) << "visible in Home Assistant";
    EXPECT_TRUE(SP(h.rol).ctl_cmd().sleep_unconfirmed);
    // The teardown "Command failed after retries - clearing session" is NOT applied.
    EXPECT_TRUE(h.rol.session_confirmed()) << "the session is kept";
    EXPECT_TRUE(h.rol.login_acked());
    EXPECT_EQ(h.rol.pending_session_id(), 0x1234u);
    EXPECT_EQ(countLoginFrames(h), logins0) << "and no forced re-login is sent into the night";
    EXPECT_EQ(h.rol.last_sleep_epoch_, 0u) << "a sleep nobody confirmed is not recorded";
}

TEST(NightlySleep, TheNextUplinkFromTheNodeSettlesAnUnconfirmedSleep) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    h.rol.enterSleep();
    exhaustRetries(h);
    ASSERT_TRUE(SP(h.rol).ctl_cmd().sleep_unconfirmed);
    ASSERT_TRUE(h.rol.commandFailed());

    SP(h.rol).note_node_heard_();

    EXPECT_FALSE(SP(h.rol).ctl_cmd().sleep_unconfirmed);
    EXPECT_FALSE(h.rol.commandFailed()) << "the alarm clears: the node is demonstrably there";
}

TEST(NightlySleep, HearingTheNodeDoesNotClearALaterCommandsFailure) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    h.rol.login_state_for_test().confirmed = true;
    h.rol.enterSleep();
    exhaustRetries(h);
    ASSERT_TRUE(SP(h.rol).ctl_cmd().sleep_unconfirmed);

    sendOpen(h);                    // a cover op replaces the sleep as the tracked op
    exhaustRetries(h);
    ASSERT_TRUE(h.rol.commandFailed()) << "the cover op failed on its own account";

    SP(h.rol).note_node_heard_();
    EXPECT_FALSE(SP(h.rol).ctl_cmd().sleep_unconfirmed);
    EXPECT_TRUE(h.rol.commandFailed()) << "that failure is the cover op's, not the sleep's";
}

TEST(NightlySleep, AnAutoModeNodeIsSkippedExactlyAsBefore) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    h.rol.set_auto_mode_default(true);
    const size_t sends = h.tracker.sent_copies.size();

    h.rol.enterSleep();
    h.clock.tick(30'000);

    EXPECT_FALSE(h.rol.awaitingAck());
    EXPECT_EQ(h.tracker.sent_copies.size(), sends) << "nothing is sent";
    EXPECT_EQ(h.rol.last_sleep_epoch_, 0u);
    EXPECT_TRUE(h.rol.login_acked()) << "the session is not discarded";
    EXPECT_EQ(h.rol.pending_session_id(), 0x1234u);
}

TEST(NightlySleep, ASecondRequestWhileOneIsPendingChangesNothing) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    h.rol.enterSleep();
    const size_t   sends = h.tracker.sent_copies.size();
    const uint32_t gen   = SP(h.rol).ctl_cmd().generation;
    const uint32_t id    = SP(h.rol).ctl().last_fcnt;

    h.rol.enterSleep();

    EXPECT_EQ(h.tracker.sent_copies.size(), sends) << "no second command";
    EXPECT_EQ(SP(h.rol).ctl_cmd().generation, gen) << "the first is not superseded";
    EXPECT_EQ(SP(h.rol).ctl().last_fcnt, id);

    ackSleep(h);
    ASSERT_FALSE(h.rol.awaitingAck());
    h.rol.enterSleep();                 // a request AFTER the ack is a fresh one
    EXPECT_TRUE(h.rol.awaitingAck());
    EXPECT_GT(h.tracker.sent_copies.size(), sends);
}

// A sleep waiting for a session that does not come back is dropped, not sent late.
TEST(NightlySleep, ASleepDeferredBehindARelogin_IsDroppedAfterTheExpiryNotSentHoursLate) {
    using namespace real_helpers;
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    SP(r.rol).login_state_for_test().relogin_pending = true;            // the session is being rebuilt
    const size_t frames = r.radio.hub_to_node_frames().size();

    r.rol.enterSleep();
    EXPECT_TRUE(SP(r.rol).ctl_cmd().deferred_until_login);
    EXPECT_EQ(r.radio.hub_to_node_frames().size(), frames) << "nothing in the clear";

    r.secs(170);
    EXPECT_TRUE(SP(r.rol).ctl_cmd().deferred_until_login) << "still within the expiry";
    r.secs(20);
    EXPECT_FALSE(SP(r.rol).ctl_cmd().deferred_until_login) << "expired";
    EXPECT_TRUE(SP(r.rol).ctl_cmd().sleep_unconfirmed);
    EXPECT_TRUE(r.rol.commandFailed());

    SP(r.rol).confirm_session_();                 // the node finally comes back
    EXPECT_EQ(r.radio.hub_to_node_frames().size(), frames) << "the stale sleep is not sent";
    EXPECT_FALSE(r.rol.awaitingAck());
}

TEST(NightlySleep, ASleepDeferredBehindARelogin_IsSentWhenTheSessionReturnsInTime) {
    using namespace real_helpers;
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    SP(r.rol).login_state_for_test().relogin_pending = true;
    r.rol.enterSleep();
    r.secs(175);                                  // 5 s before the expiry

    SP(r.rol).confirm_session_();
    EXPECT_TRUE(r.rol.awaitingAck()) << "sent from confirm_session_()";
    EXPECT_FALSE(SP(r.rol).ctl_cmd().deferred_until_login);

    r.secs(6);                                    // the expiry timer fires meanwhile
    EXPECT_TRUE(r.rol.awaitingAck()) << "the expiry does not kill a sleep that is being retried";
    EXPECT_FALSE(SP(r.rol).ctl_cmd().sleep_unconfirmed);
    deliverAck(r.rol, SP(r.rol).ctl().last_fcnt);
    EXPECT_NE(r.rol.last_sleep_epoch_, 0u);
}

// TIMED MODE: the supervisor and the sleeping node.
TEST(NightlySleep, ASleepIssuedDuringAWarmupStopsItAndTheAckKeepsItOff) {
    using namespace real_helpers;
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    r.secs(5);
    ASSERT_TRUE(r.rol.mode_test_active());
    ASSERT_EQ(r.rol.mbs_warmups_started_, 1u);

    r.rol.enterSleep();
    EXPECT_FALSE(r.rol.mode_test_active()) << "the marks stop the moment the sleep is issued";
    EXPECT_EQ(r.rol.modeBSupervisor().failures(), 0u) << "yielding is not a failed warm-up";

    r.secs(3);
    deliverAck(r.rol, SP(r.rol).ctl().last_fcnt);
    ASSERT_FALSE(P(r.rol).is_node_awake_()) << "acked: the hub now models the node as asleep";
    r.secs(900);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 1u) << "no warm-up into a sleeping node";
    EXPECT_FALSE(r.rol.mode_test_active());
}

TEST(NightlySleep, AfterTheSleepTheNodesRebootBringsModeBBack) {
    using namespace real_helpers;
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    r.rol.notePhaseReportForTest(2, 100, 200, 12, 0, /*node_timed_rx=*/true);   // promoted
    r.rol.enterSleep();
    r.secs(3);
    deliverAck(r.rol, SP(r.rol).ctl().last_fcnt);
    r.secs(60);
    ASSERT_EQ(r.rol.mbs_warmups_started_, 0u);

    // The node wakes (a fresh REGISTER), logs in, takes the grid again.
    r.time.set_now(kModeBNow + 601, /*valid=*/true);   // ten minutes on: the test sleep
    auto reg = real_helpers::serialize_register(kMacRol2);
    r.rol.set_response(reg.data(), reg.size());
    proto_sim_timer_advance_us(
        (int64_t) (esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 200) * 1000);
    r.clock.tick(esphome::lora_tracker::LORAListener::kRegisterToLoginDelayMs + 200);
    r.secs(3);
    ASSERT_TRUE(r.rol.gridSyncAwaitingAck());
    r.ackGrid();
    EXPECT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0)
        << "the supervisor re-establishes Mode B once the node is back";
}

TEST(NightlySleep, ASecondRequestWhileTheFirstIsDeferredBehindARelogin_ChangesNothing) {
    using namespace real_helpers;
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    SP(r.rol).login_state_for_test().relogin_pending = true;
    r.rol.enterSleep();
    ASSERT_TRUE(SP(r.rol).ctl_cmd().deferred_until_login);
    const uint32_t gen = SP(r.rol).ctl_cmd().generation;

    r.rol.enterSleep();

    EXPECT_EQ(SP(r.rol).ctl_cmd().generation, gen) << "the deferred sleep is not re-issued";
}

TEST(NightlySleep, ASleepWhoseRetriesAreStuckBehindARelogin_IsGivenUpAtTheExpiry) {
    using namespace real_helpers;
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enterSleep();
    ASSERT_TRUE(r.rol.awaitingAck());
    SP(r.rol).login_state_for_test().relogin_pending = true;            // the session dies under it: retries defer

    r.secs(200);

    EXPECT_FALSE(r.rol.awaitingAck()) << "not retried into the afternoon";
    EXPECT_TRUE(SP(r.rol).ctl_cmd().sleep_unconfirmed);
    EXPECT_EQ(r.rol.last_sleep_epoch_, 0u);
}

TEST(NightlySleep, AnAckForAnyOtherTrackedOpRecordsNoSleep) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    h.rol.login_state_for_test().confirmed = true;
    h.rol.enterSleep();
    ackSleep(h);
    ASSERT_NE(h.rol.last_sleep_epoch_, 0u);
    h.rol.last_sleep_epoch_ = 0;                  // the node woke; the hub knows
    h.rol.login_state_for_test().login_acked = true;

    h.rol.triggerOTA();                           // a different SYSOP
    ackSleep(h);
    EXPECT_EQ(h.rol.last_sleep_epoch_, 0u) << "an OTA ack is not a sleep";
    EXPECT_TRUE(h.rol.login_acked());

    sendOpen(h);                                  // and a COVER op, with sysop still CMD_OTA
    ackSleep(h);
    EXPECT_EQ(h.rol.last_sleep_epoch_, 0u);
    EXPECT_TRUE(h.rol.login_acked());
}

TEST(NightlySleep, AnAckedCoverOpAfterASleepIsNotASleepEither) {
    // sysop keeps its last value; only kind says whether it is live.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    h.rol.login_state_for_test().confirmed = true;
    h.rol.enterSleep();
    ackSleep(h);
    h.rol.last_sleep_epoch_ = 0;
    h.rol.login_state_for_test().login_acked = true;

    sendOpen(h);                                  // sysop is still CMD_SLEEP
    ackSleep(h);

    EXPECT_EQ(h.rol.last_sleep_epoch_, 0u) << "a cover op's ack must not replay the sleep";
    EXPECT_TRUE(h.rol.login_acked());
}

TEST(NightlySleep, WithoutAValidClockTheSleepIsStillAckedAndTheFallbackStillArmed) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    h.time.set_now(kModeBNow, /*valid=*/false);
    h.rol.set_sleep_duration(60);
    h.rol.enterSleep();
    ackSleep(h);

    EXPECT_EQ(h.rol.last_sleep_epoch_, 0u) << "no clock, no timestamp (as before)";
    EXPECT_FALSE(h.rol.login_acked()) << "but the session still ends";
    const int logins0 = countLoginFrames(h);
    h.clock.tick(60u * 1000u + 5000u + 100u);
    EXPECT_EQ(countLoginFrames(h), logins0 + 1);
}

TEST(NightlySleep, ANewSleepAckedAfterAnUnconfirmedOneClearsTheUnconfirmedFlag) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    h.rol.enterSleep();
    exhaustRetries(h);
    ASSERT_TRUE(SP(h.rol).ctl_cmd().sleep_unconfirmed);

    h.rol.enterSleep();                           // the operator tries again
    ASSERT_TRUE(h.rol.awaitingAck()) << "an unconfirmed sleep does not block a new request";
    deliverAck(h.rol, SP(h.rol).ctl().last_fcnt);  // (no note_node_heard_: the flag is the ack's to clear)

    EXPECT_FALSE(SP(h.rol).ctl_cmd().sleep_unconfirmed);
    EXPECT_NE(h.rol.last_sleep_epoch_, 0u);
}

TEST(NightlySleep, AnAckedSleepCancelsALoginRetryThatWasAlreadyRunning) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    h.rol.set_sleep_duration(60);
    SP(h.rol).do_login_and_arm_retry_();          // a login challenge in flight, retry timer armed
    const int logins0 = countLoginFrames(h);
    ASSERT_GE(logins0, 1);
    SP(h.rol).login_state_for_test().relogin_pending = false;           // (the retry timer is what this test is about)
    h.rol.enterSleep();
    ASSERT_TRUE(h.rol.awaitingAck()) << "sent, not deferred";
    ackSleep(h);

    h.clock.tick(40'000);                         // well past the first retry, before the wake

    EXPECT_EQ(countLoginFrames(h), logins0) << "no login retry into a node that was just told to sleep";
}

// =============================================================================
// "Unified MAC delivery path" refactor, STEP 0: characterisation of what the
// delivery machinery does TODAY, for the cases the design review found
// unpinned. Every test here passes on the unmodified code. Tests whose name
// contains KnownBug pin behaviour that is WRONG and is scheduled to be fixed
// (step 3: schedule/GridSync retry ladders; step 5: one tracked command at a
// time, OTA at-most-once). When that step lands the KnownBug test is expected
// to FAIL on purpose and must be rewritten to assert the fixed behaviour.
// (Step 5 has landed: the OneSlot and OtaRepack KnownBug tests were rewritten
// as ControlQueue.* and OtaRepack.* tests asserting the fixed behaviour.)
// =============================================================================
namespace {

struct DlvProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::ctl;
    using esphome::lora_tracker::LORAListener::ctl_cmd_;
    using esphome::lora_tracker::LORAListener::clearSessionKeys_;
    using esphome::lora_tracker::LORAListener::confirm_session_;
    using esphome::lora_tracker::LORAListener::sleep_op_in_flight_;
    using TrackedOpKind = esphome::lora_tracker::LORAListener::TrackedOpKind;
};
DlvProbe &DP(real_helpers::RealHubHarness &h) { return static_cast<DlvProbe &>(h.rol); }

using OpCmd = proto_sim::LoraClientOperationMessage::Cmd;

// msgids of every plaintext hub->node frame of one kind, in air order.
std::vector<uint32_t> msgidsOf(real_helpers::RealHubHarness &h, OpCmd cmd) {
    std::vector<uint32_t> ids;
    for (const auto &f : h.radio.hub_to_node_frames()) {
        auto m = proto_sim::as_op(f);
        if (m && m->cmd == cmd) ids.push_back(m->header.msgId);
    }
    return ids;
}

std::vector<uint32_t> sysopMsgids(real_helpers::RealHubHarness &h, proto_sim::ClientOperation op) {
    std::vector<uint32_t> ids;
    for (const auto &f : h.radio.hub_to_node_frames()) {
        auto m = proto_sim::as_op(f);
        if (m && m->cmd == OpCmd::Sysop && m->sysop == op) ids.push_back(m->header.msgId);
    }
    return ids;
}

constexpr uint32_t kSchedStepMs = esphome::lora_tracker::LORAListener::kSchedRetryMs + 50;

// A registered node with a plaintext session and a schedule the node does not hold.
void schedReady(real_helpers::RealHubHarness &h) {
    h.rol.registered_ = true;
    h.rol.node_sched_version_ = h.rol.schedule_version() ^ 1u;
}

}  // namespace

// (a) The ScheduleConfig ladder: the first push plus kSchedMaxRetries resends,
// each a FRESH frame (new msgid), then a WARNING and silence. Giving up keeps the
// session, and every msgid of the ladder stays on record.
TEST(SchedPush, TheLadderIsOnePushPlusKSchedMaxRetriesResendsThenItGivesUpAndKeepsTheSession) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    schedReady(h);
    h.rol.login_state_for_test().confirmed = false;
    h.rol.send_schedule_config();
    ASSERT_EQ(msgidsOf(h, OpCmd::Schedule).size(), 1u);

    for (int i = 0; i < 12; ++i) h.clock.tick(kSchedStepMs);

    const auto ids = msgidsOf(h, OpCmd::Schedule);
    ASSERT_EQ(ids.size(), 1u + LORAClient::kSchedMaxRetries) << "first push + the counted resends";
    for (size_t i = 1; i < ids.size(); ++i)
        EXPECT_GT(ids[i], ids[i - 1]) << "every resend is a new frame with a new msgid";
    EXPECT_FALSE(AK(h.rol).cfg().awaiting_ack) << "the ladder is spent";
    EXPECT_EQ(h.rol.schedulePushFcnt(), ids.back()) << "the latest msgid is kept after giving up";
    EXPECT_NE(h.rol.node_sched_version_, h.rol.schedule_version()) << "the node never confirmed";
    // A failed schedule push never tears the session down.
    EXPECT_FALSE(h.rol.commandFailed());
    EXPECT_FALSE(DP(h).relogin_pending());
    EXPECT_EQ(msgidsOf(h, OpCmd::Login).size(), 0u) << "no forced re-login";
}

// A failed push must also leave a CONFIRMED session alone: this is the half the
// plaintext ladder above cannot see (FailRelogin clears session_confirmed_).
TEST(SchedPush, AFailedPushLeavesAConfirmedSessionConfirmed) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    ASSERT_TRUE(r.rol.session_confirmed()) << "precondition";
    const size_t logins0 = msgidsOf(r, OpCmd::Login).size();
    r.rol.node_sched_version_ = r.rol.schedule_version() ^ 1u;
    r.rol.send_schedule_config();
    ASSERT_TRUE(AK(r.rol).cfg().awaiting_ack);
    r.secs(60);                                    // far past the whole ladder
    EXPECT_FALSE(AK(r.rol).cfg().awaiting_ack) << "the ladder ran out";
    EXPECT_TRUE(r.rol.session_confirmed()) << "and the session was left alone";
    EXPECT_FALSE(DP(r).relogin_pending());
    EXPECT_EQ(msgidsOf(r, OpCmd::Login).size(), logins0) << "no re-login";
}

// The retry budget is per REQUEST. After the ladder is spent, a NEW push (a fresh
// HA edit, the next beacon) gets a whole ladder of its own.
TEST(SchedPush, ANewPushAfterTheLadderIsSpentGetsAFullFreshLadder) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    schedReady(h);
    h.rol.send_schedule_config();
    for (int i = 0; i < 12; ++i) h.clock.tick(kSchedStepMs);
    ASSERT_FALSE(AK(h.rol).cfg().awaiting_ack);
    const size_t before = msgidsOf(h, OpCmd::Schedule).size();
    ASSERT_EQ(before, 1u + LORAClient::kSchedMaxRetries);

    h.rol.send_schedule_config();            // a NEW push
    EXPECT_EQ(msgidsOf(h, OpCmd::Schedule).size(), before + 1);
    EXPECT_TRUE(AK(h.rol).cfg().awaiting_ack);
    EXPECT_EQ(AK(h.rol).cfg().retry_count, 0) << "the new request starts with an unspent budget";
    for (int i = 0; i < 12; ++i) h.clock.tick(kSchedStepMs);

    EXPECT_EQ(msgidsOf(h, OpCmd::Schedule).size(), before + 1u + LORAClient::kSchedMaxRetries)
        << "the second push gets its own first send and every resend";
    EXPECT_FALSE(AK(h.rol).cfg().awaiting_ack);
}

// The ack of the LATEST attempt resets everything.
TEST(SchedPush, AnAckOfTheLatestAttemptClearsTheLadderAndAllowsAFullOneNextTime) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    schedReady(h);
    h.rol.send_schedule_config();
    h.clock.tick(kSchedStepMs);                       // one resend
    ASSERT_EQ(AK(h.rol).cfg().retry_count, 1);
    deliverAck(h.rol, h.rol.schedulePushFcnt());
    EXPECT_EQ(h.rol.schedulePushFcnt(), 0u);
    EXPECT_EQ(AK(h.rol).cfg().retry_count, 0);
    EXPECT_FALSE(AK(h.rol).cfg().awaiting_ack);
    EXPECT_EQ(h.rol.node_sched_version_, h.rol.schedule_version());
    const size_t sent = msgidsOf(h, OpCmd::Schedule).size();
    h.clock.tick(3 * kSchedStepMs);
    EXPECT_EQ(msgidsOf(h, OpCmd::Schedule).size(), sent) << "the ack cancelled the retry timer";

    const size_t before = msgidsOf(h, OpCmd::Schedule).size();
    h.rol.node_sched_version_ ^= 1u;
    h.rol.send_schedule_config();
    for (int i = 0; i < 12; ++i) h.clock.tick(kSchedStepMs);
    EXPECT_EQ(msgidsOf(h, OpCmd::Schedule).size(), before + 1u + LORAClient::kSchedMaxRetries)
        << "after an ack the next push gets the whole ladder";
}

// (b) The node acks every copy it hears (and re-acks byte-identical retries), so
// the ack of an EARLIER attempt can arrive after a later one went out. Every msgid
// of the request is on record: it is recognised, the schedule is delivered, and
// the retries stop.
TEST(SchedPush, ALateAckForAnEarlierAttemptIsRecognisedAndEndsTheRetries) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    schedReady(h);
    esphome::binary_sensor::BinarySensor bs;
    h.rol.set_schedule_pending_binary_sensor(&bs);
    bs.publish_state(true);
    h.rol.send_schedule_config();
    h.clock.tick(kSchedStepMs);                       // the second attempt
    const auto ids = msgidsOf(h, OpCmd::Schedule);
    ASSERT_EQ(ids.size(), 2u);
    ASSERT_NE(ids[0], ids[1]);
    ASSERT_EQ(h.rol.schedulePushFcnt(), ids[1]);

    deliverAck(h.rol, ids[0]);                        // the node's ack of the FIRST copy, late

    EXPECT_EQ(h.rol.schedulePushFcnt(), 0u) << "delivered: nothing is awaited any more";
    EXPECT_FALSE(AK(h.rol).cfg().awaiting_ack);
    EXPECT_EQ(h.rol.node_sched_version_, h.rol.schedule_version());
    EXPECT_FALSE(bs.state) << "Schedule Pending clears";
    h.clock.tick(3 * kSchedStepMs);
    EXPECT_EQ(msgidsOf(h, OpCmd::Schedule).size(), 2u) << "and it is not resent again";
    deliverAck(h.rol, ids[1]);                        // the duplicate ack is harmless
    EXPECT_EQ(h.rol.node_sched_version_, h.rol.schedule_version());
}

// A late ack is still recognised AFTER the ladder was given up, and delivers it.
TEST(SchedPush, AnAckOfAnyAttemptOfASpentLadderStillDeliversTheSchedule) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    schedReady(h);
    h.rol.send_schedule_config();
    for (int i = 0; i < 12; ++i) h.clock.tick(kSchedStepMs);
    const auto ids = msgidsOf(h, OpCmd::Schedule);
    ASSERT_EQ(ids.size(), 1u + LORAClient::kSchedMaxRetries);
    ASSERT_FALSE(AK(h.rol).cfg().awaiting_ack);
    ASSERT_NE(h.rol.node_sched_version_, h.rol.schedule_version());

    deliverAck(h.rol, ids[1]);

    EXPECT_EQ(h.rol.node_sched_version_, h.rol.schedule_version());
    EXPECT_EQ(h.rol.schedulePushFcnt(), 0u);
}

// An ack names an attempt, and applies what THAT attempt carried. The schedule
// is edited while a push is in flight: the newer push replaces the old request,
// but the old attempt's ack is still recognised, applies the OLD version (the
// node holds that one) and leaves the newer attempt awaited.
TEST(SchedPush, ANewerScheduleSupersedesTheRequestButTheOldAckIdsStillCount) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    schedReady(h);
    esphome::binary_sensor::BinarySensor bs;
    h.rol.set_schedule_pending_binary_sensor(&bs);
    bs.publish_state(true);
    const uint32_t v1 = h.rol.schedule_version();
    h.rol.send_schedule_config();                     // attempt carrying v1
    h.clock.tick(2000);
    h.rol.set_checkin_interval(h.rol.checkin_interval_ + 60);   // the user edits the schedule
    const uint32_t v2 = h.rol.schedule_version();
    ASSERT_NE(v1, v2);
    h.rol.send_schedule_config();                     // supersedes: carries v2
    const auto ids = msgidsOf(h, OpCmd::Schedule);
    ASSERT_EQ(ids.size(), 2u);
    ASSERT_EQ(AK(h.rol).cfg().retry_count, 0) << "the newer request has a fresh budget";

    deliverAck(h.rol, ids[0]);                        // the node got the OLD one

    EXPECT_EQ(h.rol.node_sched_version_, v1) << "it holds what that attempt carried";
    EXPECT_TRUE(h.rol.schedule_pending()) << "but not the current schedule";
    EXPECT_TRUE(bs.state) << "so Schedule Pending stays on";
    EXPECT_TRUE(AK(h.rol).cfg().awaiting_ack) << "and the newer attempt is still awaited";
    EXPECT_EQ(h.rol.schedulePushFcnt(), ids[1]);

    deliverAck(h.rol, ids[1]);
    EXPECT_EQ(h.rol.node_sched_version_, v2);
    EXPECT_FALSE(h.rol.schedule_pending());
    EXPECT_FALSE(bs.state);
    EXPECT_FALSE(AK(h.rol).cfg().awaiting_ack);
    deliverAck(h.rol, ids[0]);                        // a duplicate of the OLD ack, after completion
    EXPECT_EQ(h.rol.node_sched_version_, v2) << "must not move the node back to the old version";
}

// A resend carries the LATEST schedule, not the one the ladder started with.
TEST(SchedPush, AResendIsRebuiltFromTheLatestSchedule) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    schedReady(h);
    h.rol.send_schedule_config();
    const uint32_t v1 = h.rol.schedule_version();
    h.rol.set_checkin_interval(h.rol.checkin_interval_ + 60);
    const uint32_t v2 = h.rol.schedule_version();
    ASSERT_NE(v1, v2);
    h.clock.tick(kSchedStepMs);                       // the resend, no new send_schedule_config call
    const auto ids = msgidsOf(h, OpCmd::Schedule);
    ASSERT_EQ(ids.size(), 2u);
    deliverAck(h.rol, ids[1]);
    EXPECT_EQ(h.rol.node_sched_version_, v2) << "the resend carried the edit";
}

// Replacing a request cancels the old one's timer: two ladders never run at once.
TEST(SchedPush, ASupersededRequestsTimerDoesNotFireAlongsideTheNewOne) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    schedReady(h);
    h.rol.send_schedule_config();                     // t = 0, would resend at 5000
    h.clock.tick(2000);
    h.rol.send_schedule_config();                     // t = 2000, resends at 7000
    ASSERT_EQ(msgidsOf(h, OpCmd::Schedule).size(), 2u);
    h.clock.tick(3100);                               // t = 5100: the OLD timer's moment
    EXPECT_EQ(msgidsOf(h, OpCmd::Schedule).size(), 2u) << "the superseded request's timer is gone";
    h.clock.tick(2000);                               // t = 7100
    EXPECT_EQ(msgidsOf(h, OpCmd::Schedule).size(), 3u) << "the new request's own resend";
}

// The ladder waits out a relogin without spending its budget.
TEST(SchedPush, AReloginInTheMiddleDefersTheResendAndChargesNothing) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    schedReady(h);
    h.rol.send_schedule_config();
    DP(h).login_state_for_test().relogin_pending = true;
    for (int i = 0; i < 6; ++i) h.clock.tick(kSchedStepMs);
    EXPECT_EQ(msgidsOf(h, OpCmd::Schedule).size(), 1u) << "nothing is sent into a rebuilt session";
    EXPECT_EQ(AK(h.rol).cfg().retry_count, 0) << "and nothing is charged";
    EXPECT_TRUE(AK(h.rol).cfg().awaiting_ack);
    DP(h).login_state_for_test().relogin_pending = false;
    h.clock.tick(kSchedStepMs);
    EXPECT_EQ(msgidsOf(h, OpCmd::Schedule).size(), 2u) << "the ladder resumes where it was";
    EXPECT_EQ(AK(h.rol).cfg().retry_count, 1);
}

// A new login restarts the msgid numbering, so ids on record would alias new ones:
// an ack for a number that now means something else must not apply a schedule.
TEST(SchedPush, ANewLoginForgetsTheIdsOnRecord) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    schedReady(h);
    h.rol.send_schedule_config();
    const uint32_t id = h.rol.schedulePushFcnt();
    ASSERT_NE(id, 0u);
    h.rol.send_login();
    EXPECT_EQ(h.rol.schedulePushFcnt(), 0u) << "the old numbering is gone";
    deliverAck(h.rol, id);
    EXPECT_NE(h.rol.node_sched_version_, h.rol.schedule_version()) << "an alias is not an ack";
    EXPECT_TRUE(AK(h.rol).cfg().awaiting_ack) << "but the request itself goes on";
}

// Two nodes pushing at once: separate listeners, separate slots, separate ladders.
TEST(SchedPush, TwoNodesPushingAtOnceDoNotShareState) {
    TwoNodeHub h(/*answer_1=*/false, /*answer_2=*/false);
    h.rol_1.node_sched_version_ = h.rol_1.schedule_version() ^ 1u;
    h.rol_2.node_sched_version_ = h.rol_2.schedule_version() ^ 1u;
    auto countTo = [&](uint32_t addr) {
        size_t n = 0;
        for (const auto &f : h.radio.hub_to_node_frames()) {
            auto m = proto_sim::as_op(f);
            if (m && m->cmd == OpCmd::Schedule && m->header.destAddress == addr) ++n;
        }
        return n;
    };
    h.rol_1.send_schedule_config();
    h.rol_2.send_schedule_config();
    ASSERT_EQ(countTo(17), 1u);
    ASSERT_EQ(countTo(18), 1u);
    const uint32_t id1 = h.rol_1.schedulePushFcnt();
    const uint32_t id2 = h.rol_2.schedulePushFcnt();
    ASSERT_NE(id1, 0u);
    ASSERT_NE(id2, 0u);

    deliverAck(h.rol_1, id1);                         // only node 17 answers
    EXPECT_FALSE(AK(h.rol_1).cfg().awaiting_ack);
    EXPECT_TRUE(AK(h.rol_2).cfg().awaiting_ack) << "node 18's push is untouched";
    EXPECT_NE(h.rol_2.node_sched_version_, h.rol_2.schedule_version());
    for (int i = 0; i < 12; ++i) h.clock.tick(kSchedStepMs);
    EXPECT_EQ(countTo(17), 1u) << "node 17 is done: no resends";
    EXPECT_EQ(countTo(18), 1u + LORAClient::kSchedMaxRetries) << "node 18 runs its whole ladder";
    EXPECT_EQ(h.rol_1.node_sched_version_, h.rol_1.schedule_version());
    EXPECT_NE(h.rol_2.node_sched_version_, h.rol_2.schedule_version());
}

// ---- the warm-up and a schedule push ---------------------------------------

// A schedule push in flight counts as busy: no warm-up starts into it, and one
// starts as soon as it is done.
TEST(SchedPush, NoModeBWarmUpStartsWhileAPushIsInFlightAndOneStartsAfter) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    AK(r.rol).pushInFlight(9, 0, r.rol.schedule_version());   // no timer: stays in flight
    r.secs(modebsup::kGridSettleS + modebsup::kJitterMaxS + 30);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u) << "the push owns the node";
    EXPECT_FALSE(r.rol.mode_test_active());
    r.rol.node_sched_version_ = r.rol.schedule_version() ^ 1u;
    deliverAck(r.rol, 9);                                     // delivered
    ASSERT_GE(r.untilWarmup(modebsup::kJitterMaxS + modebsup::kYieldRetryS + 20), 0);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 1u);
}

// A cover op parked behind a relogin is busy too (it will go out the moment the
// session is confirmed).
TEST(SchedPush, ACoverOpDeferredBehindAReloginCountsAsBusyForTheWarmUp) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    AK(r.rol).noPush();
    ASSERT_FALSE(AK(r.rol).delivery_busy_());
    static_cast<TrackedOpProbe &>(r.rol).ctl_cmd_.deferred_until_login = true;
    EXPECT_TRUE(AK(r.rol).delivery_busy_());
    r.secs(modebsup::kGridSettleS + modebsup::kJitterMaxS + 30);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u) << "the parked op owns the node";
}

// A GridSync in flight is busy too (the grid is not settled until it is acked).
TEST(SchedPush, AGridSyncInFlightCountsAsBusyForTheWarmUp) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    AK(r.rol).noPush();
    ASSERT_FALSE(AK(r.rol).delivery_busy_());
    AK(r.rol).gridInFlight({0x4321});
    EXPECT_TRUE(AK(r.rol).delivery_busy_());
    AK(r.rol).noGrid();
    EXPECT_FALSE(AK(r.rol).delivery_busy_());
}

// A warm-up already on the air when the push is issued is stopped for it: its marks
// would otherwise fight the 152 B frame for the same slots. Not a failed warm-up.
TEST(SchedPush, APushIssuedDuringAWarmUpStopsItAndIsStillSent) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    r.secs(5);
    ASSERT_TRUE(r.rol.mode_test_active());
    const size_t frames_before = r.radio.hub_to_node_frames().size();

    r.rol.send_schedule_config();

    EXPECT_GT(r.radio.hub_to_node_frames().size(), frames_before) << "the push went out";
    EXPECT_TRUE(AK(r.rol).cfg().awaiting_ack);
    EXPECT_FALSE(r.rol.mode_test_active()) << "the marks stopped the moment the push was issued";
    EXPECT_EQ(r.rol.modeBSupervisor().failures(), 0u) << "yielding is not a failed warm-up";
    EXPECT_EQ(r.rol.modeBSupervisor().phase(), modebsup::Phase::Idle);
}

// ...and only THIS node's: a schedule push is routine (every beacon of an auto-mode
// node) and must not postpone the other nodes' warm-ups the way a cover op does.
TEST(SchedPush, AScheduleUnlikeACoverOpDoesNotHoldOtherNodesWarmUpsOff) {
    ensure_psa_ready();
    {
        ModeBRig r;
        r.session();
        r.secs(modebsup::kLoginHoldOffS);   // past the session's own LOGIN hold-off
        r.rol.send_schedule_config();
        auto &arb = LORAClient::mbs_arbiter_();
        ASSERT_TRUE(arb.request(777));
        EXPECT_TRUE(arb.granted(777, r.rol.mbs_now_s_())) << "no hold-off after a schedule push";
    }
    {
        ModeBRig r;
        r.session();
        r.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_OPEN, 0.0f);
        auto &arb = LORAClient::mbs_arbiter_();
        ASSERT_TRUE(arb.request(777));
        EXPECT_FALSE(arb.granted(777, r.rol.mbs_now_s_())) << "(the cover op does hold off: the control)";
    }
}

// Mode A / auto mode: the push works the same and no warm-up is ever started.
TEST(SchedPush, AnAutoModeNodeIsPushedToAsAlwaysAndNeverWarmedUp) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.set_auto_mode_default(true);
    r.rol.enable_timed_mode(true);
    r.rol.node_sched_version_ = r.rol.schedule_version() ^ 1u;
    r.rol.send_schedule_config();
    ASSERT_TRUE(AK(r.rol).cfg().awaiting_ack);
    const uint32_t first_id = r.rol.schedulePushFcnt();
    r.secs(8);
    EXPECT_NE(r.rol.schedulePushFcnt(), first_id) << "the ladder is the same: a resend under a new id";
    deliverAck(r.rol, r.rol.schedulePushFcnt());
    EXPECT_EQ(r.rol.node_sched_version_, r.rol.schedule_version());
    r.secs(modebsup::kGridSettleS + modebsup::kJitterMaxS + 60);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u);
    EXPECT_FALSE(r.rol.mode_test_active());
}

// ---- the glue itself: a request that gives up with FailRelogin ----------------

namespace {
struct GlueProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::deliver_;
    using esphome::lora_tracker::LORAListener::cfg;
};
}  // namespace

namespace {
// S7: a test request's payload, framed through the delivery service's FrameFn
// (the service owns the header, the msgid and the pack).
bool frameASchedule(const esphome::lora_tracker::DeliveryRequest::FrameFn &frame) {
    ScheduleConfig sc = SCHEDULE_CONFIG__INIT;
    hubframes::Down op{};
    op.cmd_case = hubframes::DL_SCHEDULE;
    op.schedule = &sc;
    return frame(&op);
}
}  // namespace

TEST(DeliveryGlue, AFailReloginRequestClearsTheSessionAndLogsInAgainWhereAFailKeepOneDoesNot) {
    using namespace real_helpers;
    for (const bool relogin : {false, true}) {
        RealHubHarness h{18, kMacRol2};
        h.rol.registered_ = true;
        h.rol.login_state_for_test().confirmed = true;
        int failed = 0, built = 0;
        esphome::lora_tracker::DeliveryRequest req;
        req.what   = "test";
        req.policy = deliverypolicy::kSchedulePolicy;
        req.policy.max_retries = 1;
        req.policy.give_up = relogin ? deliverypolicy::GiveUpAction::FailRelogin
                                     : deliverypolicy::GiveUpAction::FailKeep;
        req.encode  = [&](bool, uint32_t *tag, const esphome::lora_tracker::DeliveryRequest::FrameFn &frame) {
            *tag = 5;
            ++built;
            return frameASchedule(frame);
        };
        req.on_fail = [&]() { ++failed; };
        static_cast<GlueProbe &>(h.rol).deliver_(esphome::lora_tracker::CH_CONFIG, std::move(req));
        for (int i = 0; i < 8; ++i) h.clock.tick(kSchedStepMs);
        EXPECT_EQ(built, 2) << "one send and max_retries=1 resend";
        EXPECT_EQ(failed, 1) << "on_fail runs once";
        EXPECT_FALSE(static_cast<GlueProbe &>(h.rol).cfg().awaiting_ack);
        EXPECT_EQ(h.rol.session_confirmed(), !relogin);
        EXPECT_EQ(msgidsOf(h, OpCmd::Login).size() > 0, relogin);
    }
}

TEST(DeliveryGlue, AFireRequestSendsOnceAndNeverWaitsForAnAck) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    int filled = 0, sent = 0;
    esphome::lora_tracker::DeliveryRequest req;
    req.what   = "test";
    req.policy = deliverypolicy::kSchedulePolicy;
    req.policy.mode = deliverypolicy::Mode::Fire;
    req.policy.shape = deliverypolicy::Shape::Bare;
    // A schedule-shaped payload: the mechanism owns header and msgid, the request the command.
    req.fill   = [&](hubframes::Down *op) {
        ++filled;
        static ScheduleConfig sc = SCHEDULE_CONFIG__INIT;
        op->cmd_case = hubframes::DL_SCHEDULE;
        op->schedule = &sc;
    };
    req.on_sent = [&](uint32_t) { ++sent; };
    static_cast<GlueProbe &>(h.rol).deliver_(esphome::lora_tracker::CH_CONFIG, std::move(req));
    EXPECT_EQ(filled, 1);
    EXPECT_EQ(sent, 1);
    EXPECT_FALSE(static_cast<GlueProbe &>(h.rol).cfg().awaiting_ack);
    for (int i = 0; i < 8; ++i) h.clock.tick(kSchedStepMs);
    EXPECT_EQ(filled, 1) << "never retried";
    EXPECT_EQ(sent, 1);
}

// A resend that fails to pack still spends its slot of the ladder: the request
// runs to its end (and fails) instead of hanging, awaited, forever.
TEST(DeliveryGlue, ARetryThatCannotBeBuiltStillRunsTheLadderToItsEnd) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    int built = 0, failed = 0;
    esphome::lora_tracker::DeliveryRequest req;
    req.what   = "test";
    req.policy = deliverypolicy::kSchedulePolicy;
    req.policy.max_retries = 2;
    req.encode  = [&](bool retry, uint32_t *tag, const esphome::lora_tracker::DeliveryRequest::FrameFn &frame) {
        ++built;
        *tag = 1;
        return retry ? false : frameASchedule(frame);   // a retry that cannot be built
    };
    req.on_fail = [&]() { ++failed; };
    static_cast<GlueProbe &>(h.rol).deliver_(esphome::lora_tracker::CH_CONFIG, std::move(req));
    ASSERT_TRUE(static_cast<GlueProbe &>(h.rol).cfg().awaiting_ack);
    for (int i = 0; i < 10; ++i) h.clock.tick(kSchedStepMs);
    EXPECT_EQ(built, 3) << "the send and both counted retries were attempted";
    EXPECT_EQ(failed, 1);
    EXPECT_FALSE(static_cast<GlueProbe &>(h.rol).cfg().awaiting_ack);
}

TEST(DeliveryGlue, ARequestThatCannotBeBuiltStartsNothing) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    int built = 0;
    esphome::lora_tracker::DeliveryRequest req;
    req.what   = "test";
    req.policy = deliverypolicy::kSchedulePolicy;
    req.encode = [&](bool, uint32_t *, const esphome::lora_tracker::DeliveryRequest::FrameFn &) {
        ++built;
        return false;   // nothing framed
    };
    static_cast<GlueProbe &>(h.rol).deliver_(esphome::lora_tracker::CH_CONFIG, std::move(req));
    EXPECT_FALSE(static_cast<GlueProbe &>(h.rol).cfg().awaiting_ack);
    for (int i = 0; i < 8; ++i) h.clock.tick(kSchedStepMs);
    EXPECT_EQ(built, 1) << "no timer, no ladder";
}

// (c) GridSync: the ladder is the first publish + kGridSyncMaxRepublishes
// re-publishes. Running out clears the wait; a late ack for ANY earlier publish
// is then unrecognised; a fresh publish starts a fresh ladder (this half works).
TEST(GridSyncLadder, RunningOutOfRepublishesClearsTheWaitAndALateAckIsIgnored) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    ASSERT_TRUE(h.rol.gridSyncAwaitingAck());
    const size_t sends0 = h.tracker.sent_copies.size();
    const uint32_t first = AK(h.rol).mac().acks.id[0];
    for (int i = 0; i < 12; ++i)
        h.clock.tick(LORAClient::kGridSyncRetryMs + 50);

    EXPECT_EQ(h.tracker.sent_copies.size() - sends0, (size_t) LORAClient::kGridSyncMaxRepublishes)
        << "exactly kGridSyncMaxRepublishes more GridSync frames, then silence";
    EXPECT_EQ(h.rol.gridSyncRepublishes(), LORAClient::kGridSyncMaxRepublishes);
    EXPECT_FALSE(h.rol.gridSyncAwaitingAck()) << "the wait is cleared: 'stays in Mode A until its next login'";

    const int64_t ack_us = h.rol.last_gridsync_ack_us_;
    deliverAck(h.rol, first);                          // late ack of the first publish
    EXPECT_EQ(h.rol.last_gridsync_ack_us_, ack_us) << "no longer recognised as a GridSync ack";
    EXPECT_FALSE(h.rol.gridSyncAwaitingAck());
}

TEST(GridSyncLadder, AFreshPublishAfterExhaustionStartsAFreshLadder) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    for (int i = 0; i < 12; ++i)
        h.clock.tick(LORAClient::kGridSyncRetryMs + 50);
    ASSERT_FALSE(h.rol.gridSyncAwaitingAck());
    ASSERT_EQ(h.rol.gridSyncRepublishes(), LORAClient::kGridSyncMaxRepublishes);

    const size_t sends0 = h.tracker.sent_copies.size();
    h.rol.send_grid_sync(true);
    EXPECT_TRUE(h.rol.gridSyncAwaitingAck());
    EXPECT_EQ(h.rol.gridSyncRepublishes(), 0) << "the counter restarts with a new wait";
    for (int i = 0; i < 12; ++i)
        h.clock.tick(LORAClient::kGridSyncRetryMs + 50);
    EXPECT_EQ(h.tracker.sent_copies.size() - sends0, 1u + LORAClient::kGridSyncMaxRepublishes);
}

TEST(GridSyncLadder, EveryPublishOfTheLadderIsAckableUntilTheWaitIsCleared) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    for (int i = 0; i < 3; ++i)
        h.clock.tick(LORAClient::kGridSyncRetryMs + 50);
    ASSERT_EQ(h.rol.gridSyncRepublishes(), 3);
    ASSERT_EQ(AK(h.rol).mac().acks.n, 4) << "four publishes are on record";
    const uint32_t third = AK(h.rol).mac().acks.id[2];
    deliverAck(h.rol, third);                          // an ack of a middle publish confirms the grid
    EXPECT_FALSE(h.rol.gridSyncAwaitingAck());
    const size_t sends = h.tracker.sent_copies.size();
    h.clock.tick(5 * LORAClient::kGridSyncRetryMs);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends) << "and the re-publishing stops";
}

// ---------------------------------------------------------------------------
// GridSync (enable) as the Mac channel's request on the generic delivery glue
// (step 4). The ladder, the frame and the log lines are today's; these pin what
// the migration must keep and what the glue now decides.
// ---------------------------------------------------------------------------
namespace {
struct PublishedGrid { uint32_t msgid; uint32_t txround; uint32_t txslot; };

// Every plaintext GridSync PUBLISH (enable = true) on the air, in air order, as
// the frame declared itself.
std::vector<PublishedGrid> publishedGrids(real_helpers::RealHubHarness &h) {
    std::vector<PublishedGrid> out;
    for (const auto &f : h.radio.hub_to_node_frames()) {
        RealDown *m = real_down_plain(f.bytes);
        if (m == nullptr) continue;
        if (m->cmd_case == hubframes::DL_GRIDSYNC &&
            m->gridsync != nullptr && m->gridsync->enable)
            out.push_back({m->header->fcnt, m->gridsync->txround, m->gridsync->txslot});
        delete m;
    }
    return out;
}

int occurrences(const std::string &hay, const std::string &needle) {
    int n = 0;
    for (size_t p = hay.find(needle); p != std::string::npos; p = hay.find(needle, p + 1)) ++n;
    return n;
}

constexpr uint32_t kGridStepMs = LORAClient::kGridSyncRetryMs + 50;
}  // namespace

TEST(GridSyncGlue, EveryRepublishRedeclaresTheCurrentPositionWhileTheAckIdSetAccumulates) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    for (int i = 0; i < 3; ++i) h.clock.tick(kGridStepMs);

    const auto g = publishedGrids(h);
    ASSERT_EQ(g.size(), 4u) << "the publish and three re-publishes, each a frame of its own";
    ASSERT_GE(h.tracker.sent_earliest_us.size(), 4u);
    const auto &e = h.tracker.sent_earliest_us;
    for (size_t i = 1; i < g.size(); ++i) {
        EXPECT_GT(g[i].msgid, g[i - 1].msgid) << "rebuilt under a fresh msgid, not the stored bytes";
        EXPECT_GT(g[i].txround, g[i - 1].txround)
            << "a re-publish declares the round it will occupy NOW; a stale one anchors the node wrong";
        EXPECT_EQ(g[i].txslot, g[0].txslot);
        EXPECT_GT(e[e.size() - 4 + i], e[e.size() - 4 + i - 1]) << "and is placed on a later mark";
    }
    for (size_t i = 0; i < g.size(); ++i)
        EXPECT_NE(e[e.size() - 4 + i], 0) << "every one is placed on a pre-planned mark";
    for (int c : h.tracker.sent_copies)
        EXPECT_EQ(c, h.tracker.defaultBurstCopies()) << "always the explicit full burst";
    const auto &acks = AK(h.rol).mac().acks;
    ASSERT_EQ(acks.n, 4) << "the ack-id set accumulates every publish";
    for (size_t i = 0; i < g.size(); ++i) EXPECT_EQ(acks.id[i], g[i].msgid);
}

TEST(GridSyncGlue, ALateAckForAnEarlierRepublishEndsTheLadderAndStampsTheAck) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    proto_sim_timer_reset();
    proto_sim_timer_advance_us(1000);   // esp_timer 0 reads as "never"
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    for (int i = 0; i < 2; ++i) h.clock.tick(kGridStepMs);
    ASSERT_EQ(h.rol.gridSyncRepublishes(), 2u);
    const uint32_t middle = AK(h.rol).mac().acks.id[1];
    ASSERT_EQ(h.rol.last_gridsync_ack_us_, 0);

    proto_sim_timer_advance_us(2000);   // the node answers after the frame was sent
    testing::internal::CaptureStderr();
    deliverAck(h.rol, middle);
    const std::string log = testing::internal::GetCapturedStderr();

    EXPECT_FALSE(h.rol.gridSyncAwaitingAck());
    EXPECT_NE(h.rol.last_gridsync_ack_us_, 0) << "the supervisor's 'acknowledged GridSync' stamp";
    EXPECT_TRUE(h.rol.mbs_grid_acked_()) << "and it is later than the last publish";
    EXPECT_EQ(h.rol.gridSyncRepublishes(), 2u);
    EXPECT_EQ(occurrences(log, "GridSync acknowledged (msgid=" + std::to_string(middle) +
                               ", 2 re-publishes)"), 1)
        << log;
    EXPECT_EQ(AK(h.rol).mac().acks.n, 0) << "the set is released with the ladder";

    const size_t sent = publishedGrids(h).size();
    h.clock.tick(5 * kGridStepMs);
    EXPECT_EQ(publishedGrids(h).size(), sent) << "the re-publishing stopped";
    const int64_t stamp = h.rol.last_gridsync_ack_us_;
    h.clock.tick(10);
    proto_sim_timer_advance_us(2000);
    deliverAck(h.rol, middle);
    EXPECT_EQ(h.rol.last_gridsync_ack_us_, stamp) << "a second ack of it is not a GridSync ack";
}

TEST(GridSyncGlue, AFreshPublishAfterExhaustionGetsAFullLadderAndOnlyItsOwnIdsAreRecognised) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    proto_sim_timer_reset();
    proto_sim_timer_advance_us(1000);   // esp_timer 0 reads as "never"
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    for (uint8_t i = 0; i < LORAClient::kGridSyncMaxRepublishes; ++i) h.clock.tick(kGridStepMs);
    ASSERT_EQ(AK(h.rol).mac().acks.n, 1 + LORAClient::kGridSyncMaxRepublishes);
    const uint32_t old_first = AK(h.rol).mac().acks.id[0];
    const uint32_t old_last  = AK(h.rol).mac().acks.id[LORAClient::kGridSyncMaxRepublishes];
    for (int i = 0; i < 4; ++i) h.clock.tick(kGridStepMs);
    ASSERT_FALSE(h.rol.gridSyncAwaitingAck()) << "the ladder is spent";
    EXPECT_EQ(AK(h.rol).mac().acks.n, 0) << "and its ids are dropped";

    const size_t sent = publishedGrids(h).size();
    h.rol.send_grid_sync(true);
    ASSERT_TRUE(h.rol.gridSyncAwaitingAck());
    EXPECT_EQ(h.rol.gridSyncRepublishes(), 0u);
    EXPECT_EQ(AK(h.rol).mac().retry_count, 0) << "an unspent budget";
    deliverAck(h.rol, old_first);
    deliverAck(h.rol, old_last);
    EXPECT_TRUE(h.rol.gridSyncAwaitingAck()) << "an id of the spent ladder is not this publish's";
    EXPECT_EQ(h.rol.last_gridsync_ack_us_, 0);

    for (uint8_t i = 0; i < LORAClient::kGridSyncMaxRepublishes; ++i) h.clock.tick(kGridStepMs);
    EXPECT_EQ(publishedGrids(h).size(), sent + 1u + LORAClient::kGridSyncMaxRepublishes)
        << "the full ladder again";
    const uint32_t mine = AK(h.rol).mac().acks.id[2];
    proto_sim_timer_advance_us(2000);
    deliverAck(h.rol, mine);
    EXPECT_FALSE(h.rol.gridSyncAwaitingAck());
    EXPECT_NE(h.rol.last_gridsync_ack_us_, 0);
}

TEST(GridSyncGlue, GivingUpLogsTheSameLinesAndKeepsTheSession) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    ASSERT_TRUE(r.rol.session_confirmed());
    const size_t logins0 = msgidsOf(r, OpCmd::Login).size();

    testing::internal::CaptureStderr();
    r.rol.enable_timed_mode(true);
    r.secs(60);
    const std::string log = testing::internal::GetCapturedStderr();

    EXPECT_EQ(occurrences(log, "GridSync PUBLISHED (slot"), 6) << "the publish and five re-publishes";
    for (unsigned k = 1; k <= LORAClient::kGridSyncMaxRepublishes; ++k)
        EXPECT_EQ(occurrences(log, "GridSync not acknowledged — re-publishing (" + std::to_string(k) +
                                   "/5)"), 1) << "re-publish " << k;
    EXPECT_EQ(occurrences(log, "GridSync not acknowledged after 5 re-publishes — "
                               "the node stays in Mode A until its next login"), 1) << log;
    EXPECT_EQ(occurrences(log, "clearing session"), 0) << "giving up does not tear the session down";
    EXPECT_FALSE(r.rol.gridSyncAwaitingAck());
    EXPECT_TRUE(r.rol.session_confirmed());
    EXPECT_FALSE(DP(r).relogin_pending());
    EXPECT_EQ(msgidsOf(r, OpCmd::Login).size(), logins0) << "and no login follows";
    EXPECT_EQ(r.rol.last_gridsync_ack_us_, 0);
}

TEST(GridSyncGlue, TheWarmUpWaitsForAGridSyncInFlightAndStartsAfterItsAck) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    // The grid is settled and acked; a GridSync is published again and not yet
    // answered (held in flight without a timer so it cannot expire under the test).
    AK(r.rol).gridInFlight({0x4321});
    ASSERT_TRUE(AK(r.rol).delivery_busy_());
    r.secs(modebsup::kGridSettleS + modebsup::kJitterMaxS + 6 * modebsup::kTickS);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u) << "never into a grid that is still being published";
    EXPECT_FALSE(r.rol.mode_test_active());

    proto_sim_timer_advance_us(2000);
    deliverAck(r.rol, 0x4321);
    ASSERT_FALSE(AK(r.rol).delivery_busy_());
    EXPECT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + modebsup::kYieldRetryS + 30), 0)
        << "and it starts once the node has acknowledged the grid";
    EXPECT_EQ(r.rol.mbs_warmups_started_, 1u);
}

TEST(GridSyncGlue, TwoNodesGridSyncLaddersAreIndependent) {
    ensure_psa_ready();
    ModeBRig r;
    LORAClient rol2;
    rol2.set_name("rol2");
    rol2.set_short_address(19);
    rol2.set_subnet_address(2);
    rol2.set_sleep_duration(21600);
    rol2.set_address(0xE08CFE5F9EC5ULL);
    rol2.set_time(&r.time);
    r.tracker.register_client(&rol2);
    rol2.registered_ = true;
    r.rol.registered_ = true;
    r.rol.enable_timed_mode(true);
    rol2.enable_timed_mode(true);
    ASSERT_TRUE(r.rol.gridSyncAwaitingAck());
    ASSERT_TRUE(rol2.gridSyncAwaitingAck());
    const uint32_t id1 = AK(r.rol).mac().acks.id[0];
    const uint32_t id2 = AK(rol2).mac().acks.id[0];
    ASSERT_NE(id1, 0u);
    ASSERT_NE(id2, 0u);

    proto_sim_timer_advance_us(2000);
    r.clock.tick(10);
    deliverAck(rol2, id2);
    EXPECT_FALSE(rol2.gridSyncAwaitingAck());
    EXPECT_TRUE(r.rol.gridSyncAwaitingAck()) << "the other node's ladder runs on";
    EXPECT_EQ(r.rol.last_gridsync_ack_us_, 0);

    r.clock.tick(kGridStepMs);
    EXPECT_EQ(r.rol.gridSyncRepublishes(), 1u) << "node 1 re-publishes";
    EXPECT_EQ(rol2.gridSyncRepublishes(), 0u) << "node 2 does not";
    deliverAck(rol2, AK(r.rol).mac().acks.id[1]);
    EXPECT_TRUE(r.rol.gridSyncAwaitingAck()) << "a node's ack never ends another node's ladder";
}

TEST(GridSyncGlue, ANodeResetMidLadderForgetsTheIdsAndTheRepublishWaitsForTheSession) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    proto_sim_timer_reset();
    proto_sim_timer_advance_us(1000);   // esp_timer 0 reads as "never"
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    ASSERT_TRUE(h.rol.gridSyncAwaitingAck());
    const uint32_t before = AK(h.rol).mac().acks.id[0];
    h.clock.tick(10);

    h.rol.send_login();                       // the node rebooted: a new session, a new msgid space
    EXPECT_EQ(AK(h.rol).mac().acks.n, 0) << "ids of the old space would alias new ones";
    proto_sim_timer_advance_us(2000);
    deliverAck(h.rol, before);
    EXPECT_EQ(h.rol.last_gridsync_ack_us_, 0) << "an ack from before the reset confirms nothing";
    EXPECT_TRUE(h.rol.gridSyncAwaitingAck()) << "the ladder itself goes on";

    const size_t sent = publishedGrids(h).size();
    h.clock.tick(2 * kGridStepMs);
    EXPECT_EQ(publishedGrids(h).size(), sent) << "nothing is published into a session being rebuilt";
    EXPECT_EQ(AK(h.rol).mac().retry_count, 0) << "and the wait costs the budget nothing";
    EXPECT_EQ(h.rol.gridSyncRepublishes(), 0u);

    DP(h).login_state_for_test().relogin_pending = false;           // the session is confirmed again
    h.clock.tick(kGridStepMs);
    EXPECT_EQ(publishedGrids(h).size(), sent + 1) << "the ladder resumes where it was";
    EXPECT_EQ(AK(h.rol).mac().retry_count, 1);
}

TEST(GridSyncGlue, AWithdrawalIsAPlainBurstThatEndsTheWaitOutsideTheMechanism) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    h.clock.tick(kGridStepMs);
    ASSERT_TRUE(h.rol.gridSyncAwaitingAck());
    ASSERT_NE(AK(h.rol).published_resync_max_s_, 0u) << "a publish records its resync bound";
    const size_t sent = h.tracker.sent_copies.size();

    testing::internal::CaptureStderr();
    h.rol.enable_timed_mode(false);
    EXPECT_EQ(AK(h.rol).published_resync_max_s_, 0u) << "a withdrawal takes the bound with it";
    const std::string log = testing::internal::GetCapturedStderr();

    EXPECT_FALSE(h.rol.gridSyncAwaitingAck());
    EXPECT_EQ(AK(h.rol).mac().acks.n, 0);
    EXPECT_EQ(h.tracker.sent_copies.size(), sent + 1) << "one frame";
    EXPECT_EQ(h.tracker.sent_copies.back(), 0) << "a plain send: no shape, not placed";
    EXPECT_EQ(h.tracker.last_earliest_us, 0);
    EXPECT_EQ(occurrences(log, "GridSync WITHDRAWN (slot"), 1) << log;
    EXPECT_EQ(publishedGrids(h).size(), 2u) << "the withdrawal is not a publish";
    h.clock.tick(5 * kGridStepMs);
    EXPECT_EQ(h.tracker.sent_copies.size(), sent + 1) << "nothing is re-published";
}

TEST(GridSyncGlue, ThePublishIsDeferredWhileTheSessionIsBeingRebuilt) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    h.clock.tick(10);
    h.rol.send_login();
    ASSERT_TRUE(DP(h).relogin_pending());
    AK(h.rol).noGrid();
    const size_t sent = h.tracker.sent_copies.size();

    h.rol.send_grid_sync(true);

    EXPECT_EQ(h.tracker.sent_copies.size(), sent) << "nothing goes into a session that cannot encrypt it";
    EXPECT_FALSE(h.rol.gridSyncAwaitingAck()) << "and no wait is started";
}

TEST(GridSyncGlue, TheFirstRepublishComesSixSecondsAfterThePublishNotBefore) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    h.clock.tick(5900);
    EXPECT_EQ(h.rol.gridSyncRepublishes(), 0u);
    h.clock.tick(200);
    EXPECT_EQ(h.rol.gridSyncRepublishes(), 1u);
}

TEST(GridSyncGlue, ARequestMinutesIntoALadderThatIsStillAwaitingItsAckIsNotAnswered) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    ASSERT_TRUE(h.rol.gridSyncAwaitingAck());
    // Well past the once-a-minute bound, so only the in-flight wait can refuse it.
    proto_sim_timer_advance_us((int64_t) (timedmode::kHubSyncRequestMinIntervalS + 30) * 1'000'000);
    const uint32_t ignored = h.rol.gridSyncRequestsIgnored();

    deliverSyncRequest(h.rol);

    EXPECT_EQ(h.rol.gridSyncRequestsIgnored(), ignored + 1);
    EXPECT_EQ(h.rol.gridSyncRepublishes(), 0u);
    EXPECT_EQ(AK(h.rol).mac().acks.n, 1) << "no second publish";
}

TEST(GridSyncGlue, APublishDuringAWarmUpDoesNotStopIt) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    r.secs(5);
    ASSERT_TRUE(r.rol.mode_test_active());

    r.rol.send_grid_sync(true);

    EXPECT_TRUE(r.rol.gridSyncAwaitingAck());
    EXPECT_TRUE(r.rol.mode_test_active()) << "unlike a command, a grid publish leaves the warm-up running";
}

// (d) ClientConfig: one bare, unacked, unplaced send. No tracked-op state, no
// retry timer, no supersede key.
TEST(ConfigShape, AClientConfigIsOneBareUnackedSendWithNoRetry) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    const size_t sends0 = h.tracker.sent_copies.size();

    h.rol.send_remote_config();

    ASSERT_EQ(h.tracker.sent_copies.size(), sends0 + 1);
    EXPECT_EQ(h.tracker.last_copies, 0) << "no shape requested: the default burst";
    EXPECT_EQ(h.tracker.last_earliest_us, 0) << "not placed on a grid mark";
    EXPECT_EQ(h.tracker.last_supersede_key, 0u) << "no supersession";
    EXPECT_EQ(msgidsOf(h, OpCmd::ClientConfig).size(), 1u);
    EXPECT_FALSE(h.rol.awaitingAck());
    EXPECT_EQ(h.rol.schedulePushFcnt(), 0u);
    EXPECT_FALSE(h.rol.gridSyncAwaitingAck());
    h.clock.tick(120'000);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends0 + 1) << "never retransmitted";
    EXPECT_EQ(msgidsOf(h, OpCmd::ClientConfig).size(), 1u);
}

TEST(ConfigShape, AClientConfigDoesNotDisturbATrackedOpInFlight) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    sendOpen(h);
    ASSERT_TRUE(h.rol.awaitingAck());
    const uint32_t first = DP(h).ctl().first_fcnt;
    const uint32_t last  = DP(h).ctl().last_fcnt;

    h.rol.send_remote_config();

    EXPECT_TRUE(h.rol.awaitingAck());
    EXPECT_EQ(DP(h).ctl().first_fcnt, first);
    EXPECT_EQ(DP(h).ctl().last_fcnt, last) << "the config frame took a msgid but is not part of the op's range";
    EXPECT_EQ(h.tracker.last_supersede_gen, 0u) << "the config send carries no generation";
    deliverAck(h.rol, last);
    EXPECT_FALSE(h.rol.awaitingAck());
}

// =============================================================================
// The Control channel is ONE command in flight per node, and the rest in line
// (step 5d). A newer cover op replaces an older cover op (in flight or waiting);
// everything else -- a SLEEP, an OTA, a mode switch, a debug toggle, and a cover op
// arriving while one of those is in flight -- WAITS its turn. Before: there was one
// slot and a newer request silently overwrote whatever was in it, so a cover op
// sent while a SLEEP was in flight made the hub forget the sleep (never
// retransmitted, its own ack no longer recognised, the sleep never recorded).
// =============================================================================
namespace {

struct QProbe : DlvProbe {
    using esphome::lora_tracker::LORAListener::ctl_queue_;
    using esphome::lora_tracker::LORAListener::dispatch_payload_;
    using esphome::lora_tracker::LORAListener::note_node_heard_;
};
QProbe &QP(LORAClient &c) { return static_cast<QProbe &>(c); }
QProbe &QP(real_helpers::RealHubHarness &h) { return static_cast<QProbe &>(h.rol); }

constexpr int32_t kOpSleep   = CLIENT_OPERATION__CMD_SLEEP;
constexpr int32_t kOpOta     = CLIENT_OPERATION__CMD_OTA;
constexpr int32_t kOpStatus  = CLIENT_OPERATION__CMD_STATUS;
constexpr int32_t kOpWifiOn  = CLIENT_OPERATION__CMD_ENABLE_WIFI;
constexpr int32_t kOpWifiOff = CLIENT_OPERATION__CMD_DISABLE_WIFI;

void sendClose(LORAClient &rol) {
    rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_CLOSE, 0.0f);
}
void sendOpenTo(LORAClient &rol) {
    rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_OPEN, 0.0f);
}

// The commands that have gone out to `dest`, in the order each FIRST went out
// (a retransmission repeats a msgid and is not listed again). "S<n>" is a sysop
// (ClientOperation n), "C<n>" a cover operation (CovOperation n).
std::vector<std::string> airOrder(proto_sim::SimRadio &radio, uint32_t dest = 0) {
    std::vector<std::string> out;
    std::vector<uint32_t> seen;
    const auto frames = radio.hub_to_node_frames();   // by value: never iterate the temporary
    for (const auto &f : frames) {
        auto m = proto_sim::as_op(f);
        if (!m) continue;
        if (dest != 0 && m->header.destAddress != dest) continue;
        if (m->cmd != OpCmd::Operation && m->cmd != OpCmd::Sysop) continue;
        if (std::find(seen.begin(), seen.end(), m->header.msgId) != seen.end()) continue;
        seen.push_back(m->header.msgId);
        out.push_back(m->cmd == OpCmd::Sysop ? "S" + std::to_string((int) m->sysop)
                                             : "C" + std::to_string((int) m->operation.operation));
    }
    return out;
}
std::vector<std::string> airOrder(real_helpers::RealHubHarness &h) { return airOrder(h.radio); }
using Order = std::vector<std::string>;

// How many frames of one msgid went out (a retransmission repeats it).
int copiesOf(proto_sim::SimRadio &radio, uint32_t msgid) {
    int n = 0;
    const auto frames = radio.hub_to_node_frames();
    for (const auto &f : frames) {
        auto m = proto_sim::as_op(f);
        if (m && (m->cmd == OpCmd::Operation || m->cmd == OpCmd::Sysop) && m->header.msgId == msgid) ++n;
    }
    return n;
}

// The node's CommandAck for the command in flight.
void ackInFlight(real_helpers::RealHubHarness &h) { deliverAck(h.rol, DP(h).ctl().last_fcnt); }

}  // namespace

// A cover op sent while a SLEEP is in flight WAITS behind it: the sleep keeps its
// slot, is retransmitted as itself, and its own ack is recognised and recorded.
TEST(ControlQueue, ACoverOpSentWhileASleepIsInFlightQueuesBehindItAndTheSleepIsRecorded) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    h.rol.enterSleep();
    ASSERT_TRUE(DP(h).sleep_op_in_flight_());
    ASSERT_EQ(countSleepFrames(h), 1);
    const uint32_t sleep_id = DP(h).ctl().last_fcnt;

    sendOpen(h);

    EXPECT_TRUE(DP(h).sleep_op_in_flight_()) << "the sleep keeps its slot";
    EXPECT_EQ(DP(h).ctl_cmd().kind, DlvProbe::TrackedOpKind::SYSOP);
    EXPECT_EQ(DP(h).ctl().last_fcnt, sleep_id);
    EXPECT_EQ(QP(h).ctl_queue_.size(), 1u) << "the cover op is waiting";
    EXPECT_EQ(airOrder(h), (Order{"S4"})) << "nothing else on the air yet";

    h.clock.tick(3050);
    EXPECT_EQ(countSleepFrames(h), 2) << "the sleep is retransmitted, as itself";
    EXPECT_EQ(DP(h).ctl().last_fcnt, sleep_id);
    EXPECT_EQ(airOrder(h), (Order{"S4"}));

    ackSleep(h);                                       // the node DID hear it
    EXPECT_NE(h.rol.last_sleep_epoch_, 0u) << "its own ack is recognised: the sleep is recorded";
    EXPECT_FALSE(h.rol.login_acked()) << "and the hub's session with the sleeping node ends";
    EXPECT_EQ(QP(h).ctl_queue_.size(), 0u);
    EXPECT_EQ(airOrder(h), (Order{"S4"})) << "the cover op is NOT sent into the sleeping node";
    EXPECT_EQ(DP(h).ctl_cmd().kind, DlvProbe::TrackedOpKind::COVER);
    EXPECT_TRUE(DP(h).ctl_cmd().deferred_until_login) << "it is held for the node's wake";
    EXPECT_FALSE(h.rol.awaitingAck());
    EXPECT_FALSE(h.rol.commandFailed());
}

// ...and when the node is back the held cover op goes out, exactly once.
TEST(ControlQueue, ACoverOpThatWaitedBehindASleepIsSentWhenTheNodeIsBack) {
    using namespace real_helpers;
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enterSleep();
    ASSERT_TRUE(DP(r).sleep_op_in_flight_());
    sendOpen(r);
    ASSERT_EQ(QP(r).ctl_queue_.size(), 1u);
    ackSleep(r);
    ASSERT_TRUE(DP(r).ctl_cmd().deferred_until_login);
    const size_t before = r.radio.hub_to_node_frames().size();

    // The wake: the node is HEARD (every confirmation is preceded by the uplink that
    // proves it; a node heard after the sleep is awake, and a command issued to a
    // node still modelled asleep is ignored) and logs in afresh.
    r.time.set_now(kModeBNow + 601, /*valid=*/true);
    QP(r).note_node_heard_();
    DP(r).login_state_for_test().relogin_pending = true;
    DP(r).confirm_session_();

    EXPECT_FALSE(DP(r).ctl_cmd().deferred_until_login);
    EXPECT_TRUE(r.rol.awaitingAck()) << "sent from confirm_session_()";
    EXPECT_EQ(DP(r).ctl_cmd().kind, DlvProbe::TrackedOpKind::COVER);
    EXPECT_GT(r.radio.hub_to_node_frames().size(), before);
    ackInFlight(r);
    EXPECT_FALSE(r.rol.awaitingAck());
    EXPECT_FALSE(r.rol.commandFailed());

    // The wake ended the hold: what waits behind a command NOW goes out as soon as
    // that command is acknowledged, not at some later login.
    r.rol.triggerOTA();
    sendClose(r.rol);
    ASSERT_EQ(QP(r).ctl_queue_.size(), 1u);
    ackInFlight(r);
    EXPECT_FALSE(DP(r).ctl_cmd().deferred_until_login);
    EXPECT_TRUE(r.rol.awaitingAck()) << "the cover op that waited behind the OTA is sent";
    EXPECT_EQ(DP(r).ctl_cmd().kind, DlvProbe::TrackedOpKind::COVER);
}

// The same when the sleep itself is still waiting for a session (deferred).
TEST(ControlQueue, ACoverOpSentWhileASleepIsDeferredQueuesBehindItThere_Too) {
    using namespace real_helpers;
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    DP(r).login_state_for_test().relogin_pending = true;
    r.rol.enterSleep();
    ASSERT_TRUE(DP(r).ctl_cmd().deferred_until_login);
    ASSERT_TRUE(DP(r).sleep_op_in_flight_());

    sendOpen(r);

    EXPECT_TRUE(DP(r).ctl_cmd().deferred_until_login) << "still the sleep that is deferred";
    EXPECT_TRUE(DP(r).sleep_op_in_flight_()) << "and it is still the sleep";
    EXPECT_EQ(QP(r).ctl_queue_.size(), 1u);
    DP(r).confirm_session_();
    EXPECT_TRUE(r.rol.awaitingAck()) << "the sleep is sent from confirm_session_()";
    EXPECT_EQ(DP(r).ctl_cmd().kind, DlvProbe::TrackedOpKind::SYSOP);
    EXPECT_EQ(DP(r).ctl_cmd().sysop, kOpSleep);
    ackSleep(r);
    EXPECT_NE(r.rol.last_sleep_epoch_, 0u) << "the sleep was not lost";
}

// A set_auto_mode sysop issued while a cover op is in flight waits for it: the cover
// op keeps its ladder and its ack, and the sysop goes out when it is done.
TEST(ControlQueue, ASetAutoModeSysopDuringACoverOpQueuesBehindIt) {
    using namespace real_helpers;
    ensure_psa_ready();
    ModeBRig h;
    h.session();
    ASSERT_TRUE(h.rol.session_confirmed());
    sendOpen(h);
    ASSERT_TRUE(h.rol.awaitingAck());
    const uint32_t cover_id = DP(h).ctl().last_fcnt;
    ASSERT_EQ(DP(h).ctl_cmd().kind, DlvProbe::TrackedOpKind::COVER);

    h.rol.set_auto_mode(true);

    EXPECT_EQ(DP(h).ctl_cmd().kind, DlvProbe::TrackedOpKind::COVER) << "the cover op is not displaced";
    EXPECT_EQ(DP(h).ctl().last_fcnt, cover_id);
    EXPECT_EQ(QP(h).ctl_queue_.size(), 1u);
    h.clock.tick(3050);
    EXPECT_EQ(h.rol.opRetryCount(), 1u) << "the cover op's own ladder runs on";

    deliverAck(h.rol, cover_id);                       // the cover op's ack
    EXPECT_EQ(QP(h).ctl_queue_.size(), 0u);
    EXPECT_EQ(DP(h).ctl_cmd().kind, DlvProbe::TrackedOpKind::SYSOP) << "now the sysop";
    EXPECT_EQ(DP(h).ctl_cmd().sysop, (int32_t) CLIENT_OPERATION__CMD_MODE_AUTO);
    EXPECT_TRUE(h.rol.awaitingAck());
    EXPECT_EQ(h.rol.opRetryCount(), 0u) << "with a fresh retry budget";
    deliverAck(h.rol, cover_id);                       // a duplicate ack of the cover op
    EXPECT_TRUE(h.rol.awaitingAck()) << "does not complete the sysop";
    ackInFlight(h);
    EXPECT_FALSE(h.rol.awaitingAck());
}

// FIFO: what waits goes out in the order it was asked for, one at a time, each only
// after the one before it was acknowledged.
TEST(ControlQueue, WhatWaitsGoesOutInOrderOneAtATime) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.triggerOTA();
    h.rol.sendDebugSysop(kOpStatus);
    h.rol.sendDebugSysop(kOpWifiOn);
    h.rol.sendDebugSysop(kOpWifiOff);
    h.clock.tick(10);
    EXPECT_EQ(QP(h).ctl_queue_.size(), 3u);
    EXPECT_EQ(airOrder(h), (Order{"S2"})) << "only the OTA is on the air";

    ackInFlight(h); h.clock.tick(10);
    EXPECT_EQ(airOrder(h), (Order{"S2", "S3"}));
    ackInFlight(h); h.clock.tick(10);
    EXPECT_EQ(airOrder(h), (Order{"S2", "S3", "S0"}));
    ackInFlight(h); h.clock.tick(10);
    EXPECT_EQ(airOrder(h), (Order{"S2", "S3", "S0", "S1"}));
    EXPECT_EQ(QP(h).ctl_queue_.size(), 0u);
    ackInFlight(h);
    EXPECT_FALSE(h.rol.awaitingAck());
    h.clock.tick(60'000);
    EXPECT_EQ(airOrder(h).size(), 4u) << "nothing more";
}

// A command that gives up (out of retries) hands the channel to the next one; the
// session teardown it causes makes that one wait for the new session.
TEST(ControlQueue, AFailedCommandHandsTheChannelOnToTheNextOneWhichWaitsForTheNewSession) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    sendOpen(h);
    h.rol.sendDebugSysop(kOpStatus);
    ASSERT_EQ(QP(h).ctl_queue_.size(), 1u);

    for (int i = 0; i < 5; ++i) h.clock.tick(3050);    // 4 retries, then the give-up

    EXPECT_TRUE(h.rol.commandFailed() || DP(h).ctl_cmd().deferred_until_login);
    EXPECT_EQ(QP(h).ctl_queue_.size(), 0u) << "the sysop took the channel";
    EXPECT_EQ(DP(h).ctl_cmd().kind, DlvProbe::TrackedOpKind::SYSOP);
    EXPECT_TRUE(DP(h).ctl_cmd().deferred_until_login) << "but the session is being rebuilt: it waits for it";
    EXPECT_EQ(airOrder(h), (Order{"C0"})) << "not sent into the dead session";
}

// Overflow: when the line is full the NEWEST request is refused (logged, Command
// Failed raised) -- never an older one, which was asked for and stays.
TEST(ControlQueue, AFullLineRefusesTheNewestRequestAndKeepsEverythingAlreadyWaiting) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.triggerOTA();
    for (unsigned i = 0; i < deliverypolicy::ControlQueue::kDepth; ++i)
        h.rol.sendDebugSysop(kOpStatus);
    ASSERT_EQ(QP(h).ctl_queue_.size(), deliverypolicy::ControlQueue::kDepth);
    ASSERT_FALSE(h.rol.commandFailed()) << "a full line is not yet an overflow";

    h.rol.sendDebugSysop(kOpWifiOff);                  // one too many

    EXPECT_TRUE(h.rol.commandFailed()) << "Command Failed is raised";
    EXPECT_EQ(QP(h).ctl_queue_.size(), deliverypolicy::ControlQueue::kDepth) << "nothing displaced";

    sendClose(h.rol);                                  // a cover op meets the same full line
    EXPECT_EQ(QP(h).ctl_queue_.size(), deliverypolicy::ControlQueue::kDepth);
    EXPECT_FALSE(QP(h).ctl_queue_.hasCover()) << "refused too";

    for (unsigned i = 0; i < deliverypolicy::ControlQueue::kDepth + 1; ++i) {
        ackInFlight(h);
        h.clock.tick(10);
    }
    EXPECT_EQ(airOrder(h), (Order{"S2", "S3", "S3", "S3", "S3"})) << "the refused ones never go out";
}

// ...but a cover op that REPLACES the one already waiting needs no room.
TEST(ControlQueue, ANewerCoverOpReplacesTheWaitingOneEvenWhenTheLineIsFull) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.triggerOTA();
    h.rol.sendDebugSysop(kOpStatus);
    h.rol.sendDebugSysop(kOpStatus);
    h.rol.sendDebugSysop(kOpStatus);
    sendOpenTo(h.rol);
    ASSERT_EQ(QP(h).ctl_queue_.size(), deliverypolicy::ControlQueue::kDepth);

    sendClose(h.rol);

    EXPECT_FALSE(h.rol.commandFailed()) << "a replacement is not an overflow";
    EXPECT_EQ(QP(h).ctl_queue_.size(), deliverypolicy::ControlQueue::kDepth);
    for (int i = 0; i < 5; ++i) { ackInFlight(h); h.clock.tick(10); }
    EXPECT_EQ(airOrder(h), (Order{"S2", "S3", "S3", "S3", "C1"})) << "the CLOSE, never the OPEN";
}

// A newer cover op replaces a QUEUED one (latest wins) and takes its place at the
// back of the line, behind a sysop asked for in between.
TEST(ControlQueue, ANewerCoverOpReplacesAQueuedCoverOpAndGoesToTheBack) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.triggerOTA();
    sendOpenTo(h.rol);
    h.rol.sendDebugSysop(kOpStatus);
    sendClose(h.rol);
    EXPECT_EQ(QP(h).ctl_queue_.size(), 2u) << "one cover op (the latest) and the sysop";

    ackInFlight(h); h.clock.tick(10);
    ackInFlight(h); h.clock.tick(10);
    ackInFlight(h); h.clock.tick(10);

    EXPECT_EQ(airOrder(h), (Order{"S2", "S3", "C1"})) << "OPEN was replaced before it was ever sent";
}

// A newer cover op replaces the cover op IN FLIGHT, as before: the old one is
// retired (its ack no longer matches) and the line behind it is untouched.
TEST(ControlQueue, ANewerCoverOpReplacesTheCoverOpInFlightAndLeavesTheLineAlone) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    sendOpen(h);
    const uint32_t first = DP(h).ctl().last_fcnt;
    h.rol.sendDebugSysop(kOpStatus);
    ASSERT_EQ(QP(h).ctl_queue_.size(), 1u);

    sendClose(h.rol);
    h.clock.tick(10);

    const uint32_t second = DP(h).ctl().last_fcnt;
    EXPECT_NE(second, first);
    EXPECT_EQ(airOrder(h), (Order{"C0", "C1"})) << "the replacement goes out at once";
    EXPECT_EQ(QP(h).ctl_queue_.size(), 1u) << "the sysop is still waiting, not displaced";
    h.clock.tick(3050);
    EXPECT_EQ(copiesOf(h.radio, second), 2) << "it is the CLOSE that is retransmitted";
    EXPECT_EQ(copiesOf(h.radio, first), 1);

    deliverAck(h.rol, first);                          // the retired command's ack
    EXPECT_TRUE(h.rol.awaitingAck()) << "is not matched";
    EXPECT_EQ(DP(h).ctl_cmd().kind, DlvProbe::TrackedOpKind::COVER) << "the CLOSE is still the one awaited";
    EXPECT_EQ(DP(h).ctl().last_fcnt, second);
    EXPECT_EQ(QP(h).ctl_queue_.size(), 1u) << "and the sysop has not been let through";
    ackInFlight(h);
    h.clock.tick(10);
    EXPECT_EQ(airOrder(h), (Order{"C0", "C1", "S3"})) << "now the sysop";
}

// A command given up on is over: the ack of one of its copies that turns up late
// neither revives it nor clears the Command Failed it raised.
TEST(ControlQueue, ALateAckOfACommandThatWasGivenUpOnChangesNothing) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    sendOpen(h);
    const uint32_t id = DP(h).ctl().last_fcnt;
    for (int i = 0; i < 5; ++i) h.clock.tick(3050);    // 4 retries, then the give-up
    ASSERT_FALSE(h.rol.awaitingAck());
    ASSERT_TRUE(h.rol.commandFailed());

    deliverAck(h.rol, id);

    EXPECT_TRUE(h.rol.commandFailed()) << "Command Failed stays";
    EXPECT_FALSE(h.rol.awaitingAck());
}

// Two nodes: each has its own channel and its own line.
TEST(ControlQueue, TwoNodesControlChannelsAreIndependent) {
    using namespace real_helpers;
    TwoNodeHub h(false, false);
    h.rol_1.registered_ = true;
    h.rol_2.registered_ = true;
    h.rol_1.triggerOTA();
    sendOpenTo(h.rol_1);                               // waits behind node 1's OTA
    ASSERT_EQ(QP(h.rol_1).ctl_queue_.size(), 1u);

    sendClose(h.rol_2);                                // node 2: nothing in its way
    h.clock.tick(10);

    EXPECT_EQ(QP(h.rol_2).ctl_queue_.size(), 0u);
    EXPECT_TRUE(h.rol_2.awaitingAck());
    EXPECT_EQ(airOrder(h.radio, 18), (Order{"C1"})) << "node 2's command went out at once";
    EXPECT_EQ(airOrder(h.radio, 17), (Order{"S2"})) << "node 1 still has only its OTA on the air";
    deliverAck(h.rol_2, QP(h.rol_2).ctl().last_fcnt);
    EXPECT_FALSE(h.rol_2.awaitingAck());
    EXPECT_TRUE(h.rol_1.awaitingAck()) << "node 2's ack did nothing to node 1";
    EXPECT_EQ(QP(h.rol_1).ctl_queue_.size(), 1u);
    deliverAck(h.rol_1, QP(h.rol_1).ctl().last_fcnt);
    h.clock.tick(10);
    EXPECT_EQ(airOrder(h.radio, 17), (Order{"S2", "C0"}));
}

// OTA is at-most-once, and a command waiting behind it still gets its turn.
TEST(ControlQueue, AnAbandonedOtaHandsTheChannelToTheCommandWaitingBehindIt) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.triggerOTA();
    sendOpenTo(h.rol);
    ASSERT_EQ(QP(h).ctl_queue_.size(), 1u);

    DP(h).clearSessionKeys_();                         // the session changed mid-delivery
    h.clock.tick(3050);

    EXPECT_EQ(airOrder(h), (Order{"S2", "C0"})) << "the OTA is not re-sent; the cover op follows";
    EXPECT_EQ(DP(h).ctl_cmd().kind, DlvProbe::TrackedOpKind::COVER);
    EXPECT_TRUE(h.rol.awaitingAck());
}

// A retried sleep is acked once per copy the node heard (it re-acks a duplicate from
// its AckCache): the second ack must not run the sleep's effects again.
TEST(ControlQueue, ARetriedSleepsSecondAckChangesNothing) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    h.rol.enterSleep();
    const uint32_t id = DP(h).ctl().last_fcnt;
    h.clock.tick(3050);                                // a retry
    ASSERT_EQ(countSleepFrames(h), 2);

    ackSleep(h);
    ASSERT_NE(h.rol.last_sleep_epoch_, 0u);
    ASSERT_FALSE(h.rol.login_acked());
    const uint32_t epoch = h.rol.last_sleep_epoch_;
    h.rol.login_state_for_test().login_acked = true;                         // anything on_sleep_acknowledged_ would undo

    deliverAck(h.rol, id);                             // the re-ack of the duplicate

    EXPECT_TRUE(h.rol.login_acked()) << "the sleep's effects ran once";
    EXPECT_EQ(h.rol.last_sleep_epoch_, epoch);
    EXPECT_FALSE(h.rol.awaitingAck());
}

// A node's position report is not the answer to a sysop: with a sleep in flight it
// must not be taken for the sleep's ack. Since review F3 (2026-10-16) it is not the
// answer to a cover op either (PositionIsNotAnAck.* below has the full case).
TEST(ControlQueue, APositionReportConfirmsNeitherASysopNorACoverOp) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    h.rol.enterSleep();
    ASSERT_TRUE(DP(h).sleep_op_in_flight_());
    hubframes::Up pos{};
    pos.proto_case = hubframes::UL_POSITION;

    QP(h).dispatch_payload_(&pos);

    EXPECT_TRUE(h.rol.awaitingAck()) << "the sleep is still waiting for its own ack";
    EXPECT_EQ(h.rol.last_sleep_epoch_, 0u) << "and was not recorded";
    ackSleep(h);
    EXPECT_NE(h.rol.last_sleep_epoch_, 0u);

    // Nor is a cover op confirmed by a position: only its CommandAck does that.
    RealHubHarness g{18, kMacRol2};
    g.rol.registered_ = true;
    sendOpen(g);
    ASSERT_TRUE(g.rol.awaitingAck());
    QP(g).dispatch_payload_(&pos);
    EXPECT_TRUE(g.rol.awaitingAck()) << "a position is telemetry, not the cover op's ack";
    ackInFlight(g);
    EXPECT_FALSE(g.rol.awaitingAck()) << "the ack is";
}

// A second sleep request while one is waiting in line is the same sleep.
TEST(ControlQueue, ASleepAlreadyWaitingInLineIsNotQueuedTwice) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    sendOpen(h);                                       // in flight
    h.rol.enterSleep();                                // waits
    ASSERT_EQ(QP(h).ctl_queue_.size(), 1u);

    h.rol.enterSleep();                                // the same night's request again

    EXPECT_EQ(QP(h).ctl_queue_.size(), 1u) << "Sleep already pending";
    ackInFlight(h); h.clock.tick(10);
    EXPECT_EQ(airOrder(h), (Order{"C0", "S4"}));
    EXPECT_EQ(countSleepFrames(h), 1);
}

// A sleep that waits for a session longer than the night allows is dropped, not sent
// late: in line behind a command that is itself waiting for the session...
TEST(ControlQueue, ASleepWaitingInLineForTooLongIsDroppedAndTheCommandAheadOfItStays) {
    using namespace real_helpers;
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    DP(r).login_state_for_test().relogin_pending = true;
    sendOpen(r);                                       // deferred
    r.rol.enterSleep();                                // behind it
    ASSERT_EQ(QP(r).ctl_queue_.size(), 1u);
    ASSERT_TRUE(DP(r).ctl_cmd().deferred_until_login);

    r.secs(179);
    EXPECT_EQ(QP(r).ctl_queue_.size(), 1u) << "still within the expiry";
    r.secs(2);

    EXPECT_EQ(QP(r).ctl_queue_.size(), 0u) << "expired";
    EXPECT_TRUE(DP(r).ctl_cmd().deferred_until_login) << "the cover op ahead of it is untouched";
    EXPECT_EQ(DP(r).ctl_cmd().kind, DlvProbe::TrackedOpKind::COVER);
    EXPECT_FALSE(r.rol.commandFailed()) << "a sleep that was never sent is not an unconfirmed one";
    DP(r).confirm_session_();
    EXPECT_TRUE(r.rol.awaitingAck());
    ackInFlight(r);
    r.secs(5);
    EXPECT_EQ(countSleepFrames(r), 0) << "the stale sleep is never sent";
}

// ...and a sleep in flight that expires hands the channel to what waits behind it.
TEST(ControlQueue, AnExpiredSleepInFlightHandsTheChannelOnToWhatWaitsBehindIt) {
    using namespace real_helpers;
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    DP(r).login_state_for_test().relogin_pending = true;
    r.rol.enterSleep();                                // deferred
    sendOpen(r);                                       // behind it
    ASSERT_EQ(QP(r).ctl_queue_.size(), 1u);

    r.secs(181);

    EXPECT_FALSE(DP(r).sleep_op_in_flight_()) << "the sleep was dropped";
    EXPECT_EQ(QP(r).ctl_queue_.size(), 0u);
    EXPECT_EQ(DP(r).ctl_cmd().kind, DlvProbe::TrackedOpKind::COVER) << "the cover op took the channel";
    EXPECT_TRUE(DP(r).ctl_cmd().deferred_until_login);
    DP(r).confirm_session_();
    EXPECT_TRUE(r.rol.awaitingAck());
    EXPECT_EQ(countSleepFrames(r), 0);
}

// An auto-mode node: no nightly sleep is queued or sent, and its cover ops are not
// delayed by it.
TEST(ControlQueue, AnAutoModeNodeQueuesNoSleepAndItsCoverOpsGoOutAtOnce) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    sleepReady(h);
    h.rol.set_auto_mode_default(true);

    h.rol.enterSleep();
    EXPECT_EQ(countSleepFrames(h), 0);
    EXPECT_EQ(QP(h).ctl_queue_.size(), 0u);
    EXPECT_FALSE(h.rol.awaitingAck());

    sendOpen(h);
    h.clock.tick(10);
    EXPECT_EQ(airOrder(h), (Order{"C0"}));
    EXPECT_EQ(QP(h).ctl_queue_.size(), 0u);
    ackInFlight(h);
    EXPECT_FALSE(h.rol.awaitingAck());
}

// A node in plain Mode A: a lone cover op is exactly what it was -- one send, the
// ladder, no queue involved.
TEST(ControlQueue, ALoneCoverOpNeverTouchesTheLine) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    sendOpen(h);
    h.clock.tick(10);
    EXPECT_EQ(QP(h).ctl_queue_.size(), 0u);
    EXPECT_EQ(airOrder(h), (Order{"C0"}));
    for (int i = 0; i < 2; ++i) h.clock.tick(3050);
    EXPECT_EQ(h.rol.opRetryCount(), 2u);
    EXPECT_EQ(copiesOf(h.radio, DP(h).ctl().last_fcnt), 3) << "the same bytes, three times";
    ackInFlight(h);
    EXPECT_FALSE(h.rol.awaitingAck());
    EXPECT_FALSE(h.rol.commandFailed());
}

// Warm-up: a sysop (like a cover op) issued during a Mode B warm-up stops it -- the
// policy's yields_warmup -- and the node is busy while the command is in flight.
// (A command cannot WAIT during a warm-up: a warm-up never starts under a busy
// node, so the in-flight command always stopped it first.)
TEST(ControlQueue, ASysopStopsAWarmUpAndKeepsTheNodeBusyWhileItIsInFlight) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    r.secs(5);
    ASSERT_TRUE(r.rol.mode_test_active());

    ASSERT_FALSE(AK(r.rol).delivery_busy_());

    r.rol.triggerOTA();                                // in flight: stops the warm-up

    EXPECT_FALSE(r.rol.mode_test_active()) << "the marks stopped the moment the sysop was issued";
    EXPECT_EQ(r.rol.modeBSupervisor().failures(), 0u) << "yielding is not a failed warm-up";
    EXPECT_TRUE(AK(r.rol).delivery_busy_());
    r.rol.sendDebugSysop(kOpStatus);                   // and one that waits keeps it busy
    ackInFlight(r);                                    // the OTA is acked: the waiting one takes over
    EXPECT_TRUE(AK(r.rol).delivery_busy_());
    EXPECT_TRUE(r.rol.awaitingAck());
}

TEST(OneSlot, ASetAutoModeWithoutAConfirmedSessionSendsNothingAndLeavesTheCoverOpAlone) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    sendOpen(h);
    ASSERT_FALSE(h.rol.session_confirmed());
    const uint32_t last = DP(h).ctl().last_fcnt;

    h.rol.set_auto_mode(true);                         // saved, pushed with the schedule later

    EXPECT_EQ(DP(h).ctl_cmd().kind, DlvProbe::TrackedOpKind::COVER);
    EXPECT_EQ(DP(h).ctl().last_fcnt, last);
}

// (g) OTA is AT-MOST-ONCE (step 5e). When a REGISTER / relogin clears the stored
// frame inside the retry window, the retry used to be RE-PACKED with a fresh
// msgid -- a NEW command, while the node may have run the first one already (its
// ack lost): a second OTA. Now the command is failed and nothing is sent.
TEST(OtaRepack, AnOtaWhoseSessionChangedMidDeliveryIsFailedNotRepackedWithAFreshMsgid) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.triggerOTA();
    ASSERT_TRUE(h.rol.awaitingAck());
    ASSERT_FALSE(DP(h).ctl().frame.bytes.empty()) << "pack-once: the frame is stored";
    const auto ota = sysopMsgids(h, proto_sim::ClientOperation::CMD_OTA);
    ASSERT_EQ(ota.size(), 1u);

    // What handle_register_ does when the node reboots mid-delivery.
    DP(h).clearSessionKeys_();
    ASSERT_TRUE(DP(h).ctl().frame.bytes.empty());
    DP(h).login_state_for_test().relogin_pending = true;
    h.clock.tick(10'000);                              // retries defer, nothing is sent or charged
    EXPECT_EQ(sysopMsgids(h, proto_sim::ClientOperation::CMD_OTA).size(), 1u);
    EXPECT_EQ(h.rol.opRetryCount(), 0u);
    EXPECT_TRUE(h.rol.awaitingAck()) << "still waiting for the session, not failed yet";
    const int logins = countLoginFrames(h);
    DP(h).login_state_for_test().relogin_pending = false;                    // the new session is up

    h.clock.tick(3050);                                // the next retry is due

    EXPECT_EQ(sysopMsgids(h, proto_sim::ClientOperation::CMD_OTA).size(), 1u)
        << "no second OTA command: it is failed, not re-packed";
    EXPECT_FALSE(h.rol.awaitingAck());
    EXPECT_TRUE(h.rol.commandFailed()) << "Command Failed is raised";
    EXPECT_EQ(countLoginFrames(h), logins) << "the relogin that cleared the frame is the session change; no second one";
    h.clock.tick(60'000);
    EXPECT_EQ(sysopMsgids(h, proto_sim::ClientOperation::CMD_OTA).size(), 1u) << "and it stays failed";
    deliverAck(h.rol, ota[0]);                         // a late ack of the original
    EXPECT_TRUE(h.rol.commandFailed()) << "does not revive it";
}

// At-most-once forbids a NEW command, not the same bytes again: while the stored
// frame is intact the OTA is retried like any sysop (same msgid, the node re-acks
// a duplicate), and out of retries it tears the session down like any sysop.
TEST(OtaRepack, AnOtaWithItsStoredFrameIsRetriedWithTheSameMsgidAndThenGivenUpLikeAnySysop) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.triggerOTA();
    const auto ota = sysopMsgids(h, proto_sim::ClientOperation::CMD_OTA);
    ASSERT_EQ(ota.size(), 1u);
    for (int i = 0; i < 4; ++i) h.clock.tick(3050);
    EXPECT_EQ(h.rol.opRetryCount(), 4u);
    const auto after = sysopMsgids(h, proto_sim::ClientOperation::CMD_OTA);
    ASSERT_EQ(after.size(), 5u) << "the first send and four retries";
    for (uint32_t id : after) EXPECT_EQ(id, ota[0]) << "every retry is the SAME command";
    h.clock.tick(3050);                                // the fifth expiry is the give-up
    EXPECT_FALSE(h.rol.awaitingAck());
    EXPECT_TRUE(h.rol.commandFailed());
    EXPECT_FALSE(h.rol.session_confirmed()) << "the session is presumed dead (FailRelogin)";
}

// Triggering OTA again after a failed one is a deliberate new request: it is sent.
TEST(OtaRepack, ATriggerAfterAFailedOtaIsANewRequestAndIsSent) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.triggerOTA();
    DP(h).clearSessionKeys_();
    h.clock.tick(3050);
    ASSERT_FALSE(h.rol.awaitingAck());
    ASSERT_TRUE(h.rol.commandFailed());
    ASSERT_EQ(sysopMsgids(h, proto_sim::ClientOperation::CMD_OTA).size(), 1u);

    h.rol.triggerOTA();

    EXPECT_TRUE(h.rol.awaitingAck());
    EXPECT_FALSE(h.rol.commandFailed()) << "a new command clears the indication";
    EXPECT_EQ(sysopMsgids(h, proto_sim::ClientOperation::CMD_OTA).size(), 2u);
}

// ...whereas a cover op (not at-most-once) whose stored frame a relogin cleared IS
// re-packed: it is a new command in the new session, and the ack of its NEW msgid
// completes it.
TEST(OtaRepack, ACoverOpWhoseStoredFrameWasClearedByAReloginIsRePackedAndItsNewMsgidCompletesIt) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    sendOpen(h);
    const uint32_t old_id = DP(h).ctl().last_fcnt;
    DP(h).clearSessionKeys_();
    ASSERT_TRUE(DP(h).ctl().frame.bytes.empty());
    DP(h).login_state_for_test().relogin_pending = true;
    h.clock.tick(10'000);
    EXPECT_EQ(msgidsOf(h, OpCmd::Operation).size(), 1u) << "nothing is sent into a session being rebuilt";
    DP(h).login_state_for_test().relogin_pending = false;

    h.clock.tick(3050);

    const auto ids = msgidsOf(h, OpCmd::Operation);
    ASSERT_EQ(ids.size(), 2u) << "re-packed and sent";
    EXPECT_NE(ids[1], old_id);
    EXPECT_EQ(DP(h).ctl().last_fcnt, ids[1]);
    EXPECT_TRUE(h.rol.awaitingAck());
    deliverAck(h.rol, ids[1]);
    EXPECT_FALSE(h.rol.awaitingAck());
    EXPECT_FALSE(h.rol.commandFailed());
}

// The ordinary cover-op retry, by contrast, keeps the stored bytes and msgid
// (pack once): the stored-frame path is what the OTA bug bypasses.
TEST(OtaRepack, ACoverOpRetryWithAStoredFrameKeepsItsMsgid) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    sendOpen(h);
    const uint32_t id = DP(h).ctl().last_fcnt;
    h.clock.tick(3050);
    EXPECT_EQ(h.rol.opRetryCount(), 1u);
    EXPECT_EQ(DP(h).ctl().last_fcnt, id);
    EXPECT_EQ(DP(h).ctl().first_fcnt, id);
}

// Step 2 of the delivery refactor moved two pieces of confirm_session_ and the
// "may the node sleep" term of send_timesync into their own functions. Neither
// had a test of its own; these pin the behaviour that moved.
TEST(ConfirmSession, AResumedSessionWithoutConfigSyncSchedulesAFreshLoginAt500ms) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.login_state_for_test().login_acked = false;                 // the first confirmation of this session
    h.rol.config_synced_ = false;
    const size_t logins0 = msgidsOf(h, OpCmd::Login).size();

    DP(h).confirm_session_();

    EXPECT_TRUE(h.rol.login_acked());
    h.clock.tick(400);
    EXPECT_EQ(msgidsOf(h, OpCmd::Login).size(), logins0) << "not before 500 ms";
    h.clock.tick(200);
    EXPECT_EQ(msgidsOf(h, OpCmd::Login).size(), logins0 + 1) << "a fresh login to pull the config";
}

TEST(ConfirmSession, ASessionWhoseConfigIsInSyncSchedulesNoLoginAndAnAlreadyAckedLoginDoesNotRearm) {
    using namespace real_helpers;
    {
        RealHubHarness h{18, kMacRol2};
        h.rol.registered_ = true;
        h.rol.login_state_for_test().login_acked = false;
        h.rol.config_synced_ = true;
        const size_t logins0 = msgidsOf(h, OpCmd::Login).size();
        DP(h).confirm_session_();
        h.clock.tick(5000);
        EXPECT_EQ(msgidsOf(h, OpCmd::Login).size(), logins0);
    }
    {
        RealHubHarness h{18, kMacRol2};
        h.rol.registered_ = true;
        h.rol.login_state_for_test().login_acked = true;                 // not the first confirmation: the block is skipped
        h.rol.config_synced_ = false;
        const size_t logins0 = msgidsOf(h, OpCmd::Login).size();
        DP(h).confirm_session_();
        h.clock.tick(5000);
        EXPECT_EQ(msgidsOf(h, OpCmd::Login).size(), logins0);
    }
}

namespace {
// The sleepOk bit of the TimeSync that send_timesync() just put on the air
// (encrypted when the session is confirmed, plaintext otherwise); -1 when none.
int sleepOkAfterTimesync(ModeBRig &r) {
    const size_t n0 = r.radio.hub_to_node_frames().size();
    r.rol.send_timesync();
    const auto frames = r.radio.hub_to_node_frames();
    for (size_t i = frames.size(); i-- > n0;) {
        RealDown *m = decrypt_downlink_real(frames[i].bytes, r.base);
        if (m == nullptr)
            m = real_down_plain(frames[i].bytes);
        if (m == nullptr) continue;
        int v = -1;
        if (m->cmd_case == hubframes::DL_TIMESYNC && m->timesync != nullptr)
            v = m->timesync->sleepok ? 1 : 0;
        delete m;
        if (v >= 0) return v;
    }
    return -1;
}

void settleEverythingOwed(ModeBRig &r) {
    r.rol.node_sched_version_ = r.rol.schedule_version();
    r.rol.sched_dirty_ = false;
}
}  // namespace

TEST(TimeSyncSleepOk, TheNodeMayOnlySleepWhenTheHubOwesItNothing) {
    using namespace real_helpers;
    ensure_psa_ready();
    {   // nothing owed: a confirmed session, schedule in sync, no command in flight
        ModeBRig r;
        r.session();
        settleEverythingOwed(r);
        ASSERT_FALSE(r.rol.awaitingAck());
        ASSERT_TRUE(r.rol.session_confirmed());
        EXPECT_EQ(sleepOkAfterTimesync(r), 1) << "nothing owed: sleep immediately";
    }
    {   // a command awaiting its ack keeps the node awake
        ModeBRig r;
        r.session();
        settleEverythingOwed(r);
        sendOpen(r);
        ASSERT_TRUE(r.rol.awaitingAck());
        EXPECT_EQ(sleepOkAfterTimesync(r), 0) << "a command is still owed an ack";
    }
    {   // a schedule the node does not hold keeps it awake
        ModeBRig r;
        r.session();
        settleEverythingOwed(r);
        r.rol.node_sched_version_ ^= 1u;
        EXPECT_EQ(sleepOkAfterTimesync(r), 0) << "a schedule push is due";
    }
    {   // so does a session that is still settling
        ModeBRig r;
        r.session();
        settleEverythingOwed(r);
        r.rol.login_state_for_test().confirmed = false;
        EXPECT_EQ(sleepOkAfterTimesync(r), 0) << "login still settling";
    }
}

// =============================================================================
// 2026-10-11: a node that REBOOTS on a RESUMED session (no REGISTER, no LOGIN)
// lost its RAM grid but the hub never re-published GridSync: the D1 publish lives
// in confirm_session_ only. The supervisor's gate trusted the pre-reboot ack.
// =============================================================================
namespace {
// What the node sends after esp_restart(): a beacon with a non-deep-sleep reset
// reason and a PhaseReport that says it is NOT in timed RX.
void deliverRebootBeacon(LORAClient &rol, WakeReason reason, uint32_t reset_reason,
                         bool timed_rx = false, NodeMode mode = NODE_MODE__MODE_INTERACTIVE,
                         uint32_t phase_samples = 0, uint32_t prev_msgid = 0, bool resume = true) {
    ::PhaseReport pr = PHASE_REPORT__INIT;
    pr.timedrxactive = timed_rx;
    pr.samples       = phase_samples;
    NodeWakeBeacon b = NODE_WAKE_BEACON__INIT;
    b.reason       = reason;
    b.resetreason  = reset_reason;
    b.mode         = mode;
    b.fwversion    = 0x00010203;
    b.sessionresume = resume;
    b.prevbeaconfcnt = prev_msgid;
    b.phase        = &pr;
    static_cast<BeaconProbe &>(rol).handle_beacon_(&b);
}

constexpr uint32_t kResetSw = 3, kResetDeepSleep = 8, kResetPoweron = 1;

// Timed Mode ON, grid acknowledged, node promoted, settled: the state before the reboot.
void promotedNode(ModeBRig &r) {
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    r.rol.notePhaseReportForTest(2, 100, 200, 12, 0, /*node_timed_rx=*/true);
    r.secs(modebsup::kGridSettleS + 5);
}
}  // namespace

namespace {
struct RegridProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::dispatch_mac_payload_;
    using esphome::lora_tracker::LORAListener::on_sleep_acknowledged_;
    using esphome::lora_tracker::LORAListener::confirm_session_;
    using esphome::lora_tracker::LORAListener::acked_since_confirm_;
    using esphome::lora_tracker::LORAListener::handle_command_ack_;
};
RegridProbe &RP(LORAClient &c) { return static_cast<RegridProbe &>(c); }

// A node that answers a ModeTest with an arm refusal (the report it sends instantly).
void deliverArmRefusal(LORAClient &rol, uint32_t refusal) {
    ModeTestReport rep = MODE_TEST_REPORT__INIT;
    rep.mode       = 0;
    rep.armrefusal = refusal;
    hubframes::Up msg{};
    msg.proto_case     = hubframes::UL_MODETESTREPORT;
    msg.modetestreport = &rep;
    static_cast<RegridProbe &>(rol).dispatch_mac_payload_(&msg);
}

// Encrypted GridSync PUBLISH frames (enable = true) on the air so far.
size_t encryptedGridPublishes(ModeBRig &r) {
    size_t n = 0;
    for (const auto &f : r.radio.hub_to_node_frames()) {
        RealDown *m = decrypt_downlink_real(f.bytes, r.base);
        if (m == nullptr) continue;
        if (m->cmd_case == hubframes::DL_GRIDSYNC && m->gridsync != nullptr &&
            m->gridsync->enable)
            ++n;
        delete m;
    }
    return n;
}

// Run `s` seconds with the log captured; the number of GridSync publishes in it.
int publishesDuring(ModeBRig &r, uint32_t s) {
    testing::internal::CaptureStderr();
    r.secs(s);
    return occurrences(testing::internal::GetCapturedStderr(), "GridSync PUBLISHED (slot");
}
}  // namespace

// The observed pair: MODE_CHANGED then BOOT, both reset=SW, on a resumed session.
TEST(RebootRegrid, ASoftRebootOnAResumedSessionRepublishesTheGridOnce) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    ASSERT_TRUE(r.rol.mbs_grid_acked_());
    ASSERT_EQ(r.rol.mbs_warmups_started_, 0u);
    const size_t enc0 = encryptedGridPublishes(r);

    testing::internal::CaptureStderr();
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_MODE_CHANGED, kResetSw);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    const std::string head = testing::internal::GetCapturedStderr();

    EXPECT_FALSE(r.rol.mbs_grid_acked_()) << "the pre-reboot acknowledgement no longer counts";
    EXPECT_EQ(r.rol.last_gridsync_ack_us_, 0);
    EXPECT_EQ(occurrences(head, "GridSync PUBLISHED (slot"), 0) << "not before the 1.25 s the D1 path waits";
    EXPECT_EQ(occurrences(head, "Node rebooted without a login"), 1) << "the pair is ONE event";

    EXPECT_EQ(publishesDuring(r, 3), 1) << "re-published ~1.25 s later, once";
    EXPECT_TRUE(r.rol.gridSyncAwaitingAck());
    EXPECT_EQ(encryptedGridPublishes(r), enc0 + 1) << "under the live session, not in the clear";
    EXPECT_EQ(publishedGrids(r).size(), 0u);
}

TEST(RebootRegrid, ALoneBootBeaconRepublishesToo) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    EXPECT_EQ(publishesDuring(r, 3), 1);
}

TEST(RebootRegrid, ABeaconThatArrivesWhileThePublishIsAwaitingItsAckDoesNotPublishAgain) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_MODE_CHANGED, kResetSw);
    EXPECT_EQ(publishesDuring(r, 3), 1);
    ASSERT_TRUE(r.rol.gridSyncAwaitingAck());
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);   // the late half of the pair
    EXPECT_EQ(publishesDuring(r, 3), 0) << "the ladder in flight is already doing the job";
}

TEST(RebootRegrid, TheSupervisorWarmsUpOnlyAfterTheNewAckHasSettled) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_MODE_CHANGED, kResetSw);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    // Without the fix the stale ack let a warm-up start within ~20 s.
    r.secs(3);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u) << "never against the pre-reboot acknowledgement";
    ASSERT_TRUE(r.rol.gridSyncAwaitingAck());
    r.ackGrid();                                     // the node adopts the NEW grid
    r.secs(modebsup::kGridSettleS - 2);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 0u) << "and not before that one has settled";
    ASSERT_GE(r.untilWarmup(modebsup::kJitterMaxS + 3 * modebsup::kTickS), 0);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 1u) << "Mode B is re-established automatically";
}

TEST(RebootRegrid, TheRebootAlsoDropsThePromotedBeliefAndTheBackoff) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    ASSERT_TRUE(r.rol.hubBeliefNow_().phase_reported);
    // The beacon itself still carries phase samples (a stale report is what the
    // forgetting has to outweigh).
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw, false, NODE_MODE__MODE_INTERACTIVE, 12);
    const timedmode::HubBelief b = r.rol.hubBeliefNow_();
    EXPECT_FALSE(b.phase_reported);
    EXPECT_FALSE(b.node_timed_rx);
    EXPECT_EQ(b.phase_samples, 0u);
    EXPECT_EQ(b.confirmation_age_s, 0xFFFFFFFFu) << "no report from this boot yet";
    EXPECT_TRUE(b.rebooted_since_confirm) << "single shot must be earned again";
    EXPECT_EQ(r.rol.txPolicyNow(), timedmode::TxPolicy::Burst);
    EXPECT_EQ(r.rol.modeBSupervisor().failures(), 0u);
}

TEST(RebootRegrid, AMidWarmUpRebootBeaconAbortsTheWarmUpAndResetsTheBackoff) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    EXPECT_FALSE(r.rol.mode_test_active()) << "the marks go to a node with no grid";
    EXPECT_EQ(r.rol.modeBSupervisor().phase(), modebsup::Phase::Idle);
}

TEST(RebootRegrid, OrdinaryBeaconsAndAStaleResetReasonDoNotRepublish) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_TIMER_CHECKIN, kResetSw, true);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BUTTON, kResetSw, true);
    EXPECT_EQ(publishesDuring(r, 5), 0) << "periodic beacons never trigger it";
    EXPECT_TRUE(r.rol.mbs_grid_acked_());

    // A node that says it is in timed RX holds a grid whatever else it says.
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw, /*timed_rx=*/true);
    EXPECT_EQ(publishesDuring(r, 5), 0);
    EXPECT_TRUE(r.rol.mbs_grid_acked_());
}

TEST(RebootRegrid, AModeChangedBeaconWithAnUnchangedResetReasonIsNotAReboot) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_MODE_CHANGED, kResetSw);   // the reboot
    EXPECT_EQ(publishesDuring(r, 3), 1);
    r.ackGrid();
    r.secs(modebsup::kRegridMinGapS + 5);
    r.rol.notePhaseReportForTest(2, 100, 200, 12, 0, true);
    // Later, an ordinary mode change still reports the old SW reset reason.
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_MODE_CHANGED, kResetSw, true);
    EXPECT_EQ(publishesDuring(r, 5), 0);
}

TEST(RebootRegrid, ADeepSleepWakeIsLeftToItsExistingPath) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetDeepSleep);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_MODE_CHANGED, kResetDeepSleep);
    EXPECT_EQ(publishesDuring(r, 5), 0);
    EXPECT_TRUE(r.rol.mbs_grid_acked_()) << "nothing is invalidated";
}

TEST(RebootRegrid, ANodeWithTimedModeOffIsUntouched) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    ASSERT_FALSE(r.rol.timed_mode_enabled());
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_MODE_CHANGED, kResetSw);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    EXPECT_EQ(publishesDuring(r, 5), 0) << "no GridSync for a node that is not meant to have a grid";
    EXPECT_FALSE(r.rol.regrid_pending_);
    EXPECT_FALSE(r.rol.gridSyncAwaitingAck());
}

TEST(RebootRegrid, AnAutoModeNodeIsUntouched) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_MODE_CHANGED, kResetSw, false, NODE_MODE__MODE_AUTO);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw, false, NODE_MODE__MODE_AUTO);
    EXPECT_EQ(publishesDuring(r, 5), 0) << "an auto-mode node deep-sleeps; Mode B cannot hold there";
    EXPECT_TRUE(r.rol.mbs_grid_acked_());
}

TEST(RebootRegrid, TwoNodesAreIndependent) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    SecondNode b(r);
    ASSERT_TRUE(b.rol2.timed_mode_enabled());
    r.secs(1);
    const bool b_acked = b.rol2.mbs_grid_acked_();
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    EXPECT_FALSE(r.rol.mbs_grid_acked_());
    EXPECT_EQ(b.rol2.mbs_grid_acked_(), b_acked) << "the other node's acknowledgement is its own";
    EXPECT_FALSE(b.rol2.regrid_pending_);
    EXPECT_TRUE(r.rol.regrid_pending_);
}

TEST(RebootRegrid, ABeaconBeforeALoginDefersToTheLoginPublish) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    // A full relogin is under way: the D1 publish at its confirmation will do it.
    static_cast<RegridProbe &>(r.rol).login_state_for_test().relogin_pending = true;
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    EXPECT_EQ(publishesDuring(r, 4), 0) << "send_grid_sync defers while the session is rebuilt";
}

// --- the same class of failure, whatever the trigger: the node says NoGrid --------------

TEST(RebootRegrid, ANoGridRefusalOfTheWarmUpRepublishesTheGridInsteadOfBlindlyRetrying) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    ASSERT_TRUE(r.rol.mbs_grid_acked_());

    testing::internal::CaptureStderr();
    deliverArmRefusal(r.rol, modebsup::kArmRefusalNoGrid);
    const std::string head = testing::internal::GetCapturedStderr();
    EXPECT_FALSE(r.rol.mode_test_active()) << "the refused warm-up is stopped, not left running";
    EXPECT_FALSE(r.rol.mbs_grid_acked_());
    EXPECT_EQ(occurrences(head, "Node refused the Mode B warm-up: no grid"), 1);
    EXPECT_EQ(publishesDuring(r, 3), 1);
    EXPECT_TRUE(r.rol.gridSyncAwaitingAck());

    // The supervisor carries on: this attempt fails, the backoff applies, and the
    // next warm-up waits for the new ack.
    r.ackGrid();                                     // the node adopts the re-published grid
    ASSERT_TRUE(r.untilFailures(1, modebsup::kVerifyGraceS + modebsup::kWarmupS + 30));
    const uint32_t started = r.rol.mbs_warmups_started_;
    const int again = r.untilWarmup(modebsup::kBackoffS[0] + modebsup::kJitterMaxS + 30);
    EXPECT_GE(again, (int) (modebsup::kBackoffS[0] - 2 * modebsup::kTickS))
        << "the failure backoff still applies: no tight retry loop";
    EXPECT_EQ(r.rol.mbs_warmups_started_, started + 1) << "and it does retry, on an acknowledged grid";
}

TEST(RebootRegrid, ANoGridRefusalOutweighsEverythingTheHubBelievedAboutTheNodesGrid) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    // Whatever earlier reports said, a refusal for want of a grid is the newest word.
    r.rol.notePhaseReportForTest(2, 100, 200, 12, 0, /*node_timed_rx=*/true);
    RP(r.rol).link_timing().belief_for_test().in_slot_acks = 5;
    RP(r.rol).link_timing().set_in_slot_confirm_for_test(true);
    ASSERT_TRUE(r.rol.hubBeliefNow_().node_timed_rx);
    deliverArmRefusal(r.rol, modebsup::kArmRefusalNoGrid);
    const timedmode::HubBelief b = r.rol.hubBeliefNow_();
    EXPECT_FALSE(b.node_timed_rx);
    EXPECT_FALSE(b.phase_reported);
    EXPECT_EQ(b.phase_samples, 0u);
    EXPECT_EQ(b.in_slot_acks, 0u);
    EXPECT_FALSE(RP(r.rol).link_timing().have_in_slot_confirm_for_test());
    EXPECT_EQ(b.confirmation_age_s, 0xFFFFFFFFu);
}

TEST(RebootRegrid, ALateNoGridReportAfterTheWarmUpEndedOrOnAnOperatorsTestDoesNotRepublish) {
    ensure_psa_ready();
    {   // our warm-up has run out; the supervisor's ownership flag is still set
        ModeBRig r;
        r.session();
        r.rol.enable_timed_mode(true);
        r.ackGrid();
        ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
        r.secs(modebsup::kWarmupS + 6);
        ASSERT_FALSE(r.rol.mode_test_active());
        deliverArmRefusal(r.rol, modebsup::kArmRefusalNoGrid);
        EXPECT_EQ(publishesDuring(r, 3), 0);
        EXPECT_TRUE(r.rol.mbs_grid_acked_());
    }
    {   // the operator's ModeTest is on the air
        ModeBRig r;
        r.session();
        r.rol.enable_timed_mode(true);
        r.ackGrid();
        r.rol.start_mode_test(900, 1500, 2, 1, true, true, false, true);
        ASSERT_TRUE(r.rol.mode_test_active());
        ASSERT_FALSE(r.rol.mbs_owns_test_);
        r.secs(modebsup::kRegridMinGapS + 5);   // so only the ownership test stands in the way
        deliverArmRefusal(r.rol, modebsup::kArmRefusalNoGrid);
        EXPECT_TRUE(r.rol.mode_test_active()) << "somebody else's measurement is left alone";
        EXPECT_EQ(publishesDuring(r, 3), 0);
        EXPECT_TRUE(r.rol.mbs_grid_acked_());
    }
}

TEST(RebootRegrid, OtherRefusalsAndAnOperatorsTestDoNotRepublish) {
    ensure_psa_ready();
    {   // a different refusal on OUR warm-up
        ModeBRig r;
        r.session();
        r.rol.enable_timed_mode(true);
        r.ackGrid();
        ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
        deliverArmRefusal(r.rol, 5 /* BatteryTooLow */);
        EXPECT_EQ(publishesDuring(r, 3), 0);
        EXPECT_TRUE(r.rol.mbs_grid_acked_());
    }
    {   // NoGrid, but nobody's warm-up is on the air
        ModeBRig r;
        r.session();
        r.rol.enable_timed_mode(true);
        r.ackGrid();
        r.secs(modebsup::kRegridMinGapS + 5);
        deliverArmRefusal(r.rol, modebsup::kArmRefusalNoGrid);
        EXPECT_EQ(publishesDuring(r, 3), 0);
        EXPECT_TRUE(r.rol.mbs_grid_acked_());
    }
}

// --- one publish whatever order the login and the BOOT beacon arrive in (2026-10-11 hardware) ---
namespace {
// The node's REGISTER; the hub logs it in ~800 ms later.
void nodeRegisters(ModeBRig &r) {
    auto reg = real_helpers::serialize_register(kMacRol2);
    r.rol.set_response(reg.data(), reg.size());
}
void advanceMs(ModeBRig &r, uint32_t ms) {
    proto_sim_timer_advance_us((int64_t) ms * 1000);
    r.clock.tick(ms);
}
}  // namespace

TEST(RegridOnce, ALoginThenABootBeacon36MsLaterPublishesOnce) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    testing::internal::CaptureStderr();
    nodeRegisters(r);
    advanceMs(r, 900);                         // login acknowledged: session confirmed
    advanceMs(r, 36);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    r.secs(5);
    const std::string log = testing::internal::GetCapturedStderr();
    EXPECT_EQ(occurrences(log, "GridSync PUBLISHED (slot"), 1) << log;
    EXPECT_EQ(occurrences(log, "Node rebooted without a login"), 0) << "there WAS a login";
}

TEST(RegridOnce, ABootBeaconThenTheLoginPublishesOnce) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    testing::internal::CaptureStderr();
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    advanceMs(r, 36);
    nodeRegisters(r);
    advanceMs(r, 900);
    r.secs(5);
    const std::string log = testing::internal::GetCapturedStderr();
    EXPECT_EQ(occurrences(log, "GridSync PUBLISHED (slot"), 1) << log;
}

TEST(RegridOnce, AResumedSessionRebootWithNoLoginStillPublishesOnce) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    testing::internal::CaptureStderr();
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_MODE_CHANGED, kResetSw);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    r.secs(5);
    const std::string log = testing::internal::GetCapturedStderr();
    EXPECT_EQ(occurrences(log, "GridSync PUBLISHED (slot"), 1) << log;
    EXPECT_EQ(occurrences(log, "Node rebooted without a login"), 1);
}

TEST(RegridOnce, ASecondGenuineRebootMinutesLaterPublishesAgain) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    EXPECT_EQ(publishesDuring(r, 3), 1);
    r.ackGrid();
    r.secs(60);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    EXPECT_EQ(publishesDuring(r, 3), 1) << "a new reboot is a new event";
}

// --- 2026-10-11: the downlink counter advances once per node BOOT -----------------------
namespace {
uint32_t txId(LORAClient &rol) { return RP(rol).sequencer().txId(); }
}  // namespace

TEST(BootAdvance, TwoConsecutiveSoftRebootsAdvanceTwice) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    const uint32_t t0 = txId(r.rol);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_MODE_CHANGED, kResetSw);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    EXPECT_EQ(txId(r.rol), t0 + modebsup::kTxBootMargin) << "the MODE_CHANGED + BOOT pair is ONE boot";
    r.secs(60);
    const uint32_t t1 = txId(r.rol);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_MODE_CHANGED, kResetSw);   // same reset reason again
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    EXPECT_EQ(txId(r.rol), t1 + modebsup::kTxBootMargin) << "the 2nd OTA restart advances too";
}

TEST(BootAdvance, ALoneBootBeaconAfterAnEarlierSwRebootStillAdvances) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    r.secs(60);
    const uint32_t t1 = txId(r.rol);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    EXPECT_EQ(txId(r.rol), t1 + modebsup::kTxBootMargin);
}

TEST(BootAdvance, ADuplicateBootBeaconAdvancesOnce) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    testing::internal::CaptureStderr();
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    r.secs(5);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    EXPECT_EQ(occurrences(testing::internal::GetCapturedStderr(), "advancing tx_message_id by 16"), 1);
}

TEST(BootAdvance, PeriodicBeaconsWithAStaleResetReasonDoNotAdvance) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    r.secs(60);
    const uint32_t t1 = txId(r.rol);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_TIMER_CHECKIN, kResetSw, true);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BUTTON, kResetSw, true);
    EXPECT_EQ(txId(r.rol), t1);
}

TEST(BootAdvance, ADeepSleepWakeOnAResumedSessionAdvancesOncePerWake) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    testing::internal::CaptureStderr();
    // beacons of ONE wake carry the same previous-beacon msgid
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_MODE_CHANGED, kResetDeepSleep, true, NODE_MODE__MODE_INTERACTIVE, 0, 77);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_TIMER_CHECKIN, kResetDeepSleep, true, NODE_MODE__MODE_INTERACTIVE, 0, 77);
    r.secs(30);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_TIMER_CHECKIN, kResetDeepSleep, true, NODE_MODE__MODE_INTERACTIVE, 0, 77);
    EXPECT_EQ(occurrences(testing::internal::GetCapturedStderr(), "advancing tx_message_id by 16"), 1);
    testing::internal::CaptureStderr();
    r.secs(600);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_TIMER_CHECKIN, kResetDeepSleep, true, NODE_MODE__MODE_INTERACTIVE, 0, 90);
    EXPECT_EQ(occurrences(testing::internal::GetCapturedStderr(), "advancing tx_message_id by 16"), 1) << "the next wake";
}

TEST(BootAdvance, ADeepSleepWakeThatDidNotResumeTheSessionDoesNotAdvance) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    const uint32_t t0 = txId(r.rol);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_TIMER_CHECKIN, kResetDeepSleep, true, NODE_MODE__MODE_INTERACTIVE, 0, 77, /*resume=*/false);
    EXPECT_EQ(txId(r.rol), t0) << "it logs in: the login resets the counters";
}

TEST(BootAdvance, ASpentGridSyncLadderWithNoAckAfterARebootForcesOneLoginAtMost) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    const size_t logins0 = msgidsOf(r, OpCmd::Login).size();
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    r.secs(70);                                  // publish + 5 re-publishes, nobody answers
    EXPECT_GT(msgidsOf(r, OpCmd::Login).size(), logins0) << "a deaf node gets a fresh LOGIN";
    const size_t logins1 = msgidsOf(r, OpCmd::Login).size();
    r.secs(modebsup::kRegridMinGapS + 5);
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    r.secs(70);
    EXPECT_EQ(msgidsOf(r, OpCmd::Login).size(), logins1) << "rate limited: no relogin storm";
}

TEST(BootAdvance, AnAckedGridSyncAfterARebootNeverForcesALogin) {
    ensure_psa_ready();
    ModeBRig r;
    promotedNode(r);
    const size_t logins0 = msgidsOf(r, OpCmd::Login).size();
    deliverRebootBeacon(r.rol, WAKE_REASON__WAKE_BOOT, kResetSw);
    r.secs(3);
    r.ackGrid();
    r.secs(120);
    EXPECT_EQ(msgidsOf(r, OpCmd::Login).size(), logins0);
}

// --- B: one wake, one login --------------------------------------------------------------
namespace {
// Sleep acknowledged, then the node wakes on a RESUMED session (no REGISTER).
void sleepThenResumedWake(ModeBRig &r, bool node_acks) {
    r.rol.set_sleep_duration(600);
    RP(r.rol).on_sleep_acknowledged_();
    r.secs(595);
    RP(r.rol).confirm_session_();                 // the first decrypted uplink after the wake
    ASSERT_TRUE(RP(r.rol).login_acked());
    RP(r.rol).acked_since_confirm_ = node_acks;   // it has (not) acked a downlink since
}
}  // namespace

TEST(WakeFallback, AResumedNodeThatAcksGetsNoSecondLogin) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    const size_t logins0 = msgidsOf(r, OpCmd::Login).size();
    sleepThenResumedWake(r, true);
    r.secs(60);                                   // past the fallback (sleep + 5 s + stagger)
    EXPECT_EQ(msgidsOf(r, OpCmd::Login).size(), logins0) << "the fallback is a no-op";
}

TEST(WakeFallback, AResumedNodeThatNeverAcksStillGetsTheFallbackLoginAfterOneRecheck) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    const size_t logins0 = msgidsOf(r, OpCmd::Login).size();
    sleepThenResumedWake(r, false);
    r.secs(10);                                   // the fallback has fired once and deferred
    EXPECT_EQ(msgidsOf(r, OpCmd::Login).size(), logins0) << "re-checked first";
    r.secs(modebsup::kFallbackRecheckMs / 1000 + 5);
    EXPECT_EQ(msgidsOf(r, OpCmd::Login).size(), logins0 + 1) << "a node deaf to us is repaired by a LOGIN";
}

TEST(WakeFallback, ANodeThatNeverWokeGetsTheFallbackLoginAtOnce) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    const size_t logins0 = msgidsOf(r, OpCmd::Login).size();
    r.rol.set_sleep_duration(600);
    RP(r.rol).on_sleep_acknowledged_();
    r.secs(612);
    EXPECT_EQ(msgidsOf(r, OpCmd::Login).size(), logins0 + 1);
}

TEST(WakeFallback, AnAckArrivingAfterTheWakeDisarmsTheFallbackLogin) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    const size_t logins0 = msgidsOf(r, OpCmd::Login).size();
    sleepThenResumedWake(r, false);
    ASSERT_FALSE(RP(r.rol).acked_since_confirm_);
    RP(r.rol).handle_command_ack_(4242);          // the node acknowledges something we sent
    EXPECT_TRUE(RP(r.rol).acked_since_confirm_);
    r.secs(60);
    EXPECT_EQ(msgidsOf(r, OpCmd::Login).size(), logins0);
}

// =============================================================================
// "Unified MAC delivery path" refactor, STEP 6: the three unacked application
// frames -- TimeSync, ClientConfig, CoverConfig -- are Fire requests on the
// generic mechanism. One transmission through deliver_(): the relogin deferral,
// the msgid, the header, the encryption decision, the shape and the failure log
// live there once. A Fire request occupies no channel, so it can neither cancel
// nor delay an acked request in flight (a ScheduleConfig / GridSync / cover op
// ladder shares the air with all three).
// =============================================================================
namespace {

struct FireProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::deliver_;
    using esphome::lora_tracker::LORAListener::cfg;
    using esphome::lora_tracker::LORAListener::mac;
    using esphome::lora_tracker::LORAListener::ctl;
    using esphome::lora_tracker::LORAListener::ctl_cmd_;
    using esphome::lora_tracker::LORAListener::last_timesync_sent_us_;
    using esphome::lora_tracker::LORAListener::delivery_busy_;
    using esphome::lora_tracker::LORAListener::clearSessionKeys_;
    uint32_t txId() const { return this->sequencer().txId(); }
};
FireProbe &FP(LORAClient &c) { return static_cast<FireProbe &>(c); }
FireProbe &FP(real_helpers::RealHubHarness &h) { return static_cast<FireProbe &>(h.rol); }

struct Seen {
    OpCmd    cmd;
    uint32_t msgid;
    uint32_t dest;
    bool     sealed;
};

// Every hub->node frame, in air order, decrypted when it is sealed under `base`.
std::vector<Seen> airSeen(proto_sim::SimRadio &radio, uint32_t base = 0) {
    std::vector<Seen> out;
    const auto frames = radio.hub_to_node_frames();   // by value: never iterate the temporary
    for (const auto &f : frames) {
        auto p = proto_sim::as_op(f);
        if (!p) continue;
        if (p->cmd == OpCmd::Encrypted) {
            auto inner = decrypt_downlink(f, base);
            if (inner) out.push_back({inner->cmd, p->header.msgId, p->header.destAddress, true});
        } else {
            out.push_back({p->cmd, p->header.msgId, p->header.destAddress, false});
        }
    }
    return out;
}
size_t countCmd(const std::vector<Seen> &v, OpCmd cmd, size_t from = 0) {
    size_t n = 0;
    for (size_t i = from; i < v.size(); ++i) n += (v[i].cmd == cmd);
    return n;
}
// The msgid of the (single) frame of one kind at or after `from`; 0 when none.
uint32_t idOf(const std::vector<Seen> &v, OpCmd cmd, size_t from = 0) {
    for (size_t i = from; i < v.size(); ++i)
        if (v[i].cmd == cmd) return v[i].msgid;
    return 0;
}

void makeCover(LORAClient &rol, esphome::loracov::LoraCoverComponent &cover) {
    cover.set_name("rol_cover");
    cover.set_open_duration(60);
    cover.set_close_duration(61);
    cover.set_invert_position(false);
    cover.set_blind_height_mm(2000.0f);
    cover.set_axle_diameter_mm(60.0f);
    cover.set_blind_thickness_mm(8.0f);
    cover.setup();
    rol.register_lora_node(&cover);
}

// A TimeSync, a ClientConfig and a CoverConfig, in that order.
void fireAllThree(LORAClient &rol, esphome::loracov::LoraCoverComponent &cover) {
    rol.send_timesync();
    rol.send_remote_config();
    cover.send_remote_config();
}

// A Fire request of the given shape that says "TimeSync" (the payload is beside the
// point: the mechanism does not look at it).
esphome::lora_tracker::DeliveryRequest probeFire(deliverypolicy::Shape shape, int *sent) {
    esphome::lora_tracker::DeliveryRequest req;
    req.what         = "probe";
    req.policy       = deliverypolicy::kConfigPushPolicy;
    req.policy.shape = shape;
    req.fill         = [](hubframes::Down *op) {
        static TimeSync ts = TIME_SYNC__INIT;
        op->cmd_case = hubframes::DL_TIMESYNC;
        op->timesync = &ts;
    };
    req.on_sent      = [sent](uint32_t) { ++*sent; };
    return req;
}

// A node the hub trusts with a single shot, so Auto, Burst and Bare are three
// different things on the air.
void singleShotReady(real_helpers::RealHubHarness &h) {
    h.rol.registered_ = true;
    h.rol.node_fw_version_ = 0x00010203;
    h.rol.enable_timed_mode(true);
    give_phase_report(h);
}

}  // namespace

// ---- shape: what goes on the air is what went on the air before ------------------

TEST(FireDelivery, ATimeSyncFromANodeTheHubCannotPlaceIsOneBurstSentOnce) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    ASSERT_EQ(h.rol.node_mode_, (uint32_t) NODE_MODE__MODE_INTERACTIVE);
    const size_t sends0 = h.tracker.sent_copies.size();

    h.rol.send_timesync();

    ASSERT_EQ(h.tracker.sent_copies.size(), sends0 + 1);
    EXPECT_EQ(h.tracker.last_copies, h.tracker.defaultBurstCopies()) << "an unacked frame is never one copy";
    EXPECT_EQ(h.tracker.last_supersede_key, 0u);
    h.clock.tick(120'000);
    EXPECT_EQ(h.tracker.sent_copies.size(), sends0 + 1) << "never retransmitted";
    EXPECT_EQ(countCmd(airSeen(h.radio), OpCmd::TimeSync), 1u);
    EXPECT_FALSE(FP(h).cfg().awaiting_ack);
    EXPECT_FALSE(h.rol.awaitingAck());
    EXPECT_FALSE(h.rol.gridSyncAwaitingAck());
}

TEST(FireDelivery, ATimeSyncForAClassANodeIsOneCopyAimedAtItsOpenWindow) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.node_mode_ = (uint32_t) NODE_MODE__MODE_AUTO;
    constexpr int64_t kT0 = 100'000;
    h.rol.link_timing().set_last_uplink_t0_for_test(kT0);
    proto_sim_timer_set_now_us(kT0 + 50'000);
    const size_t sends0 = h.tracker.sent_copies.size();

    testing::internal::CaptureStderr();
    h.rol.send_timesync();
    const std::string log = testing::internal::GetCapturedStderr();

    ASSERT_EQ(h.tracker.sent_copies.size(), sends0 + 1) << "one frame";
    EXPECT_EQ(h.tracker.last_copies, 1) << "one copy, not a burst";
    EXPECT_GT(h.tracker.last_earliest_us, 0) << "aimed at the window";
    EXPECT_EQ(occurrences(log, "reply aimed at RX1"), 1) << log;
    EXPECT_EQ(occurrences(log, "TimeSync sent (epoch="), 1) << log;
    EXPECT_EQ(h.rol.class_a_stats().offered, 1u);
}

TEST(FireDelivery, ATimeSyncForAClassANodeWhoseWindowsHaveClosedIsDroppedAndSaysSo) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.node_mode_ = (uint32_t) NODE_MODE__MODE_AUTO;
    constexpr int64_t kT0 = 100'000;
    h.rol.link_timing().set_last_uplink_t0_for_test(kT0);
    proto_sim_timer_set_now_us(kT0 + (int64_t) classa::kRx2DelayUs + 1);
    const size_t sends0 = h.tracker.sent_copies.size();
    const uint32_t id0 = FP(h).txId();

    testing::internal::CaptureStderr();
    h.rol.send_timesync();
    const std::string log = testing::internal::GetCapturedStderr();

    EXPECT_EQ(h.tracker.sent_copies.size(), sends0) << "17 copies at a sleeping node buy nothing";
    EXPECT_EQ(occurrences(log, "TimeSync dropped — both Class A windows past, the node is asleep; "
                               "its next beacon gets one"), 1) << log;
    EXPECT_EQ(occurrences(log, "TimeSync sent"), 0) << "and it does not claim to have been sent";
    EXPECT_EQ(FP(h).txId(), id0 + 1) << "the msgid is taken before the placement is known, as before";
    EXPECT_EQ(h.rol.class_a_stats().offered, 0u);
}

TEST(FireDelivery, ATimeSyncForAClassANodeTheHubHasNeverHeardIsABurstToo) {
    // Class A but no uplink stamp: the hub does not know where the node listens,
    // so the burst spans every window it might open. Only "known to be asleep" drops.
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.node_mode_ = (uint32_t) NODE_MODE__MODE_AUTO;
    ASSERT_EQ(h.rol.link_timing().last_uplink_t0_us(), 0);
    const size_t sends0 = h.tracker.sent_copies.size();

    testing::internal::CaptureStderr();
    h.rol.send_timesync();
    const std::string log = testing::internal::GetCapturedStderr();

    ASSERT_EQ(h.tracker.sent_copies.size(), sends0 + 1);
    EXPECT_EQ(h.tracker.last_copies, h.tracker.defaultBurstCopies());
    EXPECT_EQ(occurrences(log, "TimeSync sent (epoch="), 1) << log;
    EXPECT_EQ(h.rol.class_a_stats().offered, 0u) << "a burst is not an aimed offer";
}

TEST(FireDelivery, ACoverConfigReportsWhetherItWentOut) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    CoverConfig cc = COVER_CONFIG__INIT;
    cc.opentime  = 60;
    cc.closetime = 61;

    EXPECT_TRUE(h.rol.send_cover_config(cc));
    h.tracker.drop_next_sends = 1;
    EXPECT_FALSE(h.rol.send_cover_config(cc)) << "the transmit pool refused it";
    EXPECT_TRUE(h.rol.send_cover_config(cc)) << "and the next one is a fresh attempt";
}

TEST(FireDelivery, AClientConfigCarriesEveryFieldTheNodeIsProvisionedFrom) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.set_battery_update_interval(1234);

    h.rol.send_remote_config();

    int seen = 0;
    const auto frames = h.radio.hub_to_node_frames();
    for (const auto &f : frames) {
        auto m = proto_sim::as_op(f);
        if (!m || m->cmd != OpCmd::ClientConfig) continue;
        ++seen;
        EXPECT_EQ(m->clientconfig.mac_addr, kMacRol2);
        EXPECT_EQ(m->clientconfig.addr, 18u);
        EXPECT_EQ(m->clientconfig.subnt, 2u);
        EXPECT_EQ(m->clientconfig.name, "rol");
        EXPECT_EQ(m->clientconfig.sleepDuration, 21600u);
        EXPECT_EQ(m->clientconfig.batteryInterval, 1234u);
    }
    EXPECT_EQ(seen, 1);
}

// Review HB3 (2026-10-25). The Control slot's stored frame was overwritten only
// when a pack SUCCEEDED and was never cleared for a new request, so a new
// command whose first pack failed (seal refused, no key, oversize) entered the
// retry ladder and its first retry re-sent the PREVIOUS command's bytes -- an
// earlier OPEN, a SLEEP or an OTA. The same stale frame defeated the OTA's
// at-most-once check, which keys on the stored frame being empty.
namespace {
std::vector<uint8_t> last_downlink_of(const proto_sim::SimRadio &radio, uint32_t base,
                                      proto_sim::LoraClientOperationMessage::Cmd cmd) {
    std::vector<uint8_t> out;
    for (const auto &f : radio.hub_to_node_frames()) {
        auto m = decrypt_downlink(f, base);
        if (m && m->cmd == cmd) out = f.bytes;
    }
    return out;
}
// What the listener HANDED the tracker (before the per-copy retag): a stale
// frame is refused per copy by its key-epoch binding when the keys moved, so
// the air alone would hide a resend the listener attempted.
size_t count_handed_equal(const LORATracker &t, size_t from, const std::vector<uint8_t> &bytes) {
    size_t n = 0;
    for (size_t i = from; i < t.sent_raw.size(); ++i)
        if (t.sent_raw[i] == bytes) ++n;
    return n;
}
void ack_like_node(LORAClient &rol, uint32_t base, uint32_t acked_fcnt,
                   proto_sim::AckStatus status = proto_sim::AckStatus::ACK_OK) {
    proto_sim::LoraClientResponseMessage inner;
    inner.header.destAddress   = esphome::lora_tracker::kHubAddress;
    inner.header.destSubnet    = 2;
    inner.header.senderAddress = 18;
    inner.header.msgId         = rol.sequencer().rxId() + 1;
    inner.proto                = proto_sim::LoraClientResponseMessage::Proto::Ack;
    inner.ack.ack_msg_id       = acked_fcnt;
    inner.ack.status           = status;
    auto enc = seal_uplink_like_node(base, inner);
    proto_sim::LoraClientResponseMessage outer;
    outer.header    = inner.header;
    outer.proto     = proto_sim::LoraClientResponseMessage::Proto::Encrypted;
    outer.encrypted = enc.payload();
    auto frame = proto_sim::serialize_resp(outer);
    rol.set_response(frame.data(), frame.size());
}
}  // namespace

TEST(TrackedOpRetry, ANewCommandWhoseFirstPackFailsNeverResendsThePreviousOne) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    const uint32_t base = drive_session(h.clock, h.radio, h.rol);
    ASSERT_TRUE(h.rol.session_confirmed()) << "precondition";

    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, 0.25f);
    h.clock.tick(10);
    ASSERT_FALSE(last_downlink_of(h.radio, base, OpCmd::Operation).empty())
        << "precondition: the first command went out sealed";
    const auto first = h.tracker.sent_raw.back();

    // The keys go (the session id stays): every seal from here on is refused.
    mac2::LinkSecurity::hub().store().clearKeys(18);
    const size_t from = h.tracker.sent_raw.size();
    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, 0.90f);
    h.clock.tick(5000);   // past the first retry

    EXPECT_EQ(count_handed_equal(h.tracker, from, first), 0u)
        << "the retry of a command that was never framed re-sent the PREVIOUS command";
}

TEST(TrackedOpRetry, AnOtaWhoseFirstPackFailsIsNeverReplacedByAnOlderFrame) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    const uint32_t base = drive_session(h.clock, h.radio, h.rol);
    ASSERT_TRUE(h.rol.session_confirmed()) << "precondition";

    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, 0.25f);
    h.clock.tick(10);
    ASSERT_FALSE(last_downlink_of(h.radio, base, OpCmd::Operation).empty())
        << "precondition: the first command went out sealed";
    const auto first = h.tracker.sent_raw.back();
    auto &op = static_cast<TrackedOpProbe &>(h.rol);
    ack_like_node(h.rol, base, op.ctl().last_fcnt);
    ASSERT_FALSE(op.ctl().awaiting_ack) << "precondition: the cover op was acked";

    mac2::LinkSecurity::hub().store().clearKeys(18);
    const size_t from = h.tracker.sent_raw.size();
    h.rol.triggerOTA();
    h.clock.tick(5000);

    EXPECT_EQ(count_handed_equal(h.tracker, from, first), 0u)
        << "the OTA's retry re-sent the earlier cover op's frame";
    EXPECT_FALSE(op.ctl().awaiting_ack)
        << "an at-most-once command that was never framed is abandoned, not retried";
}

// Review HB15: send_login restarts the FCNT space but left the Control
// channel's ack ids on record, so a new-session FCNT could match a command id
// from the old session.
TEST(TrackedOpRetry, ALoginForgetsTheControlChannelsOldAckIds) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    drive_session(h.clock, h.radio, h.rol);
    ASSERT_TRUE(h.rol.session_confirmed()) << "precondition";
    h.rol.setCountersForTest(500, h.rol.sequencer().rxId() + 1);   // old-session ids far from new ones
    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, 0.25f);
    auto &op = static_cast<TrackedOpProbe &>(h.rol);
    const uint32_t old_id = op.ctl().last_fcnt;
    ASSERT_GE(old_id, 500u) << "precondition";
    ASSERT_GE(op.ctl().acks.find(old_id), 0) << "precondition: the id is on record";
    h.rol.send_login();
    EXPECT_LT(op.ctl().acks.find(old_id), 0) << "an old-session id survived the FCNT restart";
}

// Review P3 (2026-10-25): the node now answers an Acked frame it cannot
// dispatch with MacAck status ACK_ERROR instead of silence. The hub ignored the
// status, so that read as "delivered". Now it fails the command at once: no
// retries (the same bytes cannot change the answer) and no relogin (the node
// just answered under the session).
TEST(TrackedOpRetry, ACommandTheNodeRefusesFailsAtOnceWithoutTearingTheSessionDown) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ensure_psa_ready();
    const uint32_t base = drive_session(h.clock, h.radio, h.rol);
    ASSERT_TRUE(h.rol.session_confirmed()) << "precondition";
    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, 0.25f);
    h.clock.tick(10);
    auto &op = static_cast<TrackedOpProbe &>(h.rol);
    ASSERT_TRUE(op.ctl().awaiting_ack) << "precondition: the command is in flight";
    const auto cmd_frame = h.tracker.sent_raw.back();

    ack_like_node(h.rol, base, op.ctl().last_fcnt, proto_sim::AckStatus::ACK_ERROR);
    EXPECT_FALSE(op.ctl().awaiting_ack) << "a refused command is not retried";
    EXPECT_TRUE(h.rol.commandFailed()) << "a refused command is not shown as delivered";
    const size_t handed = h.tracker.sent_raw.size();
    h.clock.tick(15000);
    EXPECT_EQ(count_handed_equal(h.tracker, handed, cmd_frame), 0u) << "the command was re-sent";
    EXPECT_TRUE(h.rol.session_confirmed()) << "the session was torn down over a refusal";
}

// Review HB6: set_sleep_duration took a uint16_t, so the schema's own range
// (60..604800 s, 7 days) and the header's 24 h default were cut to 16 bits on
// the way in: 86400 s reached the node as 20864 s.
TEST(FireDelivery, AClientConfigCarriesASleepDurationWiderThanSixteenBits) {
    using namespace real_helpers;
    for (const uint32_t secs : {86400u, 604800u}) {
        RealHubHarness h{18, kMacRol2};
        h.rol.set_sleep_duration(secs);
        h.rol.send_remote_config();
        int seen = 0;
        for (const auto &f : h.radio.hub_to_node_frames()) {
            auto m = proto_sim::as_op(f);
            if (!m || m->cmd != OpCmd::ClientConfig) continue;
            ++seen;
            EXPECT_EQ(m->clientconfig.sleepDuration, secs);
        }
        EXPECT_EQ(seen, 1) << secs;
    }
}

TEST(FireDelivery, ATimeSyncSentLogLineNamesTheEpochTheOffsetAndTheMsgidOnTheAir) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    esphome::ESPTime::set_timezone_offset(7200);
    h.time.set_now(1787000000, /*valid=*/true);

    testing::internal::CaptureStderr();
    h.rol.send_timesync();
    const std::string log = testing::internal::GetCapturedStderr();

    const uint32_t id = idOf(airSeen(h.radio), OpCmd::TimeSync);
    ASSERT_NE(id, 0u);
    EXPECT_EQ(occurrences(log, "[rol] TimeSync sent (epoch=1787000000 utcoffset=+7200 s msgid=" +
                               std::to_string(id) + ")"), 1) << log;
}

TEST(FireDelivery, AClientConfigAndACoverConfigLogExactlyWhatTheyAlwaysDid) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    esphome::loracov::LoraCoverComponent cover;
    makeCover(h.rol, cover);

    testing::internal::CaptureStderr();
    h.rol.send_remote_config();
    cover.send_remote_config();
    const std::string log = testing::internal::GetCapturedStderr();

    EXPECT_EQ(occurrences(log, "Sending remote config for device"), 2) << "one per frame: " << log;
    EXPECT_EQ(occurrences(log, "Setting device name to: rol"), 1) << log;
    EXPECT_EQ(occurrences(log, "Failed to pack"), 0);
    const auto seen = airSeen(h.radio);
    EXPECT_EQ(countCmd(seen, OpCmd::ClientConfig), 1u);
    EXPECT_EQ(countCmd(seen, OpCmd::CoverConfig), 1u);
}

// ---- the mechanism owns the msgid, the header, the failure log --------------------

TEST(FireDelivery, ThreeFireFramesTakeThreeConsecutiveMsgidsFromTheListenersCounter) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    esphome::loracov::LoraCoverComponent cover;
    makeCover(h.rol, cover);
    const uint32_t id0 = FP(h).txId();

    fireAllThree(h.rol, cover);

    const auto seen = airSeen(h.radio);
    EXPECT_EQ(idOf(seen, OpCmd::TimeSync),    id0 + 1);
    EXPECT_EQ(idOf(seen, OpCmd::ClientConfig), id0 + 2);
    EXPECT_EQ(idOf(seen, OpCmd::CoverConfig), id0 + 3);
    EXPECT_EQ(FP(h).txId(), id0 + 3) << "one msgid per frame, none burned, none taken twice";
    for (const auto &s : seen) EXPECT_EQ(s.dest, 18u);
}

TEST(FireDelivery, AFrameThatCannotBePackedSendsNothingAndNamesItselfInTheLog) {
    ensure_psa_ready();
    ModeBRig r;
    esphome::loracov::LoraCoverComponent cover;
    makeCover(r.rol, cover);
    r.session();
    ASSERT_TRUE(r.rol.session_confirmed());
    ackConfigPushes(r.rol);   // the session's own acked config push is done
    // A session whose keys are gone (a new challenge cleared them): sealing is
    // impossible, and falling back to plaintext would be refused by the node.
    FP(r.rol).clearSessionKeys_();
    const size_t sends0 = r.tracker.sent_copies.size();

    testing::internal::CaptureStderr();
    fireAllThree(r.rol, cover);
    const std::string log = testing::internal::GetCapturedStderr();

    EXPECT_EQ(r.tracker.sent_copies.size(), sends0) << "nothing is sent in the clear instead";
    EXPECT_EQ(occurrences(log, "[rol] Failed to pack TimeSync"), 1) << log;
    // On a session the config goes acked (D1), one at a time on the setup
    // channel: the ClientConfig's failed pack names itself; the CoverConfig waits
    // behind it.
    EXPECT_EQ(occurrences(log, "[rol] Failed to pack ClientConfig"), 1) << log;
    EXPECT_EQ(occurrences(log, "[rol] Failed to pack CoverConfig"), 0) << log;
    EXPECT_EQ(occurrences(log, "TimeSync sent"), 0);
}

// ---- encryption: sealed once a session exists, plaintext before ------------------

TEST(FireDelivery, TheThreeFramesAreSealedOnAConfirmedSessionAndNeverInTheClear) {
    ensure_psa_ready();
    ModeBRig r;
    esphome::loracov::LoraCoverComponent cover;
    makeCover(r.rol, cover);
    r.session();
    ASSERT_TRUE(r.rol.session_confirmed());
    ackConfigPushes(r.rol);   // the session's own acked config push is done
    r.secs(5);
    const size_t n0 = airSeen(r.radio, r.base).size();

    fireAllThree(r.rol, cover);
    ackConfigPushes(r.rol);   // the setup channel sends the CoverConfig after the ClientConfig's ack

    const auto seen = airSeen(r.radio, r.base);
    ASSERT_GE(seen.size(), n0 + 3);
    for (OpCmd c : {OpCmd::TimeSync, OpCmd::ClientConfig, OpCmd::CoverConfig}) {
        ASSERT_EQ(countCmd(seen, c, n0), 1u) << "exactly one of each, decryptable under the session";
        for (size_t i = n0; i < seen.size(); ++i)
            if (seen[i].cmd == c) EXPECT_TRUE(seen[i].sealed) << "a readable frame is refused by the node";
    }
}

// On a confirmed session EVERY config is an acked setup request (review rollout-3
// D1, node 747c88a), not only the one deferred to the session: a ClientConfig or
// CoverConfig the node does not ack is sent again, the same bytes, and the next
// one waits behind it. (The sealed frame carries ACK_REQ either way -- the route
// says so -- so only the retry tells the two paths apart.)
TEST(FireDelivery, AConfigSentOnASessionIsRetriedUntilTheNodeAcksIt) {
    ensure_psa_ready();
    ModeBRig r;
    esphome::loracov::LoraCoverComponent cover;
    makeCover(r.rol, cover);
    r.session();
    ASSERT_TRUE(r.rol.session_confirmed());
    ackConfigPushes(r.rol);   // the session's own acked config push is done
    r.secs(5);
    const size_t n0 = airSeen(r.radio, r.base).size();
    auto &setup = r.rol.dlv_slot_for_test(esphome::lora_tracker::CH_SETUP);

    r.rol.send_remote_config();
    cover.send_remote_config();
    EXPECT_TRUE(setup.awaiting_ack) << "the ClientConfig waits for its ack";
    r.secs(6);                // past the first ack wait, no ack
    auto seen = airSeen(r.radio, r.base);
    EXPECT_EQ(countCmd(seen, OpCmd::ClientConfig, n0), 2u) << "retried";
    EXPECT_EQ(countCmd(seen, OpCmd::CoverConfig, n0), 0u) << "queued behind the ClientConfig";

    ackConfigPushes(r.rol);
    seen = airSeen(r.radio, r.base);
    EXPECT_EQ(countCmd(seen, OpCmd::CoverConfig, n0), 1u) << "sent once the ClientConfig is acked";
    EXPECT_FALSE(setup.awaiting_ack);
}

TEST(FireDelivery, TheThreeFramesGoInTheClearBeforeAnySessionExistsTheBootstrap) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    esphome::loracov::LoraCoverComponent cover;
    makeCover(h.rol, cover);
    ASSERT_FALSE(h.rol.session_confirmed());

    fireAllThree(h.rol, cover);

    const auto seen = airSeen(h.radio);
    ASSERT_EQ(seen.size(), 3u);
    for (const auto &s : seen) EXPECT_FALSE(s.sealed) << "an unprovisioned node holds no key to open it with";
}

// ---- relogin: a TimeSync waits, a config push does not ---------------------------

TEST(FireDelivery, ATimeSyncIsHeldBackWhileTheSessionIsRebuiltWithoutBurningAMsgidOrTheWeeklyAllowance) {
    using namespace real_helpers;
    for (const bool auto_mode : {false, true}) {
        RealHubHarness h{18, kMacRol2};
        h.rol.registered_ = true;
        h.rol.set_auto_mode_default(auto_mode);
        h.rol.send_login();
        ASSERT_TRUE(FP(h).relogin_pending());
        const size_t sends0 = h.tracker.sent_copies.size();
        const uint32_t id0  = FP(h).txId();

        h.rol.send_timesync();

        EXPECT_EQ(h.tracker.sent_copies.size(), sends0) << "auto=" << auto_mode;
        EXPECT_EQ(FP(h).txId(), id0) << "a deferred frame burns no msgid";
        EXPECT_EQ(FP(h).last_timesync_sent_us_, 0)
            << "and it does not count as this week's TimeSync: confirm_session_ must be able to send it";

        FP(h).login_state_for_test().relogin_pending = false;
        h.rol.send_timesync();
        EXPECT_EQ(h.tracker.sent_copies.size(), sends0 + 1) << "and it goes the moment the session is back";
    }
}

TEST(FireDelivery, AConfigPushIsNotHeldBackByARebuildingSessionBecauseTheRegisterThatAsksForItComesThen) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    esphome::loracov::LoraCoverComponent cover;
    makeCover(h.rol, cover);
    FP(h).login_state_for_test().relogin_pending = true;

    h.rol.send_remote_config();
    cover.send_remote_config();

    const auto seen = airSeen(h.radio);
    EXPECT_EQ(countCmd(seen, OpCmd::ClientConfig), 1u);
    EXPECT_EQ(countCmd(seen, OpCmd::CoverConfig), 1u);
}

// ---- a Fire frame never touches the ladder of an acked request ---------------------

TEST(FireDelivery, AScheduleConfigLadderRunsOnUndisturbedByTheThreeFrames) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    esphome::loracov::LoraCoverComponent cover;
    makeCover(h.rol, cover);
    schedReady(h);
    h.rol.send_schedule_config();
    ASSERT_TRUE(FP(h).cfg().awaiting_ack);
    const uint32_t push_id = h.rol.schedulePushFcnt();
    ASSERT_NE(push_id, 0u);

    fireAllThree(h.rol, cover);

    EXPECT_TRUE(FP(h).cfg().awaiting_ack) << "still waiting for its own ack";
    EXPECT_EQ(FP(h).cfg().acks.n, 1);
    EXPECT_EQ(FP(h).cfg().acks.id[0], push_id);
    EXPECT_EQ(FP(h).cfg().retry_count, 0);
    EXPECT_STREQ(FP(h).cfg().req.what, "ScheduleConfig") << "the request in the slot is still the schedule";
    EXPECT_EQ(h.rol.schedulePushFcnt(), push_id);

    // An ack for a Fire frame's msgid is nobody's ack.
    const auto seen = airSeen(h.radio);
    deliverAck(h.rol, idOf(seen, OpCmd::TimeSync));
    deliverAck(h.rol, idOf(seen, OpCmd::ClientConfig));
    deliverAck(h.rol, idOf(seen, OpCmd::CoverConfig));
    EXPECT_TRUE(FP(h).cfg().awaiting_ack) << "a stray ack must not complete the schedule push";

    // ...and the ladder runs its full length on schedule.
    for (int i = 0; i < 8; ++i) h.clock.tick(kSchedStepMs);
    const auto after = airSeen(h.radio);
    EXPECT_EQ(countCmd(after, OpCmd::Schedule), 1u + LORAClient::kSchedMaxRetries);
    EXPECT_EQ(countCmd(after, OpCmd::TimeSync), 1u) << "the Fire frames are not part of the ladder";
    EXPECT_EQ(countCmd(after, OpCmd::ClientConfig), 1u);
    EXPECT_EQ(countCmd(after, OpCmd::CoverConfig), 1u);
}

TEST(FireDelivery, AGridSyncLadderRunsOnUndisturbedByTheThreeFrames) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    esphome::loracov::LoraCoverComponent cover;
    makeCover(h.rol, cover);
    h.rol.registered_ = true;
    h.rol.enable_timed_mode(true);
    ASSERT_TRUE(h.rol.gridSyncAwaitingAck());
    const uint32_t grid_id = FP(h).mac().acks.id[0];

    fireAllThree(h.rol, cover);

    EXPECT_TRUE(h.rol.gridSyncAwaitingAck());
    EXPECT_EQ(FP(h).mac().acks.n, 1);
    EXPECT_EQ(FP(h).mac().acks.id[0], grid_id);
    EXPECT_EQ(h.rol.gridSyncRepublishes(), 0u);
    h.clock.tick(kGridStepMs);
    EXPECT_EQ(h.rol.gridSyncRepublishes(), 1u) << "the re-publish comes on its own schedule";
    EXPECT_EQ(FP(h).mac().acks.n, 2);

    const auto seen = airSeen(h.radio);
    deliverAck(h.rol, idOf(seen, OpCmd::TimeSync));
    EXPECT_TRUE(h.rol.gridSyncAwaitingAck()) << "a TimeSync's msgid does not confirm the grid";
    deliverAck(h.rol, grid_id);
    EXPECT_FALSE(h.rol.gridSyncAwaitingAck());
}

TEST(FireDelivery, ACoverOpLadderRunsOnUndisturbedByTheThreeFrames) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    esphome::loracov::LoraCoverComponent cover;
    makeCover(h.rol, cover);
    h.rol.registered_ = true;
    sendOpen(h);
    ASSERT_TRUE(h.rol.awaitingAck());
    const uint32_t first = FP(h).ctl().first_fcnt;
    const uint32_t last  = FP(h).ctl().last_fcnt;
    const uint8_t  gen   = (uint8_t) FP(h).ctl_cmd().generation;

    fireAllThree(h.rol, cover);

    EXPECT_TRUE(h.rol.awaitingAck());
    EXPECT_EQ(FP(h).ctl().first_fcnt, first);
    EXPECT_EQ(FP(h).ctl().last_fcnt, last) << "the Fire frames took msgids but are not part of the op's range";
    EXPECT_EQ((uint8_t) FP(h).ctl_cmd().generation, gen);
    EXPECT_EQ(FP(h).ctl().retry_count, 0);

    const auto seen = airSeen(h.radio);
    deliverAck(h.rol, idOf(seen, OpCmd::CoverConfig));
    EXPECT_TRUE(h.rol.awaitingAck()) << "a CoverConfig's msgid is not the op's ack";

    h.clock.tick(3000 + 100);
    EXPECT_EQ(FP(h).ctl().retry_count, 1) << "the op's retry comes on its own schedule";
    EXPECT_EQ(countCmd(airSeen(h.radio), OpCmd::TimeSync), 1u) << "and re-sends nothing of the Fire frames";
    deliverAck(h.rol, FP(h).ctl().last_fcnt);
    EXPECT_FALSE(h.rol.awaitingAck());
}

TEST(FireDelivery, AFireFrameDoesNotFillTheSlotOfAnIdleChannel) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    esphome::loracov::LoraCoverComponent cover;
    makeCover(h.rol, cover);

    fireAllThree(h.rol, cover);

    for (auto *s : {&FP(h).cfg(), &FP(h).mac(), &FP(h).ctl()}) {
        EXPECT_FALSE(s->awaiting_ack);
        EXPECT_EQ(s->acks.n, 0);
        EXPECT_EQ(s->retry_count, 0);
        EXPECT_EQ(s->first_fcnt, 0u);
        EXPECT_EQ(s->last_fcnt, 0u);
        EXPECT_EQ(s->req.encode == nullptr, true) << "no request was left in the slot";
    }
    EXPECT_FALSE(FP(h).delivery_busy_());
}

// ---- two nodes ------------------------------------------------------------------------

TEST(FireDelivery, TwoNodesFireFramesAreAddressedAndNumberedIndependently) {
    ensure_psa_ready();
    ModeBRig r;
    LORAClient rol2;
    rol2.set_name("rol2");
    rol2.set_short_address(19);
    rol2.set_subnet_address(2);
    rol2.set_sleep_duration(21600);
    rol2.set_address(0xE08CFE5F9EC5ULL);
    rol2.set_time(&r.time);
    r.tracker.register_client(&rol2);
    rol2.registered_ = true;
    r.rol.registered_ = true;

    r.rol.send_timesync();
    r.rol.send_remote_config();
    rol2.send_remote_config();
    rol2.send_timesync();

    const auto seen = airSeen(r.radio);
    ASSERT_EQ(seen.size(), 4u);
    EXPECT_EQ(seen[0].dest, 18u);
    EXPECT_EQ(seen[1].dest, 18u);
    EXPECT_EQ(seen[2].dest, 19u);
    EXPECT_EQ(seen[3].dest, 19u);
    EXPECT_EQ(seen[0].msgid, 1u) << "node 1: TimeSync is its first frame";
    EXPECT_EQ(seen[1].msgid, 2u);
    EXPECT_EQ(seen[2].msgid, 1u) << "node 2 counts from its own counter: ClientConfig is ITS first frame";
    EXPECT_EQ(seen[3].msgid, 2u);
    EXPECT_EQ(FP(r.rol).txId(), 2u);
    EXPECT_EQ(FP(rol2).txId(), 2u);

    // One node rebuilding its session holds back only its OWN TimeSync.
    FP(r.rol).login_state_for_test().relogin_pending = true;
    const size_t n0 = airSeen(r.radio).size();
    r.rol.send_timesync();
    rol2.send_timesync();
    const auto after = airSeen(r.radio);
    ASSERT_EQ(after.size(), n0 + 1);
    EXPECT_EQ(after.back().dest, 19u) << "node 2's TimeSync is not held behind node 1's relogin";
}

// ---- the mechanism itself, with a request that is not one of the three --------------------

TEST(FireDelivery, ShapeDecidesHowTheFrameIsPlacedAutoBurstAndBareAreThreeDifferentThings) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    singleShotReady(h);
    ASSERT_EQ(h.rol.txPolicyNow(), timedmode::TxPolicy::SingleShot);

    int sent = 0;
    h.clock.tick(10);
    FP(h).deliver_(esphome::lora_tracker::CH_NONE, probeFire(deliverypolicy::Shape::Auto, &sent));
    EXPECT_EQ(h.tracker.last_copies, 1) << "Auto: placed, and a single shot for a node that earned it";
    EXPECT_GT(h.tracker.last_earliest_us, 0);

    FP(h).deliver_(esphome::lora_tracker::CH_NONE, probeFire(deliverypolicy::Shape::Burst, &sent));
    EXPECT_EQ(h.tracker.last_copies, h.tracker.defaultBurstCopies()) << "Burst: placed, as a full burst";
    EXPECT_GT(h.tracker.last_earliest_us, 0);

    FP(h).deliver_(esphome::lora_tracker::CH_NONE, probeFire(deliverypolicy::Shape::Bare, &sent));
    EXPECT_EQ(h.tracker.last_copies, 0) << "Bare: no shape asked for";
    EXPECT_EQ(h.tracker.last_earliest_us, 0) << "and not placed";
    EXPECT_EQ(sent, 3);
}

TEST(FireDelivery, ARequestThatIsNotWantedOrHasNothingToSayGoesNowhereAndBurnsNoMsgid) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    const size_t sends0 = h.tracker.sent_copies.size();
    const uint32_t id0  = FP(h).txId();
    int sent = 0;

    auto unwanted  = probeFire(deliverypolicy::Shape::Bare, &sent);
    unwanted.admit = []() { return false; };
    FP(h).deliver_(esphome::lora_tracker::CH_NONE, std::move(unwanted));

    auto silent = probeFire(deliverypolicy::Shape::Bare, &sent);
    silent.fill = nullptr;
    FP(h).deliver_(esphome::lora_tracker::CH_NONE, std::move(silent));

    EXPECT_EQ(h.tracker.sent_copies.size(), sends0);
    EXPECT_EQ(FP(h).txId(), id0) << "admit runs before the msgid is taken";
    EXPECT_EQ(sent, 0);
}

TEST(FireDelivery, AnAckedRequestWithNoChannelIsRefusedRatherThanIndexedOutOfTheSlotArray) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    int built = 0;
    esphome::lora_tracker::DeliveryRequest req;
    req.what   = "test";
    req.policy = deliverypolicy::kSchedulePolicy;
    req.encode = [&](bool, uint32_t *tag, const esphome::lora_tracker::DeliveryRequest::FrameFn &frame) {
        *tag = 0;
        ++built;
        return frameASchedule(frame);
    };

    FP(h).deliver_(esphome::lora_tracker::CH_NONE, std::move(req));

    EXPECT_EQ(built, 0);
    EXPECT_FALSE(FP(h).delivery_busy_());
}

// ---- the triggers are unchanged -------------------------------------------------------------

TEST(FireDelivery, TheTimeSyncAfterALoginComesSevenHundredFiftyMillisecondsAfterTheConfirmation) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.time.set_now(1787000000, /*valid=*/true);
    ensure_psa_ready();
    const uint32_t base = drive_session(h.clock, h.radio, h.rol);
    ASSERT_NE(base, 0u);
    ASSERT_TRUE(h.rol.login_acked());
    EXPECT_EQ(countCmd(airSeen(h.radio, base), OpCmd::TimeSync), 0u) << "not inline with the login ack";

    h.clock.tick(1000);

    EXPECT_EQ(countCmd(airSeen(h.radio, base), OpCmd::TimeSync), 1u);
}

TEST(FireDelivery, ABeaconIsAnsweredWithATimeSyncSevenHundredFiftyMillisecondsLater) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    deliverBeaconWithWakeFunnel(h.rol, 1, 0, 0, 0, 0);
    EXPECT_EQ(countCmd(airSeen(h.radio), OpCmd::TimeSync), 0u) << "deferred, not inline";

    h.clock.tick(700);
    EXPECT_EQ(countCmd(airSeen(h.radio), OpCmd::TimeSync), 0u) << "not before the 750 ms";
    h.clock.tick(100);
    EXPECT_EQ(countCmd(airSeen(h.radio), OpCmd::TimeSync), 1u);
}

TEST(FireDelivery, AnAutoNodesTimeSyncStaysWeeklyThrottledAndOnlyASentOneCounts) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.set_auto_mode_default(true);
    proto_sim_timer_set_now_us(1'000'000);

    h.rol.send_timesync();
    EXPECT_EQ(countCmd(airSeen(h.radio), OpCmd::TimeSync), 1u) << "the first one always goes";
    proto_sim_timer_advance_us(3600LL * 1'000'000);
    h.rol.send_timesync();
    EXPECT_EQ(countCmd(airSeen(h.radio), OpCmd::TimeSync), 1u) << "an hour later is not due";
    proto_sim_timer_advance_us(timesyncpolicy::kAutoModeIntervalUs);
    h.rol.send_timesync();
    EXPECT_EQ(countCmd(airSeen(h.radio), OpCmd::TimeSync), 2u) << "a week on, due again";
}

TEST(FireDelivery, ATimeSyncWithoutAValidHubClockIsSkippedAndNothingIsSent) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.time.set_now(0, /*valid=*/false);
    const uint32_t id0 = FP(h).txId();

    testing::internal::CaptureStderr();
    h.rol.send_timesync();
    const std::string log = testing::internal::GetCapturedStderr();

    EXPECT_EQ(countCmd(airSeen(h.radio), OpCmd::TimeSync), 0u);
    EXPECT_EQ(FP(h).txId(), id0);
    EXPECT_EQ(occurrences(log, "TimeSync skipped — hub clock not valid yet"), 1) << log;
}

// Review rollout-3 D1: an acked config push in flight is the config sync; the
// resume-path re-login (which asks the node to REGISTER so config can be pushed)
// must not restart the session under it -- the ack ids would be forgotten.
TEST(FireDelivery, AnAckedConfigPushInFlightIsNotInterruptedByAConfigSyncRelogin) {
    ensure_psa_ready();
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_sleep_duration(21600);
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(1787000000, /*valid=*/true);
    rol.set_time(&time);
    tracker.register_client(&rol);

    auto reg = real_helpers::serialize_register(kMacRol2, /*needs_config=*/false);
    rol.set_response(reg.data(), reg.size());
    const uint32_t base = drive_session(clock, radio, rol);
    ASSERT_NE(base, 0u);
    const size_t frames = radio.hub_to_node_frames().size();
    auto logins_since = [&](size_t from) {
        size_t n = 0;
        const auto f = radio.hub_to_node_frames();
        for (size_t i = from; i < f.size(); ++i) {
            macwire::WireHdr h;
            size_t off = 0, blen = 0;
            if (macwire::decode(f[i].bytes.data(), f[i].bytes.size(), &h, &off, &blen) &&
                h.port == macwire::kPortSession)
                ++n;
        }
        return n;
    };
    clock.tick(1000);   // the 500 ms config-sync re-login would have fired
    EXPECT_EQ(logins_since(frames), 0u) << "no re-login while the acked push is on its way";
    ackConfigPushes(rol);
    EXPECT_TRUE(rol.config_synced_);

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}

TEST(FireDelivery, TheDeferredConfigPushAfterAConfirmedSessionStillSetsConfigSynced) {
    // The REGISTER flow: a provisioned node's push waits for the session, then
    // confirm_session_ sends ClientConfig and (via the stored REGISTER) CoverConfig.
    ensure_psa_ready();
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    esphome::shim_hooks::set_active_clock(&clock);
    esphome::shim_hooks::reset_nvs();
    esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
    LORATracker tracker;
    LORAClient  rol;
    rol.set_name("rol");
    rol.set_short_address(18);
    rol.set_subnet_address(2);
    rol.set_sleep_duration(21600);
    rol.set_address(kMacRol2);
    RealTimeClock time; time.set_now(1787000000, /*valid=*/true);
    rol.set_time(&time);
    tracker.register_client(&rol);
    esphome::loracov::LoraCoverComponent cover;
    makeCover(rol, cover);

    auto reg = real_helpers::serialize_register(kMacRol2, /*needs_config=*/false);
    rol.set_response(reg.data(), reg.size());
    ASSERT_FALSE(rol.config_synced_);
    testing::internal::CaptureStderr();
    const uint32_t base = drive_session(clock, radio, rol);
    const std::string log = testing::internal::GetCapturedStderr();
    ASSERT_NE(base, 0u);
    ackConfigPushes(rol);

    EXPECT_TRUE(rol.config_synced_);
    EXPECT_EQ(occurrences(log, "Session confirmed — sending the deferred config push"), 1) << log;
    const auto seen = airSeen(radio, base);
    EXPECT_EQ(countCmd(seen, OpCmd::ClientConfig), 1u);
    EXPECT_EQ(countCmd(seen, OpCmd::CoverConfig), 1u);

    esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
    esphome::shim_hooks::set_active_clock(nullptr);
}


// ===========================================================================
// A COMMAND ISSUED TO A SLEEPING NODE IS IGNORED (2026-10-12, user decision:
// "a command issued while the node is asleep shall be IGNORED, as the node is
// asleep"). Before, a cover op or sysop issued between the SLEEP ack and the
// wake was sent anyway: five frames, then "Command failed after retries --
// clearing session, forcing re-login" -- a login into a sleeping node.
// The predicate and its edge are documented in SleepModel.h.
// ===========================================================================

#include "esphome/components/text_sensor/text_sensor.h"

namespace {

struct GateProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::sleep_state_;
    using esphome::lora_tracker::LORAListener::node_asleep_;
    using esphome::lora_tracker::LORAListener::is_node_awake_;
    using esphome::lora_tracker::LORAListener::refresh_sleep_status_;
    using esphome::lora_tracker::LORAListener::start_sleep_status_;
    using esphome::lora_tracker::LORAListener::login_slot_;
    using esphome::lora_tracker::LORAListener::note_node_heard_;
    using esphome::lora_tracker::LORAListener::confirm_session_;
    using esphome::lora_tracker::LORAListener::ctl;
    using esphome::lora_tracker::LORAListener::ctl_cmd_;
    using esphome::lora_tracker::LORAListener::ctl_queue_;
};
GateProbe &GP(real_helpers::RealHubHarness &h) { return static_cast<GateProbe &>(h.rol); }
GateProbe &GP(LORAClient &r) { return static_cast<GateProbe &>(r); }

// The tests run with the hub's local time one hour ahead of UTC, so a wrong
// (UTC) rendering of a time of day cannot pass; restored on exit.
struct TzGuard {
    int32_t before;
    explicit TzGuard(int32_t tz) : before(esphome::ESPTime::timezone_offset()) {
        esphome::ESPTime::set_timezone_offset(tz);
    }
    ~TzGuard() { esphome::ESPTime::set_timezone_offset(before); }
};

// The modelled wake of a sleep acknowledged at kModeBNow (stamped one second on).
constexpr std::time_t kSleepStamp = kModeBNow + 1;
constexpr std::time_t kWakeAt     = kSleepStamp + 21600;

struct GateRig : real_helpers::RealHubHarness {
    esphome::binary_sensor::BinarySensor asleep;
    esphome::binary_sensor::BinarySensor failed;
    esphome::text_sensor::TextSensor     status;
    TzGuard                              tz{3600};

    GateRig() : real_helpers::RealHubHarness(18, kMacRol2) {
        sleepReady(*this);
        rol.set_asleep_binary_sensor(&asleep);
        rol.set_sleep_status_text_sensor(&status);
        rol.set_command_failed_binary_sensor(&failed);
        GP(*this).login_slot_ = 2;   // margin = 5 s boot + 2 x 3 s stagger = 11 s
    }
    // The nightly sleep, acknowledged now.
    void sleepNow() {
        rol.enterSleep();
        ackSleep(*this);
    }
    size_t sends() { return tracker.sent_copies.size(); }
};

}  // namespace

// ---- CHARACTERIZATION of what the gate does NOT change ----------------------

// A node the hub does not model as asleep that simply does not answer: the full
// ladder, then the session is cleared and a login forced. Unchanged -- the gate
// is for a node KNOWN to be asleep, not a shield against silence.
TEST(SleepGate, AnAwakeButSilentNodeStillRunsTheWholeLadderAndForcesARelogin) {
    GateRig h;
    h.rol.login_state_for_test().confirmed = true;
    testing::internal::CaptureStderr();
    sendOpen(h);
    ASSERT_TRUE(h.rol.awaitingAck());
    const size_t s0 = h.sends();
    exhaustRetries(h);
    const std::string log = testing::internal::GetCapturedStderr();

    EXPECT_GE(h.sends(), s0 + 1) << "retransmissions went out";
    EXPECT_TRUE(h.rol.commandFailed());
    EXPECT_FALSE(h.rol.session_confirmed()) << "and the session was torn down";
    EXPECT_EQ(occurrences(log, "Command failed after retries"), 1) << log;
}

// ---- the gate -----------------------------------------------------------------

TEST(SleepGate, ACoverOpAfterTheSleepAckIsIgnoredWithOneLogLineAndNothingElse) {
    GateRig h;
    h.rol.login_state_for_test().confirmed = true;
    h.sleepNow();
    ASSERT_TRUE(GP(h).node_asleep_());
    const size_t s0      = h.sends();
    const int    logins0 = countLoginFrames(h);
    h.failed.publishes   = 0;

    testing::internal::CaptureStderr();
    sendOpen(h);
    const std::string log = testing::internal::GetCapturedStderr();

    EXPECT_EQ(occurrences(log, "cover op ignored — node asleep until 03:53 (sleep acknowledged 21:53)"), 1) << log;
    EXPECT_EQ(h.sends(), s0) << "nothing sent";
    EXPECT_FALSE(h.rol.awaitingAck());
    EXPECT_FALSE(GP(h).ctl_cmd().deferred_until_login) << "and not held for the wake";
    EXPECT_EQ(GP(h).ctl_queue_.size(), 0u) << "no FIFO entry";
    EXPECT_FALSE(h.rol.commandFailed()) << "no Command Failed";
    EXPECT_EQ(h.failed.publishes, 0) << "the alarm sensor was not even touched";
    EXPECT_EQ(airOrder(h), (Order{"S4"})) << "only the sleep itself ever went out";

    testing::internal::CaptureStderr();
    h.clock.tick(120'000);                              // no retry ladder, no relogin
    const std::string later = testing::internal::GetCapturedStderr();
    EXPECT_EQ(h.sends(), s0);
    EXPECT_EQ(countLoginFrames(h), logins0) << "no forced relogin";
    EXPECT_EQ(occurrences(later, "Command failed"), 0) << later;
    EXPECT_EQ(occurrences(later, "retransmit"), 0) << later;
}

// Every sysop, not only cover ops: OTA, STATUS, WiFi, a mode switch.
TEST(SleepGate, EverySysopIsIgnoredWhileTheNodeSleepsAndNoneIsSentAtTheWake) {
    GateRig h;
    h.rol.login_state_for_test().confirmed = true;
    h.sleepNow();
    const size_t s0 = h.sends();

    testing::internal::CaptureStderr();
    h.rol.triggerOTA();
    h.rol.sendDebugSysop(kOpStatus);
    h.rol.sendDebugSysop(kOpWifiOn);
    h.rol.sendDebugSysop(kOpWifiOff);
    h.rol.set_auto_mode(true);
    const std::string log = testing::internal::GetCapturedStderr();

    EXPECT_EQ(occurrences(log, "sysop ignored — node asleep until 03:53"), 5) << log;
    EXPECT_EQ(h.sends(), s0);
    EXPECT_EQ(airOrder(h), (Order{"S4"}));
    EXPECT_EQ(GP(h).ctl_queue_.size(), 0u);
    EXPECT_FALSE(h.rol.commandFailed());

    // The wake: heard, new session. The OTA (and the rest) are NOT re-sent.
    h.time.set_now(kWakeAt + 5, true);
    GP(h).note_node_heard_();
    GP(h).login_state_for_test().relogin_pending = true;
    GP(h).confirm_session_();
    EXPECT_EQ(airOrder(h), (Order{"S4"})) << "an ignored command is gone, not postponed";
    EXPECT_FALSE(h.rol.awaitingAck());
}

// The sleep request itself is not a command to the sleeping node: it keeps its own
// "already pending" dedupe and is not refused by the gate.
TEST(SleepGate, ASleepRequestIsNeverRefusedByTheGate) {
    GateRig h;
    h.sleepNow();
    ASSERT_TRUE(GP(h).node_asleep_());
    const int sleeps0 = countSleepFrames(h);

    h.rol.enterSleep();

    EXPECT_EQ(countSleepFrames(h), sleeps0 + 1) << "the request went out";
    EXPECT_TRUE(h.rol.awaitingAck());
}

TEST(SleepGate, ASleepAlreadyPendingIsStillDedupedNotIgnoredByTheGate) {
    GateRig h;
    h.rol.enterSleep();
    const size_t s0 = h.sends();
    testing::internal::CaptureStderr();
    h.rol.enterSleep();
    const std::string log = testing::internal::GetCapturedStderr();
    EXPECT_EQ(occurrences(log, "Sleep already pending"), 1) << log;
    EXPECT_EQ(occurrences(log, "ignored — node asleep"), 0) << log;
    EXPECT_EQ(h.sends(), s0);
}

// ---- the edge: the boot margin before the modelled wake -------------------------

TEST(SleepGate, TheNodeIsTreatedAsAwakeFromElevenSecondsBeforeTheModelledWake) {
    GateRig h;                                           // slot 2: 5 s boot + 6 s stagger
    h.sleepNow();

    h.time.set_now(kWakeAt - 12, true);
    EXPECT_TRUE(GP(h).node_asleep_()) << "12 s ahead: still asleep";
    sendOpen(h);
    EXPECT_FALSE(h.rol.awaitingAck());

    h.time.set_now(kWakeAt - 11, true);
    EXPECT_FALSE(GP(h).node_asleep_()) << "exactly the margin ahead: awake";
    sendOpen(h);
    EXPECT_TRUE(h.rol.awaitingAck()) << "sent, and its ack ladder spans the boot";
}

TEST(SleepGate, TheMarginIsThe5SecondBootMarginPlus3SecondsPerLoginSlot) {
    EXPECT_EQ(sleepmodel::marginMs(0), 5000u);
    EXPECT_EQ(sleepmodel::marginMs(1), 8000u);
    EXPECT_EQ(sleepmodel::marginMs(4), 17000u);
}

TEST(SleepGate, AnOpAfterTheModelledWakeIsSent) {
    GateRig h;
    h.sleepNow();
    h.time.set_now(kWakeAt + 60, true);
    EXPECT_FALSE(GP(h).node_asleep_());
    sendOpen(h);
    EXPECT_TRUE(h.rol.awaitingAck());
}

// ---- hearing the node beats the model -------------------------------------------

TEST(SleepGate, ANodeHeardAgainIsAwakeAndItsOpIsSent) {
    GateRig h;
    h.sleepNow();
    h.time.set_now(kModeBNow + 100, true);               // an early reboot: it announces itself
    GP(h).note_node_heard_();
    ASSERT_GT(kWakeAt - (kModeBNow + 100), 3600);        // the model alone still says "hours"
    EXPECT_FALSE(GP(h).node_asleep_());
    sendOpen(h);
    EXPECT_TRUE(h.rol.awaitingAck());
}

// is_node_awake_()'s own "heard recently" window lapses after interactive_timeout_;
// the node then reads as asleep to the clock again although it has been heard since
// the sleep. The gate must not go back to refusing: awake stays awake until the
// next acknowledged sleep.
TEST(SleepGate, ANodeHeardSinceTheSleepStaysAwakeAfterTheHeardWindowLapses) {
    GateRig h;
    h.sleepNow();
    h.time.set_now(kModeBNow + 100, true);
    GP(h).note_node_heard_();
    h.time.set_now(kModeBNow + 100 + 7200, true);        // well past the 30 min window
    // Since review rollout-3 D2 the hearing consumes the sleep record, so the
    // clock model itself no longer says asleep again.
    EXPECT_TRUE(GP(h).is_node_awake_());
    ASSERT_LT(kModeBNow + 100 + 7200, kWakeAt - 100);
    EXPECT_FALSE(GP(h).node_asleep_());
    sendOpen(h);
    EXPECT_TRUE(h.rol.awaitingAck());
}

// ---- an unconfirmed sleep: the node is treated as awake ----------------------------

TEST(SleepGate, AnUnconfirmedSleepLeavesTheNodeAwakeAndCommandsGoOut) {
    GateRig h;
    h.rol.login_state_for_test().confirmed = true;
    h.rol.enterSleep();
    exhaustRetries(h);
    ASSERT_TRUE(GP(h).ctl_cmd().sleep_unconfirmed);
    ASSERT_EQ(h.rol.last_sleep_epoch_, 0u);

    EXPECT_FALSE(GP(h).node_asleep_());
    const size_t s0 = h.sends();
    sendOpen(h);
    EXPECT_GT(h.sends(), s0) << "sent";
    EXPECT_TRUE(h.rol.awaitingAck());
}

TEST(SleepGate, TheUnconfirmedFlagWinsOverAStaleSleepStamp) {
    // A stamp from an EARLIER acknowledged sleep must not make an unconfirmed
    // newer sleep look like sleep.
    GateRig h;
    h.rol.login_state_for_test().confirmed = true;
    h.rol.last_sleep_epoch_ = kModeBNow + 1;
    h.rol.last_heard_epoch_ = kModeBNow;
    ASSERT_TRUE(GP(h).node_asleep_()) << "precondition: the stamp alone says asleep";
    GP(h).ctl_cmd_.sleep_unconfirmed = true;
    EXPECT_FALSE(GP(h).node_asleep_());
}

// ---- what waits behind an in-flight sleep is still delivered at the wake --------------

TEST(SleepGate, ACommandQueuedBehindAnInFlightSleepIsHeldAndDeliveredAtTheWake) {
    GateRig h;
    h.rol.enterSleep();
    ASSERT_TRUE(DP(h).sleep_op_in_flight_());
    testing::internal::CaptureStderr();
    sendOpen(h);                                         // NOT asleep yet: queued, not ignored
    const std::string queued = testing::internal::GetCapturedStderr();
    EXPECT_EQ(occurrences(queued, "ignored"), 0) << queued;
    ASSERT_EQ(GP(h).ctl_queue_.size(), 1u);

    ackSleep(h);
    EXPECT_TRUE(GP(h).node_asleep_());
    EXPECT_TRUE(GP(h).ctl_cmd().deferred_until_login) << "held for the wake, as hardware-verified";
    EXPECT_EQ(airOrder(h), (Order{"S4"}));

    h.time.set_now(kWakeAt + 5, true);                   // the node is back
    GP(h).note_node_heard_();
    GP(h).login_state_for_test().relogin_pending = true;
    GP(h).confirm_session_();
    EXPECT_TRUE(h.rol.awaitingAck());
    EXPECT_EQ(airOrder(h), (Order{"S4", "C0"})) << "the held cover op (OPEN) went out once";
}

// ---- other nodes and modes -------------------------------------------------------------

TEST(SleepGate, AnAutoModeNodeIsNeverGated) {
    GateRig h;
    h.rol.set_auto_mode_default(true);
    h.rol.last_sleep_epoch_ = kModeBNow + 1;             // a stamp that would mean "asleep"
    h.rol.last_heard_epoch_ = kModeBNow;
    EXPECT_FALSE(GP(h).node_asleep_());
    sendOpen(h);
    EXPECT_TRUE(h.rol.awaitingAck()) << "an auto node's own flow is unchanged";
    EXPECT_EQ(GP(h).sleep_state_(), sleepmodel::State::Auto);
}

TEST(SleepGate, TwoNodesAreGatedIndependently) {
    TwoNodeHub h(false, false);
    TzGuard tz(0);
    for (LORAClient *r : {&h.rol_1, &h.rol_2}) {
        r->registered_ = true;
        r->login_state_for_test().login_acked = true;
        r->login_state_for_test().pending_session_id = 0x1234;
        GP(*r).login_slot_ = 0;
    }
    h.rol_1.last_sleep_epoch_ = kModeBNow + 1;           // node 17 sleeps, node 18 does not
    h.rol_1.last_heard_epoch_ = kModeBNow;
    ASSERT_TRUE(GP(h.rol_1).node_asleep_());
    ASSERT_FALSE(GP(h.rol_2).node_asleep_());

    sendOpenTo(h.rol_1);
    sendOpenTo(h.rol_2);

    EXPECT_FALSE(h.rol_1.awaitingAck());
    EXPECT_TRUE(h.rol_2.awaitingAck());
    EXPECT_EQ(airOrder(h.radio, 17), (Order{}));
    EXPECT_EQ(airOrder(h.radio, 18), (Order{"C0"}));
}

TEST(SleepGate, ATimedModeNodeIsGatedLikeAModeANode) {
    ensure_psa_ready();
    ModeBRig r;
    TzGuard tz(0);
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    r.rol.notePhaseReportForTest(2, 100, 200, 12, 0, /*node_timed_rx=*/true);   // promoted
    r.rol.enterSleep();
    r.secs(3);
    ackSleep(r);
    ASSERT_TRUE(GP(r).node_asleep_());
    const size_t s0 = r.tracker.sent_copies.size();

    sendClose(r.rol);
    r.rol.triggerOTA();

    EXPECT_EQ(r.tracker.sent_copies.size(), s0) << "nothing sent (the session is encrypted: count copies)";
    EXPECT_FALSE(r.rol.awaitingAck());
    EXPECT_EQ(GP(r).ctl_queue_.size(), 0u);
}

// ---- the cover entity ----------------------------------------------------------------------

namespace {
class DrivenCover : public esphome::loracov::LoraCoverComponent {
public:
    void drive(const esphome::cover::CoverCall &c) { this->control(c); }
    bool busy() const { return this->busy_; }
};
}  // namespace

// HA state after an ignored op: the entity stays at its REAL position, is not busy,
// claims no target, and the unchanged state is re-published once so the UI drops
// whatever it showed optimistically.
TEST(SleepGate, AnIgnoredCoverCallLeavesTheEntityAtItsRealPositionAndNotBusy) {
    GateRig h;
    DrivenCover cover;
    makeCover(h.rol, cover);
    cover.position = 0.7f;
    h.sleepNow();
    const int published0 = cover.publish_count();
    const size_t s0 = h.sends();

    esphome::cover::CoverCall call;
    call.set_position(0.2f);
    cover.drive(call);

    EXPECT_EQ(h.sends(), s0);
    EXPECT_FLOAT_EQ(cover.position, 0.7f) << "the move did not happen";
    EXPECT_FLOAT_EQ(cover.last_published(), 0.7f);
    EXPECT_EQ(cover.publish_count(), published0 + 1) << "the real state is re-published";
    EXPECT_FALSE(cover.busy()) << "not stuck 'moving'";

    esphome::cover::CoverCall stop;
    stop.set_stop(true);
    cover.drive(stop);
    EXPECT_EQ(h.sends(), s0) << "a stop is a command too";
    EXPECT_FLOAT_EQ(cover.position, 0.7f);
}

TEST(SleepGate, AnAcceptedCoverCallStillMarksTheEntityBusy) {
    GateRig h;
    DrivenCover cover;
    makeCover(h.rol, cover);
    cover.position = 0.7f;
    esphome::cover::CoverCall call;
    call.set_position(0.2f);
    cover.drive(call);
    EXPECT_TRUE(cover.busy());
    EXPECT_TRUE(h.rol.awaitingAck());
}

// ===========================================================================
// FEATURE 2: the "Asleep" binary sensor and the "Sleep Status" text sensor.
// ===========================================================================

TEST(SleepStatus, AwakeThenAsleepOnTheAckThenAwakeWhenTheNodeIsHeard) {
    GateRig h;
    GP(h).refresh_sleep_status_();
    EXPECT_FALSE(h.asleep.state);
    EXPECT_EQ(h.status.state, "awake");

    h.sleepNow();
    EXPECT_TRUE(h.asleep.state);
    EXPECT_EQ(h.status.state, "asleep until 03:53");

    h.time.set_now(kModeBNow + 500, true);
    GP(h).note_node_heard_();
    EXPECT_FALSE(h.asleep.state);
    EXPECT_EQ(h.status.state, "awake");
}

TEST(SleepStatus, AQuietNodeTurnsAwakeAtTheModelledWakeWithoutHearingAnything) {
    GateRig h;
    h.rol.set_sleep_duration(600);
    GP(h).login_slot_ = 0;                               // margin 5 s
    GP(h).refresh_sleep_status_();
    h.sleepNow();
    ASSERT_TRUE(h.asleep.state);

    h.clock.tick(300'000);                               // time has not moved: nothing changes
    EXPECT_TRUE(h.asleep.state);

    h.time.set_now(kSleepStamp + 600 - 4, true);         // inside the margin, still silent
    h.clock.tick(300'000);                               // the refresh timeout lands
    EXPECT_FALSE(h.asleep.state) << "OFF without any uplink";
    EXPECT_EQ(h.status.state, "awake");
}

TEST(SleepStatus, AnUnconfirmedSleepIsShownAndClearedWhenTheNodeIsHeard) {
    GateRig h;
    h.rol.login_state_for_test().confirmed = true;
    GP(h).refresh_sleep_status_();
    h.rol.enterSleep();
    exhaustRetries(h);
    EXPECT_FALSE(h.asleep.state);
    EXPECT_EQ(h.status.state, "sleep unconfirmed");

    h.time.set_now(kModeBNow + 30, true);
    GP(h).note_node_heard_();
    EXPECT_EQ(h.status.state, "awake");
}

TEST(SleepStatus, AnAutoModeNodeReadsAutoModeAndNeverAsleep) {
    GateRig h;
    h.rol.set_auto_mode_default(true);
    h.rol.last_sleep_epoch_ = kModeBNow + 1;
    GP(h).refresh_sleep_status_();
    EXPECT_FALSE(h.asleep.state);
    EXPECT_EQ(h.status.state, "auto mode");
}

TEST(SleepStatus, PublishesOnlyOnChange) {
    GateRig h;
    GP(h).refresh_sleep_status_();
    h.sleepNow();
    const int b = h.asleep.publishes;
    const int t = h.status.publishes;
    for (int i = 0; i < 6; ++i) GP(h).refresh_sleep_status_();
    h.clock.tick(200'000);
    EXPECT_EQ(h.asleep.publishes, b) << "no spam";
    EXPECT_EQ(h.status.publishes, t) << "no spam";
    h.time.set_now(kModeBNow + 30, true);
    GP(h).note_node_heard_();                            // a real change
    EXPECT_EQ(h.asleep.publishes, b + 1);
    EXPECT_EQ(h.status.publishes, t + 1);
    GP(h).note_node_heard_();
    EXPECT_EQ(h.asleep.publishes, b + 1);
    EXPECT_EQ(h.status.publishes, t + 1);
}

// A restored sleep becomes visible once the clock is valid: the slow safety net.
TEST(SleepStatus, TheSafetyNetShowsARestoredSleepOnceTheClockIsValid) {
    GateRig h;
    h.time.set_now(kModeBNow, /*valid=*/false);
    h.rol.last_sleep_epoch_ = kModeBNow + 1;             // restored from NVS
    GP(h).start_sleep_status_();
    EXPECT_FALSE(h.asleep.state) << "no clock: cannot tell, assume awake";
    h.time.set_now(kModeBNow + 5, /*valid=*/true);
    h.clock.tick(61'000);
    EXPECT_TRUE(h.asleep.state);
    EXPECT_EQ(h.status.state, "asleep until 03:53");
}

// =============================================================================
// F3 (docs/mac-review-2026-10-16.md): a POSITION report is telemetry, never
// delivery evidence. The node publishes POSITION at the end of EVERY motor move,
// including button- and schedule-driven ones, and CoverPosition carries no echo
// of the command it would be answering. Until 2026-10-16 any POSITION that
// arrived while a cover op was awaiting its ack completed that op, so a command
// lost on the air while a schedule move happened to finish showed as delivered.
// The CommandAck (plus the node's AckCache re-ack of a duplicate) is the only
// confirmation; the position still reaches the cover entity unchanged.
// =============================================================================
namespace {
std::vector<uint8_t> plaintextPositionFrom(uint8_t sender, uint32_t msgid, float pos) {
    proto_sim::LoraClientResponseMessage m;
    m.header.destAddress   = esphome::lora_tracker::kHubAddress;
    m.header.destSubnet    = 2;
    m.header.senderAddress = sender;
    m.header.msgId         = msgid;
    m.proto                = proto_sim::LoraClientResponseMessage::Proto::Position;
    m.position.position    = pos;
    return proto_sim::serialize_resp(m);
}
// Every copy of the cover op `id` that has gone on the air (a retry re-sends the
// same packed frame, so it repeats the msgid).
int coverFramesWithId(proto_sim::SimRadio &radio, uint32_t id) {
    int n = 0;
    const auto frames = radio.hub_to_node_frames();
    for (const auto &f : frames) {
        auto m = proto_sim::as_op(f);
        n += (m && m->cmd == OpCmd::Operation && m->header.msgId == id);
    }
    return n;
}
}  // namespace

TEST(PositionIsNotAnAck, ASpontaneousPositionLeavesAnUnackedCoverOpPendingAndRetrying) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    esphome::loracov::LoraCoverComponent cover;
    makeCover(h.rol, cover);
    h.rol.registered_ = true;
    sendOpen(h);
    ASSERT_TRUE(h.rol.awaitingAck());
    const uint32_t id = DP(h).ctl().last_fcnt;
    ASSERT_NE(id, 0u);
    ASSERT_EQ(coverFramesWithId(h.radio, id), 1);

    // A schedule/button move on the node ends and reports where it stopped, over
    // the real receive path (no session yet: the plaintext bootstrap path).
    auto pos = plaintextPositionFrom(18, 5, 0.42f);
    h.rol.set_response(pos.data(), pos.size());

    EXPECT_FLOAT_EQ(cover.position, 0.42f) << "the position itself still reaches the cover entity";
    EXPECT_TRUE(h.rol.awaitingAck()) << "a position report is not the command's ack";
    EXPECT_FALSE(h.rol.commandFailed());

    h.clock.tick(3050);                                  // the first ack wait expires
    EXPECT_EQ(coverFramesWithId(h.radio, id), 2) << "the command is retransmitted";
    EXPECT_TRUE(h.rol.awaitingAck());

    deliverAck(h.rol, id);                               // the real ack completes it
    EXPECT_FALSE(h.rol.awaitingAck());
    EXPECT_FALSE(h.rol.commandFailed());
}

// The same rule at the dispatch seam both receive paths share (plaintext and
// decrypted uplinks reach dispatch_payload_ alike).
TEST(PositionIsNotAnAck, APositionAtTheDispatchSeamDoesNotCompleteACoverOp) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    sendOpen(h);
    ASSERT_TRUE(h.rol.awaitingAck());
    ASSERT_EQ(DP(h).ctl_cmd().kind, DlvProbe::TrackedOpKind::COVER);
    hubframes::Up pos{};
    pos.proto_case = hubframes::UL_POSITION;

    QP(h).dispatch_payload_(&pos);

    EXPECT_TRUE(h.rol.awaitingAck());
}

// =============================================================================
// S2 characterization (docs/mac-separation-layering-plan.md): what the hub's
// MAC-2 key state does today, pinned BEFORE it moves into one SessionKeyStore.
// Generation is per node address and per listener lifetime; clearing keys keeps
// the counter; a frame sealed before a clear is never retagged after it; two
// nodes never disturb each other's generation.
// =============================================================================
namespace {
struct KeyStoreProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::clearSessionKeys_;
};
KeyStoreProbe &KP(LORAClient &c) { return static_cast<KeyStoreProbe &>(c); }
}  // namespace

TEST(KeyStoreS2, AFreshListenerForTheSameAddressStartsAtGenerationOneAgain) {
    { MsgidGuardFixture f; ASSERT_EQ(f.rol.sessionGenerationForTest(), 1u); }
    { MsgidGuardFixture g; EXPECT_EQ(g.rol.sessionGenerationForTest(), 1u)
          << "the generation belongs to the listener, not to a process-wide counter"; }
}

TEST(KeyStoreS2, ClearingTheKeysKeepsTheGenerationCounterMonotonic) {
    MsgidGuardFixture f;
    ASSERT_EQ(f.rol.sessionGenerationForTest(), 1u);
    KP(f.rol).clearSessionKeys_();
    EXPECT_EQ(f.rol.sessionGenerationForTest(), 1u) << "a clear does not reset the counter";
    ASSERT_TRUE(f.rol.deriveSessionKeysForTest(0xDEADBEEFu, kTestNodeNonce));
    EXPECT_EQ(f.rol.sessionGenerationForTest(), 2u) << "and the next session is a NEW generation";
}

TEST(KeyStoreS2, AFrameSealedBeforeAClearIsNeverRetaggedAfterIt) {
    MsgidGuardFixture f;
    f.rol.mark_session_confirmed_for_test();
    f.rol.send_remote_config();                          // seals: snapshots generation 1
    { RetagCase c; uint8_t want[framecrypto::kSessionCmacTagBytes];
      c.oracle(f.base, want);
      ASSERT_TRUE(retagLikeLast(f.tracker, 18, c)) << "control";
      EXPECT_EQ(0, memcmp(c.tag, want, sizeof(want))) << "the tag is the oracle's"; }
    KP(f.rol).clearSessionKeys_();
    const uint32_t before = f.rol.staleSessionDropsForTest();
    RetagCase c; memset(c.tag, 0xAA, sizeof(c.tag));
    EXPECT_FALSE(retagLikeLast(f.tracker, 18, c));
    EXPECT_EQ(f.rol.staleSessionDropsForTest(), before + 1) << "counted as stale";
    for (uint8_t b : c.tag) EXPECT_EQ(b, 0xAA);
}

// D8: a Control command's cmd_id comes from one hub-wide counter, so ids order
// commands across nodes (the node refuses to run one older than what it ran).
TEST(KeyStoreS2, CommandIdsAreOneHubWideSequenceAcrossNodes) {
    MsgidGuardFixture f;                                  // node 18
    LORAClient other;
    other.set_name("other");
    other.set_short_address(17);
    other.set_subnet_address(2);
    other.set_address(0x0102030405ULL);
    other.set_time(&f.time);
    f.tracker.register_client(&other);
    auto issue = [](LORAClient &c) {
        c.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_OPEN, 0.0f);
        return SP(c).ctl_cmd().generation;
    };
    const uint32_t a = issue(other);
    const uint32_t b = issue(f.rol);
    const uint32_t c = issue(other);
    EXPECT_LT(a, b);
    EXPECT_LT(b, c) << "node 17's second command is later than node 18's";
}

TEST(KeyStoreS2, TwoNodesKeepIndependentGenerationsAndSealSnapshots) {
    MsgidGuardFixture f;                                  // node 18, generation 1
    LORAClient other;
    other.set_name("other");
    other.set_short_address(17);
    other.set_subnet_address(2);
    other.set_address(0x0102030405ULL);
    other.set_time(&f.time);
    f.tracker.register_client(&other);
    ASSERT_TRUE(other.deriveSessionKeysForTest(0x17171717u, kTestNodeNonce));
    other.mark_session_confirmed_for_test();
    other.send_remote_config();                           // node 17 sealed under its generation 1
    f.rol.mark_session_confirmed_for_test();
    f.rol.send_remote_config();                           // node 18 sealed under its generation 1

    ASSERT_TRUE(f.rol.deriveSessionKeysForTest(0xDEADBEEFu, kTestNodeNonce));   // node 18 re-keys
    ASSERT_EQ(f.rol.sessionGenerationForTest(), 2u);
    EXPECT_EQ(other.sessionGenerationForTest(), 1u) << "node 17 is untouched";

    RetagCase c17; c17.hdr.destaddress = 17; memset(c17.tag, 0xAA, sizeof(c17.tag));
    EXPECT_TRUE(retagLikeLast(f.tracker, 17, c17)) << "node 17's copy still retags";
    bool changed = false;
    for (uint8_t b : c17.tag) changed |= (b != 0xAA);
    EXPECT_TRUE(changed);
    RetagCase c18;
    EXPECT_FALSE(retagLikeLast(f.tracker, 18, c18)) << "node 18's old copy is stale";
}

// =============================================================================
// F4 (docs/mac-review-2026-10-16.md): K_enc/K_mac generation pairing must hold
// PER FRAME. Before S4 the retag checked a per-destination snapshot that the next
// seal for that destination overwrote, so a frame still stored from generation g
// passed once anything was sealed under g+1: its copies went out with a g+1 tag
// over a g ciphertext (the node verifies, then decrypts garbage). Since S4 the
// copy sealer travels with the frame, bound to the key epoch it was sealed under.
// =============================================================================
TEST(F4PerFrameSeal, AStoredFrameSealedBeforeAReKeyIsNeverTaggedAfterIt) {
    MsgidGuardFixture f;
    f.rol.mark_session_confirmed_for_test();
    f.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_OPEN, 0.0f);
    f.clock.tick(10);
    const uint32_t id = static_cast<AckProbe &>(f.rol).ctl().last_fcnt;
    ASSERT_NE(id, 0u);
    auto copiesOf = [&](uint32_t msgid) {
        int n = 0;
        const auto frames = f.radio.hub_to_node_frames();
        for (const auto &fr : frames) {
            auto m = proto_sim::as_op(fr);
            n += (m && m->cmd == proto_sim::LoraClientOperationMessage::Cmd::Encrypted &&
                  m->header.msgId == msgid);
        }
        return n;
    };
    ASSERT_EQ(copiesOf(id), 1) << "precondition: the op went out once, sealed";

    // A re-key that does NOT pass through send_login (which would drop the
    // stored frame): the generation moves on, and a new frame is sealed under it.
    ASSERT_TRUE(f.rol.deriveSessionKeysForTest(0xDEADBEEFu, kTestNodeNonce));
    f.rol.send_remote_config();
    f.clock.tick(10);

    f.clock.tick(3050);                                  // the op's retry re-sends the STORED frame
    EXPECT_EQ(copiesOf(id), 1)
        << "the stored frame belongs to the old keys: its retry copy must be dropped, never tagged";
}

// S4: every frame leaves through mac0_send_, which attaches the frame's OWN copy
// sealer -- for a sealed frame the MAC-2 one, bound to this node; for a
// plaintext frame none.
TEST(F4PerFrameSeal, ASealedFrameCarriesItsOwnCopySealerAndAPlaintextOneNone) {
    MsgidGuardFixture f;
    f.rol.mark_session_confirmed_for_test();
    f.rol.send_remote_config();
    ASSERT_FALSE(f.tracker.sent_policy.empty());
    const auto &sealed = f.tracker.sent_policy.back();
    EXPECT_EQ(sealed.sealer, &mac2::LinkSecurity::copySealerV1);   // over the raw copy (S8)
    const mac2::FrameSeal b = mac2::FrameSeal::fromBinding(sealed.seal_binding);
    EXPECT_TRUE(b.sealed);
    EXPECT_EQ(b.peer, 18u);

    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;                            // no session: plaintext
    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_OPEN, 0.0f);
    ASSERT_FALSE(h.tracker.sent_policy.empty());
    EXPECT_EQ(h.tracker.sent_policy.back().sealer, nullptr);
    EXPECT_EQ(h.tracker.sent_policy.back().seal_binding, 0u);
}

// The frame's binding names the keys it was sealed under: after a fresh LOGIN
// challenge (keys cleared) or a re-key, the sealer refuses a copy of it, and the
// refusal is counted as stale.
TEST(F4PerFrameSeal, TheCopySealerRefusesAFrameAfterAClearAndAfterAReKey) {
    MsgidGuardFixture f;
    f.rol.mark_session_confirmed_for_test();
    f.rol.send_remote_config();
    uint64_t binding = f.tracker.sent_policy.back().seal_binding;
    RetagCase c;
    mac::MacHdr hdr = c.mac();
    const std::vector<uint8_t> cb = c.bytes();
    uint8_t tag[8];
    ASSERT_TRUE(mac2::LinkSecurity::copySealerV1(&binding, hdr, cb.data(), cb.size(), tag)) << "control";
    ASSERT_TRUE(f.rol.deriveSessionKeysForTest(0xDEADBEEFu, kTestNodeNonce));
    const uint32_t before = f.rol.staleSessionDropsForTest();
    EXPECT_FALSE(mac2::LinkSecurity::copySealerV1(&binding, hdr, cb.data(), cb.size(), tag))
        << "re-keyed since the frame was sealed";
    EXPECT_EQ(f.rol.staleSessionDropsForTest(), before + 1);
    // A frame sealed under the NEW keys is fine...
    ackConfigPushes(f.rol);   // the setup channel takes the next config once the last is acked
    f.rol.send_remote_config();
    uint64_t fresh = f.tracker.sent_policy.back().seal_binding;
    EXPECT_TRUE(mac2::LinkSecurity::copySealerV1(&fresh, hdr, cb.data(), cb.size(), tag));
    // ...until the keys are cleared (a fresh LOGIN challenge).
    KP(f.rol).clearSessionKeys_();
    EXPECT_FALSE(mac2::LinkSecurity::copySealerV1(&fresh, hdr, cb.data(), cb.size(), tag));
    EXPECT_FALSE(mac2::LinkSecurity::copySealerV1(nullptr, hdr, cb.data(), cb.size(), tag)) << "no binding";
}

// H-1 host sanity (S4): the per-copy sealer on its hot path -- one stack-built
// CMAC input, two map look-ups and one psa_mac_compute under the key lock. The
// bench budget is 1 ms p50 / 3 ms max on the ESP32; on a host it must be far
// below that, and a regression of an order of magnitude (a heap allocation per
// byte, a key re-import per copy) shows up here before a bench run.
TEST(F4PerFrameSeal, TheCopySealerHotPathStaysCheapOnTheHost) {
    MsgidGuardFixture f;
    f.rol.mark_session_confirmed_for_test();
    f.rol.send_remote_config();
    uint64_t binding = f.tracker.sent_policy.back().seal_binding;
    RetagCase c;
    mac::MacHdr hdr = c.mac();
    const std::vector<uint8_t> cb = c.bytes();
    uint8_t ct[120];
    for (size_t i = 0; i < sizeof(ct); ++i) ct[i] = (uint8_t) i;
    std::vector<int64_t> us;
    us.reserve(2000);
    uint8_t tag[8];
    for (int i = 0; i < 2000; ++i) {
        hdr.burst_idx = (uint8_t) (i % 17);
        const auto t0 = std::chrono::steady_clock::now();
        const bool ok = mac2::LinkSecurity::copySealerV1(&binding, hdr, ct, sizeof(ct), tag);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_TRUE(ok);
        us.push_back(std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count());
    }
    std::sort(us.begin(), us.end());
    EXPECT_LT(us[us.size() / 2], 200) << "p50 us";
    EXPECT_LT(us[us.size() * 99 / 100], 1000) << "p99 us";
}

// The other half of F4: under UNCHANGED keys the stored frame's retry carries the
// same binding and is tagged -- it goes out, and the node can verify and open it.
TEST(F4PerFrameSeal, AStoredFramesRetryUnderTheSameKeysIsTaggedAndVerifies) {
    MsgidGuardFixture f;
    f.rol.mark_session_confirmed_for_test();
    f.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_OPEN, 0.0f);
    f.clock.tick(10);
    const uint32_t id = static_cast<AckProbe &>(f.rol).ctl().last_fcnt;
    f.clock.tick(3050);                                  // the retry re-sends the stored frame
    int copies = 0, opened = 0;
    const auto frames = f.radio.hub_to_node_frames();
    for (const auto &fr : frames) {
        auto m = proto_sim::as_op(fr);
        if (!m || m->cmd != proto_sim::LoraClientOperationMessage::Cmd::Encrypted ||
            m->header.msgId != id)
            continue;
        ++copies;
        opened += decrypt_downlink(fr, f.base).has_value();
    }
    EXPECT_EQ(copies, 2) << "the original and its retry";
    EXPECT_EQ(opened, 2) << "both verify under the node's keys";
}

// =============================================================================
// S3 characterization (docs/mac-separation-layering-plan.md): the hub's MAC-1
// counters, pinned BEFORE they move into mac1::Sequencer (ForwardRatchet).
// Window: accept only rx < msgid <= rx + 1024. Persistence cadence: every msgid
// handed out and every committed uplink is saved at once (one write each);
// a login reset, the boot margin and the NVS apply write nothing themselves.
// =============================================================================
namespace {
esphome::lora_tracker::LORAClientRestoreState lastSaved() {
    esphome::lora_tracker::LORAClientRestoreState r{};
    const auto &b = esphome::prefs_last_save();
    EXPECT_EQ(b.size(), sizeof(r));
    if (b.size() == sizeof(r)) memcpy(&r, b.data(), sizeof(r));
    return r;
}
std::vector<uint8_t> plainAvail(uint8_t sender, uint32_t msgid) {
    return real_helpers::serialize_avail(sender, msgid);
}
}  // namespace

TEST(Mac1HubS3, EveryHandedOutMsgidIsPersistedAtOnceOneWriteEach) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    const uint32_t tx0 = h.rol.incrTxFcnt();
    const int n0 = esphome::prefs_save_count();
    const uint32_t a = h.rol.incrTxFcnt();
    const uint32_t b = h.rol.incrTxFcnt();
    EXPECT_EQ(a, tx0 + 1);
    EXPECT_EQ(b, tx0 + 2);
    EXPECT_EQ(esphome::prefs_save_count(), n0 + 2) << "one write per msgid";
    EXPECT_EQ(lastSaved().tx_fcnt, b) << "written before it is used";
}

TEST(Mac1HubS3, TheReceiveWindowIsStrictlyForwardAndAtMost1024Wide) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    give_session(h.rol);
    auto first = plainAvail(18, 10);
    feed_sealed(h.rol, first);
    ASSERT_EQ(h.rol.sequencer().rxId(), 10u);
    for (uint32_t bad : {10u, 9u, 10u + 1025u}) {
        auto f = plainAvail(18, bad);
        feed_sealed(h.rol, f);
        EXPECT_EQ(h.rol.sequencer().rxId(), 10u) << "refused: " << bad;
    }
    auto edge = plainAvail(18, 10u + 1024u);
    const int n0 = esphome::prefs_save_count();
    feed_sealed(h.rol, edge);
    EXPECT_EQ(h.rol.sequencer().rxId(), 10u + 1024u) << "the window's far edge is in";
    EXPECT_EQ(esphome::prefs_save_count(), n0 + 1) << "one write per committed uplink";
    EXPECT_EQ(lastSaved().rx_fcnt, 10u + 1024u);
}

// A refused id is not ACTED ON either (nothing forwarded), and an id the mark
// skipped over stays refused: the hub ratchets, it keeps no reorder window.
TEST(Mac1HubS3, ARefusedOrSkippedOverIdIsNeitherCommittedNorForwarded) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    give_session(h.rol);
    RecordingNode node;
    h.rol.register_lora_node(&node);
    for (uint32_t id : {10u, 15u}) {
        auto f = plainAvail(18, id);
        feed_sealed(h.rol, f);
    }
    ASSERT_EQ(h.rol.sequencer().rxId(), 15u);
    ASSERT_EQ(node.got.size(), 2u);
    for (uint32_t bad : {12u, 15u, 15u + 1025u}) {
        auto f = plainAvail(18, bad);
        feed_sealed(h.rol, f);
        EXPECT_EQ(h.rol.sequencer().rxId(), 15u) << bad;
    }
    EXPECT_EQ(node.got.size(), 2u) << "no refused frame reached a child";
}

TEST(Mac1HubS3, AnAuthenticatedUplinkCommitsAndPersistsOnceAForgedOneNeither) {
    MsgidGuardFixture f;
    const uint32_t rx = f.rol.sequencer().rxId();
    const int n0 = esphome::prefs_save_count();
    auto bad = sealed_uplink_bytes(f.base, rx + 1, avail_payload(), 0, /*corrupt_tag=*/true);
    f.rol.set_response(bad.data(), bad.size());
    EXPECT_EQ(f.rol.sequencer().rxId(), rx) << "checked, not committed";
    EXPECT_EQ(esphome::prefs_save_count(), n0);
    auto good = sealed_uplink_bytes(f.base, rx + 1, avail_payload());
    f.rol.set_response(good.data(), good.size());
    EXPECT_EQ(f.rol.sequencer().rxId(), rx + 1);
    EXPECT_EQ(esphome::prefs_save_count(), n0 + 1);
    EXPECT_EQ(lastSaved().rx_fcnt, rx + 1);
}

TEST(Mac1HubS3, ALoginResetZeroesBothCountersWithoutAWriteAndTheNextIdIsOne) {
    real_helpers::RealHubHarness f{18, kMacRol2};      // no login-ack sink on this radio
    f.rol.registered_ = true;
    f.rol.incrTxFcnt();
    ASSERT_GT(f.rol.sequencer().txId(), 0u);
    f.rol.login_state_for_test().pending_session_id = 0;                      // a FRESH challenge
    const int n0 = esphome::prefs_save_count();
    f.rol.send_login();
    EXPECT_EQ(f.rol.sequencer().rxId(), 0u);
    EXPECT_EQ(f.rol.sequencer().txId(), 1u) << "the LOGIN itself took id 1";
    EXPECT_EQ(esphome::prefs_save_count(), n0 + 1) << "only the LOGIN's id was written";
    EXPECT_EQ(lastSaved().tx_fcnt, 1u);
}

TEST(Mac1HubS3, TheBootMarginMovesTxWithoutAWriteAndTheNextIdIsPersisted) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    const uint32_t tx = h.rol.incrTxFcnt();
    ::NodeWakeBeacon b = NODE_WAKE_BEACON__INIT;
    const int n0 = esphome::prefs_save_count();
    h.rol.advance_tx_for_boot_(&b);
    EXPECT_EQ(h.rol.sequencer().txId(), tx + modebsup::kTxBootMargin);
    EXPECT_EQ(esphome::prefs_save_count(), n0) << "the margin itself writes nothing";
    const uint32_t next = h.rol.incrTxFcnt();
    EXPECT_EQ(next, tx + modebsup::kTxBootMargin + 1);
    EXPECT_EQ(esphome::prefs_save_count(), n0 + 1);
    EXPECT_EQ(lastSaved().tx_fcnt, next);
}

TEST(Mac1HubS3, TheNvsApplyRestoresRxAndTxPlus64) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    esphome::lora_tracker::LORAClientRestoreState r{};
    r.version = esphome::lora_tracker::LORAListener::kRestoreStateVersion;
    r.rx_fcnt = 100;
    r.tx_fcnt = 200;
    r.logged_in = true;
    const int n0 = esphome::prefs_save_count();
    r.apply(&h.rol);
    EXPECT_EQ(h.rol.sequencer().rxId(), 100u);
    EXPECT_EQ(h.rol.sequencer().txId(), 264u);
    EXPECT_EQ(esphome::prefs_save_count(), n0);
    EXPECT_EQ(h.rol.incrTxFcnt(), 265u);
    EXPECT_EQ(lastSaved().tx_fcnt, 265u);
    EXPECT_EQ(lastSaved().rx_fcnt, 100u);
}

TEST(Mac1HubS3, AMacPingReservationTakesABlockAndPersistsItsEnd) {
    MsgidGuardFixture f;
    f.rol.mark_session_confirmed_for_test();
    const uint32_t tx = f.rol.sequencer().txId();
    f.rol.start_mac_ping(/*duration_s=*/10, /*grid_ms=*/1000, true, 0, /*crypto=*/true);
    // frames = 10 s / 1 s + 2 = 12: ids tx+1 .. tx+12 reserved.
    EXPECT_EQ(f.rol.sequencer().txId(), tx + 12);
    EXPECT_EQ(lastSaved().tx_fcnt, tx + 12) << "the reservation's end is persisted";
    f.rol.stop_mac_ping();
}

// =============================================================================
// S5 characterization: the hub's MAC-0 timing commit. The tracker's receive
// stamp (T0 and its uncertainty) of the frame being processed becomes this
// node's uplink origin only once the frame earned it (MAC-1 commit), only when
// its length is a trustworthy T0 input, and it is the stamp of THAT frame.
// =============================================================================
TEST(Mac0TimingS5, TheCommittedOriginIsThisFramesStampAndUncertainty) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    give_session(h.rol);
    h.tracker.last_rx_t0_us_v  = 123'000;
    h.tracker.rx_uncertainty_v = 250;
    auto a = serialize_avail(18, 1);
    feed_sealed(h.rol, a);
    EXPECT_EQ(h.rol.link_timing().last_uplink_t0_us(), 123'000);
    EXPECT_EQ(h.rol.link_timing().last_uplink_unc_us(), 250u);

    // A refused frame (stale id) commits nothing: the origin stays.
    h.tracker.last_rx_t0_us_v  = 456'000;
    h.tracker.rx_uncertainty_v = 999;
    auto stale = serialize_avail(18, 1);
    feed_sealed(h.rol, stale);
    EXPECT_EQ(h.rol.link_timing().last_uplink_t0_us(), 123'000);
    EXPECT_EQ(h.rol.link_timing().last_uplink_unc_us(), 250u);

    // The next admitted one moves both.
    auto b = serialize_avail(18, 2);
    feed_sealed(h.rol, b);
    EXPECT_EQ(h.rol.link_timing().last_uplink_t0_us(), 456'000);
    EXPECT_EQ(h.rol.link_timing().last_uplink_unc_us(), 999u);
}

// =============================================================================
// S6 characterization: what the application children (the cover entity and the
// sensor platform) get from an uplink, pinned BEFORE they stop parsing raw wire
// bytes. Positions and battery telemetry reach them from the node's OWN
// admitted uplinks -- plaintext before a session, decrypted after one -- and
// never from another node's frame or a refused one.
// =============================================================================
namespace {
struct SensorRig {
    esphome::loracov::LoraCover child;
    esphome::sensor::Sensor battery, voltage, rssi, current;
    explicit SensorRig(LORAClient &rol) {
        child.set_battery(&battery);
        child.set_voltage(&voltage);
        child.set_rssi(&rssi);
        child.set_motor_current(&current);
        child.setup();
        rol.register_lora_node(&child);
    }
};
std::vector<uint8_t> plainFrom(uint8_t sender, uint32_t msgid,
                               proto_sim::LoraClientResponseMessage m) {
    m.header.destAddress   = esphome::lora_tracker::kHubAddress;
    m.header.destSubnet    = 2;
    m.header.senderAddress = sender;
    m.header.msgId         = msgid;
    return proto_sim::serialize_resp(m);
}
proto_sim::LoraClientResponseMessage positionMsg(float pos, float v, float cur) {
    proto_sim::LoraClientResponseMessage m;
    m.proto = proto_sim::LoraClientResponseMessage::Proto::Position;
    m.position.position = pos;
    m.position.voltage  = v;
    m.position.current  = cur;
    return m;
}
proto_sim::LoraClientResponseMessage stateMsg(float v) {
    proto_sim::LoraClientResponseMessage m;
    m.proto = proto_sim::LoraClientResponseMessage::Proto::State;
    m.state.voltage = v;
    return m;
}
}  // namespace

TEST(AppChildrenS6, OwnPlaintextPositionAndStateReachTheCoverAndTheSensor) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.tracker.last_rssi = -71;
    esphome::loracov::LoraCoverComponent cover;
    makeCover(h.rol, cover);
    SensorRig s(h.rol);

    auto pos = plainFrom(18, 1, positionMsg(0.25f, 11.4f, 321.0f));
    h.rol.set_response(pos.data(), pos.size());
    EXPECT_FLOAT_EQ(cover.position, 0.25f);
    EXPECT_FLOAT_EQ(s.voltage.state, 11.4f);
    EXPECT_FLOAT_EQ(s.current.state, 321.0f);
    EXPECT_FLOAT_EQ(s.rssi.state, -71.0f);
    EXPECT_EQ(s.battery.publishes, 1);

    auto st = plainFrom(18, 2, stateMsg(12.0f));
    h.rol.set_response(st.data(), st.size());
    EXPECT_FLOAT_EQ(s.voltage.state, 12.0f);
    EXPECT_EQ(s.battery.publishes, 2);
    EXPECT_FLOAT_EQ(cover.position, 0.25f) << "a STATE does not move the cover";
}

TEST(AppChildrenS6, AnotherNodesOrARefusedFrameReachesNoChild) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    esphome::loracov::LoraCoverComponent cover;
    makeCover(h.rol, cover);
    SensorRig s(h.rol);
    auto ok = plainFrom(18, 5, positionMsg(0.5f, 11.0f, 1.0f));
    h.rol.set_response(ok.data(), ok.size());
    ASSERT_FLOAT_EQ(cover.position, 0.5f);
    const int pubs = s.voltage.publishes;

    auto other = plainFrom(17, 6, positionMsg(0.9f, 12.5f, 2.0f));   // cross-talk
    h.rol.set_response(other.data(), other.size());
    auto stale = plainFrom(18, 5, positionMsg(0.1f, 12.5f, 2.0f));   // replayed id
    h.rol.set_response(stale.data(), stale.size());
    EXPECT_FLOAT_EQ(cover.position, 0.5f);
    EXPECT_EQ(s.voltage.publishes, pubs);
}

TEST(AppChildrenS6, AnUnregisteredListenerForwardsNothingToTheChildren) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    ASSERT_FALSE(h.rol.registered_);
    esphome::loracov::LoraCoverComponent cover;
    makeCover(h.rol, cover);
    SensorRig s(h.rol);
    const float start = cover.position;
    auto pos = plainFrom(18, 1, positionMsg(0.7f, 11.0f, 1.0f));
    h.rol.set_response(pos.data(), pos.size());
    EXPECT_FLOAT_EQ(cover.position, start) << "nothing reaches a child before REGISTER";
    EXPECT_EQ(s.voltage.publishes, 0);
}

TEST(AppChildrenS6, AnAuthenticPositionReachesTheChildrenOnceDecrypted) {
    MsgidGuardFixture f;
    esphome::loracov::LoraCoverComponent cover;
    makeCover(f.rol, cover);
    SensorRig s(f.rol);
    const uint32_t rx = f.rol.sequencer().rxId();
    send_encrypted_uplink(f.rol, f.base, rx + 1, 18, 2, positionMsg(0.33f, 11.7f, 9.0f));
    EXPECT_FLOAT_EQ(cover.position, 0.33f);
    EXPECT_FLOAT_EQ(s.voltage.state, 11.7f);
    EXPECT_FLOAT_EQ(s.current.state, 9.0f);
}

// S6: the demultiplexer. Only mac::Port::App frames reach a child, decoded and
// flagged authentic or not; MAC management frames (an ack, a ModeTest report,
// a MAC echo, a GridSync request) stay with the MAC handlers; a REGISTER is a
// notice, not a frame.
TEST(AppChildrenS6, OnlyApplicationFramesReachAChildAndAREGISTERIsANotice) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    RecordingNode node;
    h.rol.register_lora_node(&node);
    proto_sim::LoraClientResponseMessage ack;
    ack.proto = proto_sim::LoraClientResponseMessage::Proto::Ack;
    ack.ack.ack_msg_id = 3;
    auto a = plainFrom(18, 1, ack);
    h.rol.set_response(a.data(), a.size());
    EXPECT_TRUE(node.got.empty()) << "a CommandAck is MAC management, not application";

    auto pos = plainFrom(18, 2, positionMsg(0.4f, 11.0f, 1.0f));
    h.rol.set_response(pos.data(), pos.size());
    ASSERT_EQ(node.got.size(), 1u);
    EXPECT_EQ(node.got[0].proto_case, (int) hubframes::UL_POSITION);
    EXPECT_FALSE(node.got[0].authentic) << "the pre-session plaintext bootstrap";
    EXPECT_EQ(node.got[0].hdr.src, 18u);
    EXPECT_EQ(node.got[0].hdr.fcnt, 2u);

    auto reg = real_helpers::serialize_register(kMacRol2, /*needs_config=*/true);
    h.rol.set_response(reg.data(), reg.size());
    EXPECT_EQ(node.registers, 1) << "the child is told the node registered";
    EXPECT_EQ(node.got.size(), 1u) << "and gets no REGISTER frame";
}

TEST(AppChildrenS6, ThePortTableClassifiesEveryUplinkCase) {
    using porttable::uplinkPort;
    EXPECT_EQ(uplinkPort(hubframes::UL_REGISTER), mac::Port::Session);
    EXPECT_EQ(uplinkPort(hubframes::UL_ACK), mac::Port::Mac0Mgmt);
    EXPECT_EQ(uplinkPort(hubframes::UL_MACCONTROL), mac::Port::Mac0Mgmt);
    EXPECT_EQ(uplinkPort(hubframes::UL_MODETESTREPORT), mac::Port::Mac0Mgmt);
    EXPECT_EQ(uplinkPort(hubframes::UL_GRIDSYNCREQUEST), mac::Port::Mac0Mgmt);
    EXPECT_EQ(uplinkPort(hubframes::UL_AVAIL), mac::Port::App);
    EXPECT_EQ(uplinkPort(hubframes::UL_STATE), mac::Port::App);
    EXPECT_EQ(uplinkPort(hubframes::UL_POSITION), mac::Port::App);
    EXPECT_EQ(uplinkPort(hubframes::UL_BEACON), mac::Port::App);
}

// =============================================================================
// S7 characterization: the Control channel's attempts as the operator sees them
// in the log, and the re-pack fallback, pinned BEFORE the msgid handling moves
// from the cover/sysop glue into the delivery service.
// =============================================================================
TEST(ArqS7, TheControlChannelLogsEveryAttemptAndTheAckWithTheFrameId) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    testing::internal::CaptureStderr();
    sendOpen(h);
    const uint32_t id = DP(h).ctl().last_fcnt;
    h.clock.tick(3050);                                  // retry 1: the stored bytes again
    deliverAck(h.rol, id);
    const std::string log = testing::internal::GetCapturedStderr();
    const std::string sid = std::to_string(id);
    EXPECT_EQ(occurrences(log, "[rol] Cover op sent (msgid=" + sid + ") \u2014 awaiting ack"), 1) << log;
    EXPECT_EQ(occurrences(log, "[rol] Tracked op retransmit 1/4 (msgid=" + sid + ")"), 1) << log;
    EXPECT_EQ(occurrences(log, "[rol] Tracked op acknowledged (ack_msg_id=" + sid + ")"), 1) << log;
    EXPECT_FALSE(h.rol.awaitingAck());
    EXPECT_EQ(DP(h).ctl().first_fcnt, id) << "a retry keeps the command's id";
}

TEST(ArqS7, AStoredFrameLostToASessionChangeIsRepackedUnderAFreshId) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    sendOpen(h);
    const uint32_t id = DP(h).ctl().last_fcnt;
    DP(h).clearSessionKeys_();                           // drops the stored frame
    testing::internal::CaptureStderr();
    h.clock.tick(3050);
    const std::string log = testing::internal::GetCapturedStderr();
    EXPECT_EQ(occurrences(log, "no stored frame to retransmit \u2014 re-packing"), 1) << log;
    const uint32_t fresh = DP(h).ctl().last_fcnt;
    EXPECT_EQ(fresh, id + 1) << "a NEW frame, a new id";
    EXPECT_EQ(DP(h).ctl().first_fcnt, fresh) << "the command's range moves with it";
    deliverAck(h.rol, fresh);
    EXPECT_FALSE(h.rol.awaitingAck());
}

// S7: a re-send of the STORED frame (here the burst fallback after a missed
// optimistic single shot) keeps the first shot's placed mark, so the late ack is
// still reported against that mark -- and, not being a clean sample, is not
// recorded into the node's latency history.
TEST(ArqS7, AnAckAfterTheBurstFallbackIsMeasuredFromTheFirstShotsMarkAndNotRecorded) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    staleButOtherwiseGood(h);
    h.rol.enable_optimistic_single_shot(true);
    sendOpen(h);
    ASSERT_EQ(h.tracker.last_copies, 1);
    const uint32_t wait_ms = expectedWaitMs(h);
    h.clock.tick(wait_ms + 30);                          // the short wait runs out
    ASSERT_TRUE(h.rol.op_short_wait_spent_for_test()) << "precondition: the burst fallback went out";
    const uint32_t before = h.rol.ack_latency_for_test().count(nowMs());
    testing::internal::CaptureStderr();
    deliverAck(h.rol, P(h).ctl().first_fcnt);
    const std::string log = testing::internal::GetCapturedStderr();
    EXPECT_EQ(occurrences(log, "after a burst fallback or retry, not recorded"), 1) << log;
    EXPECT_EQ(h.rol.ack_latency_for_test().count(nowMs()), before);
}

// =============================================================================
// Session diagnostics on the sensor child (SessionDiag.h): the counters and the
// last recovery time, as Home Assistant sees them. The tracker is pinned in
// session_diag_test.cpp and its wiring in SessionDiagListener
// (mac_wire_v1_test.cpp); this pins the child's publishing.
// =============================================================================
namespace {
struct DiagSensorRig : real_helpers::RealHubHarness {
    esphome::loracov::LoraCover child;
    esphome::sensor::Sensor recovery, logins, reg_ok, reg_refused, keyless, dropped, stale;
    DiagSensorRig() : real_helpers::RealHubHarness(18, kMacRol2) {
        child.set_session_recovery_time(&recovery);
        child.set_login_messages(&logins);
        child.set_registers_accepted(&reg_ok);
        child.set_registers_refused(&reg_refused);
        child.set_keyless_uplinks(&keyless);
        child.set_sessions_dropped(&dropped);
        child.set_stale_periods(&stale);
        child.setup();
        rol.register_lora_node(&child);
    }
};
struct ConfirmProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::confirm_session_;
};
}  // namespace

TEST(SessionDiagSensors, TheCountersFollowARegisterAndItsLoginAndPublishOnChangeOnly) {
    using namespace real_helpers;
    DiagSensorRig h;
    proto_sim_timer_advance_us(100'000'000);

    auto reg = serialize_register(kMacRol2, /*needs_config=*/true);
    h.rol.set_response(reg.data(), reg.size());
    ASSERT_TRUE(h.rol.registered_);
    EXPECT_FLOAT_EQ(h.reg_ok.state, 1.0f);
    EXPECT_EQ(h.reg_ok.publishes, 1);
    EXPECT_EQ(h.logins.publishes, 1) << "a counter still at 0 is published too, once";
    EXPECT_FLOAT_EQ(h.logins.state, 0.0f);
    EXPECT_EQ(h.recovery.publishes, 0) << "no recovery has been measured yet";

    proto_sim_timer_advance_us(4'100'000);
    h.clock.tick(4100);                         // the REGISTER's login fires
    EXPECT_FLOAT_EQ(h.logins.state, 1.0f);
    EXPECT_EQ(h.reg_ok.publishes, 1) << "unchanged: not published again";
    EXPECT_EQ(h.keyless.publishes, 1);
    EXPECT_FLOAT_EQ(h.keyless.state, 0.0f);
    EXPECT_FLOAT_EQ(h.dropped.state, 0.0f);
    EXPECT_FLOAT_EQ(h.stale.state, 0.0f);
    EXPECT_FLOAT_EQ(h.reg_refused.state, 0.0f);
}

TEST(SessionDiagSensors, TheRecoveryTimeIsPublishedInSecondsAtTheConfirmation) {
    using namespace real_helpers;
    DiagSensorRig h;
    proto_sim_timer_advance_us(100'000'000);
    h.rol.registered_ = true;
    h.rol.send_login();
    ASSERT_EQ(h.recovery.publishes, 0);

    proto_sim_timer_advance_us(6'500'000);
    static_cast<ConfirmProbe &>(h.rol).confirm_session_();
    EXPECT_EQ(h.recovery.publishes, 1);
    EXPECT_FLOAT_EQ(h.recovery.state, 6.5f);

    static_cast<ConfirmProbe &>(h.rol).confirm_session_();   // every later uplink confirms again
    EXPECT_EQ(h.recovery.publishes, 1);
}

// =============================================================================
// The node's own account of its REGISTER / LOGIN path (NodeWakeBeacon.sess*,
// node SessionForensics.h): the hub logs each new report once, warns when the
// node could not save its register_seq, and keeps it in the session event log.
// =============================================================================
namespace {
void deliverBeaconWithSessionReport(LORAClient &rol, uint32_t registers, uint32_t wait_ms,
                                    uint32_t copy, uint32_t save_fails) {
    NodeWakeBeacon b = NODE_WAKE_BEACON__INIT;
    b.reason              = (WakeReason) WAKE_REASON__WAKE_MODE_CHANGED;
    b.sessregisterssent   = registers;
    b.sessloginwaitms     = wait_ms;
    b.sesslogincopy       = copy;
    b.sessregseqsavefails = save_fails;
    static_cast<BeaconProbe &>(rol).handle_beacon_(&b);
}
int countOf(const std::string &hay, const char *needle) {
    int n = 0;
    for (size_t p = hay.find(needle); p != std::string::npos; p = hay.find(needle, p + 1)) ++n;
    return n;
}
}  // namespace

TEST(NodeSessionReport, ANewReportIsLoggedOnceAndRepeatsAreSilent) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    testing::internal::CaptureStderr();
    deliverBeaconWithSessionReport(h.rol, 2, 6100, 5, 0);
    deliverBeaconWithSessionReport(h.rol, 2, 6100, 5, 0);   // the next beacon repeats it
    deliverBeaconWithSessionReport(h.rol, 2, 6100, 5, 0);
    const std::string log = testing::internal::GetCapturedStderr();
    EXPECT_EQ(countOf(log, "Node reports its session path"), 1) << log;
    EXPECT_NE(log.find("2 REGISTER sent, LOGIN accepted after 6100 ms (copy 5 of the burst)"),
              std::string::npos) << log;
    EXPECT_EQ(countOf(log, "COULD NOT SAVE"), 0);
    EXPECT_EQ(h.rol.node_session_report().registers_sent, 2u);
    EXPECT_EQ(h.rol.node_session_report().login_wait_ms, 6100u);
}

TEST(NodeSessionReport, ABeaconFromOldFirmwareSaysNothing) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    testing::internal::CaptureStderr();
    deliverBeaconWithSessionReport(h.rol, 0, 0, 0, 0);
    const std::string log = testing::internal::GetCapturedStderr();
    EXPECT_EQ(countOf(log, "Node reports its session path"), 0) << log;
    EXPECT_TRUE(h.rol.node_session_report().empty());
}

TEST(NodeSessionReport, AChangedReportIsLoggedAgain) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    testing::internal::CaptureStderr();
    deliverBeaconWithSessionReport(h.rol, 1, 6000, 1, 0);
    deliverBeaconWithSessionReport(h.rol, 4, 187000, 9, 0);
    const std::string log = testing::internal::GetCapturedStderr();
    EXPECT_EQ(countOf(log, "Node reports its session path"), 2) << log;
    EXPECT_NE(log.find("LOGIN accepted after 187000 ms"), std::string::npos) << log;
}

TEST(NodeSessionReport, ARegisterSeqThatWasNotSavedIsAWarningOncePerFailure) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    testing::internal::CaptureStderr();
    deliverBeaconWithSessionReport(h.rol, 1, 6000, 1, 1);
    deliverBeaconWithSessionReport(h.rol, 1, 6000, 1, 1);
    deliverBeaconWithSessionReport(h.rol, 2, 6000, 1, 1);   // news, but no NEW failure
    const std::string log = testing::internal::GetCapturedStderr();
    EXPECT_EQ(countOf(log, "COULD NOT SAVE ITS register_seq"), 1) << log;
}

TEST(NodeSessionReport, ANodeRebootIsNotNewsButTheNextReportAfterItIs) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    deliverBeaconWithSessionReport(h.rol, 2, 6100, 5, 0);
    testing::internal::CaptureStderr();
    deliverBeaconWithSessionReport(h.rol, 0, 0, 0, 0);       // its counters restarted
    deliverBeaconWithSessionReport(h.rol, 2, 6100, 5, 0);    // the same numbers, a new cycle
    const std::string log = testing::internal::GetCapturedStderr();
    EXPECT_EQ(countOf(log, "Node reports its session path"), 1) << log;
}

namespace {
struct GroupAckProbe : TrackedOpProbe {
    using esphome::lora_tracker::LORAListener::dispatch_mac_payload_;
};
}  // namespace

// docs/subnet-groupcast-concept.md: an ack that names a group key counts in that
// key's counter space and must never retire a per-node command with the same number.
TEST(RealLoraClient, AGroupAckNeverRetiresAPerNodeCommandWithTheSameNumber) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    h.rol.registered_ = true;
    h.rol.login_state_for_test().confirmed = true;
    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_OPEN, 0.0f);
    auto &op = static_cast<GroupAckProbe &>(h.rol);
    ASSERT_TRUE(op.ctl().awaiting_ack) << "precondition: a command is in flight";

    hubframes::UpAck ack;
    ack.ack_fcnt = op.ctl().last_fcnt;
    ack.key_id   = 0x600DCAFEu;
    hubframes::Up up;
    up.proto_case = hubframes::UL_ACK;
    up.ack        = &ack;
    op.dispatch_mac_payload_(&up);
    EXPECT_TRUE(op.ctl().awaiting_ack);

    ack.key_id = 0;
    op.dispatch_mac_payload_(&up);
    EXPECT_FALSE(op.ctl().awaiting_ack) << "control: the session ack does retire it";
}

// ---------------------------------------------------------------------------
// Room-group key install (docs/subnet-groupcast-concept.md section 6, review F5):
// the hub installs the key after EVERY login (every LOGIN says "hub rebooted", so
// the node has dropped it) and when a beacon names a key the book does not hold.
// ---------------------------------------------------------------------------
namespace {
using esphome::lora_tracker::groupbook::GroupKeyBook;
struct GroupKeyProbe : LORAClient {
    using esphome::lora_tracker::LORAListener::handle_beacon_;
    using esphome::lora_tracker::LORAListener::handle_command_ack_;
    using esphome::lora_tracker::LORAListener::group_install_refused_;
    using esphome::lora_tracker::LORAListener::group_key_installed_;
    using esphome::lora_tracker::LORAListener::group_install_backoff_until_ms_;
    using esphome::lora_tracker::LORAListener::session_on_login_acknowledged;
};
GroupKeyProbe &GKP(LORAClient &c) { return static_cast<GroupKeyProbe &>(c); }
// A book with one room, 18 (the fixture's node) at rank 1 behind node 17.
struct RoomBook {
    RoomBook() {
        GroupKeyBook::hub().clearForTest();
        EXPECT_EQ(GroupKeyBook::hub().declare(3, {17, 18}), esphome::lora_tracker::groupbook::Declare::Ok);
    }
    ~RoomBook() { GroupKeyBook::hub().clearForTest(); }
};
bool groupInstallInFlight(LORAClient &c) {
    return c.dlv_slot_for_test(esphome::lora_tracker::CH_GROUP).awaiting_ack;
}
void groupBeacon(LORAClient &c, uint32_t held_key_id, uint32_t fw) {
    NodeWakeBeacon b = NODE_WAKE_BEACON__INIT;
    b.reason         = (WakeReason) WAKE_REASON__WAKE_TIMER_CHECKIN;
    b.mode           = NODE_MODE__MODE_AUTO;
    b.groupkeyid     = held_key_id;
    b.fwversion      = fw;
    GKP(c).handle_beacon_(&b);
}
}  // namespace

TEST(GroupKeyBookTest, DeclareChecksAndWhatAMemberIsTold) {
    using namespace esphome::lora_tracker::groupbook;
    auto &book = GroupKeyBook::hub();
    book.clearForTest();
    EXPECT_EQ(book.declare(0, {1, 2}), Declare::BadGroupId);
    EXPECT_EQ(book.declare(255, {1, 2}), Declare::BadGroupId);
    EXPECT_EQ(book.declare(3, {1}), Declare::BadSize);
    EXPECT_EQ(book.declare(3, {1, 2, 3, 4, 5, 6, 7}), Declare::BadSize);
    EXPECT_EQ(book.declare(3, {1, 1}), Declare::MemberInGroup);
    ASSERT_EQ(book.declare(3, {5, 6, 7}), Declare::Ok);
    EXPECT_EQ(book.declare(3, {8, 9}), Declare::BadGroupId) << "group address is unique";
    EXPECT_EQ(book.declare(4, {7, 9}), Declare::MemberInGroup) << "a blind is in one room (D14)";

    Install a, b, none;
    ASSERT_TRUE(book.install(5, &a));
    ASSERT_TRUE(book.install(7, &b));
    EXPECT_FALSE(book.install(9, &none));
    EXPECT_EQ(a.group_id, 3u);
    EXPECT_EQ(a.rank, 0u);
    EXPECT_EQ(b.rank, 2u);
    EXPECT_EQ(a.size, 3u);
    EXPECT_NE(a.key_id, 0u);
    EXPECT_EQ(a.key_id, b.key_id);
    EXPECT_EQ(0, memcmp(a.key, b.key, kKeyBytes)) << "one key per room";
    EXPECT_EQ(book.keyIdOf(9), 0u);

    // The floor is the last FCNT issued: a re-install never reopens an old frame.
    EXPECT_EQ(book.nextFcnt(3), 1u);
    EXPECT_EQ(book.nextFcnt(3), 2u);
    ASSERT_TRUE(book.install(5, &a));
    EXPECT_EQ(a.fcnt_floor, 2u);
    // A new key restarts the counter, and is a different key.
    Install before = a;
    ASSERT_TRUE(book.rotate(3));
    ASSERT_TRUE(book.install(5, &a));
    EXPECT_NE(a.key_id, before.key_id);
    EXPECT_NE(0, memcmp(a.key, before.key, kKeyBytes));
    EXPECT_EQ(a.fcnt_floor, 0u);
    book.clearForTest();
}

// Review I-9: declare() runs at setup, before WiFi is up and esp_random() is only
// pseudo-random, so the key is minted on first use instead.
TEST(GroupKeyBookMint, TheKeyIsMintedOnFirstUseNotAtDeclare) {
    auto &book = GroupKeyBook::hub();
    book.clearForTest();
    ASSERT_EQ(book.declare(3, {5, 6}), esphome::lora_tracker::groupbook::Declare::Ok);
    EXPECT_FALSE(book.keyMinted(3));
    const uint32_t id = book.keyIdOf(5);
    EXPECT_NE(id, 0u);
    EXPECT_TRUE(book.keyMinted(3));
    EXPECT_EQ(book.keyIdOf(6), id) << "one key for the room, minted once";
    book.clearForTest();
}

TEST(GroupKeyInstall, IsSentAfterEveryLoginAndAckedOnItsOwnChannel) {
    RoomBook room;
    MsgidGuardFixture f;                                   // node 18; the login is done
    ASSERT_TRUE(f.rol.login_acked());
    EXPECT_FALSE(groupInstallInFlight(f.rol)) << "deferred past the TimeSync, like the grid";
    f.clock.tick(2200);
    ASSERT_TRUE(groupInstallInFlight(f.rol)) << "F5: a login drops the node's key, so it is installed";
    auto &s = f.rol.dlv_slot_for_test(esphome::lora_tracker::CH_GROUP);
    EXPECT_NE(s.last_fcnt, 0u);
    GKP(f.rol).handle_command_ack_(s.last_fcnt);
    EXPECT_FALSE(groupInstallInFlight(f.rol));
    EXPECT_EQ(GKP(f.rol).group_key_installed_, GroupKeyBook::hub().keyIdOf(18));
}

// Review I-3: a login drops the node's key, so the hub's belief that it holds one must
// go with it -- or every room command until the install is acked is dropped silently.
TEST(GroupKeyInstall, ALoginEndsTheHubsBeliefThatTheNodeHoldsTheKey) {
    RoomBook room;
    MsgidGuardFixture f;
    GKP(f.rol).group_key_installed_ = GroupKeyBook::hub().keyIdOf(18);
    GKP(f.rol).session_on_login_acknowledged();
    EXPECT_EQ(GKP(f.rol).group_key_installed_, 0u);
}

TEST(GroupKeyInstall, NothingForANodeInNoRoom) {
    GroupKeyBook::hub().clearForTest();
    MsgidGuardFixture f;
    f.clock.tick(2200);
    EXPECT_FALSE(groupInstallInFlight(f.rol));
    groupBeacon(f.rol, 0, 10200);
    f.clock.tick(2200);
    EXPECT_FALSE(groupInstallInFlight(f.rol));
}

TEST(GroupKeyInstall, ABeaconNamingAnotherKeyInstallsAgainAndTheRightKeyDoesNot) {
    RoomBook room;
    MsgidGuardFixture f;
    f.clock.tick(2200);
    auto &s = f.rol.dlv_slot_for_test(esphome::lora_tracker::CH_GROUP);
    GKP(f.rol).handle_command_ack_(s.last_fcnt);
    ASSERT_FALSE(groupInstallInFlight(f.rol));

    const uint32_t id = GroupKeyBook::hub().keyIdOf(18);
    groupBeacon(f.rol, id, 10200);                         // it holds the right key
    f.clock.tick(2200);
    EXPECT_FALSE(groupInstallInFlight(f.rol)) << "nothing to install";

    groupBeacon(f.rol, 0, 10200);                          // woke from deep sleep: key gone
    f.clock.tick(2200);
    EXPECT_TRUE(groupInstallInFlight(f.rol)) << "the wake report is how the hub learns it";
}

// Review P3: an auto-mode node loses the key at every deep sleep, so each wake would
// re-install it and stay awake 2-3 s longer for a key it never uses.
TEST(GroupKeyInstall, AnAutoModeNodeIsNotGivenTheKeyOnAWake) {
    RoomBook room;
    MsgidGuardFixture f;
    f.clock.tick(2200);
    GKP(f.rol).handle_command_ack_(f.rol.dlv_slot_for_test(esphome::lora_tracker::CH_GROUP).last_fcnt);
    ASSERT_FALSE(groupInstallInFlight(f.rol));
    f.rol.set_auto_mode_default(true);
    groupBeacon(f.rol, 0, 10200);
    f.clock.tick(2200);
    EXPECT_FALSE(groupInstallInFlight(f.rol));
}

// Review P3: after an install ran out of retries a weak-link node is not asked again at
// every beacon; the back-off ends on its own.
TEST(GroupKeyInstall, AFailedInstallBacksOffBeforeTheNextBeaconAsksAgain) {
    RoomBook room;
    MsgidGuardFixture f;
    f.clock.tick(2200);
    GKP(f.rol).handle_command_ack_(f.rol.dlv_slot_for_test(esphome::lora_tracker::CH_GROUP).last_fcnt);
    ASSERT_FALSE(groupInstallInFlight(f.rol));
    GKP(f.rol).group_install_backoff_until_ms_ = 1000;   // millis() is 0 in the sim
    groupBeacon(f.rol, 0, 10200);
    f.clock.tick(2200);
    EXPECT_FALSE(groupInstallInFlight(f.rol)) << "backing off";
    GKP(f.rol).group_install_backoff_until_ms_ = 0;
    groupBeacon(f.rol, 0, 10200);
    f.clock.tick(2200);
    EXPECT_TRUE(groupInstallInFlight(f.rol)) << "over";
}

TEST(GroupKeyInstall, ANodeThatRefusesTheCaseIsNotAskedAgainUntilItsFirmwareChanges) {
    RoomBook room;
    MsgidGuardFixture f;
    f.clock.tick(2200);
    auto &s = f.rol.dlv_slot_for_test(esphome::lora_tracker::CH_GROUP);
    ASSERT_TRUE(s.awaiting_ack);
    groupBeacon(f.rol, 0, 10100);                          // records the firmware (re-arms the install)
    GKP(f.rol).handle_command_ack_(s.last_fcnt, ACK_STATUS__ACK_ERROR);   // "no such case"
    ASSERT_FALSE(groupInstallInFlight(f.rol));
    ASSERT_TRUE(GKP(f.rol).group_install_refused_);

    groupBeacon(f.rol, 0, 10100);
    f.clock.tick(2200);
    EXPECT_FALSE(groupInstallInFlight(f.rol)) << "same firmware, same answer";

    groupBeacon(f.rol, 0, 10300);                          // updated
    f.clock.tick(2200);
    EXPECT_TRUE(groupInstallInFlight(f.rol));
}

// ---------------------------------------------------------------------------
// A STOP goes out at once, then as any command (a moving node needs no mark)
// ---------------------------------------------------------------------------

namespace {
// A node on the grid, a moment after a mark; returns the hub time the command was given.
int64_t onGrid(real_helpers::RealHubHarness &h, bool aligned = true) {
    ensure_psa_ready();
    h.rol.registered_ = true;
    h.tracker.startGrid();
    h.rol.set_grid_aligned(aligned);
    h.tracker.sim_now_us = h.tracker.gridAnchorUs() + 1;
    return h.tracker.sim_now_us;
}
}  // namespace

TEST(StopNow, AStopToANodeOnTheGridIsAlsoSentAtOnce) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    const int64_t now = onGrid(h);
    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_STOP, 0.0f);
    ASSERT_EQ(h.tracker.sent_copies.size(), 2u);
    EXPECT_EQ(h.tracker.sent_copies[0], 1) << "one copy, at once";
    EXPECT_LT(h.tracker.sent_earliest_us[0], now + 100'000);
    EXPECT_GT(h.tracker.sent_earliest_us[1], h.tracker.sent_earliest_us[0]) << "the command as usual follows";
    EXPECT_EQ(h.tracker.sent_policy[0].priority, 0) << "a STOP goes first";
    EXPECT_TRUE(h.tracker.sent_policy[0].urgent) << "into a running burst's gap";
    EXPECT_EQ(h.tracker.sent_policy[1].priority, 0) << "its burst too";
    const auto frames = h.radio.hub_to_node_frames();
    ASSERT_EQ(frames.size(), 2u);
    // Only the on-slot flag (byte 1) and so the tag differ: same counter, same body, so
    // the node runs it once.
    ASSERT_EQ(frames[0].bytes.size(), frames[1].bytes.size());
    const auto a = frames[0].bytes, b = frames[1].bytes;
    EXPECT_EQ(std::vector<uint8_t>(a.begin() + 2, a.end() - 8), std::vector<uint8_t>(b.begin() + 2, b.end() - 8));
}

TEST(StopNow, AMoveIsNotSentAtOnce) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    onGrid(h);
    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_OPEN, 0.0f);
    EXPECT_EQ(h.tracker.sent_copies.size(), 1u);
    EXPECT_EQ(h.tracker.sent_policy[0].priority, 1) << "a move takes its turn";
    EXPECT_FALSE(h.tracker.sent_policy[0].urgent);
}

TEST(StopNow, ANodeOffTheGridGetsItsBurstOnly) {
    using namespace real_helpers;
    RealHubHarness h{18, kMacRol2};
    onGrid(h, /*aligned=*/false);
    h.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_STOP, 0.0f);
    EXPECT_EQ(h.tracker.sent_copies.size(), 1u) << "a burst already starts at once";
}

// NOTHING THE SUPERVISOR DECIDES MAY BE SILENT (2026-12-31: a success line that
// never reached the log could not be told apart from a silent give-up).
TEST(ModeBListener, AVerificationGivenUpSaysSoAndNamesTheGate) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    r.secs(modebsup::kWarmupS + 6);
    ASSERT_EQ(r.rol.modeBSupervisor().phase(), modebsup::Phase::Verifying);
    testing::internal::CaptureStderr();
    r.rol.set_grid_aligned(false);
    r.secs(2 * modebsup::kTickS);
    const std::string log = testing::internal::GetCapturedStderr();
    EXPECT_NE(log.find("Mode B verification abandoned (not supervised)"), std::string::npos) << log;
}

TEST(ModeBListener, ARestartThatDropsAVerificationSaysSo) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    r.secs(modebsup::kWarmupS + 6);
    ASSERT_EQ(r.rol.modeBSupervisor().phase(), modebsup::Phase::Verifying);
    testing::internal::CaptureStderr();
    r.rol.enable_timed_mode(false);
    const std::string log = testing::internal::GetCapturedStderr();
    EXPECT_NE(log.find("Mode B verification abandoned (restart)"), std::string::npos) << log;
}

TEST(ModeBListener, TheWarmupTallyIsRepeatedSoALostLineCanBeSeen) {
    ensure_psa_ready();
    ModeBRig r;
    r.session();
    r.rol.enable_timed_mode(true);
    r.ackGrid();
    testing::internal::CaptureStderr();
    ASSERT_GE(r.untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
    r.secs(modebsup::kWarmupS + 6);
    r.rol.notePhaseReportForTest(2, 100, 200, 12, 0, true);
    r.secs(2 * modebsup::kTickS);
    r.secs(2 * modebsup::kTallyLogS);
    const std::string log = testing::internal::GetCapturedStderr();
    const std::string line =
        "Mode B warm-ups since boot: 1 started, 1 succeeded, 0 failed, 0 abandoned";
    const size_t first = log.find(line);
    ASSERT_NE(first, std::string::npos) << log;
    EXPECT_NE(log.find(line, first + 1), std::string::npos) << "repeated, not once";
}

// A warm-up judged good on the test report alone leaves the hub not knowing the
// node's mode (the node announces a change once, unconfirmed). The hub asks: a
// STATUS sysop, whose ack carries the PhaseReport.
namespace {
struct ProbeRig : ModeBRig {
    TrackedOpProbe &op() { return static_cast<TrackedOpProbe &>(rol); }
    bool probing() { return op().ctl().awaiting_ack && rol.ctl_cmd().sysop == CLIENT_OPERATION__CMD_STATUS; }
    // Warm up, let it end, show a Mode B test report, tick once.
    void warmedUpOnReportAlone() {
        session();
        rol.enable_timed_mode(true);
        ackGrid();
        ASSERT_GE(untilWarmup(modebsup::kGridSettleS + modebsup::kJitterMaxS + 10), 0);
        secs(modebsup::kWarmupS + 6);
        ASSERT_EQ(rol.modeBSupervisor().phase(), modebsup::Phase::Verifying);
        auto &sum = P(rol).mode_test_.summary_for_test();
        sum.valid = true; sum.mode = 2; sum.elapsed_s = 60; sum.windows_armed = 38; sum.windows_hit = 38;
    }
    void succeed() {
        for (int i = 0; i < 6 && rol.modeBSupervisor().phase() != modebsup::Phase::Idle; ++i) secs(1);
        ASSERT_EQ(rol.modeBSupervisor().phase(), modebsup::Phase::Idle);
    }
};
}  // namespace

TEST(ModeBProbeAsk, SuccessOnTheReportAloneAsksTheNode) {
    ensure_psa_ready();
    ProbeRig r;
    r.warmedUpOnReportAlone();
    const size_t frames = r.radio.hub_to_node_frames().size();
    r.succeed();
    EXPECT_TRUE(r.probing());
    EXPECT_GT(r.radio.hub_to_node_frames().size(), frames);
    // The node's answer (the ack carries its PhaseReport) ends the warm-ups.
    deliverAck(r.rol, r.op().ctl().last_fcnt);
    r.rol.notePhaseReportForTest(2, 100, 200, 12, 0, true);
    r.secs(1200);
    EXPECT_EQ(r.rol.mbs_warmups_started_, 1u);
}

TEST(ModeBProbeAsk, NoQuestionWhenTheNodeHasAlreadySaidSo) {
    ensure_psa_ready();
    ProbeRig r;
    r.warmedUpOnReportAlone();
    r.rol.notePhaseReportForTest(2, 100, 200, 12, 0, true);
    r.succeed();
    EXPECT_FALSE(r.op().ctl().awaiting_ack);
}

TEST(ModeBProbeAsk, AnUnansweredQuestionIsNoFailureAndCostsNoSession) {
    ensure_psa_ready();
    ProbeRig r;
    r.warmedUpOnReportAlone();
    r.succeed();
    ASSERT_TRUE(r.probing());
    r.secs(120);
    EXPECT_FALSE(r.op().ctl().awaiting_ack) << "the ladder is spent";
    EXPECT_FALSE(r.rol.commandFailed());
    r.secs(modebsup::kRearmHoldS);
    EXPECT_GE(r.rol.mbs_warmups_started_, 2u) << "session kept: it warms up again";
}

TEST(ModeBProbeAsk, ACoverOpGoesOutAtOnceInsteadOfWaitingBehindTheQuestion) {
    ensure_psa_ready();
    ProbeRig r;
    r.warmedUpOnReportAlone();
    r.succeed();
    ASSERT_TRUE(r.probing());
    const size_t frames = r.radio.hub_to_node_frames().size();
    r.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_STOP, 0.0f);
    EXPECT_EQ(r.rol.ctl_cmd().kind, decltype(r.rol.ctl_cmd().kind)::COVER);
    EXPECT_GT(r.radio.hub_to_node_frames().size(), frames);
    deliverAck(r.rol, r.op().ctl().last_fcnt);
    EXPECT_FALSE(r.op().ctl().awaiting_ack) << "and nothing of the question is left behind";
    // A later unanswered cover op is still a failure: the quietness did not stick.
    r.rol.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_OPEN, 0.0f);
    r.secs(120);
    EXPECT_TRUE(r.rol.commandFailed());
}

TEST(ModeBProbeAsk, TheQuestionDoesNotHideAnEarlierFailure) {
    ensure_psa_ready();
    ProbeRig r;
    r.warmedUpOnReportAlone();
    P(r.rol).command_failed_ = true;
    r.succeed();
    ASSERT_TRUE(r.probing());
    EXPECT_TRUE(r.rol.commandFailed()) << "sending it cleared the flag";
    deliverAck(r.rol, r.op().ctl().last_fcnt);
    EXPECT_TRUE(r.rol.commandFailed()) << "its ack cleared the flag";
}

TEST(ModeBProbeAsk, TheQuestionDoesNotHoldOffTheOtherNodesWarmups) {
    ensure_psa_ready();
    ProbeRig r;
    r.warmedUpOnReportAlone();
    r.succeed();
    ASSERT_TRUE(r.probing());
    auto &arb = ModeBProbe::mbs_arbiter_();
    ASSERT_TRUE(arb.request(99));
    EXPECT_TRUE(arb.granted(99, P(r.rol).mbs_now_s_()));
}

TEST(ModeBProbeAsk, NothingIsAskedWhileACommandIsAlreadyInFlight) {
    ensure_psa_ready();
    ProbeRig r;
    r.warmedUpOnReportAlone();
    r.op().dlv_slot_for_test(esphome::lora_tracker::CH_CONFIG).awaiting_ack = true;
    r.succeed();
    EXPECT_FALSE(r.op().ctl().awaiting_ack) << "that command's ack will say it";
}

// The answer to the question is in the log: without it a probe that found the
// node not timed reads the same as one that found it timed.
TEST(ModeBProbeAsk, TheAnswerIsLogged) {
    ensure_psa_ready();
    ProbeRig r;
    r.warmedUpOnReportAlone();
    testing::internal::CaptureStderr();
    r.succeed();
    const std::string asked = testing::internal::GetCapturedStderr();
    EXPECT_NE(asked.find("node phase report: present 0, timed 0; ModeTest report 1"), std::string::npos) << asked;
    ASSERT_TRUE(r.probing());
    r.rol.notePhaseReportForTest(2, 100, 200, 12, 0, false);
    testing::internal::CaptureStderr();
    deliverAck(r.rol, r.op().ctl().last_fcnt);
    const std::string got = testing::internal::GetCapturedStderr();
    EXPECT_NE(got.find("the node says: report present 1, timed 0, demotion reason 0"), std::string::npos) << got;
}
