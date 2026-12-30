// Host-side SHIM for lora_tracker.h. The real header pulls in FreeRTOS +
// SX1278 driver; for protocol tests we only need LORATracker::send() and
// LORATracker::register_client() — the rest of the radio HAL is not under
// test here. Hub-side TX is routed into a SimRadio configured by the
// test fixture.
#pragma once

#include "esphome/core/component.h"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <map>
#include <vector>

// Production's real lora_tracker.h pulls in lora_client.h transitively;
// the cover .cpp expects LORAListener/LORAClient/LORAClientNode to be
// fully visible after this header. Mirror that.
#include "esphome/components/lora_client/lora_client.h"
#include "esphome/components/lora_client/lora_client_node.h"
#include "esphome/components/lora_client/FrameCrypto.h"
#include "esphome/components/lora_client/MacSap.h"
// Mirrors production: lora_tracker.h includes the generated stubs, and the
// loracover children rely on that.
#include "esphome/components/blindsproto/blinds.pb-c.h"

namespace proto_sim { class SimRadio; }

namespace esphome::lora_tracker {

// Mirrors production: namespace scope, not nested — lora_client.h only
// forward-declares LORATracker.
struct TxPolicy {
    int      copies{0};
    uint32_t stride_ms{0};
    // B1a. Mirrors the production fields so a test can assert what a caller
    // asked for, not merely that it asked.
    int64_t  earliest_us{0};
    uint8_t  priority{1};
    // Supersession, mirrored: a queued frame is dropped at the front once a
    // higher generation is queued under the same key. 0 = takes no part.
    uint32_t supersede_key{0};
    uint32_t supersede_gen{0};
    // earliest_us is the destination's grid mark (header onMark), mirrored.
    bool     on_mark{false};
    // Whether a node answers the frame (response window held), mirrored.
    bool     expects_reply{true};
    // S4, mirrored: MAC-2's per-copy sealer bound to this frame, and the
    // opaque binding handed back to it as ctx. nullptr = plaintext.
    mac::CopySealer sealer{nullptr};
    uint64_t        seal_binding{0};
    bool            fire_stamp{true};
    bool     urgent{false};
};


// LORAListener / LORAClient already declared by the includes above; no
// forward decl needed.

namespace shim_hooks {
// Test-side hook for routing send() → SimRadio.
proto_sim::SimRadio* active_radio();
void set_active_radio(proto_sim::SimRadio* r);
} // namespace shim_hooks

class LORATracker : public Component {
public:
    // Radio parameters: LoraTiming.h, as in production.
    static constexpr uint64_t loraPollingTimeout    = 75;
    static constexpr uint8_t  broadcastAddressing   = 0xFF;
    static constexpr uint8_t  subnetAddressing      = 0xFE;

    void setup() override {}
    void dump_config() override {}
    void loop() override {}
    void checkReception() {}   // production: hands queued uplinks to the clients
    int tx_override{-1};        // CAD probe test: -1 = configured power
    int tx_override_boost{-1};  // -1 = configured pin, 0 = RFO, 1 = PA_BOOST
    void override_tx_power(int dbm) { tx_override = dbm; tx_override_boost = -1; }
    void override_tx_power(int dbm, bool boost) { tx_override = dbm; tx_override_boost = boost ? 1 : 0; }
    void restore_tx_power() { tx_override = -1; tx_override_boost = -1; }

    // Mirrors the production TxPolicy: the copy count belongs to the FRAME,
    // not to the tracker. The old global setBurstCopies() meant any command
    // sent during a drift test went out as a single copy.

    // B1 grid anchor — mirrors production. Set once, never moved.
    void    startGrid();
    int64_t gridAnchorUs() const { return grid_anchor_us_; }
    void    set_grid_anchor_for_test(int64_t a) { grid_anchor_us_ = a; }
    bool    gridStarted() const  { return grid_started_; }
    // Mirrors production: false until setup() has finished. The shim never runs
    // setup(), so it defaults to true; a test that models a hub boot clears it.
    bool    setupDone() const    { return setup_done; }
    bool    setup_done{true};
    int64_t nextT0ForSlotUs(uint8_t slot, int64_t now_us) const;
    // Section 4.4: the round a slot's mark falls in. Mirrors production — a
    // placed frame declares it so both ends number rounds the same way.
    uint32_t roundForSlotT0(uint8_t slot, int64_t t0_us) const;
    uint32_t msUntilNextT0(uint8_t slot) const;
    int64_t  busyUntilUs() const;
    int64_t  nextClearT0ForSlotUs(uint8_t slot, int64_t now_us) const;
    // The frame-shaped form; the shim has no reservations, so it is the same
    // floor arithmetic.
    int64_t  nextClearT0ForSlotUs(uint8_t slot, int64_t now_us, int copies,
                                  size_t len, bool expects_reply) const;
    uint32_t msUntilNextClearT0(uint8_t slot) const;
    // Listen windows (the real TxScheduler holds bursts past them). The shim
    // records them: key -> [start, end); a release clears the key.
    struct ListenWindow { int64_t start_us{0}; int64_t end_us{0}; };
    std::map<uint32_t, ListenWindow> listen_windows;
    void reserveListen(uint32_t key, int64_t start_us, int64_t end_us) {
        listen_windows[key] = ListenWindow{start_us, end_us};
    }
    void releaseListen(uint32_t key) { listen_windows.erase(key); }
    // Test seam: stand a burst in the way of the grid.
    int64_t  busy_until_us{0};
    // Test seam for txDrainUs(): production prices the frames queued behind the
    // one on the air; a listener-level test only needs to say how deep the
    // queue is and check that its ack timers stretch to match.
    int64_t  tx_drain_us{0};
    int64_t  txDrainUs() const { return tx_drain_us; }

    // Bx's receive stamp, mirrored. A test sets these directly; production
    // derives them from the poll gap in checkReception().
    int64_t  last_rx_t0_us() const { return this->last_rx_t0_us_v; }
    int64_t  last_rx_done_us() const { return this->last_rx_done_us_v; }
    uint32_t rx_stamp_uncertainty_us() const { return this->rx_uncertainty_v; }
    int64_t  last_rx_t0_us_v{0};
    int64_t  last_rx_done_us_v{0};
    uint32_t rx_uncertainty_v{0};

    // What the last send() was asked for, so a test can assert the SCHEDULE a
    // caller requested and not only the bytes.
    int64_t              last_earliest_us{0};
    uint8_t              last_priority{1};
    // Supersession, as requested. A listener-level test can only see what the
    // policy CARRIED; whether the frame is then dropped at the front of the
    // queue is the real tracker's business and is tested there.
    uint32_t             last_supersede_key{0};
    uint32_t             last_supersede_gen{0};
    std::vector<uint32_t> sent_supersede_gen;
    // supersede(key, gen): what the hub declared stale without sending anything newer.
    std::vector<std::pair<uint32_t, uint32_t>> superseded;
    void supersede(uint32_t key, uint32_t gen) { superseded.emplace_back(key, gen); }
    std::vector<int64_t> sent_earliest_us;
    bool                 last_on_mark{false};
    bool                 last_expects_reply{true};
    // The sim's "now" for grid arithmetic. Production reads esp_timer_get_time();
    // a test sets this instead so the answer is deterministic.
    int64_t sim_now_us{0};
    int64_t grid_anchor_us_{0};
    bool    grid_started_{false};

    // Section 4.4's fleet key, mirrored. Deterministic here rather than random:
    // a test that asserts the node adopted the key the hub minted has to be
    // able to name it. The PRODUCTION mint is random and lives in the real
    // tracker; what this shim stands in for is the plumbing, not the entropy.
    const uint8_t *netKey() const   { return net_key_; }
    uint32_t       netKeyId() const { return net_key_id_; }
    uint8_t  net_key_[framecrypto::kNetKeyBytes]{};
    uint32_t net_key_id_{0};

    // Hub→node TX: emits an AirFrame{HubToNode, bytes} into the active SimRadio.
    // Returns false when the frame was dropped, mirroring production.
    bool send(uint8_t* data, size_t len) { return send(data, len, TxPolicy{}); }
    bool send(uint8_t* data, size_t len, const TxPolicy& policy);

    // Mirrors production: the copy count a TxPolicy of 0 resolves to, so a
    // caller that must not be reduced to a single copy can ask for the burst.
    int defaultBurstCopies() const { return default_copies; }

    // Mirrors production: the RSSI of the last packet (the sensor child
    // publishes it). A test sets last_rssi.
    int get_last_rssi() const { return last_rssi; }
    int last_rssi{0};

    // Test hook: make the next `drop_next_sends` calls to send() report a drop,
    // the way production does when the buffer pool is exhausted or the handoff
    // queue is full. Production has no return-value-free way to signal this, so
    // a caller that mishandles a drop is otherwise untestable.
    int drop_next_sends{0};

    // Per-frame record of how each send was requested, so tests can assert that
    // a normal command is never silently reduced to one copy.
    std::vector<int> sent_copies;
    int last_copies{0};

    // S0 golden frames (docs/mac-separation-layering-plan.md): the exact bytes
    // and policy each producer handed to send(), BEFORE the shim's per-copy
    // re-stamp/retag. The radio transcript holds what went on the air after it.
    std::vector<std::vector<uint8_t>> sent_raw;
    std::vector<TxPolicy>             sent_policy;

    // Emit `copies` AirFrames instead of one, so node-side duplicate handling
    // sees a real burst. OPT-IN: the default of one frame is what every
    // protocol test counts on, and silently multiplying their transcripts by
    // 17 would rewrite their assertions rather than strengthen them. Burst
    // GEOMETRY is covered by sim/air_channel.h, which models time; this is for
    // tests that care about duplicate ADMISSION.
    void set_expand_bursts(bool v) { expand_bursts = v; }
    bool expand_bursts{false};
    // OPT-IN (seam tests that need a node to anchor a start on a copy): stamp every
    // copy with its own fire instant on the grid, now + index x 88 ms, relative to
    // the grid anchor, as the real tracker's stampCopy_ does. Off: unstamped.
    void set_stamp_copies(bool v) { stamp_copies = v; }
    bool stamp_copies{false};
    int  default_copies{17};

    void register_client(LORAClient* client);
    void register_listener(LORAListener* listener);

    // For tests that want to inspect the registered list.
    const std::vector<LORAClient*>&  clients()   const { return clients_; }

private:
    std::vector<LORAClient*>   clients_;
    std::vector<LORAListener*> listeners_;
};

} // namespace esphome::lora_tracker
