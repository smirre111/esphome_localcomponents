#pragma once

#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"

#include <esp_bt_defs.h> //For esp_bd_addr_t

#include <array>
#include <atomic>
#include "esp_attr.h"
#include <mutex>
#include <string>
#include <vector>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <esp_err.h>

// mac::CopySealer: MAC-2's per-copy sealer travels with an encrypted frame (S4).
#include "esphome/components/lora_client/MacSap.h"
// B1a: the reordering transmit queue. Dependency-free (stdint only), so
// including it here costs nothing; qualified path for the same reason as
// TimedGrid.h in the .cpp.
#include "esphome/components/lora_client/TxQueue.h"
#include "esphome/components/lora_client/TxAccuracy.h"
// Section 4.4's beacon authenticator. Dependency-free (no PSA), like TxQueue.h
// above — only the byte LAYOUT lives there; the PSA call stays in the .cpp.
#include "esphome/components/lora_client/FrameCrypto.h"
// SHADOW pending-data mask: the would-be bitmap, computed and logged by
// serviceBeacon but never transmitted. Dependency-free, hub-only.
// S5: the MAC management unit (fleet key, beacon build).
#include "mac_mgmt.h"

// The transmit buffer pool and its buffer type (TxPool, review HB10).
#include "tx_pool.h"
#include "hub_grid.h"
#include "tx_scheduler.h"

namespace mac0
{
class WireBurstFrame;
}  // namespace mac0

namespace esphome
{
  namespace lora_tracker
  {
  // How one frame is transmitted. At NAMESPACE scope, not nested in
  // LORATracker: lora_client.h only forward-declares the tracker, and a nested
  // type of an incomplete class cannot be named. It describes a frame anyway.
  struct TxPolicy
  {
    int      copies{0};     // 0 = txSlotsPerRound, the normal burst
    uint32_t stride_ms{0};  // 0 = txIntervalMs

    // B1a. Not before this instant, on the hub's esp_timer clock; 0 means
    // "as soon as the radio is free". This is what section 4.5's deferral
    // needs and what B-1 deliberately left out until there was a scheduler
    // that could honour it — a FIFO cannot express "later than the frame
    // behind me".
    //
    // THIS IS A FIRE INSTANT, NOT A T0. It is the moment lora_tx() is called,
    // i.e. when the first chirp leaves the antenna. The receiver's reference
    // T0 is kDownlinkPreambleToT0Us (4160 us) LATER, plus the unmeasured PA ramp.
    //
    // A producer that knows the T0 it wants must convert:
    //     policy.earliest_us = loratiming::fireInstantUs(t0, d_tx_ramp_us);
    // Passing a wanted T0 here directly puts the frame 4160 us late at the
    // receiver, which spends 22 % of a 14080 us guard band before the link
    // has done anything at all.
    int64_t  earliest_us{0};
    // Lower numbers go first; matches txqueue::Priority, kept as a plain
    // integer so this header does not force TxQueue.h on every includer.
    // 0 = Immediate, 1 = Normal, 2 = Background.
    uint8_t  priority{1};

    // Supersession. A frame queued under a key is dropped at the front of the
    // queue if a HIGHER generation has since been queued under the same key —
    // which is how a command the hub has already stopped tracking stops being
    // transmitted. See txqueue::SupersedeTable for why it is done there rather
    // than by cancelling out of the queue.
    //
    // 0 (the default) means this frame takes no part in it, which is every
    // frame except a tracked cover op or sysop.
    uint32_t supersede_key{0};
    uint32_t supersede_gen{0};

    // earliest_us is the destination node's GRID MARK, not merely some instant.
    // Stamped into FLAGS.ON_MARK, which is the only thing that lets the node
    // commit the frame's arrival as a phase sample. A Class A reply is placed
    // too, but on the node's uplink, not on its mark — it must leave this false.
    bool     on_mark{false};

    // A STOP. A single urgent copy may go out in a gap of a burst that is already
    // on the air, and cuts short the listen after one. Priority alone does not
    // say this: beacons and reply-window frames are Immediate too.
    bool     urgent{false};

    // Whether a node answers this frame, so the hub must hold the channel in RX
    // for responseWindowMs after it — and reserve that span when placing other
    // frames. A broadcast beacon and a ModeTest mark are answered by nobody.
    // Measured 2026-09-15 on node 2: the beacon's 400 ms hold sent the next
    // round's slot-1 mark (94 ms after it) 344 872 us late, and its reservation
    // made the hub skip two marks — lost frames and empty windows around every
    // beacon.
    bool     expects_reply{true};

    // S4: MAC-2's per-copy sealer for an ENCRYPTED frame (review 5.3), set by
    // the producer that sealed it and bound to that ONE frame: `seal_binding`
    // is opaque to MAC-0, stored with the queued frame and handed back to the
    // sealer as its ctx (a pointer to it) once per stamped copy. The tracker
    // never looks up a client or a key. nullptr = a plaintext frame.
    mac::CopySealer sealer{nullptr};
    uint64_t        seal_binding{0};

    // Stamp each copy's fire instant (fireRound/fireOffsetUs). False only for
    // the broadcast beacon: it declares its own round and slot, the node reads
    // it on its own path, and the stamp would take it past kBeaconPayloadBytes.
    bool     fire_stamp{true};
  };


    // class LORATracker;

    // class LORAClientNode
    // {
    // public:
    //   virtual void set_response(uint8_t *data, size_t len) = 0;


    // protected:
    //   LORAClient *parent_{nullptr};
    // };

    class LORAListener;
    class LORAClient;


    // The send task when no timed frame is being waited for or prepared.
    static constexpr unsigned kTxTaskPriority = 1;

    // TX write to first symbol on air: medians 313..514 us over three captures of 2026-12-29
    // (min 200). A placed frame is written this much before its instant.
    static constexpr int32_t kRadioStartUs = 440;

    class LORATracker : public Component
    {
    public:
      LORATracker();

      // The radio parameters (frequency, SF, BW, CR, sync word, preambles) are
      // defined once, in LoraTiming.h, for the hub and the node alike.
      static const uint64_t loraPollingTimeout = 75;

      static const uint8_t broadcastAddressing = 0xFF;
      static const uint8_t subnetAddressing = 0xFE;

      /// Setup the FreeRTOS task and the Bluetooth stack.
      void setup() override;
      // Transmit power in dBm on the RFO pin, from the YAML `tx_power` (default 8, the value the hub has always used).
      void set_tx_power(int dbm) { this->tx_power_dbm_ = dbm; }
      // Which SX127x output feeds the antenna. TTGO LoRa32: PA_BOOST only (RFO is not connected).
      void set_pa_boost(bool boost) { this->pa_boost_ = boost; }
      // Bench only (CAD probe test): a temporary TX power on the running radio, and back to
      // the configured one. 2..10 dBm (433 MHz allows 10 mW ERP).
      void override_tx_power(int dbm) { this->override_tx_power(dbm, this->pa_boost_); }
      void override_tx_power(int dbm, bool pa_boost);   // ... on a chosen output pin
      void restore_tx_power() { this->override_tx_power(this->tx_power_dbm_); }
      void dump_config() override;
      float get_setup_priority() const override;

      void loop() override;
      void receive();
      void checkReception();
      // How one frame is transmitted.
      //
      // This replaces setBurstCopies(), which was a MUTABLE FIELD ON THE
      // TRACKER read at burst time. The copy count was chosen by the caller at
      // enqueue and read by sendTask at dequeue, so every frame queued while
      // the field was set inherited it: during a 300 s drift test, a user
      // pressing a blind button in Home Assistant had their command sent as ONE
      // copy instead of seventeen — about 5.8 % delivery against a node in the
      // ordinary 3-window mode. The old code's own comment worried about
      // leaving the field set afterwards, which is the smaller half of the
      // problem.
      //
      // There is deliberately no first_mark_us here yet. Placing a frame at an
      // absolute instant needs the reordering transmit scheduler (B1a); a field
      // nothing honours would be worse than its absence.

      // --- B1: the grid anchor (implementation-plan.md 4.2) ---------------
      //
      //   T0_k(n) = A + n * kRoundUs + k * kSlotPitchUs
      //
      // A is set ONCE, here, and never moved. That is what lets a node hold a
      // phase across hours; it is also why a hub restart invalidates every
      // node's phase at once, and why the grid must be withdrawn on startup
      // before anything else is transmitted.
      //
      // The anchor lives on the tracker rather than per client because there
      // is one grid per radio: two anchors would put two nodes on overlapping
      // slots while each believed it owned its own.
      void      startGrid();

      // --- Section 4.4: the periodic broadcast beacon ---------------------
      //
      // It lives on the TRACKER, not on a listener, for the same reason the
      // anchor does: there is one grid per radio and one beacon for the whole
      // fleet. A per-listener beacon would be 32 broadcasts of the same frame,
      // which is the unicast keepalive section 4.4 prices and rejects.
      //
      // Called from loop(). Cheap and idempotent: it queues at most one beacon
      // per beacon round, placed on that round's beacon mark.
      void      serviceBeacon();
      // The round `t0` falls in, for the beacon slot. The number both ends must
      // agree on: the hub declares it so "beacon round" means the same thing at
      // each end.
      uint32_t  beaconRoundForT0(int64_t t0_us) const;
      // The round a given slot's mark falls in. A placed frame declares this so
      // the node numbers its rounds the same way the hub does — without it,
      // "beacon round" means something different at each end.
      uint32_t  roundForSlotT0(uint8_t slot, int64_t t0_us) const;
      // The next beacon mark at or after now_us, and 0 when there is no grid.
      int64_t   nextBeaconT0Us(int64_t now_us) const;
      // --- The fleet key the beacon is signed under (section 4.4) ---------
      //
      // Minted WITH the anchor, in startGrid(), and re-minted on every hub
      // restart. That costs nothing: a restart already invalidates every node's
      // anchor and forces GridSync to be re-published, so the key's lifetime is
      // exactly the grid's and there is nothing to persist.
      //
      // The id is random rather than a counter for the same reason — a counter
      // would need NVS on a hub that has just lost the state a counter is for.
      // A node holding a different id refuses the beacon and coasts on
      // resyncMaxS, which is the pre-beacon behaviour and safe.
      // Owned by the MAC management unit since S5 (mac_mgmt.h); these delegate.
      const uint8_t *netKey() const   { return this->mgmt_.netKey(); }
      uint32_t       netKeyId() const { return this->mgmt_.netKeyId(); }
      // The MAC management unit (S5): fleet key, beacon build.
      macmgmt::HubMacManagement       &mgmt()       { return this->mgmt_; }
      const macmgmt::HubMacManagement &mgmt() const { return this->mgmt_; }

      // How many queued frames were dropped at the front because a newer
      // generation had superseded them. Diagnostic, and the only visible sign
      // that the supersession path is doing anything.
      uint32_t  supersededDrops() const { return this->tx_superseded_drops_; }

      // Placed frames that reached the radio more than a guard past their mark,
      // and so went out without claiming it. Should stay 0; see sendPacketBurst.
      uint32_t  latePlacedFrames() const { return this->tx_late_placed_; }
      // Copies dropped because their sealer refused them (HB8: counted, not logged per copy).
      uint32_t  txSealDrops() const { return this->tx_seal_drops_; }
      // On-mark frames that left more than kMarkLateToleranceUs after their mark
      // but inside the guard, so they still claimed it. Should stay 0.
      // How long sendTask holds the radio in RX after the frame it just sent:
      // the response window if a node answers that frame, otherwise nothing.
      uint32_t  postTxHoldMs() const
      {
        return this->last_tx_expects_reply_ ? (uint32_t) this->responseWindowMs : 0u;
      }

      // T-2: frames refused because the buffer pool was empty.
      //
      // The pool (loratx::kPoolSize = 5) is the real depth of a queue that advertises
      // loratx::kQueueDepth (20), because nothing enters the queue without a buffer
      // and a PLACED frame holds its buffer from send() until its mark. A
      // fleet-wide push places one frame per node and all 32 marks fall inside
      // one round, so the sixth send onwards is refused.
      //
      // send() returns false for each, which the caller must act on — it used
      // to return void, and a mark was then recorded as spent for a frame that
      // never entered the queue. This is the same fact as a total: a push that
      // silently loses most of a fleet looks exactly like one that worked, and
      // the count was already being kept with nothing able to read it.
      uint32_t  poolAllocationFailures() const;

      // For tests: how many beacons have actually been queued.
      uint32_t  beaconsSent() const { return this->beacons_sent_; }

      int64_t   gridAnchorUs() const { return this->grid_.anchor_us(); }
      bool      gridStarted() const  { return this->grid_.started(); }
      // True once setup() has finished: the radio is configured and the send task
      // is running. Component setup order puts the template switches (798) and the
      // listeners (600) BEFORE this component (300), so a switch restored at boot
      // runs its action while this is still false - see
      // LORAListener::restore_timed_mode_at_boot_.
      bool      setupDone() const    { return this->setup_done_; }

      // The next T0 for `slot` at or after `now_us`. Returns now_us itself when
      // the grid has not started, so a caller that ignores gridStarted() sends
      // immediately rather than at an arbitrary instant derived from a zero
      // anchor.
      int64_t   nextT0ForSlotUs(uint8_t slot, int64_t now_us) const;

      // Milliseconds to wait before a frame for `slot` would start on the
      // grid. 0 means "send now" — both when the grid is not running and when
      // T0 is already upon us, so a caller never has to special-case either.
      // Rounds UP: arriving a millisecond early would put the frame in the
      // previous slot's tail.
      uint32_t  msUntilNextT0(uint8_t slot) const;

      // Section 4.5's slot-aware deferral. A burst denies 31 of the 32 slots in
      // the round it runs in, so a timed downlink whose mark falls inside one
      // must move to the next CLEAR mark rather than be transmitted into it.
      int64_t   busyUntilUs() const;
      // The end of the last PLACED frame's burst, from the moment send() accepted
      // it — before sendTask has dequeued it. nextClearT0ForSlotUs clears it too.
      int64_t   placedBusyUntilUs() const;
      // How long until everything ACCEPTED so far has left the radio, in us —
      // the burst on the air plus every frame queued behind it, each priced as
      // its own burst and response window. 0 when idle.
      //
      // This is what an ack timer has to add to its base delay. The hub airs one
      // 17-copy burst plus a response window at a time (~1.85 s), so a frame
      // queued behind four others has not even STARTED when a 5 s retry timer
      // started at send() expires: the retransmit joins the back of the same
      // queue and the backlog only grows. Measured 2026-09-26, two nodes after a
      // hub restart: 16 bursts back to back for 30 s, every ScheduleConfig
      // "not acknowledged" three times over while the node was acking each one.
      int64_t   txDrainUs() const;
      int64_t   nextClearT0ForSlotUs(uint8_t slot, int64_t now_us) const;
      // The next T0 for `slot` where a frame of this shape — its guard before,
      // its copies, air time and (if answered) response window after — overlaps
      // nothing reserved. Unlike the two-argument form, a mark BEFORE a queued
      // frame is clear if it ends before that frame starts.
      int64_t   nextClearT0ForSlotUs(uint8_t slot, int64_t now_us, int copies,
                                     size_t len, bool expects_reply) const;
      // A node (`key`, its short address) owes the hub a reply in [start, end):
      // no burst is started in that window (TxScheduler listen windows).
      void      reserveListen(uint32_t key, int64_t start_us, int64_t end_us)
      {
        this->sched_.reserve_listen(key, start_us, end_us);
      }
      void      releaseListen(uint32_t key) { this->sched_.release_listen(key); }
      uint32_t  msUntilNextClearT0(uint8_t slot) const;
      // A newer command now exists under `key` (generation `gen`): a frame still queued
      // under it with a lower generation is dropped at the front of the queue. For a
      // command the hub has stopped tracking without sending anything newer for it.
      void      supersede(uint32_t key, uint32_t gen) { this->sched_.note_generation(key, gen); }

      // Returns false when the frame was DROPPED rather than queued — no free
      // pool buffer, or the handoff queue full. Callers that merely want the
      // frame out may ignore it; a caller that consumed a scarce resource to
      // build the frame (a grid mark, a tracked-op slot) must not record that
      // resource as spent when the frame never entered the queue.
      bool send(uint8_t *data, size_t len) { return this->send(data, len, TxPolicy{}); }
      bool send(uint8_t *data, size_t len, const TxPolicy &policy);
      // How early the scheduler releases a PLACED frame so the caller has time
      // to prepare before firing, and what firePacket then busy-waits out. Well
      // inside kMaxFireBusyWaitUs, which is the ceiling for a MISCOMPUTED
      // instant, not a budget to spend.
      //
      // Defined in TxQueue.h, next to the popDue() that takes it: it binds the
      // PRODUCER of a placed frame as much as this consumer, since an instant
      // closer than this cannot be fired on. A second copy here is how the two
      // would come to disagree.
      static constexpr int64_t kPrepareLeadUs = txqueue::kPrepareLeadUs;

      // Ceiling on firePacket's busy wait. A caller asking for more than this
      // has computed its instant wrongly — most likely against the wrong clock
      // — and spinning for it would starve the task and trip the watchdog.
      // One slot pitch is generous: a correctly prepared frame waits
      // microseconds. Public so a test can assert the bound rather than
      // restate the number, which is how two constants drift apart.
      static constexpr int64_t kMaxFireBusyWaitUs = 46875;

      // How far ahead of "now" a copy's fire instant is chosen when it is
      // stamped (the STAMP extension: fire round / offset). The stamp is packed into
      // the copy BEFORE it is prepared, so it can only be true if the pack, the
      // radio mutex and the SPI prepare all fit in front of it; firePacket then
      // busy-waits to exactly this instant. Well under kMaxFireBusyWaitUs.
      static constexpr int64_t kStampLeadUs = 10000;
      // A copy inside a burst's gap: the SPI prepare before it starts, the time
      // left after it for the next burst copy to be prepared, and the stamp
      // lead of that copy (it must fit inside the margin).
      static constexpr int64_t kGapPrepareUs        = 3000;
      static constexpr int64_t kGapEndMarginUs      = 5000;
      static constexpr int64_t kAfterGapStampLeadUs = 3000;
      // A copy that left more than this after its stamped instant is counted.
      static constexpr int64_t kStampToleranceUs = 1000;

      // Copies whose actual fire instant missed the instant stamped into them by
      // more than kStampToleranceUs. Should stay 0: a miss is a phase sample that
      // lies to the node by the amount of the miss.
      uint32_t  stampMisses() const { return this->tx_stamp_misses_; }

      // The copy count a TxPolicy of 0 resolves to. Public so a caller that
      // must NOT be reduced to a single copy can ask for the burst explicitly:
      // TxPolicy::copies == 0 means "no shape requested", which is exactly the
      // condition §4.6 uses to decide it may send one copy instead.
      int defaultBurstCopies() const { return this->txSlotsPerRound; }

      void sendPacketBurst(uint8_t *data, size_t len, int copies = 0,
                           uint32_t stride_ms = 0, int64_t not_before_us = 0,
                           bool on_mark = false, mac::CopySealer sealer = nullptr,
                           uint64_t seal_binding = 0, bool fire_stamp = true,
                           uint32_t supersede_key = 0, uint32_t supersede_gen = 0);

    private:
      // ---- the burst engine: sendPacketBurst's per-copy steps (HB10) ----
      // Nothing here logs or allocates (HB8): send task, between a copy's stamp
      // and its fire instant.
      struct BurstCopy
      {
        bool             encrypted{false};
        bool             fire_stamp{true};
        bool             on_mark{false};
        mac::CopySealer  sealer{nullptr};
        uint64_t        *seal_binding{nullptr};
      };
      bool    burstClaimsMark_(bool on_mark, int64_t not_before_us, bool *late);
      int64_t waitCopyInstant_(int cnt, int64_t not_before_us, uint32_t stride_eff_ms);
      void    sendStampedCopy_(mac0::WireBurstFrame &frame, int cnt, int64_t copy_at_us,
                               const BurstCopy &spec);
      bool    stampCopy_(mac0::WireBurstFrame &frame, bool fire_stamp, int64_t *fire_at_us);
      bool    sealCopy_(mac0::WireBurstFrame &frame, const BurstCopy &spec, int cnt);
      void    fireCopy_(mac0::WireBurstFrame &frame, int cnt, int64_t copy_at_us,
                        int64_t stamp_at_us, bool on_mark);
      void    rxGap_(bool paced, TickType_t *last_wake, TickType_t frequency, int64_t next_copy_us);
      void    sendUrgentInGap_(int64_t next_copy_us);
      void    sendGapCopy_(tx_buffer_t *b, int64_t at_us);

    public:

      // Drift test: emit ONE copy instead of txSlotsPerRound.
      //
      // Deliberately reuses the burst path rather than adding a second
      // transmit route. An earlier attempt called sendPacketOnce straight from
      // an esp_timer callback and wedged the radio: that bypasses the TxDone
      // handling and the return to RX which live in the main loop, so the
      // SX1278 was left in TX and every later beginPacket failed. The hub went
      // silent until it was restarted.
      //
      // 0 restores the normal 17-copy burst.
      void sendPacketBytes(uint8_t *data, size_t len);
      // sendPacketBytes with a fire instant: prepare now, fire at not_before_us.
      // 0 means fire as soon as the payload is in the FIFO, which is what
      // sendPacketBytes does.
      void sendPacketAt(uint8_t *data, size_t len, int64_t not_before_us);

      // B5's prepare/fire split. See the banner above preparePacket in the
      // .cpp for why the radio mutex spans the pair.
      bool preparePacket(uint8_t *data, size_t len);
      bool firePacket(int64_t not_before_us = 0);
      void abortPreparedPacket();
      void sendTask(void *pvParameters);

      // B1a: one pass of the transmit scheduler — drain the handoff queue into
      // the reordering queue, then send the frame that is eligible now, if any.
      // Returns true if a frame was transmitted.
      //
      // Split out of sendTask's for(;;) so it can be tested: the task itself is
      // an infinite loop with blocking waits, and the interesting behaviour —
      // which frame goes next, and when — is all here.
      bool serviceTxQueue(int64_t now_us);
      // The send task's wait between two passes (sendTask).
      void waitForTxWork(int64_t now_us);
      // The listen after a burst. True: ended early because a STOP is due.
      bool holdAfterBurst_(uint32_t hold_ms);
      void drainHandoffQueue_();
      // When the scheduler next has something to send. INT64_MAX if idle.
      int64_t nextTxEligibleUs(int64_t now_us) const;
      void register_listener(LORAListener *listener);
      void register_client(LORAClient *client);

      // F-11: link-quality of the most recently received packet.  Updated in
      // checkReception() before the packet is dispatched, so a client that
      // accepts the packet can read the value that belongs to it.
      int get_last_rssi() const { return this->last_packet_rssi_; }

      // --- Bx: hub RX timestamping -----------------------------------------
      //
      // Before this the hub had no timestamp of ANY kind — esp_timer_get_time,
      // micros() and millis() appeared zero times in this component — so an
      // uplink's position in time was simply unknown, which is why Class A
      // (C2) could not be built against it.
      //
      // What it can know today is bounded by how it learns about a packet: a
      // poll from loop(), with esphome::delay(10) per iteration. RxDone
      // happened somewhere between the previous poll and this one, so the
      // unbiased estimate is the MIDPOINT of that interval and the uncertainty
      // is half its width. Both are reported rather than assumed; the interval
      // is measured, because 10 ms is the delay, not the period.
      //
      // This does NOT meet C2's ±1 ms gate and cannot: that needs DIO0 wired
      // to the ESP32 and an ISR stamp, exactly as the node does it
      // (g_dio0_rx_us in isr_pinLoraDIO0). DIO0 is not in the hub's pin map at
      // all, so the ISR half is a hardware change, not a code one. The
      // arithmetic above it — T0 from RxDone via LoraTiming.h — is the same
      // either way, so it is written once, here, and an ISR stamp would only
      // replace where last_rx_done_us_ comes from.
      //
      // Clients read these inside set_response(), which the tracker calls
      // synchronously on the same task immediately after updating them — the
      // same contract get_last_rssi() already relies on. That is why the
      // timestamp is not threaded through set_response()'s signature.
      int64_t  last_rx_done_us() const { return this->last_rx_done_us_; }
      int64_t  last_rx_t0_us() const   { return this->last_rx_t0_us_; }
      uint32_t rx_stamp_uncertainty_us() const {
        return this->last_rx_uncertainty_us_;
      }
      // Worst poll gap seen since boot. The uncertainty above is per-packet;
      // this is what a bench procedure should report.
      uint32_t worst_poll_gap_us() const { return this->worst_poll_gap_us_; }

    protected:
      // Stages of serviceBeacon(). The build is the MAC
      // management unit's (mgmt_.buildBeacon, S5).
      bool         beacon_due_(int64_t &now, int64_t &t0, uint32_t &round, int64_t &fire);
      bool         queue_beacon_(std::vector<uint8_t> &buf, int64_t fire, uint32_t round);

      int   last_packet_rssi_{0};
      float last_packet_snr_{0.0f};

      // An explicit flag, not `last_poll_us_ > 0`. esp_timer_get_time() starts
      // near zero at boot, so a sentinel of 0 makes the first polls report a
      // gap of 0 — an uncertainty of ±0 µs, which is a false claim of
      // precision at exactly the moment the hub knows least.
      bool     have_poll_baseline_{false};
      int64_t  last_poll_us_{0};
      uint32_t last_crc_errors_{0};   // lora_rxCrcErrors() as last logged
      // Modem counters vs frames delivered (diagnostic for lost back-to-back acks, 2026-12-22).
      bool     cnt_have_{false};
      uint16_t cnt_last_hdr_{0}, cnt_last_pkt_{0};
      uint32_t cnt_hdr_{0}, cnt_pkt_{0}, cnt_delivered_{0}, cnt_logged_gap_{0}, cnt_logged_hdr_gap_{0};
      // Headers counted by the look BEFORE the last one: a header seen once may belong to a frame still
      // on the air (25-40 ms at SF7/BW500); one that is older than a look and has no packet is orphaned.
      uint32_t cnt_hdr_prev_{0};
      int tx_power_dbm_{10};
      bool pa_boost_{true};
      int  pa_pin_() const;   // the driver's pin number for pa_boost_
      int64_t  last_rx_done_us_{0};
      int64_t  last_rx_t0_us_{0};
      uint32_t last_rx_uncertainty_us_{0};
      uint32_t worst_poll_gap_us_{0};

      // Frame-level trace (diagnostic, 2026-12-22): what the radio did and when, from both the
      // send task and the main loop, so a missing ack can be lined up against our own TX.
      // Producers only write a slot (no logging, no allocation); loop() prints them.
      struct TraceEntry { int64_t us; uint8_t kind; uint8_t a; uint16_t b; int16_t c; };
      static constexpr uint32_t kTraceSlots = 128;
      TraceEntry trace_ring_[kTraceSlots]{};
      std::atomic<uint32_t> trace_head_{0};
      uint32_t trace_tail_{0};
      // RX path (2026-12-22): the SX1278's RxDone interrupt (DIO0, GPIO26) wakes rx_task_, which reads
      // the FIFO under radio_mutex_ and queues the frame; loop() dispatches it on the main task (the
      // clients publish, write NVS and schedule, which only the main loop may do). A 20 ms timeout
      // poll stays as the safety net for a missed edge.
      struct RxSlot { uint8_t data[255]; uint16_t len; int16_t rssi; float snr; int64_t done_us; uint32_t unc_us; };
      static constexpr uint32_t kRxSlots = 6;
      RxSlot rx_ring_[kRxSlots]{};
      std::atomic<uint32_t> rx_head_{0};
      std::atomic<uint32_t> rx_tail_{0};
      uint32_t rx_ring_drops_{0};
    public:
      uint32_t rx_ring_drops() const { return this->rx_ring_drops_; }
      // Headers older than one look that never became a packet (see cnt_hdr_prev_).
      uint32_t orphaned_headers() const { return this->cnt_hdr_prev_ > this->cnt_pkt_ ? this->cnt_hdr_prev_ - this->cnt_pkt_ : 0; }
    protected:
      uint32_t rx_isr_edges_{0};
      uint32_t rx_isr_reads_{0}, rx_poll_reads_{0};
      // The RxDone edge instant, written by the ISR as a seqlock (two 32-bit halves and a counter:
      // a 64-bit access is not atomic on Xtensa, and std::atomic<int64_t> must not be used from an
      // ISR). A stamp is unconsumed while its sequence differs from rx_isr_taken_.
      volatile uint32_t rx_isr_seq_{0}, rx_isr_lo_{0}, rx_isr_hi_{0};
      uint32_t rx_isr_taken_{0};
      void IRAM_ATTR noteIsrStamp_(int64_t us);
      int64_t takeIsrStamp_(int64_t now_us);
      TaskHandle_t rx_task_{nullptr};
      static void IRAM_ATTR dio0Isr_(void *arg);
      static void rxTaskEntry_(void *arg);
      void pollRadio_();
      void readLocked_(int64_t poll_us, int64_t gap_us);
      void spawnRxTask_();
      void reportRxCounters_();
      uint32_t last_gap_us_logged_{0};
      void trace_(uint8_t kind, uint8_t a = 0, uint16_t b = 0, int16_t c = 0, int64_t us = 0);
      void drainTrace_();

      esp_err_t init_memory_pool(void);

      // The grid: its anchor and the round / slot arithmetic (hub_grid.h).
      HubGrid grid_;
      // The last beacon round this hub queued a frame for, so loop() does not
      // queue the same beacon repeatedly while its mark approaches. Held as
      // "one past" rather than a bool so a beacon missed entirely (a hub busy
      // through the whole window) is simply skipped rather than sent late into
      // a slot the nodes have stopped listening in.
      uint32_t beacon_round_queued_{0xFFFFFFFFu};
      uint32_t tx_superseded_drops_{0};
      uint32_t beacons_sent_{0};
      bool    setup_done_{false};
      // Section 4.4's fleet key (minted in startGrid(), published inside each
      // node's already-encrypted GridSync, never sent in the clear), the beacon
      // build: the MAC management unit's (S5).
      macmgmt::HubMacManagement mgmt_;
      // The transmit scheduler (tx_scheduler.h): the queue's order, supersession
      // and the channel calendar (burst on air, placed frames, the queue's
      // drain, every reserved span), under its own mutex (HB2).
      TxScheduler sched_;
      uint32_t tx_late_placed_{0};
      uint32_t tx_mark_late_{0};
      // HB8: send-task counters (no logging there) and what loop() last reported.
      uint32_t tx_seal_drops_{0};
      int64_t  tx_last_late_us_{0};
      int64_t  tx_last_mark_late_us_{0};
      uint32_t rep_late_{0}, rep_mark_{0}, rep_stamp_{0}, rep_seal_{0}, rep_supers_{0};
      int64_t  rep_last_us_{0};
      void drainTxAnomalyReport_();
      // The first frames that left late, by name: they happen at startup, before a
      // log reader is connected, so the loop logs each one and all of them again
      // after kLateRepeatUs. Written by the send task, published by the count.
      struct LateFrame
      {
        int64_t queued_us, due_us, late_us;
        uint8_t dst, port, copies, len;
      };
      static constexpr uint8_t kLateKept     = 8;
      static constexpr int64_t kLateRepeatUs = 90'000'000;   // since boot
      LateFrame            late_log_[kLateKept]{};
      std::atomic<uint8_t> late_kept_{0};
      uint8_t              late_logged_{0};
      bool                 late_repeated_{false};
      int64_t              sending_queued_us_{0};   // send task: the frame in hand
      void noteLate_(const uint8_t *frame, size_t len, int copies, int64_t due_us);
      void drainLateLog_();
      // The send task's per-copy pack buffer (a frame is at most 255 B; the
      // STAMP extension is inserted per copy).
      uint8_t copy_buf_[loratx::kBufferSize + 16]{};
      // Whether the frame sendTask last sent is answered (see postTxHoldMs).
      bool last_tx_expects_reply_{true};
      // How far a placement looks for a clear mark (nextClearT0ForSlotUs).
      static constexpr uint32_t kMaxClearSearchRounds = 64;
      // The instant lora_tx() was called for the last copy, and how many copies
      // missed their stamped instant. See kStampLeadUs.
      int64_t last_fire_us_{0};
      // Transmit accuracy, from the TxDone edge on DIO0 (send task writes,
      // loop() reports): the TX write after its instant, and write to on air.
      txaccuracy::Stat tx_acc_late_{};
      txaccuracy::Stat tx_acc_radio_{};
      uint32_t         tx_prepared_len_{0};
      uint32_t         rep_acc_n_{0};
      int64_t          rep_acc_us_{0};
      void noteTxAccuracy_(int64_t target_us);
      // The queued beacon's instant and round (loop() writes before queueing it),
      // and how its transmit went (send task fills, loop() reports).
      int64_t            beacon_fire_us_{0};
      uint32_t           beacon_fire_round_{0};
      int32_t            beacon_late_us_{0};
      int32_t            beacon_radio_us_{0};
      bool               beacon_timed_{false};
      std::atomic<bool>  beacon_report_due_{false};
      // The last copy's TxDone measurement, and how the stamped copies of one
      // burst went out against their stamps. The send task fills stamped_acc_
      // and hands it to loop() through stamped_rep_ when loop() has taken the
      // previous one; otherwise the newer burst goes unreported.
      struct StampedBurst
      {
        uint32_t fcnt{0};
        uint8_t  dst{0}, port{0};
        uint16_t len{0};
        uint16_t copies{0}, timed{0};
        int32_t  first_us{0}, min_us{0}, max_us{0};
        int32_t  write_max_us{0};
      };
      bool               last_tx_timed_{false};
      int32_t            last_tx_radio_us_{0};
      StampedBurst       stamped_acc_{};
      int64_t after_gap_copy_us_{0};   // send task only: the next burst copy follows a gap copy
      StampedBurst       stamped_rep_{};
      std::atomic<bool>  stamped_report_due_{false};
      void noteStampedCopy_(const mac0::WireBurstFrame &frame, int64_t stamp_at_us);
      void publishStampedBurst_();
      // Where the time went on a transmit that went out more than kLateTxUs
      // after its instant: all against that instant, the last three also less
      // the air time. One slot, taken by loop(); a second one meanwhile is lost.
      struct LateTx
      {
        uint16_t len{0};
        bool     timed{false};
        int32_t  on_air_us{0}, ready_us{0}, write_us{0}, written_us{0}, polled_us{0};
      };
      static constexpr int32_t kLateTxUs = 1000;   // radio start alone is 210..600
      int64_t            tx_ready_us_{0};
      LateTx             late_tx_{};
      std::atomic<bool>  late_tx_due_{false};
      void noteLateTx_(int64_t target_us, int64_t written_us);
      void drainTxAccuracyReport_();
      // Both above lwIP (18), which may run on either core. WiFi (23) and esp_timer
      // (22) are higher but on core 0; the radio tasks are on core 1 with the main
      // loop (1). The send task keeps its low priority unless a timed copy is due,
      // because it spins while a frame is on the air; the receive task therefore must
      // not wait on radio_mutex_ meanwhile (tx_holds_radio_), or it lends it 20.
      static constexpr UBaseType_t kRxTaskPriority = 20;
      static constexpr UBaseType_t kFirePriority   = 19;
      static_assert(kFirePriority > 18, "above lwIP");
      static_assert(kRxTaskPriority > kFirePriority, "reception preempts a send that is waiting");
      std::atomic<bool> tx_holds_radio_{false};
      uint32_t tx_stamp_misses_{0};
      // H-1 (mac-separation-implementation-plan.md's hardware acceptance
      // gates): per-copy tag-write latency (stamp -> tag written, i.e. the
      // wall-clock cost of the copy sealer (BurstFrame::seal) inside sendPacketBurst's retag
      // loop). A fixed-width histogram rather than storing samples: the
      // accept gate only needs p50/p99/max against a 1ms/3ms budget, and a
      // run exercises far more than kTagLatencyReportEvery copies.
      // kTagLatencyBucketUs-wide buckets up to kTagLatencyBuckets*that many
      // us, plus one overflow bucket for anything at or past that — a
      // latency landing there already fails the 3ms max gate regardless of
      // which bucket it would have been.
      static constexpr uint32_t kTagLatencyBucketUs    = 50;
      static constexpr uint32_t kTagLatencyBuckets     = 80;   // 0..4000 us
      static constexpr uint32_t kTagLatencyReportEvery = 2000; // matches H-1's own "≥2000 copies"
      std::array<uint32_t, kTagLatencyBuckets + 1> tag_latency_hist_{};
      uint32_t tag_latency_n_{0};
      uint32_t tag_latency_max_us_{0};
      int64_t  tag_latency_max_at_us_{0};   // esp_timer instant of the max sample
      int      tag_latency_max_copy_{-1};   // its copy index in the burst
      // Security review finding 8: the ESP_LOGW itself must not run inside
      // sendPacketBurst's retag loop (the very interval being measured) —
      // noteTagWriteLatencyUs_() only computes into these and sets the
      // ready flag; drainTagLatencyReport_(), called from loop(), does the
      // actual logging. "_sat_" flags whether that percentile landed in the
      // overflow bucket, since its displayed edge is otherwise numerically
      // identical to the last real bucket's.
      bool     tag_latency_report_ready_{false};
      uint32_t tag_latency_report_n_{0};
      uint32_t tag_latency_report_p50_us_{0};
      bool     tag_latency_report_p50_sat_{false};
      uint32_t tag_latency_report_p99_us_{0};
      bool     tag_latency_report_p99_sat_{false};
      uint32_t tag_latency_report_max_us_{0};
      int64_t  tag_latency_report_max_at_us_{0};
      int      tag_latency_report_max_copy_{-1};
      // Computes a p50/p99/max/n summary every kTagLatencyReportEvery
      // samples into the report fields above, then resets the histogram —
      // so successive reports describe disjoint windows rather than a
      // single ever-growing one. Never logs itself; see drainTagLatencyReport_().
      void noteTagWriteLatencyUs_(uint32_t us, int64_t at_us = 0, int copy = -1);
      void drainTagLatencyReport_();
      size_t  onAirLen_(size_t len, bool fire_stamp) const;
      // StackWatch.h: low-rate stack high-water readout from loop().
      void    logStackWatermarks_();
      int64_t stack_report_last_us_{0};
      // This T0 as the hub grid describes it: round since the anchor and the
      // offset into that round. False without a grid, or before the anchor.
      bool fireStampFor_(int64_t t0_us, uint32_t *round, uint32_t *offset_us) const;
      TxPolicy deferPastListen_(const TxPolicy &in, size_t len) const;
      // One expression for when a burst stops occupying the channel.
      int64_t burstEndUs_(int64_t start_us, int copies, uint32_t stride_ms,
                          size_t len, bool expects_reply = true) const;

      // The transmit buffer pool (tx_pool.h).
      TxPool pool_;

      // Group 1: Large objects (12+ bytes) - vectors and callback manager
      std::vector<LORAClient *> clients_;
      // Group 4: 1-byte types (enums, uint8_t, bool)

      // Serialises all SX1278 SPI access so a TX copy and an RX read can never
      // overlap on the shared bus.  lora_tx_busy_ is kept only as a lightweight
      // hint that lets the main loop skip receive() while a copy is actively
      // transmitting (avoiding needless blocking on the mutex); the mutex is the
      // actual mutual-exclusion guarantee between sendTask and the main loop.
      // data_queue (lora_tracker.cpp) stays the handoff from producer tasks — a
      // FreeRTOS queue, writable from anywhere — and sendTask drains it into
      // sched_, where ordering and eligibility are decided.

      // A frame is in the FIFO and the radio mutex is held, waiting for FIRE.
      bool tx_prepared_{false};


      SemaphoreHandle_t radio_mutex_{nullptr};
      std::atomic<bool> lora_tx_busy_{false};   // sendTask writes, loop() reads
      uint8_t buf_[255]; // Maximum Payload size of SX1276/77/78/79 is 255


      int rxSlotsPerRound{3};
      int txSlotsPerRound{17};
      int roundDurationMs{1500};
      // Quiet window held in RX after each burst so the addressed node can send
      // its deferred reply (ACK/position) without being stepped on by the next
      // burst.  Sized for the node's estimate error + pre-CAD backoff + CAD +
      // ~60-byte airtime (the node can take a few hundred ms after burst-end to
      // actually get the reply on air).
      int responseWindowMs{400};
      int slotDurationMs{roundDurationMs / (rxSlotsPerRound * txSlotsPerRound)};
      int rxIntervalMs{roundDurationMs / rxSlotsPerRound};
      int txIntervalMs{roundDurationMs / txSlotsPerRound};

    public:
      // Logs, once, when the last beacon really went on air. Called from loop().
      void reportBeaconOnAir();
      // Logs, once, how far from their stamps the last stamped frame's copies
      // went on air: a node takes its anchor from the stamp. Called from loop().
      void reportStampedOnAir();
      // Logs, once, the last late transmit. Called from loop().
      void reportLateTransmit();
      const txaccuracy::Stat &txLateStat() const { return tx_acc_late_; }
      const txaccuracy::Stat &txRadioStat() const { return tx_acc_radio_; }
      // Test seam: the DIO0 edge, as the ISR would report it.
      void noteDio0EdgeForTest(int64_t us) { this->noteIsrStamp_(us); }
    };

    // NOLINTNEXTLINE
    extern LORATracker *volatile global_lora_tracker;

  } // namespace esphome::lora_tracker
}
