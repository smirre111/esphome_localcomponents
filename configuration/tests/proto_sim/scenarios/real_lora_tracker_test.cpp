// The REAL lora_tracker.cpp, compiled and exercised.
//
// The point of this file is as much that it LINKS as what it asserts: until it
// existed, lora_tracker.cpp reached no compiler in this suite, and two review
// findings lived in that gap.

#include "esphome/components/lora_client/GroupKeyBook.h"
#include "PendingData.h"
#include <gtest/gtest.h>

#include "esphome/components/lora_tracker/lora_tracker.h"
#include "esphome/components/lora_client/lora_client.h"   // LORAClient, kHubAddress
#include "lora_hal_recorder.h"
#include "MacWire.h"
#include "esphome/components/lora_client/HubFrames.h"
#include "TimedGrid.h"
#include "LoraTiming.h"
#include "esp_timer.h"
#include "blinds.pb-c.h"

#include <cstring>
#include <vector>

using esphome::lora_tracker::LORATracker;
using esphome::lora_tracker::TxPolicy;

namespace {

// What the radio got, read as a v1 frame: the header (as the hub's own
// hubframes::Hdr), the MAC management body if PORT 0 carries one, and for an
// AUTH = SESSION copy (fake sealer, no keys) the raw ciphertext and tag.
struct View {
    hubframes::Hdr      hdr{};
    hubframes::Hdr     *header{&hdr};
    hubframes::DownCase cmd_case{hubframes::DL_NOT_SET};
    HubMacPdu          *mac{nullptr};
    GridBeacon         *gridbeacon{nullptr};
    hubframes::Sealed   sealed{};
    hubframes::Sealed  *encrypted{nullptr};
    std::vector<uint8_t> bytes;
    ~View() { if (mac) hub_mac_pdu__free_unpacked(mac, nullptr); }
};

View *unpackView(const uint8_t *data, size_t len) {
    macwire::WireHdr w;
    size_t off = 0, blen = 0;
    if (!macwire::decode(data, len, &w, &off, &blen)) return nullptr;
    View *v = new View;
    v->bytes.assign(data, data + len);
    v->hdr.destaddress   = w.dst;
    v->hdr.destsubnet    = w.subnet;
    v->hdr.senderaddress = w.src;
    v->hdr.fcnt         = w.fcnt;
    v->hdr.burstindex    = w.burst_idx;
    v->hdr.burstcount    = w.burst_cnt;
    v->hdr.onmark        = w.onMark();
    v->hdr.firestamped   = w.stamped();
    v->hdr.fireround     = w.fire_round;
    v->hdr.fireoffsetus  = w.fire_offset_us;
    if (w.auth() == macwire::Auth::Session) {
        v->sealed.ciphertext.data = v->bytes.data() + off;
        v->sealed.ciphertext.len  = blen;
        v->sealed.tag.data = v->bytes.data() + len - macwire::kTagBytes;
        v->sealed.tag.len  = macwire::kTagBytes;
        v->encrypted = &v->sealed;
    } else if (w.port == macwire::kPortMac0Mgmt) {
        v->mac = hub_mac_pdu__unpack(nullptr, blen, data + off);
        if (v->mac && v->mac->pdu_case == HUB_MAC_PDU__PDU_GRIDBEACON) {
            v->cmd_case   = hubframes::DL_GRIDBEACON;
            v->gridbeacon = v->mac->gridbeacon;
        }
    }
    return v;
}
void freeView(View *v) { delete v; }

std::vector<uint8_t> v1Frame(uint8_t dst, uint8_t subnet, uint32_t fcnt, macwire::Auth a,
                             const std::vector<uint8_t> &body) {
    macwire::WireHdr h;
    h.flags = macwire::withAuth(0, a);
    h.dst = dst; h.src = 1; h.subnet = subnet; h.fcnt = fcnt; h.port = macwire::kPortApp;
    std::vector<uint8_t> f(macwire::headerLen(h) + body.size() + macwire::tagLen(h.flags), 0);
    macwire::encodeHeader(h, f.data(), f.size());
    std::copy(body.begin(), body.end(), f.begin() + macwire::headerLen(h));
    return f;
}

// A real, packable operation frame. The burst loop only re-stamps copies it can
// unpack; a buffer of zeroes fails to unpack, so a test that fed one would take
// the raw-bytes fallback and never touch the indexing code at all.
std::vector<uint8_t> packedOperationFrame() {
    LoraCoverOperation op1 = LORA_COVER_OPERATION__INIT;
    HubAppPdu pdu = HUB_APP_PDU__INIT;
    pdu.pdu_case  = HUB_APP_PDU__PDU_OPERATION;
    pdu.operation = &op1;
    std::vector<uint8_t> body(hub_app_pdu__get_packed_size(&pdu));
    hub_app_pdu__pack(&pdu, body.data());
    return v1Frame(7, 0, 42, macwire::Auth::None, body);
}

} // namespace

TEST(RealTracker, TheGridAnchorIsSetOnceAndNeverMoves) {
    LORATracker t;
    EXPECT_FALSE(t.gridStarted());
    t.startGrid();
    ASSERT_TRUE(t.gridStarted());
    const int64_t a = t.gridAnchorUs();
    t.startGrid();
    EXPECT_EQ(t.gridAnchorUs(), a);
}

TEST(RealTracker, SlotsArePitchApartOnTheRealImplementation) {
    // The shim mirrors this arithmetic; here it is the production copy.
    LORATracker t;
    t.startGrid();
    const int64_t base = t.gridAnchorUs();
    for (uint8_t k = 0; k + 1 < timedgrid::kSlotCount; ++k)
        EXPECT_EQ(t.nextT0ForSlotUs(k + 1, base) - t.nextT0ForSlotUs(k, base),
                  (int64_t) timedgrid::kSlotPitchUs) << "slot " << (int) k;
}

TEST(RealTracker, NextT0IsNeverInThePast) {
    LORATracker t;
    t.startGrid();
    const int64_t a = t.gridAnchorUs();
    for (int64_t off = 0; off < (int64_t) timedgrid::kRoundUs; off += 13000)
        EXPECT_GE(t.nextT0ForSlotUs(11, a + off), a + off) << "off " << off;
}

TEST(RealTracker, MsUntilNextT0IsZeroWithoutAGrid) {
    LORATracker t;
    ASSERT_FALSE(t.gridStarted());
    EXPECT_EQ(t.msUntilNextT0(5), 0u) << "no grid means send now, not wait";
}

TEST(RealTracker, ABurstEmitsTheDefaultCopyCount) {
    // sendPacketBurst is called DIRECTLY: sendTask is an infinite loop and is
    // not run here. This is the first time the production burst loop has been
    // executed by any test.
    lorahal::rec().reset();
    LORATracker t;
    uint8_t frame[24] = {0};
    t.sendPacketBurst(frame, sizeof(frame));

    EXPECT_EQ(lorahal::rec().count("lora_tx"), (size_t) 17)
        << "the default burst is txSlotsPerRound copies (lora_tx is the fire)";
    EXPECT_EQ(lorahal::rec().packets.size(), (size_t) 17);
}

TEST(RealTracker, APerFrameCopyCountIsHonouredByTheRealBurstLoop) {
    // B-1's whole point, on the production code path rather than the shim.
    lorahal::rec().reset();
    LORATracker t;
    uint8_t frame[24] = {0};
    t.sendPacketBurst(frame, sizeof(frame), /*copies=*/1, /*stride_ms=*/0);

    EXPECT_EQ(lorahal::rec().count("lora_tx"), (size_t) 1)
        << "one copy means one frame on the air";
}

TEST(RealTracker, EachCopyIsStampedWithItsOwnBurstIndex) {
    // The indexing contract the node depends on to know when a burst ends:
    // every copy carries the same burstCount and its own 0-based burstIndex.
    lorahal::rec().reset();
    LORATracker t;
    auto frame = packedOperationFrame();
    t.sendPacketBurst(frame.data(), frame.size(), /*copies=*/5, /*stride_ms=*/0);

    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 5);
    for (size_t i = 0; i < lorahal::rec().packets.size(); ++i) {
        const auto& p = lorahal::rec().packets[i];
        View* m =
            unpackView(p.data(), p.size());
        ASSERT_NE(m, nullptr) << "copy " << i << " did not unpack";
        ASSERT_NE(m->header, nullptr);
        EXPECT_EQ(m->header->burstcount, 5u) << "copy " << i;
        EXPECT_EQ(m->header->burstindex, (uint32_t) i);
        EXPECT_EQ(m->header->fcnt, 42u) << "re-stamping must not disturb the msgid";
        freeView(m);
    }
}

TEST(RealTracker, ASingleCopyStillCarriesABurstCountOfOne) {
    // burstCount == 0 is the wire's "not part of a burst" marker. A one-copy
    // burst must not accidentally claim that: the node would skip the deferral
    // it still needs for the frame it is about to answer.
    lorahal::rec().reset();
    LORATracker t;
    auto frame = packedOperationFrame();
    t.sendPacketBurst(frame.data(), frame.size(), /*copies=*/1, /*stride_ms=*/0);

    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 1);
    const auto& p = lorahal::rec().packets.front();
    View* m =
        unpackView(p.data(), p.size());
    ASSERT_NE(m, nullptr);
    ASSERT_NE(m->header, nullptr);
    EXPECT_EQ(m->header->burstcount, 1u);
    EXPECT_EQ(m->header->burstindex, 0u);
    freeView(m);
}

TEST(RealTracker, AnUnparseableFrameIsStillSentVerbatim) {
    // The OOM / non-protobuf fallback. It matters that this path exists: the
    // tracker also carries raw bytes (OTA chunks), and dropping them because
    // they are not an operation message would be silent data loss.
    lorahal::rec().reset();
    LORATracker t;
    uint8_t raw[24];
    for (size_t i = 0; i < sizeof(raw); ++i) raw[i] = (uint8_t) (0xA0 + i);
    t.sendPacketBurst(raw, sizeof(raw), /*copies=*/3, /*stride_ms=*/0);

    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 3);
    for (const auto& p : lorahal::rec().packets)
        EXPECT_EQ(p, std::vector<uint8_t>(raw, raw + sizeof(raw)));
}

// ---------------------------------------------------------------------------
// The 1850 ms serialisation, read off the production defaults
// ---------------------------------------------------------------------------

namespace {
// responseWindowMs is protected. It is also the single number that makes the
// two-round deferral rule non-negotiable (test-plan.md section 4.2, and
// mixed_mode_test.cpp::OneRoundClearsTheAirButTwoIsStillTheRule, which shows
// the AIR is clear after one round — so this is the only thing left holding
// the rule up). Reading it through a derived class beats copying the literal
// into a test, where it would stop tracking the source.
struct TrackerProbe : LORATracker {
    using LORATracker::responseWindowMs;
    using LORATracker::txIntervalMs;
    using LORATracker::txSlotsPerRound;
};
}  // namespace

TEST(RealTracker, SendTaskBlocksAFurther400msAfterABurst) {
    TrackerProbe p;
    EXPECT_EQ(p.responseWindowMs, 400);
    // txIntervalMs is `roundDurationMs / txSlotsPerRound` — 1500/17 — and it
    // lands on 88 only because C++ truncates. The exact quotient, 88.235, is
    // the -2663 ppm ruler that cost three firmware revisions. The truncation is
    // load-bearing; assert it rather than trusting it.
    EXPECT_EQ(p.txIntervalMs, 88);
    EXPECT_EQ(p.txIntervalMs * 1000u, loratiming::kBurstCopyStrideUs)
        << "the hub's stride must equal the node's compiled kCopySpacingUs";
    EXPECT_EQ(p.txSlotsPerRound, 17);

    // 16 strides + one frame's air time + the response window.
    const int64_t burst_us =
        (int64_t) (p.txSlotsPerRound - 1) * p.txIntervalMs * 1000 +
        (int64_t) loratiming::t0ToRxDoneUs(60) + (int64_t) loratiming::kDownlinkPreambleToT0Us;
    const int64_t occupied_us = burst_us + (int64_t) p.responseWindowMs * 1000;

    EXPECT_LT(burst_us, (int64_t) timedgrid::kRoundUs)
        << "the burst itself fits in a round";
    EXPECT_GT(occupied_us, (int64_t) timedgrid::kRoundUs)
        << "but the task does not: this is why deferral is two rounds, not one";
    EXPECT_NEAR((double) occupied_us, 1850000.0, 5000.0);
}

// ---------------------------------------------------------------------------
// Bx — the hub learns when a packet arrived
// ---------------------------------------------------------------------------

namespace {
// checkReception() is public; the poll loop that drives it is not run here, so
// tests call it directly and move the harness clock between calls, which is
// exactly what a poll gap is.
struct RxProbe : LORATracker {
    // One look at the radio (the timeout poll when isr_us is 0) and the main loop's hand-over.
    void poll(int64_t isr_us = 0) { this->look(isr_us); this->checkReception(); }
    // The RX task only. A nonzero isr_us is the RxDone edge the ISR stamped before the look.
    void look(int64_t isr_us = 0) { if (isr_us != 0) this->noteIsrStamp_(isr_us); this->pollRadio_(); }
    void stamp(int64_t isr_us) { this->noteIsrStamp_(isr_us); }
    void drainBeforeIdle() { this->readLocked_(esp_timer_get_time(), 0); }
    void handOver() { this->checkReception(); }                   // the main loop only
};

std::vector<uint8_t> frameOf(size_t n) { return std::vector<uint8_t>(n, 0x5A); }
}  // namespace

// radio_mutex_ is a FreeRTOS mutex: a receive task that waits for it lends the send task its
// priority for as long as the frame is on the air. So while a copy is prepared or on the air the
// receive task does not ask for the radio; there is nothing to receive.
TEST(RealTrackerRx, TheReceiveTaskStaysOffTheRadioWhileACopyIsPreparedOrOnTheAir) {
    lorahal::rec().reset();
    RxProbe t;
    uint8_t frame[24] = {0};
    t.preparePacket(frame, sizeof(frame));
    size_t before = lorahal::rec().calls.size();
    t.look();
    EXPECT_EQ(lorahal::rec().calls.size(), before) << "prepared";
    size_t on_air = 99;
    lorahal::rec().on_tx = [&](size_t) {
        const size_t n = lorahal::rec().calls.size();
        t.look();
        on_air = lorahal::rec().calls.size() - n;
    };
    t.firePacket(0);
    EXPECT_EQ(on_air, 0u) << "on the air";
    before = lorahal::rec().calls.size();
    t.look();
    EXPECT_GT(lorahal::rec().calls.size(), before) << "after the send";
    lorahal::rec().on_tx = nullptr;
    t.preparePacket(frame, sizeof(frame));
    t.abortPreparedPacket();
    before = lorahal::rec().calls.size();
    t.look();
    EXPECT_GT(lorahal::rec().calls.size(), before) << "after an abandoned copy";
}

TEST(RealTrackerRx, NoPacketLeavesTheTimestampUnset) {
    lorahal::rec().reset();
    proto_sim_timer_set_now_us(1'000'000);

    RxProbe t;
    t.poll();
    t.poll();

    EXPECT_EQ(t.last_rx_done_us(), 0) << "an empty poll must not stamp anything";
    EXPECT_EQ(t.last_rx_t0_us(), 0);
}

TEST(RealTrackerRx, T0IsRxDoneMinusThePayloadsSymbols) {
    // The whole point of the timestamp: T0, the SFD end, which is the single
    // reference both ends agree on. Never decomposed by hand.
    lorahal::rec().reset();
    proto_sim_timer_set_now_us(5'000'000);

    RxProbe t;
    t.poll();                                    // establishes the poll baseline
    proto_sim_timer_advance_us(10'000);          // one loop() iteration
    lorahal::rec().queueRx(frameOf(60));
    t.poll();

    const int64_t rxdone = t.last_rx_done_us();
    EXPECT_EQ(t.last_rx_t0_us(),
              loratiming::t0FromRxDoneUs(rxdone, 60));
    EXPECT_LT(t.last_rx_t0_us(), rxdone) << "T0 precedes RxDone by the payload";
}

TEST(RealTrackerRx, TheEstimateIsTheMidpointOfThePollGap) {
    // RxDone happened somewhere in (previous poll, this poll]. Stamping "now"
    // would be biased late by a whole gap; the midpoint is unbiased, and the
    // uncertainty is half the gap. Both are reported, neither assumed.
    lorahal::rec().reset();
    proto_sim_timer_set_now_us(2'000'000);

    RxProbe t;
    t.poll();
    const int64_t prev_poll = 2'000'000;
    proto_sim_timer_advance_us(12'000);
    const int64_t this_poll = prev_poll + 12'000;

    lorahal::rec().queueRx(frameOf(45));
    t.poll();

    EXPECT_EQ(t.last_rx_done_us(), this_poll - 6'000);
    EXPECT_EQ(t.rx_stamp_uncertainty_us(), 6'000u);
    EXPECT_GT(t.last_rx_done_us(), prev_poll) << "not before the previous poll";
    EXPECT_LT(t.last_rx_done_us(), this_poll) << "not after this one";
}

TEST(RealTrackerRx, TheUncertaintyTracksTheMeasuredGapNotTheNominalDelay) {
    // loop() delays 10 ms; the GAP is that plus whatever else the main loop
    // did. Assuming 10 ms would understate the error exactly when the hub is
    // busy, which is when it matters.
    lorahal::rec().reset();
    proto_sim_timer_set_now_us(0);

    RxProbe t;
    t.poll();
    proto_sim_timer_advance_us(47'000);          // a slow iteration
    lorahal::rec().queueRx(frameOf(60));
    t.poll();

    EXPECT_EQ(t.rx_stamp_uncertainty_us(), 23'500u);
    EXPECT_EQ(t.worst_poll_gap_us(), 47'000u);
}

TEST(RealTrackerRx, TheWorstGapIsAHighWaterMark) {
    lorahal::rec().reset();
    proto_sim_timer_set_now_us(0);

    RxProbe t;
    t.poll();
    proto_sim_timer_advance_us(30'000);
    t.poll();
    proto_sim_timer_advance_us(9'000);
    t.poll();

    EXPECT_EQ(t.worst_poll_gap_us(), 30'000u)
        << "a later quiet iteration must not erase the outlier";
}

TEST(RealTrackerRx, ThePollPathCannotMeetC2sGate) {
    // The timeout poll (no interrupt edge) keeps the old bound: C2 wants T0 to +-1 ms and a
    // 10 ms poll gives +-5 ms at best.
    lorahal::rec().reset();
    proto_sim_timer_set_now_us(0);

    RxProbe t;
    t.poll();
    proto_sim_timer_advance_us(10'000);          // the nominal gap
    lorahal::rec().queueRx(frameOf(60));
    t.poll();

    EXPECT_GT(t.rx_stamp_uncertainty_us(), 1'000u);
    EXPECT_EQ(t.rx_stamp_uncertainty_us(), 5'000u);
}

TEST(RealTrackerRx, AnInterruptStampIsTheRxDoneInstantAndMeetsC2sGate) {
    // DIO0 is wired (GPIO26): the RxDone edge is stamped in the ISR, so the frame carries that
    // instant however late the radio is read, and the uncertainty is the interrupt latency.
    lorahal::rec().reset();
    proto_sim_timer_set_now_us(7'000'000);

    RxProbe t;
    t.poll();
    proto_sim_timer_advance_us(80'000);          // a stalled main loop between the edge and the read
    lorahal::rec().queueRx(frameOf(60));
    t.poll(/*isr_us=*/7'030'000);

    EXPECT_EQ(t.last_rx_done_us(), 7'030'000);
    EXPECT_LE(t.rx_stamp_uncertainty_us(), 1'000u);
    EXPECT_EQ(t.last_rx_t0_us(), loratiming::t0FromRxDoneUs(7'030'000, 60));
}

extern uint16_t g_stub_rx_hdr, g_stub_rx_pkt;
extern uint8_t  g_stub_irq_flags;

TEST(RealTrackerRx, AnEdgeThatFiresWhileTheLookWaitsStillStampsTheFrame) {
    // The task decides nothing before the read: an edge stamped between the 20 ms timeout and the
    // FIFO read (e.g. while the look waited for the radio mutex) belongs to the frame it finds.
    lorahal::rec().reset();
    proto_sim_timer_set_now_us(3'000'000);
    RxProbe t;
    t.look();
    proto_sim_timer_advance_us(20'000);
    t.stamp(3'015'000);                          // edge after the timeout wake, before the read
    lorahal::rec().queueRx(frameOf(40));
    t.look();                                    // a timeout-style look: no stamp handed in
    t.handOver();
    EXPECT_EQ(t.last_rx_done_us(), 3'015'000);
    EXPECT_LE(t.rx_stamp_uncertainty_us(), 1'000u);
}

TEST(RealTrackerRx, AStampIsUsedOnceAndAStaleOneIsIgnored) {
    lorahal::rec().reset();
    proto_sim_timer_set_now_us(4'000'000);
    RxProbe t;
    t.look();
    proto_sim_timer_advance_us(5'000);
    lorahal::rec().queueRx(frameOf(30));
    t.look(4'004'000);
    t.handOver();
    EXPECT_EQ(t.last_rx_done_us(), 4'004'000);

    // The next frame is found by a poll with no new edge: it must not inherit the old stamp.
    proto_sim_timer_advance_us(30'000);
    lorahal::rec().queueRx(frameOf(30));
    t.look();
    t.handOver();
    EXPECT_NE(t.last_rx_done_us(), 4'004'000) << "a stamp belongs to one frame";
    EXPECT_GT(t.rx_stamp_uncertainty_us(), 1'000u) << "no edge: the poll estimate";

    // An edge older than 100 ms cannot be this frame's (a frame read by an earlier poll).
    t.stamp(4'040'000);
    proto_sim_timer_advance_us(300'000);
    lorahal::rec().queueRx(frameOf(30));
    t.look();
    t.handOver();
    EXPECT_GT(t.rx_stamp_uncertainty_us(), 1'000u) << "a 260 ms old stamp is ignored";
}

TEST(RealTrackerRx, AHeaderStillOnTheAirIsNotCountedAsOrphaned) {
    // A header is counted when it arrives, its packet only ~30 ms later. One look later, with the
    // packet counted, nothing is orphaned; a header that is still unmatched a look later is.
    lorahal::rec().reset();
    proto_sim_timer_set_now_us(5'000'000);
    g_stub_rx_hdr = 100; g_stub_rx_pkt = 100;
    RxProbe t;
    t.look();
    g_stub_rx_hdr = 101;                         // a header, packet not done yet
    proto_sim_timer_advance_us(20'000);
    t.look();
    EXPECT_EQ(t.orphaned_headers(), 0u) << "seen at one look only: possibly still on the air";
    g_stub_rx_pkt = 101;                         // it completed
    proto_sim_timer_advance_us(20'000);
    t.look();
    EXPECT_EQ(t.orphaned_headers(), 0u);
    g_stub_rx_hdr = 102;                         // a header that never completes
    proto_sim_timer_advance_us(20'000);
    t.look();
    EXPECT_EQ(t.orphaned_headers(), 0u);
    proto_sim_timer_advance_us(20'000);
    t.look();
    EXPECT_EQ(t.orphaned_headers(), 1u) << "unmatched for a whole look: orphaned";
    g_stub_rx_hdr = 0; g_stub_rx_pkt = 0;
}

TEST(RealTrackerRx, AFrameThatFinishedBeforeACopyIsPreparedIsReadBeforeTheRadioIsIdled) {
    // Both FIFO bases are 0: preparing a copy overwrites a received frame still in the FIFO.
    lorahal::rec().reset();
    proto_sim_timer_set_now_us(6'000'000);
    RxProbe t;
    lorahal::rec().queueRx(frameOf(50));
    g_stub_irq_flags = 0x40;                     // RX_DONE
    uint8_t copy[20] = {};
    EXPECT_TRUE(t.preparePacket(copy, sizeof copy));
    g_stub_irq_flags = 0;
    t.abortPreparedPacket();
    t.handOver();
    EXPECT_EQ(t.last_rx_t0_us() != 0, true) << "the frame was queued and handed over";
    const auto &c = lorahal::rec().calls;
    const auto rx = std::find(c.begin(), c.end(), "lora_receive_packet");
    const auto idle = std::find(c.begin(), c.end(), "lora_idle");
    ASSERT_NE(rx, c.end());
    ASSERT_NE(idle, c.end());
    EXPECT_LT(rx - c.begin(), idle - c.begin()) << "read first, then idle for the copy";
}

TEST(RealTrackerRx, FramesWaitInTheRingForTheMainLoopAndAreDroppedOnlyWhenItIsFull) {
    // The RX task reads the radio the moment the edge fires; the main loop hands frames to the
    // clients when it gets round to it. Seven frames read before one hand-over: six fit.
    lorahal::rec().reset();
    proto_sim_timer_set_now_us(1'000'000);

    RxProbe t;
    t.look();
    for (int i = 0; i < 7; i++) {
        lorahal::rec().queueRx(frameOf(30 + i));
        proto_sim_timer_set_now_us(1'000'000 + 1'000 * (i + 1) + 500);   // read just after the edge
        t.look(1'000'000 + 1'000 * (i + 1));
    }
    EXPECT_EQ(t.rx_ring_drops(), 1u) << "the seventh frame found the ring full";
    t.handOver();
    EXPECT_EQ(t.last_rx_done_us(), 1'006'000) << "the last frame that fitted is the one handed over last";
    EXPECT_EQ(t.rx_ring_drops(), 1u);
}

// ---------------------------------------------------------------------------
// B1a — the reordering, time-scheduled transmit queue
// ---------------------------------------------------------------------------

namespace {
// sendTask() is an infinite loop with blocking waits, so the scheduling step
// was split out of it. This is the whole reason serviceTxQueue() exists as a
// method: the interesting behaviour — which frame goes next, and when — is
// testable, and the task around it is a thin loop.
struct TxProbe : LORATracker {
    using LORATracker::serviceTxQueue;
    using LORATracker::nextTxEligibleUs;
    void init() { this->init_memory_pool(); }
};

// A frame the burst loop will send as raw bytes, with a recognisable first byte
// so the order of transmission can be read off the recorder.
std::vector<uint8_t> tagged(uint8_t tag) {
    std::vector<uint8_t> v(24, tag);
    return v;
}

uint8_t firstByteOfPacket(size_t i) {
    return lorahal::rec().packets.at(i).front();
}
}  // namespace

TEST(RealTrackerTx, AnEligibleFrameIsSentAndAnIdleQueueReportsNothingToDo) {
    lorahal::rec().reset();
    TxProbe t;
    t.init();

    EXPECT_FALSE(t.serviceTxQueue(0)) << "nothing queued, nothing sent";
    EXPECT_EQ(t.nextTxEligibleUs(0), INT64_MAX) << "and nothing to wait for";

    auto f = tagged(0xA1);
    t.send(f.data(), f.size(), TxPolicy{/*copies=*/1});
    EXPECT_TRUE(t.serviceTxQueue(0));
    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 1);
    EXPECT_EQ(firstByteOfPacket(0), 0xA1);
}

TEST(RealTrackerTx, ADeferredFrameIsHeldAndTheWaitIsBounded) {
    // The property a FIFO cannot provide. Before this, sendTask blocked on
    // xQueueReceive(portMAX_DELAY), so a deferred frame waited not until it was
    // eligible but until some UNRELATED traffic happened to wake the task.
    lorahal::rec().reset();
    TxProbe t;
    t.init();

    auto f = tagged(0xB2);
    TxPolicy later;
    later.copies      = 1;
    later.earliest_us = 3'000'000;          // two rounds out
    t.send(f.data(), f.size(), later);

    EXPECT_FALSE(t.serviceTxQueue(0)) << "not yet";
    EXPECT_EQ(lorahal::rec().packets.size(), (size_t) 0);
    EXPECT_EQ(t.nextTxEligibleUs(0), 3'000'000)
        << "and the task knows exactly how long to sleep";

    // Released kPrepareLeadUs EARLY, and not one microsecond earlier than that.
    // The lead is what firePacket then busy-waits out: a frame handed over only
    // once its instant had passed could never be fired ON it, because the whole
    // prepare — idle, preamble, FIFO clock-in — would still be ahead of it.
    const int64_t lead = LORATracker::kPrepareLeadUs;
    EXPECT_FALSE(t.serviceTxQueue(3'000'000 - lead - 1));
    EXPECT_TRUE(t.serviceTxQueue(3'000'000 - lead))
        << "eligible one prepare-lead before the instant, not after it";
    EXPECT_EQ(lorahal::rec().packets.size(), (size_t) 1);
}

TEST(RealTrackerTx, AMiscomputedInstantCannotSpinTheRadioMutexForever) {
    // kMaxFireBusyWaitUs is documented as "the ceiling for a MISCOMPUTED
    // instant", but the cap was applied to `remaining` and then `remaining` was
    // recomputed from not_before_us inside the loop — so the ceiling was
    // restored to its original value on every iteration and the loop spun all
    // the way to not_before_us. preparePacket() takes the radio mutex and only
    // firePacket() gives it, so an uncapped spin holds the mutex that the main
    // ESPHome loop needs in checkReception(): the watchdog fires before
    // anything logs a problem.
    //
    // Today popDue only releases a frame within kPrepareLeadUs of its instant,
    // so this is reached only by a caller that computes its own instant — which
    // is precisely what B5's prepare/fire split was built to allow.
    lorahal::rec().reset();
    proto_sim_timer_reset();
    TxProbe t;
    t.init();

    constexpr int64_t kStart = 1'000'000;
    proto_sim_timer_set_now_us(kStart);

    // An instant a full minute out: a caller that computed against the wrong
    // clock, which is the failure the ceiling exists for.
    constexpr int64_t kAbsurd = kStart + 60'000'000;

    auto f = tagged(0xC0);
    ASSERT_TRUE(t.preparePacket(f.data(), f.size()));
    ASSERT_TRUE(t.firePacket(kAbsurd));

    ASSERT_EQ(lorahal::rec().tx_us.size(), (size_t) 1);
    const int64_t waited = lorahal::rec().tx_us[0] - kStart;
    EXPECT_LE(waited, LORATracker::kMaxFireBusyWaitUs)
        << "the busy wait must be bounded by the ceiling, not by the instant "
           "the caller got wrong";
    EXPECT_LT(lorahal::rec().tx_us[0], kAbsurd)
        << "and it must not have spun all the way to the bad instant";
}

TEST(RealTrackerTx, APlacedFrameFiresAtItsInstantNotWhenItIsPopped) {
    // B5's gate, end to end. preparePacket/firePacket were built, tested and
    // then called from exactly one site with not_before_us hardcoded to 0, so
    // the split existed and placed nothing: every frame still fired whenever
    // the queue got round to it, carrying the full prepare cost — idle,
    // preamble, FIFO clock-in — in front of the one register write that is the
    // actual fire instant.
    lorahal::rec().reset();
    proto_sim_timer_reset();
    TxProbe t;
    t.init();

    constexpr int64_t kTarget = 3'000'000;
    const int64_t     lead    = LORATracker::kPrepareLeadUs;

    auto f = tagged(0xB5);
    TxPolicy placed;
    placed.copies      = 1;      // a placed frame is one copy; a burst is the
    placed.stride_ms   = 0;      // opposite construction
    placed.earliest_us = kTarget;
    t.send(f.data(), f.size(), placed);

    // The task wakes one prepare-lead early and services the queue there. The
    // harness clock has to agree with the instant handed in, because firePacket
    // busy-waits against esp_timer_get_time() and delayMicroseconds advances it.
    proto_sim_timer_set_now_us(kTarget - lead);
    ASSERT_TRUE(t.serviceTxQueue(kTarget - lead));

    ASSERT_EQ(lorahal::rec().tx_us.size(), (size_t) 1);
    EXPECT_EQ(lorahal::rec().tx_us[0], kTarget - (int64_t) esphome::lora_tracker::kRadioStartUs)
        << "the frame must leave at the instant it was placed for, not at the "
           "instant the scheduler happened to release it";
}

TEST(RealTrackerTx, APlacedBurstPlacesEveryCopyOnItsOwnStride) {
    // Measured 2026-09-14 on node 2: a GridSync burst placed 571 ms out made the
    // node's grid 29 ms early. Copy 0 was placed, but copies 1.. were paced from
    // a tick taken BEFORE copy 0's wait, so they went out back to back until the
    // schedule caught up — and the node, which backs a copy out to copy 0 as
    // arrival - burstIndex * stride, put copy 0 early by whatever the shortfall
    // was. Every ModeTest mark then read -29 ms, outside the guard, and the node
    // never promoted.
    //
    // A 40 ms stride keeps each wait inside firePacket's busy-wait ceiling, which
    // is the part of the wait this harness clock can model (delayMicroseconds
    // advances it; a task delay does not). In firmware the 88 ms stride yields
    // for the bulk and busy-waits the last prepare lead.
    lorahal::rec().reset();
    proto_sim_timer_reset();
    TxProbe t;
    t.init();

    constexpr int64_t kStart  = 5'000'000;
    constexpr int64_t kFirst  = kStart + 2'000;
    constexpr uint32_t kStride = 40;   // ms
    proto_sim_timer_set_now_us(kStart);

    auto f = tagged(0xB7);
    t.sendPacketBurst(f.data(), f.size(), /*copies=*/4, kStride, /*not_before_us=*/kFirst);

    ASSERT_EQ(lorahal::rec().tx_us.size(), (size_t) 4);
    for (size_t k = 0; k < 4; ++k)
        EXPECT_EQ(lorahal::rec().tx_us[k], kFirst + (int64_t) k * (int64_t) kStride * 1000 - (int64_t) esphome::lora_tracker::kRadioStartUs)
            << "copy " << k << " must leave at copy 0 + " << k << " strides — the "
               "arithmetic every node uses to recover copy 0";
}

TEST(RealTrackerTx, APlacedFrameThatMissedItsMarkIsCountedAndNotOnMark) {
    // The queue fires a placed frame whose instant has passed as soon as it can.
    // That keeps a command, but the frame is no longer ON the mark: stamping it
    // onMark would feed the node a phase sample hundreds of ms out, and a late
    // GridSync moves the node's whole grid (measured 2026-09-14, -322 ms).
    lorahal::rec().reset();
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(5'500'000);
    LORATracker t;
    auto frame = packedOperationFrame();
    t.sendPacketBurst(frame.data(), frame.size(), /*copies=*/1, /*stride_ms=*/0,
                      /*not_before_us=*/5'000'000, /*on_mark=*/true);

    EXPECT_EQ(t.latePlacedFrames(), 1u) << "500 ms past its mark is visible";
    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 1) << "and still sent";
    const auto &p = lorahal::rec().packets[0];
    View *m =
        unpackView(p.data(), p.size());
    ASSERT_NE(m, nullptr);
    EXPECT_FALSE((bool) m->header->onmark) << "a late frame does not claim the mark";
    freeView(m);
}

namespace {
// The instant a copy declares, as the hub grid describes it.
int64_t declaredT0(const LORATracker &t, const hubframes::Hdr &h) {
    return t.gridAnchorUs() + (int64_t) h.fireround * (int64_t) timedgrid::kRoundUs
         + (int64_t) h.fireoffsetus;
}
}  // namespace

TEST(RealTrackerTx, EveryCopyDeclaresTheInstantItActuallyLeft) {
    // The declared fire instant makes every heard copy a phase sample — placed or
    // not — so it has to be the instant the copy REALLY left, to the microsecond.
    lorahal::rec().reset();
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(3'000'000);
    LORATracker t;
    t.startGrid();
    proto_sim_timer_set_now_us(5'123'457);   // an arbitrary, unplaced moment

    auto frame = packedOperationFrame();
    t.sendPacketBurst(frame.data(), frame.size(), /*copies=*/3, /*stride_ms=*/40);

    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 3);
    for (size_t k = 0; k < 3; ++k) {
        const auto &p = lorahal::rec().packets[k];
        View *m = unpackView(p.data(), p.size());
        ASSERT_NE(m, nullptr);
        ASSERT_TRUE((bool) m->header->firestamped) << "copy " << k;
        EXPECT_EQ(declaredT0(t, *m->header),
                  lorahal::rec().tx_us[k] + (int64_t) esphome::lora_tracker::kRadioStartUs + (int64_t) loratiming::kDownlinkPreambleToT0Us)
            << "copy " << k << " must declare the T0 it actually went out with";
        EXPECT_LT(m->header->fireoffsetus, (uint32_t) timedgrid::kRoundUs);
        freeView(m);
    }
    EXPECT_EQ(t.stampMisses(), 0u);
}

TEST(RealTrackerTx, APlacedFrameThatMissedItsMarkDeclaresWhenItReallyLeft) {
    // Measured 2026-09-14: GridSyncs that left ~320 ms and ~10 ms after their mark
    // moved the node's grid by that much. Late is now harmless — if it says so.
    lorahal::rec().reset();
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(1'000'000);
    LORATracker t;
    t.startGrid();
    constexpr int64_t kMark = 5'000'000;
    proto_sim_timer_set_now_us(kMark + 320'000);

    auto frame = packedOperationFrame();
    t.sendPacketBurst(frame.data(), frame.size(), /*copies=*/1, /*stride_ms=*/0,
                      /*not_before_us=*/kMark, /*on_mark=*/true);

    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 1);
    const auto &p = lorahal::rec().packets[0];
    View *m = unpackView(p.data(), p.size());
    ASSERT_NE(m, nullptr);
    ASSERT_TRUE((bool) m->header->firestamped);
    const int64_t declared = declaredT0(t, *m->header);
    EXPECT_EQ(declared, lorahal::rec().tx_us[0] + (int64_t) esphome::lora_tracker::kRadioStartUs + (int64_t) loratiming::kDownlinkPreambleToT0Us);
    EXPECT_GT(declared, kMark + 320'000) << "the instant it left, not the mark it was placed on";
    freeView(m);
}

TEST(RealTrackerTx, WithoutAGridNothingIsStamped) {
    // No anchor means no grid to describe an instant on. Unstamped is the
    // "no statement" the node already handles; a made-up round would be a lie.
    lorahal::rec().reset();
    proto_sim_timer_reset();
    LORATracker t;
    ASSERT_FALSE(t.gridStarted());
    auto frame = packedOperationFrame();
    t.sendPacketBurst(frame.data(), frame.size(), /*copies=*/1, /*stride_ms=*/0);

    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 1);
    const auto &p = lorahal::rec().packets[0];
    View *m = unpackView(p.data(), p.size());
    ASSERT_NE(m, nullptr);
    EXPECT_FALSE((bool) m->header->firestamped);
    freeView(m);
}

TEST(RealTrackerTx, OnlyAFramePlacedOnAMarkSaysSoOnEveryCopy) {
    // FLAGS.ON_MARK is the node's only licence to commit a frame's arrival
    // as a phase sample (measured 2026-09-14: one unplaced frame, 463 ms off the
    // mark, kept node 2 out of Mode B for a whole run). It must survive the
    // per-copy re-stamp, and it must never be claimed for an unplaced frame.
    struct Case { int64_t not_before; bool on_mark; bool expect; const char *what; };
    const Case cases[] = {
        {5'002'000, true,  true,  "placed on a mark"},
        {0,         true,  false, "asked for, but unplaced"},
        {5'002'000, false, false, "placed, but not on a mark (Class A)"},
    };
    for (const Case &c : cases) {
        lorahal::rec().reset();
        proto_sim_timer_reset();
        proto_sim_timer_set_now_us(5'000'000);
        LORATracker t;
        auto frame = packedOperationFrame();
        t.sendPacketBurst(frame.data(), frame.size(), /*copies=*/2, /*stride_ms=*/40,
                          c.not_before, c.on_mark);

        ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 2) << c.what;
        for (size_t i = 0; i < 2; ++i) {
            const auto &p = lorahal::rec().packets[i];
            View *m =
                unpackView(p.data(), p.size());
            ASSERT_NE(m, nullptr);
            ASSERT_NE(m->header, nullptr);
            EXPECT_EQ((bool) m->header->onmark, c.expect) << c.what << ", copy " << i;
            freeView(m);
        }
    }
}

TEST(RealTrackerTx, AnEligibleFrameOvertakesADeferredOneAheadOfIt) {
    // "Not before round n+2, and behind nothing else" — the sentence section
    // 4.5 says the old API could not express.
    lorahal::rec().reset();
    TxProbe t;
    t.init();

    auto held = tagged(0xC1);
    TxPolicy defer; defer.copies = 1; defer.earliest_us = 3'000'000;
    t.send(held.data(), held.size(), defer);

    auto now = tagged(0xC2);
    t.send(now.data(), now.size(), TxPolicy{/*copies=*/1});

    ASSERT_TRUE(t.serviceTxQueue(0));
    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 1);
    EXPECT_EQ(firstByteOfPacket(0), 0xC2) << "the second frame went first";

    ASSERT_TRUE(t.serviceTxQueue(3'000'000));
    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 2);
    EXPECT_EQ(firstByteOfPacket(1), 0xC1);
}

TEST(RealTrackerTx, EqualPriorityKeepsInsertionOrder) {
    // The tiebreak is insertion order, never earliest_us: two frames both
    // eligible now must not be reordered by a field that no longer constrains
    // either of them.
    lorahal::rec().reset();
    TxProbe t;
    t.init();

    auto a = tagged(0xD1);
    TxPolicy early; early.copies = 1; early.earliest_us = 0;
    t.send(a.data(), a.size(), early);

    auto b = tagged(0xD2);
    TxPolicy earlier; earlier.copies = 1; earlier.earliest_us = -1000;
    t.send(b.data(), b.size(), earlier);

    ASSERT_TRUE(t.serviceTxQueue(10'000));
    ASSERT_TRUE(t.serviceTxQueue(10'000));
    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 2);
    EXPECT_EQ(firstByteOfPacket(0), 0xD1);
    EXPECT_EQ(firstByteOfPacket(1), 0xD2);
}

TEST(RealTrackerTx, AnImmediateFrameJumpsAnEligibleNormalOne) {
    lorahal::rec().reset();
    TxProbe t;
    t.init();

    auto normal = tagged(0xE1);
    t.send(normal.data(), normal.size(), TxPolicy{/*copies=*/1});

    auto urgent = tagged(0xE2);
    TxPolicy now; now.copies = 1; now.priority = 0;   // Immediate
    t.send(urgent.data(), urgent.size(), now);

    ASSERT_TRUE(t.serviceTxQueue(0));
    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 1);
    EXPECT_EQ(firstByteOfPacket(0), 0xE2);
}

TEST(RealTrackerTx, PriorityDoesNotOverrideTheDeferral) {
    // An Immediate frame that is not yet eligible must still wait. Otherwise
    // "immediate" would silently mean "ignore the channel reservation", which
    // is exactly the collision the deferral exists to avoid.
    lorahal::rec().reset();
    TxProbe t;
    t.init();

    auto urgent = tagged(0xF1);
    TxPolicy p; p.copies = 1; p.priority = 0; p.earliest_us = 3'000'000;
    t.send(urgent.data(), urgent.size(), p);

    EXPECT_FALSE(t.serviceTxQueue(0));
    EXPECT_EQ(lorahal::rec().packets.size(), (size_t) 0);
    EXPECT_TRUE(t.serviceTxQueue(3'000'000));
}

// Review HB17 (2026-10-25): send() TRUNCATED a frame longer than the buffer to
// a 255-byte prefix and queued that -- a corrupt frame with a broken tag on the
// air. A LoRa frame is at most 255 bytes; anything longer is refused.
TEST(RealTrackerTx, AnOversizedFrameIsRefusedNeverTruncated) {
    lorahal::rec().reset();
    TxProbe t;
    t.init();
    std::vector<uint8_t> big(300, 0x5A);
    EXPECT_FALSE(t.send(big.data(), big.size(), TxPolicy{/*copies=*/1}));
    EXPECT_FALSE(t.serviceTxQueue(0)) << "nothing was queued";
    EXPECT_EQ(lorahal::rec().packets.size(), (size_t) 0);
    std::vector<uint8_t> max(255, 0x5B);
    EXPECT_TRUE(t.send(max.data(), max.size(), TxPolicy{/*copies=*/1})) << "255 B is a LoRa frame";
}

TEST(RealTrackerTx, TheDefaultPolicyIsSendNowAtNormalPriority) {
    // Every existing caller passes TxPolicy{} or nothing. If the defaults
    // changed behaviour, B1a would be a silent regression across the hub.
    TxPolicy p;
    EXPECT_EQ(p.earliest_us, 0);
    EXPECT_EQ(p.priority, 1);

    lorahal::rec().reset();
    TxProbe t;
    t.init();
    auto f = tagged(0x11);
    t.send(f.data(), f.size(), TxPolicy{/*copies=*/1});
    EXPECT_TRUE(t.serviceTxQueue(0)) << "eligible immediately";
}

// ---------------------------------------------------------------------------
// B5 — PREPARE and FIRE as separate acts
// ---------------------------------------------------------------------------

namespace {
struct FireProbe : LORATracker {
    using LORATracker::preparePacket;
    using LORATracker::firePacket;
    using LORATracker::abortPreparedPacket;
};

// Index of the first occurrence of a call, or SIZE_MAX.
size_t indexOf(const char* fn) {
    const auto& c = lorahal::rec().calls;
    for (size_t i = 0; i < c.size(); ++i) if (c[i] == fn) return i;
    return SIZE_MAX;
}
}  // namespace

TEST(RealTrackerFire, PrepareLoadsTheFifoAndDoesNotTransmit) {
    // The whole point: after PREPARE the frame is in the radio and nothing has
    // gone out. Everything whose duration varies with payload length — the
    // FIFO clocking above all — is behind us.
    lorahal::rec().reset();
    FireProbe t;
    uint8_t frame[60];
    for (size_t i = 0; i < sizeof(frame); ++i) frame[i] = (uint8_t) i;

    t.preparePacket(frame, sizeof(frame));

    EXPECT_EQ(lorahal::rec().count("lora_tx"), (size_t) 0)
        << "PREPARE must not fire";
    EXPECT_EQ(lorahal::rec().count("lora_beginPacket"), (size_t) 1);
    EXPECT_EQ(lorahal::rec().staging.size(), (size_t) 60)
        << "the payload is in the FIFO, waiting";

    t.firePacket(0);
    EXPECT_EQ(lorahal::rec().count("lora_tx"), (size_t) 1);
    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 1);
    EXPECT_EQ(lorahal::rec().packets[0].size(), (size_t) 60);
}

TEST(RealTrackerFire, NothingLengthDependentSitsBetweenPrepareAndTheFire) {
    // Stated as an ordering assertion because that is what the gate is about.
    // If a payload write, a config write or a mode change ever reappears after
    // PREPARE, the fire instant inherits its variance again.
    lorahal::rec().reset();
    FireProbe t;
    uint8_t frame[152];
    memset(frame, 0x77, sizeof(frame));

    t.preparePacket(frame, sizeof(frame));
    const size_t calls_after_prepare = lorahal::rec().calls.size();
    t.firePacket(0);

    // Between PREPARE returning and lora_tx there must be nothing at all.
    const size_t tx_at = indexOf("lora_tx");
    ASSERT_NE(tx_at, SIZE_MAX);
    EXPECT_EQ(tx_at, calls_after_prepare)
        << "the fire is the very next thing the radio is asked to do";
}

TEST(RealTrackerFire, FireWithoutPrepareIsRefusedRatherThanSendingStaleBytes) {
    lorahal::rec().reset();
    FireProbe t;
    EXPECT_FALSE(t.firePacket(0));
    EXPECT_EQ(lorahal::rec().count("lora_tx"), (size_t) 0)
        << "whatever is in the FIFO is not ours";
}

TEST(RealTrackerFire, ASecondPrepareDiscardsTheFirstInsteadOfSplicingIt) {
    // Two PREPAREs with no FIRE between them would otherwise clock the second
    // payload in behind the first and send them as one frame.
    lorahal::rec().reset();
    FireProbe t;
    uint8_t a[20]; memset(a, 0xA0, sizeof(a));
    uint8_t b[30]; memset(b, 0xB0, sizeof(b));

    t.preparePacket(a, sizeof(a));
    t.preparePacket(b, sizeof(b));
    t.firePacket(0);

    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 1);
    EXPECT_EQ(lorahal::rec().packets[0].size(), (size_t) 30)
        << "only the second frame goes out, whole";
    EXPECT_EQ(lorahal::rec().packets[0].front(), 0xB0);
}

TEST(RealTrackerFire, AbortLeavesTheRadioListeningNotHalfArmed) {
    lorahal::rec().reset();
    FireProbe t;
    uint8_t frame[24]; memset(frame, 0x33, sizeof(frame));

    t.preparePacket(frame, sizeof(frame));
    t.abortPreparedPacket();

    EXPECT_EQ(lorahal::rec().count("lora_tx"), (size_t) 0);
    EXPECT_GE(lorahal::rec().count("lora_receive"), (size_t) 1)
        << "a radio left armed for a transmit that never comes is deaf";
    EXPECT_FALSE(t.firePacket(0)) << "and there is nothing left to fire";
}

TEST(RealTrackerFire, SendPacketBytesStillDoesBothAndIsUnchanged) {
    // Every existing caller goes through sendPacketBytes. The split must not
    // alter what it does.
    lorahal::rec().reset();
    FireProbe t;
    uint8_t frame[45]; memset(frame, 0x5C, sizeof(frame));

    t.sendPacketBytes(frame, sizeof(frame));

    EXPECT_EQ(lorahal::rec().count("lora_beginPacket"), (size_t) 1);
    EXPECT_EQ(lorahal::rec().count("lora_tx"), (size_t) 1);
    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 1);
    EXPECT_EQ(lorahal::rec().packets[0].size(), (size_t) 45);
}

// ---------------------------------------------------------------------------
// Section 4.5's slot-aware deferral, on the production arithmetic
// ---------------------------------------------------------------------------

namespace {
struct DeferProbe : TxProbe {
    using LORATracker::busyUntilUs;
    using LORATracker::placedBusyUntilUs;
    using LORATracker::nextClearT0ForSlotUs;
    using LORATracker::holdAfterBurst_;
};
}  // namespace

TEST(RealTrackerDefer, WithNoBurstInFlightAClearMarkIsJustTheNextMark) {
    DeferProbe t;
    t.startGrid();
    const int64_t a = t.gridAnchorUs();
    EXPECT_EQ(t.busyUntilUs(), 0);
    for (uint8_t slot : {0, 5, 17, 31})
        EXPECT_EQ(t.nextClearT0ForSlotUs(slot, a),
                  t.nextT0ForSlotUs(slot, a)) << "slot " << (int) slot;
}

TEST(RealTrackerDefer, ABurstPushesAMarkOutByAWholeRound) {
    // The measured result behind this: a 17-copy burst denies 31 of the 32
    // slots in its round, so there is no hole to slide into — the only correct
    // answer is the same slot, a round later.
    lorahal::rec().reset();
    DeferProbe t;
    t.init();
    t.startGrid();
    const int64_t a = t.gridAnchorUs();

    // Send a default (full) burst, which sets the busy window.
    auto frame = packedOperationFrame();
    proto_sim_timer_set_now_us(a);
    t.send(frame.data(), frame.size(), TxPolicy{});
    ASSERT_TRUE(t.serviceTxQueue(a));

    const int64_t busy = t.busyUntilUs();
    EXPECT_GT(busy, a + (int64_t) timedgrid::kRoundUs)
        << "burst plus the response window outlasts a round — which is why the "
           "deferral is two rounds and not one";

    // Every slot's next clear mark must be at or after the channel is free.
    for (uint8_t slot = 0; slot < timedgrid::kSlotCount; ++slot) {
        const int64_t clear = t.nextClearT0ForSlotUs(slot, a);
        EXPECT_GE(clear, busy) << "slot " << (int) slot;
        // ...and it must still be one of THIS slot's marks, not a neighbour's.
        EXPECT_EQ((clear - t.nextT0ForSlotUs(slot, a)) % (int64_t) timedgrid::kRoundUs, 0)
            << "slot " << (int) slot << " was moved off its own grid";
    }
}

TEST(RealTrackerDefer, TheBusyWindowIsDeclaredBeforeTheBurstNotAfterIt) {
    // A caller deciding where to place a timed downlink must see the burst that
    // is ABOUT to run. If the window were set afterwards, a frame queued during
    // the burst would be placed against a channel the hub already knows is
    // occupied — and land in it.
    lorahal::rec().reset();
    DeferProbe t;
    t.init();
    t.startGrid();

    proto_sim_timer_set_now_us(0);
    auto frame = packedOperationFrame();
    t.send(frame.data(), frame.size(), TxPolicy{});

    EXPECT_EQ(t.busyUntilUs(), 0) << "nothing sent yet";
    ASSERT_TRUE(t.serviceTxQueue(0));
    EXPECT_GT(t.busyUntilUs(), 0) << "and now the channel is spoken for";
}

TEST(RealTrackerDefer, ASingleCopyDownlinkBarelyMovesTheWindow) {
    // B4's remaining half, seen from the other side: one copy occupies the
    // channel for one frame plus the response window, not for a round and a
    // half. That is what makes serving a Mode A node cheap enough to interleave.
    lorahal::rec().reset();
    DeferProbe t;
    t.init();
    t.startGrid();

    proto_sim_timer_set_now_us(0);
    auto frame = packedOperationFrame();
    TxPolicy one; one.copies = 1;
    t.send(frame.data(), frame.size(), one);
    ASSERT_TRUE(t.serviceTxQueue(0));

    EXPECT_LT(t.busyUntilUs(), (int64_t) timedgrid::kRoundUs)
        << "a single copy must not deny the whole round";
    EXPECT_GT(t.busyUntilUs(), 0);
}

TEST(RealTrackerDefer, APlacedFrameReservesTheChannelBeforeItIsSent) {
    // Measured 2026-09-14 on node 2 after a login: TimeSync placed 1386 ms out,
    // GridSync placed 2406 ms out — inside the TimeSync's 17-copy burst, because
    // the busy window is set only when a frame is DEQUEUED. The GridSync went out
    // ~320 ms after the mark it declared, the node anchored to that, and every
    // ModeTest mark read -322 ms: no promotion, windows 0/0.
    lorahal::rec().reset();
    proto_sim_timer_reset();
    DeferProbe t;
    t.init();
    t.startGrid();
    const int64_t a = t.gridAnchorUs();
    proto_sim_timer_set_now_us(a);

    constexpr uint8_t kSlot = 1;
    const int64_t first_t0 = t.nextT0ForSlotUs(kSlot, a + 1'000'000);
    auto frame = packedOperationFrame();
    TxPolicy burst;                                   // the default 17 copies
    burst.earliest_us = loratiming::fireInstantUs(first_t0, 0);
    ASSERT_TRUE(t.send(frame.data(), frame.size(), burst));

    EXPECT_EQ(t.busyUntilUs(), 0) << "precondition: nothing has been dequeued";
    const int64_t burst_end = burst.earliest_us
        + (int64_t) (t.defaultBurstCopies() - 1) * 88'000;
    EXPECT_GT(t.placedBusyUntilUs(), burst_end) << "the queued burst reserves its span";

    const int64_t next = t.nextClearT0ForSlotUs(kSlot, a);
    EXPECT_GT(next, burst_end)
        << "a second frame for the same node must not be placed inside the first";
    EXPECT_EQ((next - first_t0) % (int64_t) timedgrid::kRoundUs, 0)
        << "and it is still one of this slot's marks";
}

// Measured 2026-12-30 (traffic run): 22 marks left 3.5 to 4.2 ms late. The mark
// chosen was nearer than the preamble plus the time to prepare and stamp a copy.
TEST(RealTrackerDefer, AMarkTooCloseToPrepareIsLeftForTheNextRound) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    DeferProbe t;
    t.init();
    t.startGrid();
    constexpr uint8_t kSlot = 1;
    const int64_t mark = t.nextT0ForSlotUs(kSlot, t.gridAnchorUs() + 1'000'000);
    const int64_t lead = txqueue::kPrepareLeadUs + (int64_t) loratiming::kDownlinkPreambleToT0Us;

    EXPECT_EQ(t.nextClearT0ForSlotUs(kSlot, mark - lead, 1, 44, false), mark)
        << "just enough time: its fire instant is a prepare lead away";
    EXPECT_EQ(t.nextClearT0ForSlotUs(kSlot, mark - lead + 1, 1, 44, false),
              mark + (int64_t) timedgrid::kRoundUs)
        << "one microsecond less: the copy would leave after its instant";
}

// ---------------------------------------------------------------------------
// Around a beacon. Measured 2026-09-15 on node 2 (fw 1.0.76, hub 2097467): at one
// beacon two of node 2's marks were never sent, at the next one mark left
// 344 872 us late. Both from the beacon's 400 ms response window — held by
// sendTask and reserved in placement — for a broadcast nobody answers.
// ---------------------------------------------------------------------------

namespace {
struct BeaconFixture {
    DeferProbe t;
    int64_t    a{0};
    int64_t    beacon_t0{0};
    static constexpr uint8_t kSlot    = 1;
    static constexpr size_t  kMarkLen = 58;

    void queueBeacon(bool expects_reply) {
        lorahal::rec().reset();
        proto_sim_timer_reset();
        t.init();
        t.startGrid();
        a = t.gridAnchorUs();
        proto_sim_timer_set_now_us(a);
        beacon_t0 = t.nextT0ForSlotUs(timedgrid::kBeaconSlotIndex, a + 3'000'000);
        auto frame = packedOperationFrame();
        TxPolicy bp;
        bp.copies        = 1;
        bp.priority      = 0;
        bp.expects_reply = expects_reply;
        bp.earliest_us   = loratiming::fireInstantUs(beacon_t0, 0);
        ASSERT_TRUE(t.send(frame.data(), frame.size(), bp));
    }
    int64_t firstMarkAfterBeacon() const { return t.nextT0ForSlotUs(kSlot, beacon_t0 + 1); }
};
}  // namespace

TEST(RealTrackerDefer, TheMarkAfterABeaconIsClear) {
    BeaconFixture f;
    f.queueBeacon(/*expects_reply=*/false);
    ASSERT_EQ(f.firstMarkAfterBeacon() - f.beacon_t0, 2 * (int64_t) timedgrid::kSlotPitchUs)
        << "precondition: slot 1 of the next round is two pitches after the beacon";

    EXPECT_EQ(f.t.nextClearT0ForSlotUs(BeaconFixture::kSlot, f.beacon_t0, 1,
                                       BeaconFixture::kMarkLen, false),
              f.firstMarkAfterBeacon())
        << "a single-copy mark 94 ms after a beacon overlaps nothing";
}

TEST(RealTrackerDefer, AMarkBeforeAQueuedBeaconIsClear) {
    BeaconFixture f;
    f.queueBeacon(/*expects_reply=*/false);
    const int64_t first = f.t.nextT0ForSlotUs(BeaconFixture::kSlot, f.a);
    ASSERT_LT(first, f.beacon_t0);
    EXPECT_EQ(f.t.nextClearT0ForSlotUs(BeaconFixture::kSlot, f.a, 1,
                                       BeaconFixture::kMarkLen, false),
              first)
        << "the air before the beacon is free; placing after its END skipped marks";
}

TEST(RealTrackerDefer, AnAnsweredFrameStillPushesTheMarkInsideItsResponseWindow) {
    // The other side: a frame a node DOES answer keeps its window, so the mark
    // 94 ms after it moves a round — the interval test must not simply ignore it.
    BeaconFixture f;
    f.queueBeacon(/*expects_reply=*/true);
    EXPECT_EQ(f.t.nextClearT0ForSlotUs(BeaconFixture::kSlot, f.beacon_t0, 1,
                                       BeaconFixture::kMarkLen, false),
              f.firstMarkAfterBeacon() + (int64_t) timedgrid::kRoundUs);
}

TEST(RealTrackerDefer, AMarkIsNotPlacedOnTopOfAnotherPlacedMark) {
    BeaconFixture f;
    f.queueBeacon(/*expects_reply=*/false);
    const int64_t first = f.t.nextT0ForSlotUs(BeaconFixture::kSlot, f.a);
    auto frame = packedOperationFrame();
    TxPolicy mark;
    mark.copies        = 1;
    mark.expects_reply = false;
    mark.earliest_us   = loratiming::fireInstantUs(first, 0);
    ASSERT_TRUE(f.t.send(frame.data(), frame.size(), mark));
    EXPECT_EQ(f.t.nextClearT0ForSlotUs(BeaconFixture::kSlot, f.a, 1,
                                       BeaconFixture::kMarkLen, false),
              first + (int64_t) timedgrid::kRoundUs);
}

// Review F1 (group concept): the hub holds RX for the response window after a burst that
// expects replies. The largest room's staggered acks (rank 5 leaves 40 + 5 x 50 ms after
// the burst and takes ~38 ms on air) must fall inside it, or the last members' acks are
// never heard.
TEST(RealTrackerTx, TheResponseWindowCoversTheLargestRoomsAckStagger) {
    using namespace esphome::lora_tracker::groupbook;
    lorahal::rec().reset();
    proto_sim_timer_reset();
    TxProbe t;
    t.init();
    auto frame = packedOperationFrame();
    TxPolicy answered;
    answered.copies = 1;
    ASSERT_TRUE(t.send(frame.data(), frame.size(), answered));
    ASSERT_TRUE(t.serviceTxQueue(0));
    EXPECT_GE(t.postTxHoldMs(), listenWindowMs(kMaxMembers));
    EXPECT_EQ(listenWindowMs(2), 40u + 2 * 2 * 50 + 40 + 20);
}

TEST(RealTrackerTx, TheResponseWindowIsHeldOnlyAfterAnAnsweredFrame) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    TxProbe t;
    t.init();
    auto frame = packedOperationFrame();

    TxPolicy unanswered;
    unanswered.copies        = 1;
    unanswered.expects_reply = false;
    ASSERT_TRUE(t.send(frame.data(), frame.size(), unanswered));
    ASSERT_TRUE(t.serviceTxQueue(0));
    EXPECT_EQ(t.postTxHoldMs(), 0u) << "a beacon or a mark: no hold";

    TxPolicy answered;
    answered.copies = 1;
    ASSERT_TRUE(t.send(frame.data(), frame.size(), answered));
    ASSERT_TRUE(t.serviceTxQueue(0));
    EXPECT_EQ(t.postTxHoldMs(), 400u) << "a command: the node's reply window";
}

TEST(RealTrackerDefer, WithoutAGridThereIsNothingToDeferTo) {
    DeferProbe t;
    ASSERT_FALSE(t.gridStarted());
    EXPECT_EQ(t.msUntilNextClearT0(3), 0u)
        << "no grid means send now, the same answer msUntilNextT0 gives";
}

// ---------------------------------------------------------------------------
// Section 4.4 — the periodic broadcast beacon, on the real tracker.
//
// It lives here rather than on a listener because there is one grid per radio
// and one beacon for the whole fleet: a per-listener beacon would be 32
// broadcasts of the same frame, which is the unicast keepalive section 4.4
// prices at 3.4x worse than plain burst and rejects.
//
// What it BUYS is phase. Without it a node holds phase only for resyncMaxS
// after each addressed frame — at 3.5 commands/day that is 2.9 % of the day on
// the grid, and no measurable battery saving, so Mode B would be a narrower
// window for nothing.
// ---------------------------------------------------------------------------

TEST(RealTrackerBeacon, NoGridMeansNoBeacon) {
    proto_sim_timer_reset();
    TxProbe t;
    t.init();
    ASSERT_FALSE(t.gridStarted());
    t.serviceBeacon();
    EXPECT_EQ(t.beaconsSent(), 0u) << "there is no grid to beacon on";
}

TEST(RealTrackerBeacon, ABeaconIsQueuedOnceAndPlacedOnItsOwnMark) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(1'000'000);
    TxProbe t;
    t.init();
    t.startGrid();

    const int64_t beacon_t0 = t.nextBeaconT0Us(esp_timer_get_time());
    ASSERT_GT(beacon_t0, 0);

    // Round 0 is a beacon round, so a hub that has just started its grid
    // beacons within its first round rather than waiting out a whole cadence:
    // the nodes it is about to admit need a mark to hold phase against.
    //
    // Queued once, however many times the loop asks.
    t.serviceBeacon();
    t.serviceBeacon();
    t.serviceBeacon();
    ASSERT_EQ(t.beaconsSent(), 1u) << "one beacon per beacon round";

    // Fire it, and read back what actually went on the air.
    const int64_t fire = loratiming::fireInstantUs(beacon_t0, 0);
    proto_sim_timer_set_now_us(fire - LORATracker::kPrepareLeadUs);
    ASSERT_TRUE(t.serviceTxQueue(fire - LORATracker::kPrepareLeadUs));

    ASSERT_EQ(lorahal::rec().tx_us.size(), (size_t) 1)
        << "one broadcast, on one mark — a burst is the opposite construction";
    EXPECT_EQ(lorahal::rec().tx_us[0], fire - (int64_t) esphome::lora_tracker::kRadioStartUs)
        << "a beacon that slips its mark is a beacon nobody is listening for";

    const auto &bytes = lorahal::rec().packets.at(0);
    View *msg = unpackView(bytes.data(), bytes.size());
    ASSERT_NE(msg, nullptr);
    ASSERT_EQ(msg->cmd_case, hubframes::DL_GRIDBEACON);
    ASSERT_NE(msg->gridbeacon, nullptr);
    ASSERT_NE(msg->header, nullptr);

    EXPECT_EQ(msg->header->destaddress, (uint32_t) LORATracker::broadcastAddressing)
        << "one frame for 32 nodes at 32 different phases";
    // THE ROUND IT ACTUALLY GOES OUT IN. Declaring 0 would leave the node
    // numbering rounds from wherever the frame landed, and "beacon round" would
    // mean something different at each end.
    EXPECT_EQ(msg->gridbeacon->txround, t.beaconRoundForT0(beacon_t0));
    EXPECT_EQ(msg->gridbeacon->txround % timedgrid::kBeaconEveryRounds, 0u);
    EXPECT_EQ(msg->gridbeacon->txslot, timedgrid::kBeaconSlotIndex);

    // ALL LISTENING, and not a placeholder: a clear bit is still a promise this
    // hub cannot keep for an interactive node. Authenticating the beacon does
    // not by itself start clearing bits — those are two separate decisions.
    EXPECT_TRUE(msg->gridbeacon->pendingmaskvalid);
    EXPECT_EQ(msg->gridbeacon->pendingmask, pending::allListening());

    // Section 4.4: the beacon is SIGNED. An unsigned beacon from a hub that
    // holds a key is indistinguishable on the air from a forgery, so
    // serviceBeacon sends none at all rather than one without a tag.
    EXPECT_EQ(msg->gridbeacon->netkeyid, t.netKeyId());
    EXPECT_NE(msg->gridbeacon->netkeyid, 0u);
    // Spec 4.4: the frame's FLEET tag over every raw byte, under the hub's own
    // fleet key.
    {
        uint8_t tag[8];
        ASSERT_TRUE(t.mgmt().fleetTagV1(bytes.data(), bytes.size() - 8, tag));
        EXPECT_EQ(memcmp(tag, bytes.data() + bytes.size() - 8, 8), 0);
    }

    // The frame still fits the slot geometry it was priced against. A beacon
    // that outgrew kBeaconPayloadBytes would need a second clear slot after it
    // — beaconClearSlots() — and would blind a node on every beacon round
    // forever, which is a failure that would present as "node b+1 is
    // unreliable" and never be attributed to the beacon.
    EXPECT_LE(bytes.size(), (size_t) timedgrid::kBeaconPayloadBytes)
        << "the signed beacon must still fit the size the geometry assumes";

    freeView(msg);
}

TEST(RealTrackerBeacon, ABeaconIsNotQueuedMinutesAheadOfItsMark) {
    // The pool is five buffers deep and a placed frame holds one until its
    // instant, so queueing the next beacon as soon as the last one fired would
    // spend a fifth of the pool for 5.8 minutes.
    lorahal::rec().reset();
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(1'000'000);
    TxProbe t;
    t.init();
    t.startGrid();

    t.serviceBeacon();                       // round 0's beacon
    ASSERT_EQ(t.beaconsSent(), 1u);
    const int64_t first = t.nextBeaconT0Us(esp_timer_get_time());

    // Just past the first mark: the next one is a whole cadence out.
    proto_sim_timer_set_now_us(first + 1);
    t.serviceBeacon();
    EXPECT_EQ(t.beaconsSent(), 1u) << "nothing to queue yet";

    // And within a round of the next mark, it is queued.
    const int64_t second = t.nextBeaconT0Us(first + 1);
    proto_sim_timer_set_now_us(second - (int64_t) timedgrid::kRoundUs / 2);
    t.serviceBeacon();
    EXPECT_EQ(t.beaconsSent(), 2u);
}

TEST(RealTrackerBeacon, TheNextBeaconIsAWholeCadenceAfterTheLast) {
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(1'000'000);
    TxProbe t;
    t.init();
    t.startGrid();

    const int64_t first  = t.nextBeaconT0Us(esp_timer_get_time());
    const int64_t second = t.nextBeaconT0Us(first + 1);
    EXPECT_EQ(second - first,
              (int64_t) timedgrid::kRoundUs * (int64_t) timedgrid::kBeaconEveryRounds)
        << "the cadence is what bounds how long a node may hold phase";
    EXPECT_EQ(t.beaconRoundForT0(second) - t.beaconRoundForT0(first),
              timedgrid::kBeaconEveryRounds);
}

// ---------------------------------------------------------------------------
// Supersession — one Home Assistant gesture, one command on the air
//
// Placement is monotone per node, so a second command arriving before the first
// has fired is placed at the FOLLOWING mark — both are kept, deliberately, and
// that is right for two commands a person actually asked for.
//
// It was wrong for a superseded one. The hub tracks exactly ONE command per
// node: begin_tracked_op_ overwrites first_msgid, so the moment the second
// arrives the hub will neither accept the first's ack nor retry it. Sending it
// anyway made the blind move to the first position and then, 1.5 s later, to
// the second — and the ack for the one it executed was logged as rejected.
// ---------------------------------------------------------------------------

TEST(RealTrackerTx, ASupersededFrameIsDroppedAtTheFrontOfTheQueue) {
    lorahal::rec().reset();
    TxProbe t;
    t.init();

    TxPolicy first;
    first.copies        = 1;
    first.earliest_us   = 1'000'000;
    first.supersede_key = 18;          // the node's short address
    first.supersede_gen = 1;
    auto a = tagged(0xC1);
    ASSERT_TRUE(t.send(a.data(), a.size(), first));

    // The second gesture, before the first has fired. Placed a round later, as
    // the monotone rule requires — it is not a replacement in the queue.
    TxPolicy second = first;
    second.earliest_us   = 2'500'000;
    second.supersede_gen = 2;
    auto b = tagged(0xC2);
    ASSERT_TRUE(t.send(b.data(), b.size(), second));

    const int64_t lead = LORATracker::kPrepareLeadUs;

    // The first frame's mark arrives. It is no longer wanted, so nothing goes
    // out — and serviceTxQueue reports no work rather than pretending it did
    // some, because the next real frame must not be paced a service interval
    // behind a frame that was never sent.
    EXPECT_FALSE(t.serviceTxQueue(1'000'000 - lead));
    EXPECT_EQ(lorahal::rec().packets.size(), (size_t) 0)
        << "the superseded command must never reach the air";
    EXPECT_EQ(t.supersededDrops(), 1u);

    // The second one does.
    EXPECT_TRUE(t.serviceTxQueue(2'500'000 - lead));
    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 1);
    EXPECT_EQ(firstByteOfPacket(0), 0xC2);
    EXPECT_EQ(t.supersededDrops(), 1u) << "and it is not dropped itself";
}

// HW 2026-12-17: a fallback burst (17 copies, ~1.5 s) was still on the air when the room's STOP
// was issued and its node's cover op "gave way": supersession only acted when a frame was popped,
// so the STOP waited out the whole superseded burst plus its response window. The burst now
// stops between copies and gives the channel back.
TEST(RealTrackerTx, ABurstThatIsSupersededWhileOnTheAirStopsBetweenCopies) {
    lorahal::rec().reset();
    TxProbe t;
    t.init();
    TxPolicy p;                       // 17 copies, unplaced
    p.supersede_key = 18;
    p.supersede_gen = 1;
    auto a = tagged(0xE1);
    ASSERT_TRUE(t.send(a.data(), a.size(), p));
    lorahal::rec().on_tx = [&t](size_t sent) {
        if (sent == 3)
            t.supersede(18, 2);       // a newer command for this node arrives mid-burst
    };
    EXPECT_TRUE(t.serviceTxQueue(esp_timer_get_time()));
    EXPECT_EQ(lorahal::rec().packets.size(), (size_t) 3) << "no copy after the one that was on the air";
    EXPECT_EQ(t.supersededDrops(), 1u);
    EXPECT_LT(t.txDrainUs(), 200'000) << "the rest of the burst no longer occupies the channel";
}

TEST(RealTrackerTx, ADropDoesNotStallTheFrameBehindIt) {
    // Both marks in the same service call. Popping one entry and returning as
    // if work had been done would hold the live frame until the next service
    // interval — which for a placed command is the round it was aimed at, so
    // the fix for a double move would have become a late one.
    lorahal::rec().reset();
    TxProbe t;
    t.init();

    TxPolicy p;
    p.copies        = 1;
    p.earliest_us   = 1'000'000;
    p.supersede_key = 18;
    p.supersede_gen = 1;
    auto a = tagged(0xD1);
    ASSERT_TRUE(t.send(a.data(), a.size(), p));

    p.supersede_gen = 2;
    auto b = tagged(0xD2);
    ASSERT_TRUE(t.send(b.data(), b.size(), p));   // same instant, both eligible

    const int64_t lead = LORATracker::kPrepareLeadUs;
    EXPECT_TRUE(t.serviceTxQueue(1'000'000 - lead))
        << "the live frame goes out in the SAME call that skipped the stale one";
    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 1);
    EXPECT_EQ(firstByteOfPacket(0), 0xD2);
    EXPECT_EQ(t.supersededDrops(), 1u);
}

TEST(RealTrackerTx, ABeaconIsNotRetiredByACommand) {
    // Everything that is not a tracked op carries key 0. A beacon retired by
    // one node's command would be a broadcast the whole fleet stopped hearing
    // because somebody moved a blind.
    lorahal::rec().reset();
    TxProbe t;
    t.init();

    TxPolicy beacon;
    beacon.copies      = 1;
    beacon.earliest_us = 1'000'000;      // key 0 by default
    auto bc = tagged(0xE1);
    ASSERT_TRUE(t.send(bc.data(), bc.size(), beacon));

    TxPolicy cmd;
    cmd.copies        = 1;
    cmd.earliest_us   = 1'000'000;
    cmd.supersede_key = 18;
    cmd.supersede_gen = 99;
    auto c = tagged(0xE2);
    ASSERT_TRUE(t.send(c.data(), c.size(), cmd));

    const int64_t lead = LORATracker::kPrepareLeadUs;
    EXPECT_TRUE(t.serviceTxQueue(1'000'000 - lead));
    EXPECT_TRUE(t.serviceTxQueue(1'000'000 - lead));
    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 2);
    EXPECT_EQ(firstByteOfPacket(0), 0xE1) << "FIFO within a priority, unchanged";
    EXPECT_EQ(firstByteOfPacket(1), 0xE2);
    EXPECT_EQ(t.supersededDrops(), 0u);
}

TEST(RealTrackerTx, TheBufferOfADroppedFrameGoesBackToThePool) {
    // The pool is five buffers deep and a placed frame holds one until its
    // mark. A drop that leaked would exhaust it after five superseded commands
    // and every later downlink would be REFUSED — a worse failure than the one
    // being fixed, and one that would present as a dead radio.
    //
    // Three rounds of "queue four, drain": if the dropped buffers were not
    // returned, the pool would be empty by round two and send() would fail.
    lorahal::rec().reset();
    TxProbe t;
    t.init();

    const int64_t lead = LORATracker::kPrepareLeadUs;
    uint32_t gen = 0;
    for (int round = 0; round < 3; ++round)
    {
        const int64_t mark = 1'000'000 + (int64_t) round * 1'000'000;
        for (int i = 0; i < 4; ++i)
        {
            TxPolicy p;
            p.copies        = 1;
            p.earliest_us   = mark;
            p.supersede_key = 18;
            p.supersede_gen = ++gen;
            auto f = tagged((uint8_t) gen);
            ASSERT_TRUE(t.send(f.data(), f.size(), p))
                << "pool exhausted in round " << round << " — a dropped buffer leaked";
        }
        while (t.serviceTxQueue(mark - lead)) { }
    }

    // Three per round survive as drops, one per round goes out.
    EXPECT_EQ(t.supersededDrops(), 9u);
    EXPECT_EQ(lorahal::rec().packets.size(), (size_t) 3);
    EXPECT_EQ(firstByteOfPacket(0), 4);
    EXPECT_EQ(firstByteOfPacket(1), 8);
    EXPECT_EQ(firstByteOfPacket(2), 12);
}

// ---------------------------------------------------------------------------
// T-2: the buffer pool against the queue it feeds
//
// The queue holds loratx::kQueueDepth (20) entries, but nothing can ENTER it without
// a buffer from a pool of POOL_SIZE (5), and a PLACED frame holds its buffer
// from send() until its mark. So the pool, not the queue, is the real depth —
// and the scenario that finds out is a fleet-wide push, where each node's frame
// is placed on that node's own mark and all 32 marks fall inside one round.
//
// This was T-2 in the plan's index, filed under "gaps in what can be tested at
// all". These tests are what it asked for: the limit, measured, and what the
// hub does at it.
// ---------------------------------------------------------------------------

TEST(RealTrackerTx, ThePoolIsTheRealQueueDepthNotTheQueueSize) {
    lorahal::rec().reset();
    TxProbe t;
    t.init();

    // Place frames far enough out that every one is still holding its buffer.
    TxPolicy placed;
    placed.copies      = 1;
    placed.earliest_us = 10'000'000;

    size_t accepted = 0;
    for (int i = 0; i < loratx::kQueueDepth; ++i) {
        auto f = tagged((uint8_t) (0xC0 + i));
        if (t.send(f.data(), f.size(), placed)) ++accepted;
    }

    EXPECT_EQ(accepted, (size_t) loratx::kPoolSize)
        << "the queue advertises " << loratx::kQueueDepth << " slots and cannot use "
           "them: a frame needs a buffer to enter it, and a placed frame holds "
           "its buffer until its mark";
    EXPECT_LT(accepted, (size_t) loratx::kQueueDepth)
        << "if these are ever equal the sizing has been reconciled and this "
           "test should be re-read rather than re-baselined";
    EXPECT_EQ(lorahal::rec().packets.size(), (size_t) 0)
        << "nothing is eligible yet, so nothing has gone out";
}

TEST(RealTrackerTx, AnExhaustedPoolIsReportedRatherThanDroppedSilently) {
    // send() returns bool for exactly this. It used to return void, so a mark
    // was recorded as spent for a frame that never entered the queue — pushing
    // the next real command a further round out, with nothing said.
    lorahal::rec().reset();
    TxProbe t;
    t.init();

    TxPolicy placed;
    placed.copies      = 1;
    placed.earliest_us = 10'000'000;
    for (int i = 0; i < loratx::kPoolSize; ++i) {
        auto f = tagged((uint8_t) (0xD0 + i));
        ASSERT_TRUE(t.send(f.data(), f.size(), placed)) << "buffer " << i;
    }

    // A DELTA, not an absolute: the earlier sends may already have counted.
    // (The pool and its statistics were file-statics shared by every tracker
    // in the process until HB10 made them the tracker's own TxPool.)
    const uint32_t before = t.poolAllocationFailures();

    auto overflow = tagged(0xDF);
    EXPECT_FALSE(t.send(overflow.data(), overflow.size(), placed))
        << "the caller MUST be able to see that this frame was not accepted, "
           "or it will consume the node's mark for a frame that never existed";
    EXPECT_EQ(t.poolAllocationFailures(), before + 1u)
        << "and it has to be countable, not only loggable — a schedule push "
           "that silently loses a third of a fleet looks exactly like a push "
           "that worked";
}

TEST(RealTrackerTx, DrainingAPlacedFrameReturnsItsBufferForTheNextOne) {
    // The pool is only a hard ceiling while frames are WAITING. Once a placed
    // frame fires, its buffer comes back and the next send succeeds — which is
    // why a rate-limited fleet push works within a pool of five and an
    // all-at-once one does not.
    lorahal::rec().reset();
    TxProbe t;
    t.init();

    TxPolicy placed;
    placed.copies      = 1;
    placed.earliest_us = 1'000'000;
    for (int i = 0; i < loratx::kPoolSize; ++i) {
        auto f = tagged((uint8_t) (0xE0 + i));
        ASSERT_TRUE(t.send(f.data(), f.size(), placed));
    }
    auto rejected = tagged(0xEF);
    ASSERT_FALSE(t.send(rejected.data(), rejected.size(), placed));

    // Let one fire.
    ASSERT_TRUE(t.serviceTxQueue(1'000'000));
    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 1);

    auto now_ok = tagged(0xEE);
    EXPECT_TRUE(t.send(now_ok.data(), now_ok.size(), placed))
        << "the fired frame's buffer must be back in the pool";
}

// ---------------------------------------------------------------------------
// txDrainUs() — how long until everything ACCEPTED has left the radio. An ack
// timer has to add it to its base delay (see AckTimers in the client tests): the
// hub airs one 17-copy burst plus a response window at a time, so a frame queued
// behind four others has not started when a 5 s timer started at send() expires.
// ---------------------------------------------------------------------------
TEST(RealTrackerDrain, EveryAcceptedFrameIsPricedAsItsOwnBurstBehindTheOthers) {
    lorahal::rec().reset();
    DeferProbe t;
    t.init();
    proto_sim_timer_set_now_us(1'000'000);
    ASSERT_EQ(t.txDrainUs(), 0) << "an idle tracker owes nothing";

    auto frame = packedOperationFrame();
    ASSERT_TRUE(t.send(frame.data(), frame.size(), TxPolicy{}));
    const int64_t one = t.txDrainUs();
    EXPECT_GT(one, 1'400'000)
        << "a default burst is 17 copies at an 88 ms stride: >= 1.4 s on its own";

    ASSERT_TRUE(t.send(frame.data(), frame.size(), TxPolicy{}));
    ASSERT_TRUE(t.send(frame.data(), frame.size(), TxPolicy{}));
    EXPECT_EQ(t.txDrainUs(), 3 * one)
        << "three frames accepted, none aired: the third leaves after the "
           "second, which leaves after the first. Reading only the frame on the "
           "air says 0 here, which is how the retry timers were armed";

    proto_sim_timer_set_now_us(1'000'000 + 3 * one + 1);
    EXPECT_EQ(t.txDrainUs(), 0) << "and it decays to nothing once they would have left";
}

TEST(RealTrackerDrain, APlacedFrameIsPricedFromItsMarkNotFromNow) {
    lorahal::rec().reset();
    DeferProbe t;
    t.init();
    proto_sim_timer_set_now_us(0);

    TxPolicy p{/*copies=*/1};
    p.earliest_us = 5'000'000;
    auto frame = packedOperationFrame();
    ASSERT_TRUE(t.send(frame.data(), frame.size(), p));
    EXPECT_GT(t.txDrainUs(), 5'000'000)
        << "the frame cannot leave before its mark, so the backlog reaches past it";
}

// ---------------------------------------------------------------------------
// serviceBeacon characterisation (CCN refactor): the early-return ladder and
// the two refusals that must NOT be recorded as "queued".
// ---------------------------------------------------------------------------
namespace {
struct BeaconProbe : TxProbe {
    // S5: the fleet key lives in the MAC management unit.
    uint8_t *net_key() { return this->mgmt().netKeyForTest(); }
    using LORATracker::beacon_round_queued_;
};
}  // namespace

TEST(RealTrackerBeacon, ABeaconThatCannotBeSignedIsNotSentAndIsNotRecordedAsQueued) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(1'000'000);
    BeaconProbe t;
    t.init();
    t.startGrid();
    uint8_t saved[framecrypto::kNetKeyBytes];
    memcpy(saved, t.net_key(), sizeof(saved));
    ASSERT_NE(t.netKeyId(), 0u);
    memset(t.net_key(), 0, sizeof(saved));          // a hub that lost its key

    t.serviceBeacon();
    EXPECT_EQ(t.beaconsSent(), 0u) << "no beacon rather than an unsigned one";
    EXPECT_EQ(t.beacon_round_queued_, 0xFFFFFFFFu) << "not recorded, so the next pass retries";
    EXPECT_EQ(t.txDrainUs(), 0) << "nothing entered the transmit queue";

    memcpy(t.net_key(), saved, sizeof(saved));      // the key is back
    t.serviceBeacon();
    EXPECT_EQ(t.beaconsSent(), 1u);
}

TEST(RealTrackerBeacon, ABeaconDroppedForWantOfABufferIsRetriedNotRecorded) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(1'000'000);
    BeaconProbe t;
    t.init();
    t.startGrid();
    auto frame = tagged(0x5A);
    int placed = 0;
    while (placed < 32 && t.send(frame.data(), frame.size(), TxPolicy{/*copies=*/1}))
        ++placed;
    ASSERT_EQ(placed, loratx::kPoolSize) << "precondition: the pool is exhausted";

    t.serviceBeacon();
    EXPECT_EQ(t.beaconsSent(), 0u) << "dropped, not queued";
    EXPECT_EQ(t.beacon_round_queued_, 0xFFFFFFFFu) << "recording it would hide a hub that stopped beaconing";

    while (t.serviceTxQueue(1'000'000)) {}          // drain the pool
    t.serviceBeacon();
    EXPECT_EQ(t.beaconsSent(), 1u) << "and the next pass places it";
}

TEST(RealTrackerBeacon, ARepeatedPassForTheSameRoundNeverQueuesTwiceEvenAfterTheMarkPasses) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(1'000'000);
    BeaconProbe t;
    t.init();
    t.startGrid();
    t.serviceBeacon();
    ASSERT_EQ(t.beaconsSent(), 1u);
    const uint32_t queued_round = t.beacon_round_queued_;
    ASSERT_NE(queued_round, 0xFFFFFFFFu);
    t.serviceBeacon();
    EXPECT_EQ(t.beaconsSent(), 1u);
    EXPECT_EQ(t.beacon_round_queued_, queued_round);
}

TEST(RealTrackerBeacon, ABeaconIsNotQueuedWhenItsMarkIsTooCloseOrTooFar) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    BeaconProbe t;
    t.init();
    proto_sim_timer_set_now_us(1'000'000);
    t.startGrid();
    const int64_t t0   = t.nextBeaconT0Us(1'000'000);
    const int64_t fire = loratiming::fireInstantUs(t0, 0);
    ASSERT_GT(t0, 0);

    // Too close: less than the queue's prepare lead before the fire instant.
    proto_sim_timer_set_now_us(fire - LORATracker::kPrepareLeadUs + 1);
    t.serviceBeacon();
    EXPECT_EQ(t.beaconsSent(), 0u) << "too close for the queue to place it";

    // Too far: more than a round ahead.
    proto_sim_timer_set_now_us(fire - (int64_t) timedgrid::kRoundUs - 1);
    t.serviceBeacon();
    EXPECT_EQ(t.beaconsSent(), 0u) << "too far ahead to hold a buffer for";

    // Exactly on the boundaries it is queued.
    proto_sim_timer_set_now_us(fire - LORATracker::kPrepareLeadUs);
    t.serviceBeacon();
    EXPECT_EQ(t.beaconsSent(), 1u);
}

TEST(RealTrackerBeacon, ALaterBeaconCarriesItsOwnRoundAndTheFullBroadcastHeader) {
    // Round 0 hides a wrong or dropped txround (0 == 0). The SECOND beacon is a
    // whole cadence later, so every header and body field is non-trivial.
    lorahal::rec().reset();
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(1'000'000);
    BeaconProbe t;
    t.init();
    t.startGrid();
    t.serviceBeacon();
    ASSERT_EQ(t.beaconsSent(), 1u);
    const int64_t first = t.nextBeaconT0Us(esp_timer_get_time());
    proto_sim_timer_set_now_us(first + 1);
    const int64_t second = t.nextBeaconT0Us(first + 1);
    const int64_t fire   = loratiming::fireInstantUs(second, 0);

    // The very edge of the window: exactly one round ahead is still queued.
    proto_sim_timer_set_now_us(fire - (int64_t) timedgrid::kRoundUs);
    t.serviceBeacon();
    ASSERT_EQ(t.beaconsSent(), 2u) << "lead == one round is inside the window";

    lorahal::rec().reset();
    proto_sim_timer_set_now_us(fire - LORATracker::kPrepareLeadUs);
    while (t.serviceTxQueue(fire - LORATracker::kPrepareLeadUs)) {}
    ASSERT_GE(lorahal::rec().packets.size(), (size_t) 1);
    const auto &bytes = lorahal::rec().packets.back();
    View *msg = unpackView(bytes.data(), bytes.size());
    ASSERT_NE(msg, nullptr);
    ASSERT_EQ(msg->cmd_case, hubframes::DL_GRIDBEACON);
    const uint32_t want_round = t.beaconRoundForT0(second);
    ASSERT_GT(want_round, 0u) << "precondition: not round 0";
    EXPECT_EQ(msg->gridbeacon->txround, want_round);
    EXPECT_EQ(msg->header->destaddress, (uint32_t) LORATracker::broadcastAddressing);
    EXPECT_EQ(msg->header->destsubnet, (uint32_t) LORATracker::subnetAddressing);
    EXPECT_EQ(msg->header->senderaddress, (uint32_t) esphome::lora_tracker::kHubAddress);
    EXPECT_EQ(msg->header->fcnt, 0u);
    EXPECT_EQ(msg->header->burstindex, 0u);
    EXPECT_EQ(msg->header->burstcount, 1u) << "one copy, not a burst";
    {
        uint8_t tag[8];
        ASSERT_TRUE(t.mgmt().fleetTagV1(bytes.data(), bytes.size() - 8, tag));
        EXPECT_EQ(memcmp(tag, bytes.data() + bytes.size() - 8, 8), 0) << "FLEET tag (spec 4.4)";
    }
    EXPECT_EQ(t.postTxHoldMs(), 0u) << "a broadcast nobody answers: no hold after it";
    freeView(msg);
}

// =============================================================================
// S4 (docs/mac-separation-layering-plan.md): an encrypted frame carries its own
// MAC-2 copy sealer in TxPolicy. MAC-0 stamps each copy, hands the sealer the
// stamped header (as a mac::MacHdr), the ciphertext and the frame's opaque
// binding, and writes the returned tag -- it never looks up a client or a key.
// =============================================================================
namespace {
struct SealLog {
    int calls{0};
    uint64_t binding{0};
    std::vector<mac::MacHdr> hdrs;
    bool answer{true};
};
SealLog g_seal;
bool fakeSealer(void *ctx, const mac::MacHdr &h, const uint8_t *ct, size_t len, uint8_t tag[8]) {
    g_seal.calls++;
    g_seal.binding = *static_cast<uint64_t *>(ctx);
    g_seal.hdrs.push_back(h);
    (void) ct; (void) len;
    for (int i = 0; i < 8; ++i) tag[i] = (uint8_t) (0xC0 + h.burst_idx);
    return g_seal.answer;
}
std::vector<uint8_t> encryptedFrame() {
    return v1Frame(18, 2, 42, macwire::Auth::Session, {1, 2, 3, 4});
}
View *unpackPacket(size_t i) {
    const auto &p = lorahal::rec().packets.at(i);
    return unpackView(p.data(), p.size());
}
constexpr uint64_t kBinding = 0x8000001200000005ULL;
}  // namespace

TEST(RealTrackerSealer, EveryCopyIsTaggedByTheFramesOwnSealerOverItsStampedHeader) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(3'000'000);
    g_seal = SealLog{};
    LORATracker t;
    t.startGrid();
    auto f = encryptedFrame();
    t.sendPacketBurst(f.data(), f.size(), /*copies=*/3, /*stride_ms=*/40, 0, false,
                      &fakeSealer, kBinding);
    ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 3);
    ASSERT_EQ(g_seal.calls, 3) << "one sealer call per copy";
    EXPECT_EQ(g_seal.binding, kBinding) << "the frame's own binding is handed back";
    for (size_t k = 0; k < 3; ++k) {
        View *m = unpackPacket(k);
        ASSERT_NE(m, nullptr);
        const mac::MacHdr &h = g_seal.hdrs[k];
        EXPECT_EQ(h.burst_idx, k);
        EXPECT_EQ(h.burst_cnt, 3u);
        EXPECT_EQ(h.dst, 18u);
        EXPECT_EQ(h.fcnt, 42u);
        EXPECT_TRUE(h.stamped) << "the sealer sees the STAMPED header";
        EXPECT_EQ(h.fire_round, m->header->fireround);
        EXPECT_EQ(h.fire_off_us, m->header->fireoffsetus);
        ASSERT_EQ(m->encrypted->tag.len, 8u);
        for (int i = 0; i < 8; ++i) EXPECT_EQ(m->encrypted->tag.data[i], (uint8_t) (0xC0 + k));
        freeView(m);
    }
}

TEST(RealTrackerSealer, ACopyTheSealerRefusesIsDropped) {
    lorahal::rec().reset();
    g_seal = SealLog{};
    g_seal.answer = false;
    LORATracker t;
    auto f = encryptedFrame();
    t.sendPacketBurst(f.data(), f.size(), 2, 0, 0, false, &fakeSealer, kBinding);
    EXPECT_EQ(g_seal.calls, 2);
    EXPECT_EQ(lorahal::rec().packets.size(), (size_t) 0) << "refused copies never leave";
    EXPECT_EQ(t.txSealDrops(), 2u) << "each refused copy is counted for the loop's report";
}

TEST(RealTrackerSealer, AnEncryptedFrameWithoutASealerIsNeverSentHalfSealed) {
    lorahal::rec().reset();
    LORATracker t;
    auto f = encryptedFrame();
    t.sendPacketBurst(f.data(), f.size(), 2, 0);
    EXPECT_EQ(lorahal::rec().packets.size(), (size_t) 0);
}

TEST(RealTrackerSealer, APlaintextFrameNeverReachesTheSealer) {
    lorahal::rec().reset();
    g_seal = SealLog{};
    LORATracker t;
    auto f = packedOperationFrame();
    t.sendPacketBurst(f.data(), f.size(), 2, 0, 0, false, &fakeSealer, kBinding);
    EXPECT_EQ(g_seal.calls, 0);
    EXPECT_EQ(lorahal::rec().packets.size(), (size_t) 2);
}

TEST(RealTrackerSealer, TheSealerAndItsBindingTravelWithTheQueuedFrame) {
    lorahal::rec().reset();
    g_seal = SealLog{};
    TxProbe t;
    t.init();
    auto f = encryptedFrame();
    TxPolicy p;
    p.copies = 1;
    p.sealer = &fakeSealer;
    p.seal_binding = kBinding;
    ASSERT_TRUE(t.send(f.data(), f.size(), p));
    ASSERT_TRUE(t.serviceTxQueue(0));
    EXPECT_EQ(g_seal.calls, 1);
    EXPECT_EQ(g_seal.binding, kBinding);
    EXPECT_EQ(lorahal::rec().packets.size(), (size_t) 1);
}

TEST(RealTrackerSealer, AFrameAskingForNoFireStampIsNotStampedEvenOnAGrid) {
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(3'000'000);
    for (bool stamp : {true, false}) {
        lorahal::rec().reset();
        LORATracker t;
        t.startGrid();
        auto f = packedOperationFrame();
        t.sendPacketBurst(f.data(), f.size(), 1, 0, 0, false, nullptr, 0, stamp);
        ASSERT_EQ(lorahal::rec().packets.size(), (size_t) 1);
        View *m = unpackPacket(0);
        ASSERT_NE(m, nullptr);
        EXPECT_EQ((bool) m->header->firestamped, stamp);
        freeView(m);
    }
}

// ---------------------------------------------------------------------------
// Listen windows (2026-11-01 23:00): node 2's SLEEP ack was due while the hub
// burst node 1's retry, and the hub cannot receive while it transmits. A burst
// is held past another node's pending-ack window; a single copy is not.
// ---------------------------------------------------------------------------
TEST(RealTrackerListen, AnUnplacedBurstWaitsForAnotherNodesAckWindow) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    DeferProbe t;
    t.init();
    proto_sim_timer_set_now_us(10'000'000);
    const int64_t now = 10'000'000;
    t.reserveListen(18, now + 500'000, now + 3'000'000);   // node 18 owes an ack

    auto frame = packedOperationFrame();
    TxPolicy burst;                                        // 17 copies, unplaced
    ASSERT_TRUE(t.send(frame.data(), frame.size(), burst));
    EXPECT_GE(t.placedBusyUntilUs(), now + 3'000'000)
        << "the burst is placed after the window, not on top of the ack";
}

TEST(RealTrackerListen, ASingleCopyAndAReleasedWindowAreNotHeld) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    DeferProbe t;
    t.init();
    proto_sim_timer_set_now_us(10'000'000);
    const int64_t now = 10'000'000;
    t.reserveListen(18, now + 100'000, now + 3'000'000);   // overlaps even one copy

    auto frame = packedOperationFrame();
    TxPolicy one;
    one.copies = 1;
    ASSERT_TRUE(t.send(frame.data(), frame.size(), one));
    EXPECT_EQ(t.placedBusyUntilUs(), 0) << "one copy goes as asked";

    t.releaseListen(18);   // the ack arrived
    TxPolicy burst;
    ASSERT_TRUE(t.send(frame.data(), frame.size(), burst));
    EXPECT_EQ(t.placedBusyUntilUs(), 0) << "nothing to wait for any more";
}

TEST(RealTrackerListen, APlacedBurstSkipsAMarkInsideTheWindowButASingleCopyDoesNot) {
    DeferProbe t;
    t.startGrid();
    const int64_t a = t.gridAnchorUs();
    constexpr uint8_t kSlot = 1;
    const int64_t mark = t.nextT0ForSlotUs(kSlot, a + 1'000'000);
    t.reserveListen(18, mark - 100'000, mark + 1'000'000);
    EXPECT_EQ(t.nextClearT0ForSlotUs(kSlot, a + 1'000'000, 1, 26, true), mark)
        << "a single copy may use the mark";
    EXPECT_GT(t.nextClearT0ForSlotUs(kSlot, a + 1'000'000, 0, 26, true), mark)
        << "a burst may not start on top of another node's ack";
}

// ---------------------------------------------------------------------------
// Review rollout-3 F3 (regression): bursts deferred past a listen window.
// Two unplaced bursts handed over while ONE listen window is live are both
// given earliest = the window's end. They cannot both leave there: the second
// is released only when the first ends (~1.9 s later), on the PLACED path,
// whose copy instants (earliest + k * 88 ms) are then all in the past.
// ---------------------------------------------------------------------------
TEST(RealTrackerListen, TwoBurstsDeferredPastOneWindowGetDistinctStarts) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    DeferProbe t;
    t.init();
    const int64_t now = 10'000'000;
    proto_sim_timer_set_now_us(now);
    t.reserveListen(18, now + 500'000, now + 3'000'000);

    auto frame = packedOperationFrame();
    ASSERT_TRUE(t.send(frame.data(), frame.size(), TxPolicy{}));
    const int64_t end_a = t.placedBusyUntilUs();
    ASSERT_TRUE(t.send(frame.data(), frame.size(), TxPolicy{}));
    const int64_t end_b = t.placedBusyUntilUs();
    EXPECT_GT(end_b, end_a)
        << "burst B was reserved on the SAME span as burst A (both start at the "
           "window end); the queue can only send it after A, i.e. late";
}

TEST(RealTrackerListen, ASecondDeferredBurstKeepsItsEightyEightMsSpacing) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    DeferProbe t;
    t.init();
    const int64_t now = 10'000'000;
    proto_sim_timer_set_now_us(now);
    const int64_t w_end = now + 3'000'000;
    t.reserveListen(18, now + 500'000, w_end);

    auto frame = packedOperationFrame();
    ASSERT_TRUE(t.send(frame.data(), frame.size(), TxPolicy{}));   // A
    ASSERT_TRUE(t.send(frame.data(), frame.size(), TxPolicy{}));   // B

    // A leaves at the window end.
    proto_sim_timer_set_now_us(w_end);
    ASSERT_TRUE(t.serviceTxQueue(w_end));
    const size_t a_copies = lorahal::rec().tx_us.size();
    ASSERT_EQ(a_copies, (size_t) 17);

    // B is released when A (16 x 88 ms + air + response window) is over.
    const int64_t b_release = t.busyUntilUs();
    proto_sim_timer_set_now_us(b_release);
    ASSERT_TRUE(t.serviceTxQueue(b_release));
    ASSERT_EQ(lorahal::rec().tx_us.size(), a_copies + 17);
    int64_t min_gap = INT64_MAX;
    for (size_t k = a_copies + 1; k < a_copies + 17; ++k)
        min_gap = std::min(min_gap, lorahal::rec().tx_us[k] - lorahal::rec().tx_us[k - 1]);
    // In this harness vTaskDelay does not advance the clock: the only time that
    // passes per copy is firePacket's busy wait toward the copy's instant,
    // capped at kMaxFireBusyWaitUs (46.875 ms), so an ON-TIME burst also shows
    // 46.875 ms here. Copies fired back to back (every instant overdue) show 0.
    EXPECT_GE(min_gap, 40'000)
        << "B's copies left back to back: a late PLACED burst fires every overdue "
           "copy at once (waitCopyInstant_ has nothing to wait for)";
}

TEST(RealTrackerListen, ALatePlacedBurstKeepsItsSpacingFromWhenCopyZeroLeaves) {
    // F3 (b), any late placed burst (behind a longer burst, a deferral): its
    // placed instants are all past, and it must not fire them back to back.
    lorahal::rec().reset();
    proto_sim_timer_reset();
    DeferProbe t;
    t.init();
    const int64_t now = 10'000'000;
    proto_sim_timer_set_now_us(now);
    auto frame = packedOperationFrame();
    TxPolicy placed;
    placed.earliest_us = now + 100'000;
    ASSERT_TRUE(t.send(frame.data(), frame.size(), placed));

    const int64_t late = now + 2'000'000;   // released 1.9 s after its instant
    proto_sim_timer_set_now_us(late);
    ASSERT_TRUE(t.serviceTxQueue(late));
    ASSERT_EQ(lorahal::rec().tx_us.size(), (size_t) 17);
    int64_t min_gap = INT64_MAX;
    for (size_t k = 1; k < 17; ++k)
        min_gap = std::min(min_gap, lorahal::rec().tx_us[k] - lorahal::rec().tx_us[k - 1]);
    // In this harness vTaskDelay does not advance the clock: the only time that
    // passes per copy is firePacket's busy wait toward the copy's instant,
    // capped at kMaxFireBusyWaitUs (46.875 ms), so an ON-TIME burst also shows
    // 46.875 ms here. Copies fired back to back (every instant overdue) show 0.
    EXPECT_GE(min_gap, 40'000) << "the copies keep the 88 ms stride, re-based from copy 0";
}

// The TTGO LoRa32 feeds its antenna from PA_BOOST only; 433 MHz allows 10 mW ERP.
extern int g_stub_tx_level, g_stub_tx_pin;
TEST(RealTrackerPower, DefaultsToPaBoostAtTenDbmAndNeverAboveIt) {
    LORATracker t;
    t.setup();
    EXPECT_EQ(g_stub_tx_pin, 1) << "PA_OUTPUT_PA_BOOST_PIN";
    EXPECT_EQ(g_stub_tx_level, 10);
    t.override_tx_power(14);
    EXPECT_EQ(g_stub_tx_level, 10) << "capped at the band's limit";
    t.override_tx_power(0);
    EXPECT_EQ(g_stub_tx_level, 2) << "PA_BOOST's floor";
    EXPECT_EQ(g_stub_tx_pin, 1);
    t.restore_tx_power();
    EXPECT_EQ(g_stub_tx_level, 10);
    t.set_pa_boost(false);
    t.restore_tx_power();
    EXPECT_EQ(g_stub_tx_pin, 0) << "RFO stays selectable for a board wired that way";
}

TEST(RealTrackerPower, ABlockMayChooseThePinAndRestoreReturnsToTheConfiguredOne) {
    LORATracker t;
    t.set_pa_boost(false);
    t.set_tx_power(8);
    t.setup();
    EXPECT_EQ(g_stub_tx_pin, 0);
    t.override_tx_power(8, true);
    EXPECT_EQ(g_stub_tx_pin, 1);
    EXPECT_EQ(g_stub_tx_level, 8);
    t.restore_tx_power();
    EXPECT_EQ(g_stub_tx_pin, 0);
    EXPECT_EQ(g_stub_tx_level, 8);
}

// The DIO0 edge `radio_us` + the air time after the TX write, as the radio
// raises TxDone.
static void txDoneAfter(LORATracker &t, size_t len, int64_t radio_us) {
    lorahal::rec().on_tx = [&t, len, radio_us](size_t) {
        const int64_t air = (int64_t) loratiming::downlinkTimeOnAirUs((uint32_t) len);
        proto_sim_timer_advance_us(air + radio_us);
        t.noteDio0EdgeForTest(esp_timer_get_time());
    };
}

TEST(RealTracker, TxDoneGivesTheRadiosStartAndTheSoftwaresLateness) {
    lorahal::rec().reset();
    LORATracker t;
    uint8_t frame[24] = {0};
    txDoneAfter(t, sizeof(frame), 180);
    t.sendPacketAt(frame, sizeof(frame), esp_timer_get_time() + 2000);

    ASSERT_EQ(t.txRadioStat().n, 1u);
    EXPECT_NEAR(t.txRadioStat().mean_us(), 180, 30);
    ASSERT_EQ(t.txLateStat().n, 1u);
    EXPECT_NEAR(t.txLateStat().mean_us(), -(int64_t) esphome::lora_tracker::kRadioStartUs, 30);
    EXPECT_EQ(lorahal::rec().dio0_mode, 0x0 /* LORA_IRQ_DIO0_RXDONE */)
        << "left on TXDONE, the next frame received raises no interrupt";
}

TEST(RealTracker, AnUnplacedCopyHasNoLatenessAndAMissingEdgeNoSample) {
    lorahal::rec().reset();
    LORATracker t;
    uint8_t frame[24] = {0};
    txDoneAfter(t, sizeof(frame), 180);
    t.sendPacketAt(frame, sizeof(frame), 0);
    EXPECT_EQ(t.txRadioStat().n, 1u);
    EXPECT_EQ(t.txLateStat().n, 0u);

    lorahal::rec().on_tx = nullptr;
    t.sendPacketAt(frame, sizeof(frame), 0);
    EXPECT_EQ(t.txRadioStat().n, 1u) << "no edge, or the last copy's, is no sample";
}

// Queues round 0's beacon and fires it `late_us` after its mark; TxDone follows
// `radio_us` + the air time after the write (radio_us < 0: no edge). Returns
// what two report passes logged.
static std::string beaconReport(int64_t late_us, int64_t radio_us) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(1'000'000);
    TxProbe t;
    t.init();
    t.startGrid();
    const int64_t fire = loratiming::fireInstantUs(t.nextBeaconT0Us(esp_timer_get_time()), 0);
    t.serviceBeacon();
    if (radio_us >= 0)
        lorahal::rec().on_tx = [&t, radio_us](size_t) {
            const uint32_t len = (uint32_t) lorahal::rec().packets.back().size();
            proto_sim_timer_advance_us((int64_t) loratiming::downlinkTimeOnAirUs(len) + radio_us);
            t.noteDio0EdgeForTest(esp_timer_get_time());
        };
    const int64_t at = late_us > 0 ? fire + late_us : fire - LORATracker::kPrepareLeadUs;
    proto_sim_timer_set_now_us(at);
    testing::internal::CaptureStderr();
    EXPECT_TRUE(t.serviceTxQueue(at));
    t.reportBeaconOnAir();
    t.reportBeaconOnAir();
    const std::string out = testing::internal::GetCapturedStderr();
    lorahal::rec().on_tx = nullptr;
    return out;
}

static size_t occurrences(const std::string &s, const std::string &what) {
    size_t n = 0;
    for (size_t at = s.find(what); at != std::string::npos; at = s.find(what, at + 1))
        ++n;
    return n;
}

TEST(RealTrackerBeacon, TheLogSaysOnceWhenTheBeaconReallyWentOnAir) {
    const std::string out = beaconReport(0, 400);
    EXPECT_NE(out.find("beacon round 0 on air -40 us after its mark (TX write -440 us, radio start 400 us)"),
              std::string::npos) << out;
    EXPECT_EQ(occurrences(out, "beacon round 0 "), 1u) << out;
}

TEST(RealTrackerBeacon, ALateBeaconIsReportedWithItsLateness) {
    const std::string out = beaconReport(3000, 400);
    EXPECT_NE(out.find("on air +3400 us after its mark (TX write +3000 us, radio start 400 us)"),
              std::string::npos) << out;
}

TEST(RealTrackerBeacon, ABeaconWithoutATxDoneStillReportsItsWrite) {
    const std::string out = beaconReport(3000, -1);
    EXPECT_NE(out.find("beacon round 0: TX write +3000 us after its mark, no TxDone"),
              std::string::npos) << out;
}

TEST(RealTrackerBeacon, AnotherFrameIsNotReportedAsABeacon) {
    lorahal::rec().reset();
    LORATracker t;
    uint8_t frame[24] = {0};
    txDoneAfter(t, sizeof(frame), 180);
    testing::internal::CaptureStderr();
    t.sendPacketAt(frame, sizeof(frame), esp_timer_get_time() + 2000);
    t.reportBeaconOnAir();
    const std::string out = testing::internal::GetCapturedStderr();
    lorahal::rec().on_tx = nullptr;
    EXPECT_EQ(out.find("beacon round"), std::string::npos) << out;
}

// Sends a burst from a tracker on a grid; copy k's TxDone follows `radio_us[k]`
// + its air time after the write (an empty list: no edge). Returns what two
// report passes logged.
static std::string stampedReport(const std::vector<int64_t> &radio_us, bool fire_stamp = true) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(3'000'000);
    g_seal = SealLog{};
    LORATracker t;
    t.startGrid();
    size_t copy = 0;
    if (!radio_us.empty())
        lorahal::rec().on_tx = [&](size_t) {
            const uint32_t len = (uint32_t) lorahal::rec().packets.back().size();
            proto_sim_timer_advance_us((int64_t) loratiming::downlinkTimeOnAirUs(len) + radio_us.at(copy++));
            t.noteDio0EdgeForTest(esp_timer_get_time());
        };
    auto f = encryptedFrame();
    testing::internal::CaptureStderr();
    t.sendPacketBurst(f.data(), f.size(), /*copies=*/3, /*stride_ms=*/40, 0, false,
                      &fakeSealer, kBinding, fire_stamp);
    t.reportStampedOnAir();
    t.reportStampedOnAir();
    const std::string out = testing::internal::GetCapturedStderr();
    lorahal::rec().on_tx = nullptr;
    return out;
}

TEST(RealTrackerStamped, TheLogSaysOnceHowFarFromTheirStampsTheCopiesWentOnAir) {
    const std::string out = stampedReport({400, 700, 500});
    EXPECT_NE(out.find("stamped frame fcnt 42 to 18"), std::string::npos) << out;
    EXPECT_NE(out.find("3 of 3 copies timed, on air -40..+260 us after their stamps (first copy -40), "
                       "latest TX write -440 us"), std::string::npos) << out;
    EXPECT_EQ(occurrences(out, "stamped frame"), 1u) << out;
}

TEST(RealTrackerStamped, WithoutATxDoneOnlyTheWriteIsReported) {
    const std::string out = stampedReport({});
    EXPECT_NE(out.find("0 of 3 copies timed, latest TX write -440 us"), std::string::npos) << out;
}

TEST(RealTrackerStamped, AnUnstampedFrameIsNotReported) {
    EXPECT_EQ(stampedReport({400, 400, 400}, false).find("stamped frame"), std::string::npos);
}

// Sends a frame aimed `ahead_us` from now (negative: already past) whose TxDone
// follows `radio_us` + the air time after the write; returns what was logged.
static std::string lateReport(int64_t ahead_us, int64_t radio_us, bool placed = true) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(3'000'000);
    LORATracker t;
    uint8_t frame[24] = {0};
    txDoneAfter(t, sizeof(frame), radio_us);
    // The poll sees the flag 100 us after the interrupt would have.
    const auto edge = lorahal::rec().on_tx;
    lorahal::rec().on_tx = [edge](size_t n) {
        edge(n);
        lorahal::rec().txdone_us = esp_timer_get_time() + 100;
    };
    testing::internal::CaptureStderr();
    t.sendPacketAt(frame, sizeof(frame), placed ? esp_timer_get_time() + ahead_us : 0);
    t.reportLateTransmit();
    t.reportLateTransmit();
    const std::string out = testing::internal::GetCapturedStderr();
    lorahal::rec().on_tx = nullptr;
    return out;
}

TEST(RealTrackerLate, AWriteThatMissedItsInstantSaysSoOnce) {
    const std::string out = lateReport(-3000, 400);
    EXPECT_NE(out.find("late transmit, 24 B, +3400 us after its instant: ready +3000, TX write +3000, "),
              std::string::npos) << out;
    EXPECT_NE(out.find("interrupt +3400 us"), std::string::npos) << out;
    EXPECT_EQ(occurrences(out, "late transmit"), 1u) << out;
}

// A burst released late keeps its geometry from when copy 0 goes ON AIR, not from its write:
// the node backs every copy's arrival out to copy 0 with the stride.
TEST(RealTrackerStamped, ALateBurstKeepsItsStrideFromCopyZeroOnAir) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(3'000'000);
    g_seal = SealLog{};
    LORATracker t;
    t.startGrid();
    auto f = encryptedFrame();
    t.sendPacketBurst(f.data(), f.size(), /*copies=*/3, /*stride_ms=*/40, /*not_before_us=*/2'500'000, false,
                      &fakeSealer, kBinding, true);
    ASSERT_EQ(lorahal::rec().tx_us.size(), 3u);
    for (size_t k = 1; k < 3; ++k)
        EXPECT_EQ(lorahal::rec().tx_us[k] - lorahal::rec().tx_us[0], (int64_t) k * 40000) << "copy " << k;
}

TEST(RealTrackerLate, AnOnTimeWriteWithALateTxDoneShowsWhereTheTimeWent) {
    const std::string out = lateReport(2000, 2700 + esphome::lora_tracker::kRadioStartUs);
    const int64_t air = (int64_t) loratiming::downlinkTimeOnAirUs(24);
    EXPECT_NE(out.find("+2700 us after its instant: ready -2000, TX write -440, "), std::string::npos) << out;
    // The fake radio's air time passes inside the write.
    EXPECT_NE(out.find("write done +" + std::to_string(air + 2700) + ", TxDone polled +2800, "
                       "interrupt +2700 us"), std::string::npos) << out;
}

TEST(RealTrackerLate, AFrameOnTimeOrWithoutAnInstantIsNotReported) {
    EXPECT_EQ(lateReport(2000, 550).find("late transmit"), std::string::npos);
    EXPECT_EQ(lateReport(2000, 2700, /*placed=*/false).find("late transmit"), std::string::npos);
}

// The radio starts about 440 us after the TX write (measured 200..600 on the hub), and the node
// takes a frame's arrival as its instant: a placed frame is written that much ahead.
TEST(RealTracker, APlacedFrameIsWrittenOneRadioStartAheadOfItsInstant) {
    lorahal::rec().reset();
    proto_sim_timer_set_now_us(1'000'000);
    LORATracker t;
    uint8_t frame[24] = {0};
    t.preparePacket(frame, sizeof(frame));
    t.firePacket(1'010'000);
    ASSERT_EQ(lorahal::rec().tx_us.size(), 1u);
    EXPECT_EQ(lorahal::rec().tx_us[0], 1'010'000 - (int64_t) esphome::lora_tracker::kRadioStartUs);
}

TEST(RealTracker, TheSendTaskOutranksTheMainLoopUntilTheTxWrite) {
    lorahal::rec().reset();
    LORATracker t;
    uint8_t frame[24] = {0};
    proto_sim_task_priority = 1;
    UBaseType_t at_fire = 0;
    lorahal::rec().on_tx = [&at_fire](size_t) { at_fire = proto_sim_task_priority; };
    t.sendPacketBytes(frame, sizeof(frame));
    EXPECT_GT(at_fire, 18u) << "lwIP runs at 18 on either core and must not delay the TX write";
    EXPECT_EQ(proto_sim_task_priority, 1u);
    // uxTaskPriorityGet() reports a priority inherited through the radio mutex. Restoring what it
    // returned would make the loan permanent.
    proto_sim_task_priority = 20;
    t.sendPacketBytes(frame, sizeof(frame));
    EXPECT_EQ(proto_sim_task_priority, 1u);
}

// =============================================================================
// A timed frame is prepared, and waited for, above the main loop: it shares the
// send task's core, and a send task at its priority got to a placed frame up to
// 5.7 ms after its instant (hub, 2026-12-30).
// =============================================================================
namespace {
std::vector<UBaseType_t> g_prio;   // the send task's priority at each look
bool prioSealer(void *ctx, const mac::MacHdr &h, const uint8_t *ct, size_t len, uint8_t tag[8]) {
    g_prio.push_back(proto_sim_task_priority);
    return fakeSealer(ctx, h, ct, len, tag);
}
void resetPrio() {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(3'000'000);
    g_seal = SealLog{};
    g_prio.clear();
    proto_sim_task_priority = 1;
    proto_sim_on_block = nullptr;
}
bool queueSealed(TxProbe &t, int64_t earliest_us) {
    auto f = encryptedFrame();
    TxPolicy p;
    p.copies = 1;
    p.earliest_us = earliest_us;
    p.sealer = &prioSealer;
    p.seal_binding = kBinding;
    return t.send(f.data(), f.size(), p);
}
}  // namespace

TEST(RealTrackerPriority, APlacedCopyIsPreparedAboveTheMainLoop) {
    resetPrio();
    TxProbe t;
    t.init();
    ASSERT_TRUE(queueSealed(t, 3'010'000));
    ASSERT_TRUE(t.serviceTxQueue(3'000'000));
    ASSERT_EQ(g_prio.size(), 1u);
    EXPECT_GT(g_prio[0], 18u);
    EXPECT_EQ(proto_sim_task_priority, 1u);
}

TEST(RealTrackerPriority, AStampedCopyIsPreparedAboveTheMainLoop) {
    resetPrio();
    LORATracker t;
    t.startGrid();
    auto f = encryptedFrame();
    t.sendPacketBurst(f.data(), f.size(), 1, 0, 0, false, &prioSealer, kBinding);
    ASSERT_EQ(g_prio.size(), 1u);
    EXPECT_GT(g_prio[0], 18u) << "its stamp is an instant too";
    EXPECT_EQ(proto_sim_task_priority, 1u);
}

TEST(RealTrackerPriority, AFrameWithoutAnInstantIsPreparedAtTheLowPriority) {
    resetPrio();
    LORATracker t;   // no grid: nothing to stamp
    auto f = encryptedFrame();
    t.sendPacketBurst(f.data(), f.size(), 1, 0, 0, false, &prioSealer, kBinding);
    ASSERT_EQ(g_prio.size(), 1u);
    EXPECT_EQ(g_prio[0], 1u);
}

TEST(RealTrackerPriority, ADroppedCopyDoesNotLeaveThePriorityRaised) {
    resetPrio();
    g_seal.answer = false;
    LORATracker t;
    t.startGrid();
    auto f = encryptedFrame();
    lorahal::rec().on_call = [](const std::string &name) {
        if (name == "lora_receive") g_prio.push_back(proto_sim_task_priority);   // the gap's RX
    };
    t.sendPacketBurst(f.data(), f.size(), 2, 0, 0, false, &fakeSealer, kBinding);
    lorahal::rec().on_call = nullptr;
    ASSERT_FALSE(g_prio.empty()) << "the gap between the copies listened";
    for (UBaseType_t p : g_prio) EXPECT_EQ(p, 1u);
    EXPECT_EQ(proto_sim_task_priority, 1u);
}

TEST(RealTrackerPriority, ALaterCopyOfAPlacedBurstIsWaitedForAboveTheMainLoop) {
    resetPrio();
    LORATracker t;
    auto f = packedOperationFrame();
    proto_sim_on_block = [] { g_prio.push_back(proto_sim_task_priority); };
    t.sendPacketBurst(f.data(), f.size(), 2, 88, 3'010'000);
    proto_sim_on_block = nullptr;
    ASSERT_FALSE(g_prio.empty());
    EXPECT_GT(g_prio.front(), 18u);
    EXPECT_EQ(proto_sim_task_priority, 1u);
}

TEST(RealTrackerPriority, APlacedFrameIsWaitedForAboveTheMainLoop) {
    resetPrio();
    TxProbe t;
    t.init();
    ASSERT_TRUE(queueSealed(t, 4'000'000));
    ASSERT_FALSE(t.serviceTxQueue(3'000'000));
    proto_sim_on_block = [] { g_prio.push_back(proto_sim_task_priority); };
    t.waitForTxWork(3'000'000);
    proto_sim_on_block = nullptr;
    ASSERT_EQ(g_prio.size(), 1u);
    EXPECT_GT(g_prio[0], 18u) << "the wake-up for the instant preempts the main loop";
    // The pass after the wake-up that finds nothing due comes back down.
    ASSERT_FALSE(t.serviceTxQueue(3'500'000));
    EXPECT_EQ(proto_sim_task_priority, 1u);
}

TEST(RealTrackerPriority, AnIdleSendTaskWaitsAtTheLowPriority) {
    resetPrio();
    TxProbe t;
    t.init();
    proto_sim_on_block = [] { g_prio.push_back(proto_sim_task_priority); };
    t.waitForTxWork(3'000'000);
    proto_sim_on_block = nullptr;
    ASSERT_EQ(g_prio.size(), 1u);
    EXPECT_EQ(g_prio[0], 1u);
}

// Measured 2026-12-30 16:43:35: node 2's TimeSync, placed 1.3 s out, left 734 ms
// late behind node 1's warm-up START burst, accepted 130 ms after it.
TEST(RealTrackerBurstHold, AnUnplacedBurstLetsAnEarlierPlacedFrameGoOnItsInstant) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    DeferProbe t;
    t.init();
    t.startGrid();
    const int64_t a = t.gridAnchorUs();
    proto_sim_timer_set_now_us(a);
    auto frame = packedOperationFrame();
    TxPolicy one;
    one.copies      = 1;
    one.earliest_us = loratiming::fireInstantUs(t.nextT0ForSlotUs(1, a + 1'000'000), 0);
    ASSERT_TRUE(t.send(frame.data(), frame.size(), one));
    ASSERT_TRUE(t.send(frame.data(), frame.size(), TxPolicy{}));

    EXPECT_FALSE(t.serviceTxQueue(a)) << "the burst would be on the air at the mark";
    EXPECT_TRUE(lorahal::rec().packets.empty());
    proto_sim_timer_set_now_us(one.earliest_us - 15'000);
    ASSERT_TRUE(t.serviceTxQueue(one.earliest_us - 15'000));
    EXPECT_EQ(lorahal::rec().packets.size(), 1u) << "the placed copy first";
    ASSERT_TRUE(t.serviceTxQueue(one.earliest_us + 100'000));
    EXPECT_GT(lorahal::rec().packets.size(), 2u) << "then the burst";
}

TEST(RealTrackerBurstHold, AnUrgentBurstGoesNowAndDoesNotWaitOutAListenWindow) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    DeferProbe t;
    t.init();
    t.startGrid();
    const int64_t a = t.gridAnchorUs();
    proto_sim_timer_set_now_us(a);
    t.reserveListen(18, a, a + 3'000'000);
    auto frame = packedOperationFrame();
    TxPolicy one;
    one.copies      = 1;
    one.earliest_us = a + 500'000;
    ASSERT_TRUE(t.send(frame.data(), frame.size(), one));
    TxPolicy stop;
    stop.priority = 0;
    ASSERT_TRUE(t.send(frame.data(), frame.size(), stop));
    ASSERT_TRUE(t.serviceTxQueue(a));
    EXPECT_GT(lorahal::rec().packets.size(), 1u);
}

// ---------------------------------------------------------------------------
// A STOP queued while a burst is on the air goes into one of its gaps (review
// timing-2026-12-30 F2): it used to wait for the whole burst and the listen.
// In this harness a copy takes no air time and vTaskDelay no time; a stride
// under the fire busy-wait cap (46.875 ms) makes every copy hit its instant.
// ---------------------------------------------------------------------------
namespace {
constexpr uint32_t kShortStrideMs = 45;
constexpr int64_t  kBase = 10'000'000;

struct GapRig {
    DeferProbe t;
    GapRig() {
        lorahal::rec().reset();
        proto_sim_timer_reset();
        proto_sim_timer_set_now_us(kBase);
        t.init();
    }
    static TxPolicy urgent(int64_t in_us = 10'000) {
        TxPolicy p;
        p.copies      = 1;
        p.priority    = 0;
        p.urgent      = true;
        p.earliest_us = esp_timer_get_time() + in_us;
        return p;
    }
    void send(std::vector<uint8_t> f, const TxPolicy &p) { ASSERT_TRUE(t.send(f.data(), f.size(), p)); }
    // Queue a placed 5-copy burst, run `during` once its second copy has fired.
    void burst(const std::function<void()> &during) {
        TxPolicy b;
        b.copies      = 5;
        b.stride_ms   = kShortStrideMs;
        b.earliest_us = kBase + 100'000;
        send(tagged(0xAA), b);
        lorahal::rec().on_tx = [during](size_t n) { if (n == 2) during(); };
        proto_sim_timer_set_now_us(kBase + 90'000);   // copy 0 is within the prepare lead
        ASSERT_TRUE(t.serviceTxQueue(esp_timer_get_time()));
        while (t.serviceTxQueue(esp_timer_get_time())) {}
        lorahal::rec().on_tx = nullptr;
    }
    std::string order() const {
        std::string s;
        for (const auto &p : lorahal::rec().packets) s += p.front() == 0xAA ? 'b' : p.front() == 0x55 ? 'S' : '?';
        return s;
    }
};
}  // namespace

TEST(RealTrackerGap, AStopQueuedDuringABurstLeavesInTheNextGap) {
    GapRig r;
    int64_t wanted = 0;
    r.burst([&] {
        const TxPolicy s = GapRig::urgent();
        wanted = s.earliest_us;
        r.send(tagged(0x55), s);
    });
    ASSERT_EQ(r.order(), "bbSbbb");
    // The radio is triggered a fixed start-up time early, the same for every frame.
    const int64_t early = kBase + 100'000 - lorahal::rec().tx_us[0];
    ASSERT_TRUE(early >= 0 && early < 1'000) << early;
    EXPECT_EQ(lorahal::rec().tx_us[2], wanted - early) << "the STOP on its own instant";
    for (size_t k : {1u, 3u, 4u, 5u})
        EXPECT_EQ(lorahal::rec().tx_us[k] - lorahal::rec().tx_us[0], (int64_t) (k > 2 ? k - 1 : k) * 45'000)
            << "the burst keeps its geometry, copy " << k;
}

TEST(RealTrackerGap, AnImmediateFrameThatIsNotAStopWaitsForTheBurstToEnd) {
    GapRig r;
    r.burst([&] {
        TxPolicy p = GapRig::urgent();
        p.urgent   = false;
        r.send(tagged(0x55), p);
    });
    EXPECT_EQ(r.order(), "bbbbbS");
}

TEST(RealTrackerGap, AStopTooLongForTheGapWaitsAndTheBurstIsUntouched) {
    GapRig r;
    r.burst([&] { r.send(std::vector<uint8_t>(200, 0x55), GapRig::urgent()); });
    EXPECT_EQ(r.order(), "bbbbbS");
}

TEST(RealTrackerGap, ASupersededStopIsNotSentInTheGap) {
    GapRig r;
    r.burst([&] {
        TxPolicy a      = GapRig::urgent();
        a.supersede_key = 17;
        a.supersede_gen = 1;
        r.send(tagged(0x66), a);
        a.supersede_gen = 2;
        r.send(tagged(0x55), a);
    });
    EXPECT_EQ(r.order(), "bbSbbb");
}

TEST(RealTrackerGap, AnUnplacedBurstLetsAStopIntoItsGapToo) {
    GapRig r;
    r.send(tagged(0xAA), TxPolicy{});
    lorahal::rec().on_tx = [&](size_t n) { if (n == 2) r.send(tagged(0x55), GapRig::urgent()); };
    ASSERT_TRUE(r.t.serviceTxQueue(esp_timer_get_time()));
    EXPECT_EQ(r.order().substr(0, 4), "bbSb");
    EXPECT_EQ(lorahal::rec().packets.size(), 18u);
}

TEST(RealTrackerGap, TheListenAfterABurstEndsEarlyForAStopOnly) {
    GapRig r;
    EXPECT_FALSE(r.t.holdAfterBurst_(400)) << "nothing queued";
    r.send(tagged(0xAA), TxPolicy{});
    EXPECT_FALSE(r.t.holdAfterBurst_(400)) << "a burst can wait";
    TxPolicy later = GapRig::urgent(2'000'000);
    r.send(tagged(0x55), later);
    EXPECT_FALSE(r.t.holdAfterBurst_(400)) << "not due before the listen ends";
    r.send(tagged(0x55), GapRig::urgent());
    EXPECT_TRUE(r.t.holdAfterBurst_(400));
}

// ---------------------------------------------------------------------------
// The same gap with real air times and the 88 ms stride (review 2026-12-31 F1):
// copies take their time on air, delays take theirs, frames are wire v1.
// ---------------------------------------------------------------------------
namespace {
constexpr uint8_t  kBurstDst = 7, kStopDst = 9;
constexpr int64_t  kStrideUs = 88'000;

// `on_air` bytes once stamped; the STAMP extension is 6 of them.
std::vector<uint8_t> framed(uint8_t dst, size_t on_air) {
    return v1Frame(dst, 0, 42, macwire::Auth::None, std::vector<uint8_t>(on_air - 18, 0x11));
}

struct AirRig {
    DeferProbe t;
    int64_t first_end_us = 0;
    std::function<void(size_t)> during;
    AirRig() {
        lorahal::rec().reset();
        proto_sim_timer_reset();
        proto_sim_timer_set_now_us(kBase);
        t.init();
        t.startGrid();
        lorahal::rec().on_tx = [this](size_t n) {
            if (during) during(n);
            proto_sim_timer_advance_us(loratiming::downlinkTimeOnAirUs(
                (uint32_t) lorahal::rec().packets.back().size()));
            if (n == 1) first_end_us = esp_timer_get_time();
        };
        proto_sim_on_delay = [](TickType_t ms) { proto_sim_timer_advance_us((int64_t) ms * 1000); };
        // The shim's tick count starts at 0: the burst's copy 0 end.
        proto_sim_on_delay_until = [this](TickType_t wake_ms) {
            const int64_t at = first_end_us + (int64_t) wake_ms * 1000;
            if (at > esp_timer_get_time()) proto_sim_timer_set_now_us(at);
        };
    }
    ~AirRig() {
        lorahal::rec().on_tx = nullptr;
        proto_sim_on_delay = nullptr;
        proto_sim_on_delay_until = nullptr;
    }
    void send(std::vector<uint8_t> f, const TxPolicy &p) { ASSERT_TRUE(t.send(f.data(), f.size(), p)); }
    static TxPolicy stop() {
        TxPolicy p;
        p.copies     = 1;
        p.priority   = 0;
        p.urgent     = true;
        p.fire_stamp = true;
        return p;
    }
    // A 5-copy burst of `on_air` bytes (placed or not) with `s` queued during copy 1.
    void burst(size_t on_air, bool placed, const std::vector<uint8_t> &s) {
        TxPolicy b;
        b.copies     = 5;
        b.stride_ms  = 88;
        b.fire_stamp = true;
        if (placed) b.earliest_us = kBase + 100'000;
        send(framed(kBurstDst, on_air), b);
        during = [this, s](size_t n) { if (n == 2) send(s, stop()); };
        if (placed) proto_sim_timer_set_now_us(kBase + 90'000);
        ASSERT_TRUE(t.serviceTxQueue(esp_timer_get_time()));
        while (t.serviceTxQueue(esp_timer_get_time())) {}
    }
    std::string order() const {
        std::string o;
        for (const auto &p : lorahal::rec().packets) o += p[2] == kBurstDst ? 'b' : p[2] == kStopDst ? 'S' : '?';
        return o;
    }
    // Start-to-start spacing of burst copy `k` from copy 0.
    std::vector<int64_t> burstTimes() const {
        std::vector<int64_t> v;
        for (size_t i = 0; i < lorahal::rec().packets.size(); ++i)
            if (lorahal::rec().packets[i][2] == kBurstDst) v.push_back(lorahal::rec().tx_us[i]);
        return v;
    }
    bool stamped(size_t i) const { return (lorahal::rec().packets.at(i)[1] & macwire::kFlagStamped) != 0; }
};
}  // namespace

// The sizes on the air: a cover STOP is 45 B stamped (39 B as a gap copy), most
// burst frames 40-44 B, a GridSync up to 61 B. 70 B is close to the limit: the
// next copy is then released late and has to keep its instant all the same.
TEST(RealTrackerGapAir, AStopFitsBehindTheUsualFramesWhenPlaced) {
    for (size_t len : {44u, 45u, 57u, 61u, 70u}) {
        AirRig r;
        r.burst(len, true, framed(kStopDst, 45));
        ASSERT_EQ(r.order(), "bbSbbb") << len;
        const auto at = r.burstTimes();
        for (size_t k = 1; k < at.size(); ++k)
            EXPECT_EQ(at[k] - at[0], (int64_t) k * kStrideUs) << len << " copy " << k;
        EXPECT_FALSE(r.stamped(2)) << "a gap copy carries no stamp";
        EXPECT_TRUE(r.stamped(3)) << "the burst's own copies still do";
        // Off the air before the next copy starts.
        EXPECT_LT(lorahal::rec().tx_us[2] + loratiming::downlinkTimeOnAirUs(
                      (uint32_t) lorahal::rec().packets[2].size()),
                  lorahal::rec().tx_us[3]) << len;
    }
}

TEST(RealTrackerGapAir, AStopFitsBehindTheUsualFramesWhenUnplaced) {
    for (size_t len : {45u, 61u}) {
        AirRig r;
        r.burst(len, false, framed(kStopDst, 45));
        ASSERT_EQ(r.order(), "bbSbbb") << len;
        const auto at = r.burstTimes();
        for (size_t k = 2; k < at.size(); ++k)
            EXPECT_NEAR(at[k] - at[k - 1], kStrideUs, 1'000) << len << " copy " << k;
    }
}

TEST(RealTrackerGapAir, ALongFrameStillWaitsForTheBurstToEnd) {
    AirRig r;
    r.burst(95, true, framed(kStopDst, 45));
    EXPECT_EQ(r.order(), "bbbbbS");
}

// Late frames happen at startup, before a log reader is connected: each one is
// kept, logged, and logged again later.
namespace {
struct LateProbe : DeferProbe {
    using LORATracker::drainLateLog_;
    std::string drain() {
        testing::internal::CaptureStderr();
        drainLateLog_();
        return testing::internal::GetCapturedStderr();
    }
};
}  // namespace

TEST(RealTrackerLate, ALateFrameIsNamedAndNamedAgainLater) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(2'000'000);
    LateProbe t;
    t.init();
    t.startGrid();
    TxPolicy p;
    p.copies      = 1;
    p.earliest_us = 3'000'000;
    auto f = v1Frame(9, 0, 42, macwire::Auth::None, std::vector<uint8_t>(20, 0x11));
    ASSERT_TRUE(t.send(f.data(), f.size(), p));
    EXPECT_EQ(t.drain(), "") << "nothing late yet";
    proto_sim_timer_set_now_us(4'500'000);   // the channel was not free in time
    ASSERT_TRUE(t.serviceTxQueue(esp_timer_get_time()));

    const std::string first = t.drain();
    const std::string want = "late frame 1: to 9 port " + std::to_string((int) macwire::kPortApp) +
                             ", 1 x 32 B, due 3000 ms, queued 2000 ms, 1500000 us late";
    EXPECT_NE(first.find(want), std::string::npos) << first;
    EXPECT_EQ(t.drain(), "") << "once";
    proto_sim_timer_set_now_us(120'000'000);
    EXPECT_NE(t.drain().find(want), std::string::npos) << "again, for a reader that connected late";
    EXPECT_EQ(t.drain(), "");
}

TEST(RealTrackerLate, OnlyTheFirstOnesAreKept) {
    lorahal::rec().reset();
    proto_sim_timer_reset();
    proto_sim_timer_set_now_us(2'000'000);
    LateProbe t;
    t.init();
    auto f = v1Frame(9, 0, 42, macwire::Auth::None, std::vector<uint8_t>(20, 0x11));
    for (int i = 0; i < 12; ++i)
        t.sendPacketBurst(f.data(), f.size(), 1, 0, /*not_before_us=*/1'000'000, false);
    const std::string s = t.drain();
    EXPECT_NE(s.find("late frame 8:"), std::string::npos) << s;
    EXPECT_EQ(s.find("late frame 9:"), std::string::npos) << s;
}
