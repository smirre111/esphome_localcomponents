// ---------------------------------------------------------------------------
// THE REAL LoraInterface.cpp, COMPILED.
//
// §11b's last structural entry: "LoraInterface.cpp and frtosTasks.cpp are not
// compiled by the host suite at all (the CMake shims LoraInterface.h)". Two
// defects this year were invisible for exactly that reason — the uplink-aim
// call site went in untested, and a log line sitting inside the aimed critical
// path (3.5 ms of UART at 115200 baud, a quarter of the guard band) was caught
// by reading the diff rather than by any test. Every fix in that file was made
// blind.
//
// This target compiles it against the REAL driver header
// (components/lora/include/lora.h) with the driver IMPLEMENTATION replaced by a
// recorder — the arrangement the hub has had since real_lora_tracker landed.
// Using the real header rather than a paraphrase is the point: a signature that
// drifts is a build error here instead of a surprise on the roof.
//
// WHAT IS REACHABLE, AND WHAT IS NOT. init(), sendPacketBytes(),
// armNextRxWindow() and the accessors are ordinary methods and are driven
// directly.
//
// The receive task's body is reachable TOO, as of the extraction this file
// drove: serviceRxWindow / armTimedRxWindow /
// noteRxWindowSkipped / transmitOneQueuedFrame / beginCad were lifted out of
// loraRxTask's `for(;;)` without moving or reordering anything, exactly as
// CmdDispatcher::serviceTxCommand was lifted out of its own task loop. What
// the loop still owns is the blocking and the watchdog — two semaphore takes
// and a queue receive — and that is all it owns.
//
// STILL OUT OF REACH: frtosTasks.cpp, which is not compiled at all (it needs
// an ADC shim and the motor/battery task surface), and therefore the whole
// interrupt path — the DIO0/DIO1 handler, the TX_DONE branch that pairs with
// last_tx_len_, and the ISR timestamps every phase measurement rests on.
//
// AND ONE HONEST LIMIT ON WHAT IS REACHED. A test here can assert the ORDER
// of the radio operations and which branch ran; it cannot assert how long the
// critical path took. The log line that sat between the aimed instant and the
// CAD would still not be caught by anything below — what catches that is the
// comment now standing in its place, and a scope. Do not read this file as
// covering the aim's timing.
//
// The win already banked: THE PHY IS PINNED. Every constant in LoraTiming.h is
// derived from the spreading factor, the bandwidth, the coding rate and the
// CRC flag, and until this file compiled, nothing in either repository checked
// that the radio is programmed to the PHY the arithmetic assumes.
// ---------------------------------------------------------------------------

#include "WakeStamp.h"
#include "MotorPowerLocks.h"
#include "LoraInterface.h"
#include "lora_node_recorder.h"

#include "NodeClock.h"
#include "RadioMacPort.h"
#include "LoraTiming.h"
#include "TimedGrid.h"
#include "RxMovePolicy.h"

#include <lora.h>
#include <gtest/gtest.h>

#include <cstring>
#include <vector>

namespace {

// maxUplinkAimWaitUs() is protected — it is the transmit path's own business,
// and production reads it from inside the class. Subclassing to reach it keeps
// the production visibility honest rather than widening it for a test.
struct Probe : LoraInterface {
    Probe(portMUX_TYPE &m, portMUX_TYPE &b) : LoraInterface(m, b) {}
    using LoraInterface::maxUplinkAimWaitUs;
    // ArmSource decides whether an opened window counts as a MARK, which is
    // what WMR is computed from and therefore what demotion turns on. It is
    // protected because only the arming path may set it; a test has to be able
    // to say which mechanism armed this window.
    using LoraInterface::ArmSource;
    using LoraInterface::arm_source_;
    // Whether a one-shot is in use, and whether it has fired: together they say
    // if a task wake belongs to the armed window or to a stale periodic tick.
    using LoraInterface::grid_timer_running_;
    using LoraInterface::grid_arm_fire_us_;
};

struct Iface : public ::testing::Test {
    portMUX_TYPE  motorMux{};
    portMUX_TYPE  buttonMux{};
    Probe         lif{motorMux, buttonMux};

    void SetUp() override { loranode::rec().reset(); }

    const loranode::Recorder &r() const { return loranode::rec(); }
};

}  // namespace

// ---------------------------------------------------------------------------
// The PHY the whole design is derived from
// ---------------------------------------------------------------------------

TEST_F(Iface, InitProgramsThePhyLoraTimingAssumes) {
    // T_sym = 2^SF / BW, and every window, guard and symbol count in the design
    // falls out of it. If the radio is set to a different SF or bandwidth than
    // LoraTiming.h believes, every instant in the system is wrong by a ratio —
    // and nothing would have said so.
    lif.init();

    EXPECT_EQ(r().sf, (int) loratiming::kSpreadingFactor);
    EXPECT_EQ(r().bw, (long) loratiming::kBandwidthHz);
    EXPECT_EQ(r().cr_denom, (int) loratiming::kCodingRateDenom);
    EXPECT_EQ(r().preamble_len, (long) loratiming::kDownlinkPreambleSymbols)
        << "the node receives downlinks: its receiver is set for their longer preamble";
    EXPECT_EQ(r().crc_on, loratiming::kCrcOn)
        << "the CRC contributes 16 bits to the symbol count; a radio with it "
           "off makes every frame shorter than the arithmetic says";
}

TEST_F(Iface, TheProgrammedPhyReproducesTheDesignsOwnSymbolTime) {
    // Not a restatement of the constants: the check is that the numbers the
    // radio was GIVEN, put back through the design's own formula, produce the
    // 256 us symbol the static_asserts pin.
    lif.init();
    ASSERT_GT(r().bw, 0);

    const uint32_t t_sym_us =
        (uint32_t) ((1ull << r().sf) * 1000000ull / (uint64_t) r().bw);
    EXPECT_EQ(t_sym_us, loratiming::kSymbolUs);
    EXPECT_EQ(t_sym_us, 256u);
}

TEST_F(Iface, InitLeavesTheRadioAsleepWithInterruptsCleared) {
    // The state the RX path expects to start from. A radio left in continuous
    // receive here would burn the battery figure the whole mode rests on, and
    // stale interrupt flags are read as an event that already happened.
    lif.init();

    EXPECT_EQ(r().count("lora_clearInterrupts"), 1u);
    EXPECT_GE(r().count("lora_sleep"), 1u);
    EXPECT_GT(r().indexOf("lora_sleep"), r().indexOf("lora_clearInterrupts"))
        << "clear first, then sleep: sleeping on stale flags leaves an event "
           "waiting that never happened";
}

TEST_F(Iface, InitMapsDio1ToRxTimeoutWhichIsWhatEndsAWindow) {
    // DIO1 is how the node learns a window closed EMPTY — the only place
    // noteMarkMissed comes from, and therefore the only path to demotion. If
    // DIO1 were mapped to anything else, a node would never demote and its own
    // diagnostics would report a healthy link.
    lif.init();
    EXPECT_EQ(r().dio_mode[1], (uint8_t) LORA_IRQ_DIO1_RXTIMEOUT);
}

// ---------------------------------------------------------------------------
// Transmit
// ---------------------------------------------------------------------------

TEST_F(Iface, SendPacketBytesPutsExactlyThoseBytesOnTheAir) {
    // The FIFO fill was once one SPI transaction PER BYTE, each with its own
    // mutex acquisition, sitting between the decision to send and the radio
    // firing. What a test can hold it to is that the bytes arrive intact and
    // that a frame is actually closed.
    const uint8_t frame[] = {0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x02, 0x03};
    lif.sendPacketBytes(const_cast<uint8_t *>(frame), (int) sizeof(frame));

    ASSERT_EQ(r().packets.size(), 1u) << "one frame, closed";
    EXPECT_EQ(r().packets[0],
              std::vector<uint8_t>(frame, frame + sizeof(frame)));
}

TEST_F(Iface, TheTransmitLengthIsTheTaskLoopsToRecordNotThisMethods) {
    // A BOUNDARY MARKER, and the honest shape of what this target reaches so
    // far. My first draft of this test asserted lastTxLen() after
    // sendPacketBytes() and failed — correctly, because the method does not set
    // it. The task loop does, at the call site (`this->last_tx_len_ =
    // len_sent`).
    //
    // That split is deliberate and load-bearing. C2 places the node's receive
    // windows from T0_uplink = t_txdone - n_sym(len)*T_sym, so the LENGTH has
    // to travel from the send site to the TX_DONE handler. It used to be
    // recovered from the driver instead, where lora_lastTxDoneUs() is 0 forever
    // on the async path — so the windows were anchored to the CAD-done edge,
    // early by the frame's whole air time, 42 to 95 ms against a 29.44 ms
    // window. The node slept believing it had listened.
    //
    // So this pins the contract as it stands and marks where coverage ends.
    // The loop that records the length is no longer the obstacle — its body is
    // transmitOneQueuedFrame() now, and the tests below drive it — but the
    // TX_DONE handler that READS the length lives in frtosTasks.cpp, which is
    // still not compiled. The pairing is therefore still unverified end to end.
    const uint8_t frame[25] = {0};
    lif.sendPacketBytes(const_cast<uint8_t *>(frame), (int) sizeof(frame));

    ASSERT_EQ(r().packets.size(), 1u) << "the frame did go out";
    EXPECT_EQ(lif.lastTxLen(), 0)
        << "sendPacketBytes must NOT claim to have recorded the length — the "
           "task loop owns that, and a method that set it here would hide which "
           "of the two the TX_DONE handler is actually reading";
}

// ---------------------------------------------------------------------------
// The aim bound, now that the file it lives in is compiled
// ---------------------------------------------------------------------------

TEST_F(Iface, TheUplinkAimBoundIsTheBackoffItReplaces) {
    // maxUplinkAimWaitUs() is the bound the aimed uplink may wait for its mark,
    // and the only honest value is the delay the waiting REPLACES. It is
    // derived from the same member the random backoff uses so the two cannot
    // drift — and this is the first test able to read it at all, because the
    // header it lives in was shimmed away until now.
    //
    // The backoff is slotDurationMs + slotDurationMs * (esp_random() % 10), so
    // its worst case is ten slots.
    EXPECT_EQ(lif.maxUplinkAimWaitUs(),
              (int64_t) lif.rxWindowPeriodMs() * 0 + 290000)
        << "29 ms x 10, from roundDurationMs / (rxSlotsPerRound * "
           "txSlotsPerRound)";
    EXPECT_LT(lif.maxUplinkAimWaitUs(), (int64_t) timedgrid::kRoundUs)
        << "and below one round, so an aimed frame can never sit waiting for a "
           "later round";
}

// ---------------------------------------------------------------------------
// The receive task's body, now that it is callable
//
// Each test below drives one of the methods lifted out of loraRxTask. What
// they are worth is that until this extraction, NOTHING checked that a window
// is opened with the right six register writes in the right order, or which of
// the transmit retry paths returns the buffer to the pool — and both have a
// failure mode that is silent on both ends of the link.
// ---------------------------------------------------------------------------

TEST_F(Iface, ATimedWindowIsOpenedWithTheWritesInOrder) {
    // A window is not "the radio is listening"; it is this exact sequence. Get
    // the order wrong and the failure is silent: arming before the DIO map is
    // written means the first edge is reported against the previous mapping,
    // and clearing interrupts AFTER the receive starts discards the event the
    // window was opened for.
    lif.armTimedRxWindow();

    const size_t idle = r().indexOf("lora_idle");
    const size_t dio  = r().indexOf("lora_setInterruptMode");
    const size_t pre  = r().indexOf("lora_setPreambleLength");
    const size_t clr  = r().indexOf("lora_clearInterrupts");
    const size_t rx   = r().indexOf("lora_rxContinuous");

    ASSERT_LT(rx, r().calls.size()) << "the window must actually open";
    EXPECT_LT(idle, dio)    << "idle before remapping DIO";
    EXPECT_LT(dio, pre);
    EXPECT_LT(pre, clr);
    EXPECT_LT(clr, rx)
        << "clear the flags BEFORE listening, or the window's own first edge "
           "is thrown away with the stale ones";

    EXPECT_EQ(r().dio_mode[0], (uint8_t) LORA_IRQ_DIO0_RXDONE)
        << "DIO0 must report RX_DONE for a receive window — left on CADDONE "
           "from a transmit, the window cannot hear a frame at all";
}

extern "C" uint64_t proto_sim_timer_last_once_us;   // esp_idf_stubs.c

TEST_F(Iface, TheWindowIsClosedExactlyAsWideAsTheGuardBandAssumes) {
    // The one timing Mode B's geometry depends on. G = (W - T_detect)/2 is
    // computed from kWindowUs in TimedGrid.h, and since the modem runs no symbol
    // timeout any more, the node's own one-shot is what makes W true. Armed for
    // anything else, every guard band in the design is wrong by half the
    // difference — and a node would look like it was merely unlucky.
    lif.setupRXPollingTimer();
    proto_sim_timer_last_once_us = 0;
    lif.armTimedRxWindow();

    EXPECT_EQ(proto_sim_timer_last_once_us, (uint64_t) timedgrid::kWindowUs);
    EXPECT_EQ(timedgrid::kGuardUs, (timedgrid::kWindowUs - timedgrid::kDetectUs) / 2);
}

TEST_F(Iface, TheDefaultWindowIsContinuous) {
    // What every deployed node runs; only CONFIG_BLINDS_RX_WINDOW_SINGLE changes it.
    EXPECT_EQ(lif.rxWindowKind(), LoraInterface::RxWindowKind::Continuous);
}

TEST_F(Iface, TheRxSingleComparisonBuildOpensTheOldWindow) {
    // CONFIG_BLINDS_RX_WINDOW_SINGLE: the window of fw 1.0.83-1.0.89, for a 1:1 bench
    // comparison. The modem's symbol timeout is its width, and no timer closes it.
    lif.setupRXPollingTimer();
    proto_sim_timer_last_once_us = 0;
    lif.setRxWindowKind(LoraInterface::RxWindowKind::Single);
    lif.armTimedRxWindow();

    EXPECT_EQ(r().count("lora_rxSingle"), 1u);
    EXPECT_EQ(r().count("lora_rxContinuous"), 0u);
    EXPECT_EQ(r().sym_timeout, (uint16_t) timedgrid::kSymbolTimeoutSymbols);
    EXPECT_EQ((uint32_t) r().sym_timeout * loratiming::kSymbolUs, timedgrid::kWindowUs);
    EXPECT_EQ(proto_sim_timer_last_once_us, 0u) << "the modem closes this window, not a timer";
    EXPECT_LT(r().indexOf("lora_setSymbolTimeout"), r().indexOf("lora_clearInterrupts"));
    EXPECT_LT(r().indexOf("lora_clearInterrupts"), r().indexOf("lora_rxSingle"));
}

TEST_F(Iface, ASkippedWindowIsCountedAndTouchesNoRadioRegister) {
    // The radio was busy for the whole 700 ms, so this window never opened.
    // Two things must be true, and the second is the subtle one: the skip is
    // COUNTED (an unarmed window is invisible to WMR by construction, because
    // noteMarkArmed is what opens a mark), and the radio is left completely
    // alone — a half-armed window here would be worse than no window, since it
    // would interrupt whatever was actually using the radio.
    EXPECT_EQ(lif.rxBusySkips(), 0u);

    lif.noteRxWindowSkipped();
    lif.noteRxWindowSkipped();

    EXPECT_EQ(lif.rxBusySkips(), 2u);
    EXPECT_TRUE(r().calls.empty())
        << "a window that never opened must not have touched the radio";
}

// ---------------------------------------------------------------------------
// The transmit body
// ---------------------------------------------------------------------------

namespace {

// Push one frame into the transmit queue the way production does — a pooled
// buffer, by pointer — and hand back what the pool had free beforehand so a
// test can prove the buffer came back.
struct Queued {
    LoraInterface::rx_buffer_t *buf;
    UBaseType_t                 free_before;
};

Queued queueOneFrame(Probe &lif, const uint8_t *bytes, int len) {
    const UBaseType_t free_before =
        uxQueueMessagesWaiting(lif.tx_memory_pool.free_buffer_queue);
    LoraInterface::rx_buffer_t *buf = lif.get_free_tx_buffer(0);
    EXPECT_NE(buf, nullptr);
    if (buf) {
        memcpy(buf->data, bytes, (size_t) len);
        buf->length = len;
        buf->tx_class = TxClass::Fixed;
        EXPECT_EQ(xQueueSend(lif.tx_memory_pool.data_queue, &buf, 0), pdTRUE);
    }
    return Queued{buf, free_before};
}

// Answer every CAD with `busy`, from inside lora_cad() — where the real
// CAD-DONE interrupt posts it, and the only place production has not just
// wiped the queue. NOTE the type: lora_cad_queue_ is created with a ONE-BYTE
// item size while the consumer reads into an int, so the answer must be a
// uint8_t. That mismatch is pre-existing and works only because the ESP32 is
// little-endian and the int's upper bytes are zero; writing an int here would
// queue three bytes of nothing.
void answerCadWith(Probe &lif, uint8_t detected) {
    loranode::rec().on_cad = [&lif, detected]() {
        uint8_t v = detected;
        xQueueSend(lif.lora_cad_queue_, &v, 0);
    };
}

}  // namespace

TEST_F(Iface, AnEmptyTransmitQueueIsNotATransmit) {
    EXPECT_FALSE(lif.transmitOneQueuedFrame());
    EXPECT_TRUE(r().calls.empty())
        << "nothing queued must mean the radio is never touched — this runs "
           "every pass of the receive task";
}

TEST_F(Iface, AClearChannelSendsTheFrameAndReturnsTheBuffer) {
    const uint8_t frame[] = {0x11, 0x22, 0x33, 0x44};
    const Queued q = queueOneFrame(lif, frame, (int) sizeof(frame));
    answerCadWith(lif, 0 /* channel free */);

    EXPECT_TRUE(lif.transmitOneQueuedFrame());

    ASSERT_EQ(r().packets.size(), 1u);
    EXPECT_EQ(r().packets[0], std::vector<uint8_t>(frame, frame + sizeof(frame)));
    EXPECT_EQ(r().count("lora_cad"), 1u) << "one CAD, one send";
    EXPECT_EQ(lif.lastTxLen(), (int) sizeof(frame))
        << "the length the TX_DONE handler recovers T0_uplink from is recorded "
           "HERE, at the call site, not by sendPacketBytes";
    EXPECT_EQ(uxQueueMessagesWaiting(lif.tx_memory_pool.free_buffer_queue),
              q.free_before);
}

TEST_F(Iface, ABusyChannelSendsNothingAndStillReturnsTheBuffer) {
    // The leak this asserts was real: the buffer used to be returned only on
    // the success path, so sustained channel contention starved the five-entry
    // TX pool until a reboot. Nothing could reach the code to say so.
    const uint8_t frame[] = {0xAA, 0xBB};
    const Queued q = queueOneFrame(lif, frame, (int) sizeof(frame));
    answerCadWith(lif, 1 /* channel busy, every time */);

    EXPECT_TRUE(lif.transmitOneQueuedFrame())
        << "a frame WAS dequeued — the return value says that, not that it was "
           "sent, so an exhausted retry loop cannot read as an empty queue";

    EXPECT_TRUE(r().packets.empty()) << "CAD is the collision backstop";
    EXPECT_EQ(r().count("lora_cad"), 5u) << "max_retries";
    EXPECT_EQ(lif.lastTxLen(), 0) << "nothing went out, so no length to carry";
    EXPECT_EQ(uxQueueMessagesWaiting(lif.tx_memory_pool.free_buffer_queue),
              q.free_before)
        << "the buffer must come back on the exhausted path too, or the pool "
           "drains one frame at a time under contention";
}

TEST_F(Iface, NoCadAnswerAtAllAbandonsTheFrameWithoutSendingIt) {
    // F-32: the receive is bounded at 2 s so a radio that never reports CAD
    // done cannot hold the radio semaphore forever. On timeout the retry is
    // counted and the semaphore released; after max_retries the frame is
    // abandoned. What must NOT happen is a send on no answer.
    const uint8_t frame[] = {0x01};
    const Queued q = queueOneFrame(lif, frame, (int) sizeof(frame));
    loranode::rec().on_cad = nullptr;   // the radio says nothing

    EXPECT_TRUE(lif.transmitOneQueuedFrame());

    EXPECT_TRUE(r().packets.empty());
    EXPECT_EQ(r().count("lora_cad"), 5u);
    EXPECT_EQ(uxQueueMessagesWaiting(lif.tx_memory_pool.free_buffer_queue),
              q.free_before);
}

TEST_F(Iface, AStaleCadAnswerIsNotConsumedAsThisCadsAnswer) {
    // THE REGRESSION THIS EXTRACTION WAS WORTH DOING FOR.
    //
    // The CAD receive abandons its answer after 2 s; that answer stays queued.
    // If the queue is not reset immediately before lora_cad(), the next CAD
    // consumes it — a "channel free" from a second ago, decided when the
    // channel was in fact free, applied to a moment when it is not. The node
    // then transmits into a running 17-copy burst, which is the exact collision
    // CAD exists to prevent, and both ends log success.
    //
    // So: leave a stale FREE in the queue, and have the radio report BUSY for
    // this CAD. With the reset, the stale answer is gone and nothing goes out.
    // Delete the xQueueReset in beginCad() and this test transmits.
    const uint8_t frame[] = {0x77, 0x88};
    const Queued q = queueOneFrame(lif, frame, (int) sizeof(frame));

    uint8_t stale_free = 0;
    ASSERT_EQ(xQueueSend(lif.lora_cad_queue_, &stale_free, 0), pdTRUE);
    answerCadWith(lif, 1 /* the channel is busy NOW */);

    EXPECT_TRUE(lif.transmitOneQueuedFrame());

    EXPECT_TRUE(r().packets.empty())
        << "a stale 'channel free' was consumed as this CAD's answer — the "
           "node just transmitted into a burst";
    EXPECT_EQ(uxQueueMessagesWaiting(lif.tx_memory_pool.free_buffer_queue),
              q.free_before);
}

TEST_F(Iface, TheCadSetupHappensInAnOrderThatMakesTheAnswerThisCads) {
    // beginCad's whole job, stated as a sequence: leave whatever mode the radio
    // was in, point DIO0 at CAD_DONE, THEN drop any older answer, and only then
    // start the CAD. A reset placed after lora_cad() would race the interrupt
    // and discard the real answer; a reset before the DIO remap would leave a
    // window's RX_DONE to be read as a CAD result.
    lif.beginCad();

    const size_t idle = r().indexOf("lora_idle");
    const size_t dio  = r().indexOf("lora_setInterruptMode");
    const size_t cad  = r().indexOf("lora_cad");

    ASSERT_LT(cad, r().calls.size());
    EXPECT_LT(idle, dio);
    EXPECT_LT(dio, cad);
    EXPECT_EQ(r().dio_mode[0], (uint8_t) LORA_IRQ_DIO0_CADDONE);
    EXPECT_EQ(r().dio_mode[1], (uint8_t) LORA_IRQ_DIO1_RXTIMEOUT);

    // The reset is not a recorded radio call — it is a queue operation — so
    // what a test can hold it to is the observable consequence, which is the
    // previous test. This one pins the register order the reset sits inside.
    EXPECT_EQ(uxQueueMessagesWaiting(lif.lora_cad_queue_), 0u)
        << "no answer was posted, and none was left over";
}

TEST_F(Iface, ServicingAWindowOpensTheFreeRunningWindow) {
    // serviceRxWindow is the loop's one call for the receive half: take the
    // radio mutex, then open the kind of window the mode asks for. The busy
    // branch is unreachable through it on a harness whose xSemaphoreTake always
    // succeeds — which is exactly why noteRxWindowSkipped is callable alone.
    lif.serviceRxWindow();
    EXPECT_EQ(r().count("lora_rxContinuous"), 1u);
    EXPECT_EQ(r().count("lora_receive"), 0u);
    EXPECT_EQ(lif.rxBusySkips(), 0u);
}

// ---------------------------------------------------------------------------
// A stale periodic tick while a one-shot is armed
//
// Measured 2026-09-14, node 2 in Mode C: beacon TxDone 2027 ms, Class A
// one-shot armed 2127 ms, "Class A RX1: empty (timeout)" at 2167 ms. A tick
// the periodic timer left in the semaphore before armNextRxWindow stopped it
// opened a window 140 ms after TxDone; it was booked as RX1, and the real RX1
// — which caught the reply at T0_uplink + 1 018 654 us — was booked as RX2.
// ---------------------------------------------------------------------------

TEST_F(Iface, AStaleTickDoesNotOpenAWindowWhileAClassAOneShotIsPending) {
    lif.arm_source_         = Probe::ArmSource::ClassA;
    lif.grid_timer_running_ = true;
    lif.grid_arm_fire_us_   = 0;   // armed, not fired

    lif.serviceRxWindow();

    EXPECT_EQ(r().count("lora_rxContinuous"), 0u)
        << "a wake the one-shot did not cause must not open a window";
    EXPECT_FALSE(lif.takeClassAWindowOpen())
        << "and nothing may be booked against the Class A sequence";
    EXPECT_EQ(lif.staleTicksSkipped(), 1u);
}

TEST_F(Iface, TheFiredClassAOneShotOpensExactlyOneClassAWindow) {
    lif.arm_source_         = Probe::ArmSource::ClassA;
    lif.grid_timer_running_ = true;
    lif.grid_arm_fire_us_   = 2913000;   // the one-shot fired

    lif.serviceRxWindow();

    EXPECT_EQ(r().count("lora_rxContinuous"), 1u);
    EXPECT_TRUE(lif.takeClassAWindowOpen()) << "this window IS the Class A window";
    EXPECT_FALSE(lif.takeClassAWindowOpen()) << "and reports one outcome only";
    EXPECT_EQ(lif.staleTicksSkipped(), 0u);
}

TEST_F(Iface, AModeAPeriodicTickStillOpensAWindowNotBookedAsClassA) {
    lif.arm_source_         = Probe::ArmSource::None;
    lif.grid_timer_running_ = false;
    lif.grid_arm_fire_us_   = 0;

    lif.serviceRxWindow();

    EXPECT_EQ(r().count("lora_rxContinuous"), 1u) << "the free-running window is unchanged";
    EXPECT_FALSE(lif.takeClassAWindowOpen())
        << "a free-running window is never a Class A window";
    EXPECT_EQ(lif.staleTicksSkipped(), 0u);
}

TEST_F(Iface, AStaleTickIsSkippedWhenModeBGridArmingIsPendingToo) {
    // Same shared one-shot, same stale tick: an off-grid window counted as an
    // armed mark would make WMR measure the periodic timer.
    lif.arm_source_         = Probe::ArmSource::Grid;
    lif.grid_timer_running_ = true;
    lif.grid_arm_fire_us_   = 0;

    lif.serviceRxWindow();

    EXPECT_EQ(r().count("lora_rxContinuous"), 0u);
    EXPECT_EQ(lif.staleTicksSkipped(), 1u);
}

// ---------------------------------------------------------------------------
// U-2: the radio-busy skip, and what a failed transmit does to a drift test
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// The power check's radio half: on-times the currents multiply
// ---------------------------------------------------------------------------

TEST_F(Iface, AWindowCountsExactlyTheTimeTheReceiverListened) {
    // Requested 2026-09-14 once Mode B worked: RF duty cycle per operating phase.
    proto_sim_timer_set_now_us(10'000'000);
    lif.arm_source_         = Probe::ArmSource::None;
    lif.grid_timer_running_ = false;
    lif.serviceRxWindow();                       // a free-running window opens
    ASSERT_EQ(r().count("lora_rxContinuous"), 1u);

    proto_sim_timer_advance_us((int64_t) timedgrid::kWindowUs);   // it times out
    lif.noteRadioSlept();
    const auto d = lif.radioDuty();
    EXPECT_NEAR((double) d.rx_on_us, (double) timedgrid::kWindowUs, 200.0)
        << "one symbol-timeout window of receive";

    lif.noteRadioSlept();   // a second sleep with nothing open adds nothing
    EXPECT_EQ(lif.radioDuty().rx_on_us, d.rx_on_us);
}

TEST_F(Iface, ATransmitCountsItsTimeOnAirAndACadIsCounted) {
    const uint8_t frame[60] = {0};
    lif.sendPacketBytes(const_cast<uint8_t *>(frame), (int) sizeof(frame));
    EXPECT_EQ(lif.radioDuty().tx_air_us, (int64_t) loratiming::uplinkTimeOnAirUs(60))
        << "time on air from the pinned PHY, per frame";

    lif.beginCad();
    EXPECT_EQ(lif.radioDuty().cads, 1u);
}

TEST_F(Iface, AWindowTheRadioNeverClosedIsRecoveredNotLeftDeaf) {
    // Measured 2026-09-15 on node 2 (fw 1.0.84): a window whose RxTimeout never
    // came held the radio semaphore for 15 minutes; every later pass was "radio
    // busy" and the node heard nothing.
    proto_sim_timer_set_now_us(30'000'000);
    lif.arm_source_         = Probe::ArmSource::None;
    lif.grid_timer_running_ = false;
    lif.serviceRxWindow();                          // a window opens and never closes
    ASSERT_EQ(r().count("lora_rxContinuous"), 1u);

    loranode::rec().reset();
    proto_sim_timer_advance_us(100'000);            // 100 ms: an ordinary busy radio
    lif.noteRxWindowSkipped();
    EXPECT_EQ(r().count("lora_sleep"), 0u) << "a window this young is not stuck";
    EXPECT_EQ(lif.stuckWindowsRecovered(), 0u);

    proto_sim_timer_advance_us(2'000'000);          // long past any frame
    lif.noteRxWindowSkipped();
    EXPECT_GE(r().count("lora_sleep"), 1u) << "closed, so the next window can open";
    EXPECT_EQ(lif.stuckWindowsRecovered(), 1u);
}

TEST_F(Iface, ATransmitHoldingTheRadioIsNotTakenForAStuckWindow) {
    proto_sim_timer_set_now_us(40'000'000);
    lif.arm_source_         = Probe::ArmSource::None;
    lif.grid_timer_running_ = false;
    lif.serviceRxWindow();
    const uint8_t frame[30] = {0};
    lif.sendPacketBytes(const_cast<uint8_t *>(frame), (int) sizeof(frame));   // radio now transmitting
    loranode::rec().reset();
    proto_sim_timer_advance_us(2'000'000);
    lif.noteRxWindowSkipped();
    EXPECT_EQ(lif.stuckWindowsRecovered(), 0u) << "the radio is not receiving: leave it alone";
    EXPECT_EQ(r().count("lora_sleep"), 0u);
}

TEST_F(Iface, AWindowAfterATransmitListensForTheDownlinkPreamble) {
    // The node transmits the 8-symbol uplink preamble and receives the 12-symbol
    // downlink one (LoraTiming.h, 2026-09-15). The register is shared, so every
    // receive must set it back: a window left at 8 would be listening for a
    // shorter preamble than the hub now sends.
    const uint8_t frame[40] = {0};
    lif.sendPacketBytes(const_cast<uint8_t *>(frame), (int) sizeof(frame));
    ASSERT_EQ(r().preamble_len, (long) loratiming::kUplinkPreambleSymbols)
        << "precondition: a transmit programs the uplink preamble";

    proto_sim_timer_set_now_us(20'000'000);
    lif.arm_source_         = Probe::ArmSource::None;
    lif.grid_timer_running_ = false;
    lif.serviceRxWindow();
    ASSERT_GE(r().count("lora_rxContinuous"), 1u);
    EXPECT_EQ(r().preamble_len, (long) loratiming::kDownlinkPreambleSymbols);
}

TEST_F(Iface, AReArmRequestIsAStaleWakeThatOpensNoWindow) {
    // requestRearm wakes the receive task while a one-shot is armed and has not
    // fired. That wake must only bring the task round to re-arm — never open a
    // window at an instant nobody chose.
    lif.requestRearm();
    EXPECT_EQ(lif.rearmRequests(), 1u);

    lif.arm_source_         = Probe::ArmSource::Grid;
    lif.grid_timer_running_ = true;
    lif.grid_arm_fire_us_   = 0;   // armed, not fired
    lif.serviceRxWindow();
    EXPECT_EQ(r().count("lora_rxContinuous"), 0u);
    EXPECT_EQ(lif.staleTicksSkipped(), 1u);
}

TEST_F(Iface, TheSkipWarningIsThrottledButTheCountIsNot) {
    // The log line fires per PASS — every rxIntervalMs, so about twice a second
    // — and whatever wedges the radio mutex wedges it for a while. Unthrottled
    // it buried every other line the node emits while the interesting event
    // was scrolling past, and at 115200 baud each line costs ~3.5 ms of UART,
    // which is a term in the very arm residual this path exists to diagnose.
    //
    // The COUNT must stay exact regardless: it is the payload, and it is what
    // travels on PhaseReport.
    ::testing::internal::CaptureStderr();
    for (int i = 0; i < 40; ++i) lif.noteRxWindowSkipped();
    const std::string logged = ::testing::internal::GetCapturedStderr();

    EXPECT_EQ(lif.rxBusySkips(), 40u) << "every skip counts";

    size_t lines = 0;
    for (size_t at = logged.find("RX window skipped");
         at != std::string::npos;
         at = logged.find("RX window skipped", at + 1))
        ++lines;
    EXPECT_EQ(lines, 4u)
        << "first three, then every 32nd — not forty lines of the same fact";
}

// ---------------------------------------------------------------------------
// Sense modes and the slotted retry (fw 1.1.86)
// ---------------------------------------------------------------------------
namespace {
struct FakeMac : RadioMacPort {
    chansense::Mode mode{chansense::Mode::CadRssi};
    int64_t not_before{0}, round{0};
    RxBuffer *get_free_buffer(TickType_t) override { return nullptr; }
    esp_err_t submit_rx_buffer(RxBuffer *) override { return ESP_OK; }
    int armed = 0, missed = 0;
    void noteMarkArmed(uint8_t) override { armed++; }
    void noteMarkMissed(uint8_t) override { missed++; }
    void noteFrameDetected(bool) override {}
    void noteClassAWindowResult(bool, int64_t) override {}
    void noteUplinkSent(int64_t, uint32_t) override {}
    BenchDiagSink *benchDiag() override { return nullptr; }
    void onArmingPass() override {}
    bool markWindowOpen() const override { return false; }
    bool timedRxActive() const override { return false; }
    bool timedRxEnabled() const override { return false; }
    gridstate::State gridSnapshot() const override { return gridstate::State{}; }
    int64_t nextArmDelayUs(int64_t, int64_t, gridstate::WindowKind &, int64_t, int64_t *) const override { return 0; }
    // 0: not aimed. Otherwise the check starts this long after it was asked for.
    int64_t aim_in_us{0};
    int64_t aimed_at{0};
    int64_t uplinkCadStartUs(int64_t now_us, int64_t) override
    {
        return this->aim_in_us == 0 ? 0 : (this->aimed_at = now_us + this->aim_in_us);
    }
    int64_t getBurstEndUs() const override { return 0; }
    int64_t getReplyNotBeforeUs() const override { return this->not_before; }
    int64_t getReplyRoundUs() const override { return this->round; }
    chansense::Mode channelSenseMode() const override { return this->mode; }
    bool ack_due{false};
    unsigned acks_dequeued{0};
    std::vector<UplinkOrigin> requeued;
    bool groupAckDue() const override { return this->ack_due; }
    void noteGroupAckDequeued() override { ++this->acks_dequeued; this->ack_due = false; }
    void requeueUplink(const UplinkOrigin &o) override { this->requeued.push_back(o); }
    bool classAActive() const override { return false; }
    void classAPendingWindow(int64_t *, int64_t *) const override {}
};
const uint8_t kSenseFrame[] = {0x11, 0x22};
}  // namespace

TEST_F(Iface, TheCadOnlyModeNeverReadsTheRssi) {
    FakeMac mac; mac.mode = chansense::Mode::Cad;
    lif.setCmdDispatcher(&mac);
    queueOneFrame(lif, kSenseFrame, 2);
    answerCadWith(lif, 0);
    EXPECT_TRUE(lif.transmitOneQueuedFrame());
    EXPECT_EQ(r().packets.size(), 1u);
    EXPECT_EQ(r().count("lora_cad"), 1u);
    EXPECT_EQ(r().count("lora_current_rssi"), 0u);
}

TEST_F(Iface, TheRssiOnlyModeRunsNoCadAndHoldsABusyChannelTwiceThenSends) {
    FakeMac mac; mac.mode = chansense::Mode::Rssi;
    lif.setCmdDispatcher(&mac);
    queueOneFrame(lif, kSenseFrame, 2);
    EXPECT_TRUE(lif.transmitOneQueuedFrame());          // quiet: sets the noise floor
    ASSERT_EQ(r().packets.size(), 1u);
    EXPECT_EQ(r().count("lora_cad"), 0u);
    EXPECT_EQ(r().count("lora_current_rssi"), (size_t) chansense::kSamples);

    loranode::rec().rssi_dbm = -50;                      // something on the air
    queueOneFrame(lif, kSenseFrame, 2);
    EXPECT_TRUE(lif.transmitOneQueuedFrame());
    EXPECT_EQ(r().packets.size(), 2u) << "the gate never starves a frame";
    EXPECT_EQ(r().count("lora_cad"), 0u);
    EXPECT_EQ(r().count("lora_current_rssi"), (size_t) chansense::kSamples * (1 + chansense::kMaxHolds + 1));
}

TEST_F(Iface, ASlottedAckThatFindsTheChannelBusyGoesOneRoundLater) {
    FakeMac mac;
    // Short: task delays do not advance time on the host, only the bounded spin does.
    mac.not_before = nodeclock::nowUs() + 2'000;
    mac.round = 6'000;
    lif.setCmdDispatcher(&mac);
    queueOneFrame(lif, kSenseFrame, 2).buf->tx_class = TxClass::GroupAck;
    int cads = 0;
    loranode::rec().on_cad = [this, &cads]() {
        uint8_t v = cads++ == 0 ? 1 : 0;   // busy once
        xQueueSend(lif.lora_cad_queue_, &v, 0);
    };
    EXPECT_TRUE(lif.transmitOneQueuedFrame());
    ASSERT_EQ(r().tx_us.size(), 1u);
    EXPECT_GE(r().tx_us[0], mac.not_before + mac.round);
    EXPECT_LT(r().tx_us[0], mac.not_before + mac.round + 5'000);
}

// ---------------------------------------------------------------------------
// The group ack goes first (2026-12-24: a STOP's ack left 1.6 s late, behind a
// position report already waiting in the send task, and never reached the hub)
// ---------------------------------------------------------------------------
namespace {
Queued queueClassed(Probe &lif, TxClass c, uint8_t cmd = 'P', uint32_t arg = 7) {
    const Queued q = queueOneFrame(lif, kSenseFrame, 2);
    q.buf->tx_class = c;
    q.buf->origin = UplinkOrigin{cmd, arg, 3};
    return q;
}
}  // namespace

TEST_F(Iface, AStatusFrameGivesWayToADueGroupAckAndIsAskedForAgain) {
    FakeMac mac; mac.ack_due = true;
    lif.setCmdDispatcher(&mac);
    const Queued q = queueClassed(lif, TxClass::Yielding);
    answerCadWith(lif, 0);

    EXPECT_TRUE(lif.transmitOneQueuedFrame());

    EXPECT_TRUE(r().packets.empty());
    EXPECT_EQ(r().count("lora_cad"), 0u);
    ASSERT_EQ(mac.requeued.size(), 1u);
    EXPECT_EQ(mac.requeued[0].cmd, 'P');
    EXPECT_EQ(mac.requeued[0].arg, 7u);
    EXPECT_EQ(mac.requeued[0].aux, 3u);
    EXPECT_EQ(uxQueueMessagesWaiting(lif.tx_memory_pool.free_buffer_queue), q.free_before);
}

TEST_F(Iface, AStatusFrameAlreadyRetryingGivesWayWhenTheAckBecomesDue) {
    FakeMac mac;
    lif.setCmdDispatcher(&mac);
    const Queued q = queueClassed(lif, TxClass::Yielding);
    loranode::rec().on_cad = [this, &mac]() {
        mac.ack_due = true;          // the command arrives while the channel is busy
        uint8_t v = 1;
        xQueueSend(lif.lora_cad_queue_, &v, 0);
    };

    EXPECT_TRUE(lif.transmitOneQueuedFrame());

    EXPECT_TRUE(r().packets.empty());
    EXPECT_EQ(r().count("lora_cad"), 1u) << "no second attempt: the ack is next";
    EXPECT_EQ(mac.requeued.size(), 1u);
    EXPECT_EQ(uxQueueMessagesWaiting(lif.tx_memory_pool.free_buffer_queue), q.free_before);
    EXPECT_EQ(xSemaphoreTake(lif.rx_tx_semaphore_, 0), pdTRUE) << "the radio is free for the ack";
    xSemaphoreGive(lif.rx_tx_semaphore_);
}

TEST_F(Iface, AFrameThatCannotBeBuiltAgainDoesNotGiveWay) {
    FakeMac mac; mac.ack_due = true;
    lif.setCmdDispatcher(&mac);
    queueClassed(lif, TxClass::Fixed);
    answerCadWith(lif, 0);
    EXPECT_TRUE(lif.transmitOneQueuedFrame());
    EXPECT_EQ(r().packets.size(), 1u);
    EXPECT_TRUE(mac.requeued.empty());
}

TEST_F(Iface, TheGroupAckNeverGivesWayAndTakesItsSlot) {
    FakeMac mac; mac.ack_due = true;
    mac.not_before = nodeclock::nowUs() + 2'000;
    mac.round = 6'000;
    lif.setCmdDispatcher(&mac);
    queueClassed(lif, TxClass::GroupAck);
    answerCadWith(lif, 0);
    EXPECT_TRUE(lif.transmitOneQueuedFrame());
    ASSERT_EQ(r().tx_us.size(), 1u);
    EXPECT_GE(r().tx_us[0], mac.not_before);
    EXPECT_LT(r().tx_us[0], mac.not_before + mac.round) << "its own slot, not after the window";
    EXPECT_EQ(mac.acks_dequeued, 1u);
}

TEST_F(Iface, AStatusFrameStaysQuietUntilTheRoomsAckSlotsAreOver) {
    for (TxClass c : {TxClass::Yielding, TxClass::Fixed}) {
        FakeMac mac;
        mac.not_before = nodeclock::nowUs() + 1'000;
        mac.round = 2'000;   // short: only the bounded spin passes time on the host
        lif.setCmdDispatcher(&mac);
        const size_t before = r().tx_us.size();
        queueClassed(lif, c);
        answerCadWith(lif, 0);
        EXPECT_TRUE(lif.transmitOneQueuedFrame());
        ASSERT_EQ(r().tx_us.size(), before + 1);
        EXPECT_GE(r().tx_us.back(), mac.not_before + 2 * mac.round);
    }
}

// ---------------------------------------------------------------------------
// While the motor runs the radio rests in receive (RxMovePolicy.h)
// ---------------------------------------------------------------------------

namespace {

// The radio lock as the target has it: given once at init, then owned by whoever
// uses the radio. The motor moving for the length of one test.
struct Moving : public ::testing::Test {
    portMUX_TYPE motorMux{};
    portMUX_TYPE buttonMux{};
    Probe        lif{motorMux, buttonMux};

    void SetUp() override {
        loranode::rec().reset();
        xSemaphoreGive(lif.rx_tx_semaphore_);
        protoSimSem().modelled = lif.rx_tx_semaphore_;
        lif.setupRXPollingTimer();
        rxmove::noteMotorMoving(true);
    }
    void TearDown() override {
        rxmove::noteMotorMoving(false);
        protoSimSem().modelled = nullptr;
    }
    const loranode::Recorder &r() const { return loranode::rec(); }
    bool radioFree() {
        if (xSemaphoreTake(lif.rx_tx_semaphore_, 0) != pdTRUE) return false;
        xSemaphoreGive(lif.rx_tx_semaphore_);
        return true;
    }
};

}  // namespace

TEST_F(Moving, TheReceiverOpensWithoutWaitingForASlot) {
    lif.listenWhileMoving();
    EXPECT_EQ(r().count("lora_rxContinuous"), 1u);
    EXPECT_FALSE(radioFree()) << "an open receive owns the radio";
    lif.listenWhileMoving();
    EXPECT_EQ(r().count("lora_rxContinuous"), 1u) << "already listening: left alone";
}

TEST_F(Moving, AnIdleMotorLeavesTheRadioAsleep) {
    rxmove::noteMotorMoving(false);
    lif.listenWhileMoving();
    EXPECT_EQ(r().count("lora_rxContinuous"), 0u);
    EXPECT_TRUE(radioFree());
}

TEST_F(Moving, AQueuedFrameGoesOutThroughAHeldReceive) {
    // Hardware 2026-12-27: the held receive kept the radio, and the status frame of
    // all 9 moves was abandoned after 3 s.
    lif.listenWhileMoving();
    proto_sim_timer_advance_us(100000);
    const uint8_t frame[] = {0x31, 0x32};
    queueOneFrame(lif, frame, (int) sizeof(frame));
    answerCadWith(lif, 0);
    EXPECT_TRUE(lif.transmitOneQueuedFrame());
    ASSERT_EQ(r().packets.size(), 1u);
}

TEST_F(Moving, AFrameQueuedJustAfterTheReceiverOpenedStillGoesOut) {
    lif.listenWhileMoving();
    const uint8_t frame[] = {0x33};
    queueOneFrame(lif, frame, (int) sizeof(frame));
    answerCadWith(lif, 0);
    EXPECT_TRUE(lif.transmitOneQueuedFrame());
    EXPECT_EQ(r().packets.size(), 1u);
}

TEST_F(Moving, AFrameArrivingIsNotCutOffForATransmit) {
    lif.listenWhileMoving();
    proto_sim_timer_advance_us(100000);
    loranode::rec().modem_status = 0x0B;   // signal detected, synchronised, receiving
    const uint8_t frame[] = {0x34};
    queueOneFrame(lif, frame, (int) sizeof(frame));
    answerCadWith(lif, 0);
    lif.transmitOneQueuedFrame();
    EXPECT_TRUE(r().packets.empty()) << "the arriving frame keeps the radio";
}

TEST_F(Moving, ASlotDueDuringTheHeldReceiveOpensAsUsual) {
    lif.listenWhileMoving();
    proto_sim_timer_advance_us(100000);
    lif.serviceRxWindow();
    EXPECT_EQ(r().count("lora_rxContinuous"), 2u);
    EXPECT_EQ(lif.rxBusySkips(), 0u);
}

TEST_F(Moving, TheReceiveBetweenSlotsIsNotBookedAsASlot) {
    FakeMac mac;
    lif.setCmdDispatcher(&mac);
    lif.arm_source_ = Probe::ArmSource::Grid;
    lif.listenWhileMoving();
    EXPECT_EQ(mac.armed, 0) << "the hub promised nothing in this receive";
}

TEST_F(Moving, TheHeldReceiveIsBounded) {
    lif.listenWhileMoving();
    proto_sim_timer_advance_us(rxmove::kMaxListenUs + 100000);
    lif.releaseHeldListen();
    lif.listenWhileMoving();
    EXPECT_EQ(r().count("lora_rxContinuous"), 1u)
        << "a motor flag stuck on must not hold the receiver on for good";
}

// An aimed uplink fires at the END of its check budget, not when the check
// happens to finish: the hub measures it against one instant.
TEST_F(Iface, AnAimedUplinkFiresAtItsInstantNotWhenTheCheckFinishes) {
    // The check started 5 ms ago: the wait left is short enough for the host, where
    // the spin limit passes in a few ms.
    FakeMac mac; mac.aim_in_us = -5000;
    lif.setCmdDispatcher(&mac);
    queueOneFrame(lif, kSenseFrame, 2);
    answerCadWith(lif, 0);
    EXPECT_TRUE(lif.transmitOneQueuedFrame());
    const int64_t done = esp_timer_get_time();
    ASSERT_EQ(r().packets.size(), 1u);
    ASSERT_NE(mac.aimed_at, 0);
    EXPECT_GE(done, mac.aimed_at + (int64_t) chansense::kAimedCheckUs);
}

// The task that waits for the instant must not share the core with its equals: at a
// 10 ms tick one time slice is most of the guard. Raised from before the check until
// the TX write, then given back.
TEST_F(Iface, AnAimedUplinkIsSentAboveTheOtherRadioTasks) {
    FakeMac mac; mac.aim_in_us = -5000;
    lif.setCmdDispatcher(&mac);
    queueOneFrame(lif, kSenseFrame, 2);
    answerCadWith(lif, 0);
    proto_sim_task_priority = 6;
    UBaseType_t at_fire = 0;
    loranode::rec().on_tx = [&at_fire]() { at_fire = proto_sim_task_priority; };
    EXPECT_TRUE(lif.transmitOneQueuedFrame());
    EXPECT_GT(at_fire, 7u) << "above taskLoraRx (7) and the other application tasks (6)";
    EXPECT_EQ(proto_sim_task_priority, 6u);
}

TEST_F(Iface, AnUnaimedUplinkKeepsItsPriority) {
    FakeMac mac;
    lif.setCmdDispatcher(&mac);
    queueOneFrame(lif, kSenseFrame, 2);
    answerCadWith(lif, 0);
    proto_sim_task_priority = 6;
    UBaseType_t at_fire = 0;
    loranode::rec().on_tx = [&at_fire]() { at_fire = proto_sim_task_priority; };
    EXPECT_TRUE(lif.transmitOneQueuedFrame());
    EXPECT_EQ(at_fire, 6u);
    EXPECT_EQ(proto_sim_task_priority, 6u);
}

TEST_F(Iface, TxDoneOfAnAimedUplinkGivesItsTimingAndLetsTheNodeSleep) {
    // The check started 5 ms ago: the wait left is short enough for the host, where
    // the spin limit passes in a few ms.
    FakeMac mac; mac.aim_in_us = -5000;
    lif.setCmdDispatcher(&mac);
    queueOneFrame(lif, kSenseFrame, 2);
    answerCadWith(lif, 0);
    EXPECT_TRUE(lif.transmitOneQueuedFrame());
    const int64_t sent = esp_timer_get_time();
    ASSERT_EQ(r().packets.size(), 1u);
    EXPECT_TRUE(lif.txHeldAwake()) << "a sleep before TxDone would be read as a slow radio";
    EXPECT_EQ(r().dio_mode[0], (uint8_t) LORA_IRQ_DIO0_TXDONE);

    const int64_t air = (int64_t) loratiming::uplinkTimeOnAirUs((uint32_t) r().packets[0].size());
    lif.noteTxDone(sent + air + 200);
    ASSERT_EQ(lif.txSamples(), 1u);
    // `sent` is read after the call returns, and the host clock is the real one:
    // both may only add to these, by however long the PC took.
    EXPECT_GE(lif.lastTxSample().radio_us, 200);
    EXPECT_LT(lif.lastTxSample().radio_us, 10000);
    EXPECT_GE(lif.lastTxSample().late_us, 0);
    EXPECT_LT(lif.lastTxSample().late_us, 10000);
    EXPECT_FALSE(lif.txHeldAwake());

    lif.noteTxDone(sent + air + 200);
    EXPECT_EQ(lif.txSamples(), 1u) << "one sample per aimed uplink";
}

TEST_F(Iface, AnUnaimedUplinkIsNotMeasuredAndHoldsNothing) {
    FakeMac mac;
    lif.setCmdDispatcher(&mac);
    queueOneFrame(lif, kSenseFrame, 2);
    answerCadWith(lif, 0);
    EXPECT_TRUE(lif.transmitOneQueuedFrame());
    EXPECT_FALSE(lif.txHeldAwake());
    lif.noteTxDone(esp_timer_get_time() + 100000);
    EXPECT_EQ(lif.txSamples(), 0u);
}

TEST(TxAccuracy, ATxDoneThatCannotBeThisFramesIsRefused) {
    txaccuracy::Sample s{};
    EXPECT_FALSE(txaccuracy::measure(1000, 1000, 900, 20000, s)) << "before the write";
    EXPECT_FALSE(txaccuracy::measure(1000, 1000, 1000 + 20000 + 30000, 20000, s)) << "far too late";
    EXPECT_FALSE(txaccuracy::measure(1000, 1000, 2000, 40000, s)) << "far too early";
    ASSERT_TRUE(txaccuracy::measure(1000, 1500, 1500 + 20000 + 120, 20000, s));
    EXPECT_EQ(s.late_us, 500);
    EXPECT_EQ(s.radio_us, 120);
    txaccuracy::Stat st;
    st.add(10); st.add(-4); st.add(30);
    EXPECT_EQ(st.min_us, -4);
    EXPECT_EQ(st.max_us, 30);
    EXPECT_EQ(st.mean_us(), 12);
}

// A move holds both: without the APB lock the CPU keeps scaling and esp_timer,
// clocked from APB, drifts.
TEST(MotorPower, AMoveHoldsSleepOffAndTheApbClockAtFull) {
    MotorPowerLocks locks;
    ASSERT_EQ(locks.create(), ESP_OK);
    ASSERT_EQ(locks.acquire(), ESP_OK);
    EXPECT_EQ(locks.apb_max->acquired, 1);
    EXPECT_EQ(locks.no_sleep->acquired, 1);
    ASSERT_EQ(locks.release(), ESP_OK);
    EXPECT_EQ(locks.apb_max->acquired, 0);
    EXPECT_EQ(locks.no_sleep->acquired, 0);
    esp_pm_lock_delete(locks.apb_max);
    esp_pm_lock_delete(locks.no_sleep);
}

TEST(WakeStamp, OnlyTheEdgeThatWokeTheNodeIsMovedBack) {
    EXPECT_EQ(wakestamp::correct(100000, wakestamp::kWakeIsrMinUs), 100000 - 2350);
    EXPECT_EQ(wakestamp::correct(100000, 490), 100000 - 2350);
    EXPECT_EQ(wakestamp::correct(100000, wakestamp::kWakeIsrMaxUs), 100000 - 2350);
    EXPECT_EQ(wakestamp::correct(100000, 351), 100000) << "too soon after the wake to be the delayed edge";
    EXPECT_EQ(wakestamp::correct(100000, wakestamp::kWakeIsrMinUs - 1), 100000);
    EXPECT_EQ(wakestamp::correct(100000, wakestamp::kWakeIsrMaxUs + 1), 100000) << "the node was already up";
    EXPECT_EQ(wakestamp::correct(100000, INT64_MAX), 100000) << "it never slept";
    EXPECT_EQ(wakestamp::correct(100000, -1), 100000);
}

// The diagnostic build holds the node out of light sleep while it receives, so
// an arrival time is never taken late by a wake-up.
TEST_F(Iface, TheDiagnosticBuildStaysAwakeOnlyWhileAReceiveIsOpen) {
    lif.init();
    lif.setDiagAwakeRxForTest(true);
    lif.armTimedRxWindow();
    ASSERT_NE(lif.rxAwakeLockForTest(), nullptr);
    EXPECT_EQ(lif.rxAwakeLockForTest()->acquired, 1);
    lif.armTimedRxWindow();   // re-armed over an open receive: still one hold
    EXPECT_EQ(lif.rxAwakeLockForTest()->acquired, 1);
    lif.noteRadioSlept();
    EXPECT_EQ(lif.rxAwakeLockForTest()->acquired, 0);
    lif.noteRadioSlept();
    EXPECT_EQ(lif.rxAwakeLockForTest()->acquired, 0) << "never released twice";
}

TEST_F(Iface, ANormalBuildTakesNoLockForAFreeRunningWindow) {
    lif.init();
    lif.armTimedRxWindow();
    EXPECT_EQ(lif.rxAwakeLockForTest(), nullptr);
}

// A beacon window is held awake in every build: its beacon feeds the grid and
// the clock rate, so its arrival time must not be taken late by a wake-up.
TEST_F(Iface, ABeaconWindowStaysAwakeInANormalBuild) {
    lif.init();
    lif.arm_source_ = Probe::ArmSource::Beacon;
    lif.armTimedRxWindow();
    ASSERT_NE(lif.rxAwakeLockForTest(), nullptr);
    EXPECT_EQ(lif.rxAwakeLockForTest()->acquired, 1);
    lif.noteRadioSlept();
    EXPECT_EQ(lif.rxAwakeLockForTest()->acquired, 0);
}

TEST_F(Iface, AnOwnWindowAfterABeaconWindowIsNotHeld) {
    lif.init();
    lif.arm_source_ = Probe::ArmSource::Beacon;
    lif.armTimedRxWindow();
    ASSERT_NE(lif.rxAwakeLockForTest(), nullptr);
    lif.arm_source_ = Probe::ArmSource::Grid;
    lif.armTimedRxWindow();   // opened over the beacon window
    EXPECT_EQ(lif.rxAwakeLockForTest()->acquired, 0);
}
