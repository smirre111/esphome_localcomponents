#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "esp_timer.h"   // the harness clock lora_tx is stamped against

// ---------------------------------------------------------------------------
// A recording stand-in for the SX1278 driver, so the REAL lora_tracker.cpp can
// be compiled and linked by the host suite.
//
// Why this exists: until now no test compiled lora_tracker.cpp — it was
// replaced wholesale by a shim class. That blind spot hid two real defects
// found only by review: a msgid that wedges the link after ~1024 pings, and a
// TimedGrid.h include inside #ifdef USE_OTA that breaks any ESPHome build
// without OTA. Neither is exotic; both are invisible if the file never
// compiles.
//
// This does not model the radio. It records the CALL SEQUENCE and the bytes
// handed to the FIFO, which is what burst structure and per-frame TX policy are
// made of. Timing behaviour belongs in sim/air_channel.h, which does model it.
// ---------------------------------------------------------------------------

namespace lorahal {

struct Recorder {
    std::vector<std::string>          calls;
    std::vector<std::vector<uint8_t>> packets;   // one entry per endPacket
    std::vector<int64_t>              tx_us;     // when each of them fired
    std::vector<uint8_t>              staging;   // bytes since the last beginPacket
    std::function<void(size_t)>       on_tx;     // called after each fired copy with the count so far
    std::function<void(const std::string &)> on_call;   // every driver call, by name

    void note(const char* fn) {
        calls.emplace_back(fn);
        // A frame is closed by lora_tx, not by lora_endPacket.
        //
        // lora_tx IS the fire instant, and since B5's prepare/fire split the
        // tracker calls it directly — lora_endPacket (which wraps fire + wait)
        // is no longer on the transmit path at all. Keying on lora_tx records
        // what actually went out, under either arrangement.
        const std::string name(fn);
        if (on_call) on_call(name);
        if (name == "lora_tx") {
            packets.push_back(staging);
            // lora_tx IS the fire instant, so this is the only honest place to
            // record WHEN a frame went out. Without it a test can assert which
            // bytes were sent and never that they were sent on time, which is
            // the whole of B5.
            tx_us.push_back(esp_timer_get_time());
            staging.clear();
            if (on_tx) on_tx(packets.size());   // a test acting while a burst is on the air
        } else if (name == "lora_beginPacket") {
            staging.clear();
        }
    }
    void wrote(const uint8_t* p, size_t n) { staging.insert(staging.end(), p, p + n); }

    size_t count(const char* fn) const {
        size_t n = 0;
        for (const auto& c : calls) if (c == fn) ++n;
        return n;
    }
    // Packets the fake radio will hand back, oldest first. lora_receive_packet
    // pops one per call and returns 0 when the queue is empty, which is what
    // the poll loop sees on an idle channel.
    std::vector<std::vector<uint8_t>> inbox;

    // What lora_lastTxDoneUs() reports. Set by a test that cares.
    int64_t txdone_us{0};

    uint8_t dio0_mode{0};   // last mapping of DIO0

    void queueRx(std::vector<uint8_t> frame) { inbox.push_back(std::move(frame)); }

    void reset() {
        calls.clear(); packets.clear(); tx_us.clear(); staging.clear(); inbox.clear();
        txdone_us = 0;
        on_tx = nullptr;
        on_call = nullptr;
    }
};

Recorder& rec();

}  // namespace lorahal
