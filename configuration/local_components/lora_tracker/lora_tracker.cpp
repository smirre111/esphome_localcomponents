

#include <algorithm>
#include "lora_tracker.h"
#include "esphome/components/lora_client/lora_client.h"   // MAC-0 -> listener calls (fan-out gather)
#include "esphome/components/lora_client/UplinkDemux.h"
#include "esphome/core/application.h"
#include "esphome/core/defines.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"


#include "lora.h"

#include <freertos/FreeRTOS.h>
#include <freertos/FreeRTOSConfig.h>
#include <freertos/task.h>
#include <nvs_flash.h>
#include <cinttypes>
#include <cstring>
#include <esp_random.h>

// The grid geometry. Unconditional: startGrid() and nextT0ForSlotUs() use
// timedgrid:: constants whatever the ESPHome config contains, so an include
// inside #ifdef USE_OTA meant a build without OTA did not compile. Path is the
// component-qualified form every other cross-component include here uses — a
// bare "TimedGrid.h" is not on this component's quoted-include search path
// once ESPHome copies local_components/ into esphome/components/.
#include "esphome/components/lora_client/TimedGrid.h"
// Symbol arithmetic for the Bx receive timestamp (T0 from RxDone). Same
// reasoning as above: qualified path, and unconditional.
#include "esphome/components/lora_client/LoraTiming.h"
// Section 4.4's pending-data bitmap. The tracker publishes it because the
// fleet-wide view is here, where the queues are.
#include "esphome/components/lora_client/PendingData.h"
// S4: the stamped copy header, decoded for the frame's own copy sealer.
// S5: the one place the burst engine touches the app schema, and the MAC
// management unit that builds the beacon.
#include "burst_frame.h"
#include "StackWatch.h"
#include "mac_mgmt.h"

#ifdef USE_OTA
#include "esphome/components/ota/ota_backend.h"
#endif

#undef TAG

static QueueHandle_t data_queue;

namespace esphome
{
  namespace lora_tracker
  {

    static const char *const TAG = "lora_tracker";

    LORATracker *volatile global_lora_tracker = nullptr; // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

    void sendTaskDispatcher(void *pvParameters)
    {
      (void)pvParameters;
      ESP_LOGI(TAG, "sendTaskDispatcher started, waiting for global_lora_tracker initialization");

      // Wait for global_lora_tracker to be initialized with timeout
      int max_wait_ms = 5000; // 5 second timeout
      int wait_iterations = 0;

      while (global_lora_tracker == nullptr && wait_iterations < (max_wait_ms / 10))
      {
        vTaskDelay(pdMS_TO_TICKS(10)); // 10ms delay
        wait_iterations++;
      }

      if (global_lora_tracker == nullptr)
      {
        ESP_LOGE(TAG, "sendTaskDispatcher timeout: global_lora_tracker is still nullptr after %d ms", max_wait_ms);
        vTaskDelete(NULL); // Delete this task
        return;
      }

      ESP_LOGI(TAG, "sendTaskDispatcher: global_lora_tracker initialized at %p, calling sendTask", global_lora_tracker);
      global_lora_tracker->sendTask(pvParameters);

      // Task should not reach here unless sendTask returns
      ESP_LOGW(TAG, "sendTaskDispatcher: sendTask returned unexpectedly");
      vTaskDelete(NULL);
    }

    // The send task, for its stack high-water mark (StackWatch.h).
    static TaskHandle_t g_send_task_handle = nullptr;

    void spawn_send_task()
    {
      // xTaskCreatePinnedToCore(
      //     sendTaskDispatcher,
      //     "lora_send_task", // name
      //     4096,             // stack size
      //     nullptr,          // task pv params
      //     1,                // priority
      //     nullptr,          // handle
      //     1                 // core
      // );

      // xTaskCreate(sendTaskDispatcher, "sendTaskDispatcher", 4096, NULL, 2, NULL);
      BaseType_t ret = xTaskCreatePinnedToCore(sendTaskDispatcher,
                                               "sendTaskDispatcher", // A name just for humans
                                               4096,                 // This stack size can be checked & adjusted by reading the Stack Highwater
                                               NULL,
                                               kTxTaskPriority, // raised only around the fire instant
                                               &g_send_task_handle,
                                               1); // Pin task to core 1
      if (ret != pdPASS)
      {
        ESP_LOGE(TAG, "Failed to create sendTaskDispatcher task");
      }
      else
      {
        ESP_LOGI(TAG, "sendTaskDispatcher task created successfully");
      }
    }


    LORATracker::LORATracker()
        : Component()
    // ,free_buffer_queue(nullptr),
    // data_queue(nullptr),
    // pool_mutex(nullptr),
    // pool_stats({0})
    {
      ESP_ERROR_CHECK(this->init_memory_pool());
      ESP_LOGI(TAG, "LORATracker memory pool initialized");

      // Created here (before setup()/sendTask) so it is always valid by the time
      // either the main loop or the send task touches the radio.
      this->radio_mutex_ = xSemaphoreCreateMutex();
      if (this->radio_mutex_ == nullptr)
      {
        ESP_LOGE(TAG, "Failed to create radio mutex");
      }
    }

    float LORATracker::get_setup_priority() const { return setup_priority::AFTER_BLUETOOTH; }

    void LORATracker::dump_config()
    {
      ESP_LOGCONFIG(TAG, "LORA Tracker:");
      // Bx: say out loud how well the hub can place an uplink in time. The
      // number is measured, and it is the reason C2 is not buildable on this
      // hardware yet — see the note on last_rx_done_us() in the header.
      ESP_LOGCONFIG(TAG, "  RX timestamp source: main-loop poll (no DIO0 wired)");
      ESP_LOGCONFIG(TAG, "  worst poll gap so far: %u us", this->worst_poll_gap_us_);
      ESP_LOGCONFIG(TAG, "  TX power: %d dBm (%s)", this->tx_power_dbm_, this->pa_boost_ ? "PA_BOOST" : "RFO");
    }

    void LORATracker::setup()
    {
      global_lora_tracker = this;

      ESP_LOGI(TAG, "LORATracker setup started");
      this->startGrid();
      // ESP_ERROR_CHECK(this->init_memory_pool());

      lora_init();

      // Every value from LoraTiming.h, the link's one definition. The hub
      // RECEIVES uplinks, so its receiver is programmed for the uplink preamble.
      lora_setFrequency((long) loratiming::kFrequencyHz);
      lora_setSpreadingFactor(loratiming::kSpreadingFactor);
      lora_setCodingRate4(loratiming::kCodingRateDenom);
      lora_setPreambleLength(loratiming::kUplinkPreambleSymbols);
      lora_setSignalBandwidth((long) loratiming::kBandwidthHz);
      lora_setSyncWord(loratiming::kSyncWord);

      lora_setTxPower(this->tx_power_dbm_, this->pa_pin_());

      lora_enableCrc();

      // For other constants, like FHSS change channel, CRC error, or RX timeout, see the LoRa.h header file.
      // Choose from LORA_IRQ_DIOx_ variants and use this "x" number in place of the first parameter.
      // Not all DIOx and interrupt type mixes are possible.

      // lora_clearInterrupts(LORA_IRQ_FLAG_CAD_DETECTED | LORA_IRQ_FLAG_CAD_DONE);
      lora_clearInterrupts(0xff);
      lora_setInterruptMode(0 /* DIO0 */, LORA_IRQ_DIO0_CADDONE);
      lora_setInterruptMode(1 /* DIO1 */, LORA_IRQ_DIO1_RXTIMEOUT);

      spawn_send_task();
      this->spawnRxTask_();
      this->setup_done_ = true;
    }

    // Low rate (boot + 60 s, then every 5 min): the stack high-water marks of
    // the send task (4 KB, holds a v1 frame per copy), this loop task, and the
    // esp_timer task that builds and seals ModeTest / MAC ping / drift frames.
    // ESP-IDF reports bytes never used. Logged here, never from the send path.
    void LORATracker::logStackWatermarks_()
    {
      if (!stackwatch::due(esp_timer_get_time(), &this->stack_report_last_us_))
        return;
      TaskHandle_t timer_task = xTaskGetHandle("esp_timer");
      ESP_LOGI(TAG, "stack high-water (bytes free): send task %u of 4096, loop %u, esp_timer %u",
               (unsigned) (g_send_task_handle ? uxTaskGetStackHighWaterMark(g_send_task_handle) : 0),
               (unsigned) uxTaskGetStackHighWaterMark(nullptr),
               (unsigned) (timer_task ? uxTaskGetStackHighWaterMark(timer_task) : 0));
    }

    void LORATracker::loop()
    {
      if (lora_tx_busy_ == false)
        this->receive();
      this->checkReception();
      // Section 4.4's broadcast beacon. Cheap and idempotent — it queues at most
      // one frame per beacon round — so it belongs on the loop rather than on a
      // timer of its own.
      this->serviceBeacon();
      // H-1 (security review finding 8): the actual ESP_LOGW for a report
      // noteTagWriteLatencyUs_() computed, deferred out of the burst retag
      // loop to here.
      this->drainTagLatencyReport_();
      this->drainTxAnomalyReport_();
      this->drainLateLog_();
      this->drainTxAccuracyReport_();
      this->reportBeaconOnAir();
      this->reportStampedOnAir();
      this->reportLateTransmit();
      this->drainTrace_();
      this->logStackWatermarks_();
      esphome::delay(10);
    }

    void LORATracker::trace_(uint8_t kind, uint8_t a, uint16_t b, int16_t c, int64_t us)
    {
      const uint32_t i = this->trace_head_.fetch_add(1, std::memory_order_relaxed);
      TraceEntry &e = this->trace_ring_[i % kTraceSlots];
      e.us = us != 0 ? us : esp_timer_get_time();
      e.kind = kind; e.a = a; e.b = b; e.c = c;
    }

    // Prints what trace_() recorded. T/E = our TX copy fired/finished (b = length), A = RX re-armed
    // after TX, R = frame delivered (a = SRC, b = length << 8 | port, c = RSSI), M = modem counters
    // moved at a poll (a = headers, b = packets, c = delivered 0/1), C = CRC error total.
    void LORATracker::drainTrace_()
    {
      const uint32_t head = this->trace_head_.load(std::memory_order_relaxed);
      if (head - this->trace_tail_ > kTraceSlots)
      {
        ESP_LOGW(TAG, "TRACE overrun: %u entries lost", (unsigned) (head - this->trace_tail_ - kTraceSlots));
        this->trace_tail_ = head - kTraceSlots;
      }
      while (this->trace_tail_ != head)
      {
        const TraceEntry e = this->trace_ring_[this->trace_tail_ % kTraceSlots];
        this->trace_tail_++;
        ESP_LOGW(TAG, "TRACE %lld %c a=%u b=%u c=%d", (long long) e.us, (char) e.kind,
                 (unsigned) e.a, (unsigned) e.b, (int) e.c);
      }
    }

    // The RxDone edge: stamp it and wake the RX task. Nothing else, no SPI, no logging (ISR, IRAM).
    void IRAM_ATTR LORATracker::dio0Isr_(void *arg)
    {
      LORATracker *self = static_cast<LORATracker *>(arg);
      self->noteIsrStamp_(esp_timer_get_time());
      BaseType_t woken = pdFALSE;
      if (self->rx_task_ != nullptr)
        vTaskNotifyGiveFromISR(self->rx_task_, &woken);
      if (woken)
        portYIELD_FROM_ISR();
    }

    void LORATracker::rxTaskEntry_(void *arg)
    {
      LORATracker *self = static_cast<LORATracker *>(arg);
      for (;;)
      {
        (void) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));   // the edge, or the 20 ms safety poll
        self->pollRadio_();
      }
    }

    int LORATracker::pa_pin_() const { return this->pa_boost_ ? PA_OUTPUT_PA_BOOST_PIN : PA_OUTPUT_RFO_PIN; }

    void LORATracker::override_tx_power(int dbm, bool pa_boost)
    {
      const int level = dbm < 2 ? 2 : (dbm > 10 ? 10 : dbm);
      if (this->radio_mutex_ != nullptr)
        xSemaphoreTake(this->radio_mutex_, portMAX_DELAY);
      lora_setTxPower(level, pa_boost ? PA_OUTPUT_PA_BOOST_PIN : PA_OUTPUT_RFO_PIN);
      if (this->radio_mutex_ != nullptr)
        xSemaphoreGive(this->radio_mutex_);
      ESP_LOGW(TAG, "TX power now %d dBm %s (configured %d %s)", level, pa_boost ? "PA_BOOST" : "RFO", this->tx_power_dbm_,
               this->pa_boost_ ? "PA_BOOST" : "RFO");
    }

    void LORATracker::spawnRxTask_()
    {
      const BaseType_t ret = xTaskCreatePinnedToCore(rxTaskEntry_, "lora_rx", 6144, this, kRxTaskPriority, &this->rx_task_, 1);
      if (ret != pdPASS)
      {
        ESP_LOGE(TAG, "Failed to create the RX task; polling from the main loop only");
        this->rx_task_ = nullptr;
        return;
      }
      if (!lora_dio0AttachIsr(&LORATracker::dio0Isr_, this))
        ESP_LOGW(TAG, "DIO0 interrupt not attached; the RX task polls every 20 ms");
      else
        ESP_LOGI(TAG, "RX task running, RxDone interrupt on DIO0 (GPIO26)");
    }

    // The ISR's side of the stamp: a seqlock, so the task never reads half of a 64-bit time.
    void IRAM_ATTR LORATracker::noteIsrStamp_(int64_t us)
    {
      const uint32_t s = this->rx_isr_seq_;
      this->rx_isr_seq_ = s + 1;                 // odd: being written
      this->rx_isr_lo_  = (uint32_t) us;
      this->rx_isr_hi_  = (uint32_t) ((uint64_t) us >> 32);
      this->rx_isr_seq_ = s + 2;                 // even: complete
      this->rx_isr_edges_++;
    }

    // The newest RxDone edge not yet attributed to a frame, or 0 (none, or too old to be this frame's:
    // 100 ms is far more than the latency of a read that follows the edge). Taken AFTER the FIFO read:
    // an edge that fires while the task waits for the radio mutex still belongs to that frame.
    int64_t LORATracker::takeIsrStamp_(int64_t now_us)
    {
      for (int tries = 0; tries < 4; ++tries)
      {
        const uint32_t a = this->rx_isr_seq_;
        if ((a & 1u) != 0u || a == this->rx_isr_taken_)
          continue;
        const uint32_t lo = this->rx_isr_lo_, hi = this->rx_isr_hi_;
        if (this->rx_isr_seq_ != a)
          continue;
        this->rx_isr_taken_ = a;
        const int64_t us = (int64_t) (((uint64_t) hi << 32) | lo);
        return (us <= now_us && now_us - us < 100000) ? us : 0;
      }
      return 0;
    }

    // One look at the radio: read the FIFO + link quality under the radio mutex so the SPI read can
    // never interleave with a TX copy on the send task, and queue the frame for the main loop. The
    // frame's instant is the RxDone edge when one is pending (exact to the interrupt latency),
    // otherwise the midpoint since the previous look.
    void LORATracker::pollRadio_()
    {
      const int64_t poll_us = esp_timer_get_time();
      const int64_t gap_us  = this->have_poll_baseline_ ? (poll_us - this->last_poll_us_) : 0;
      this->last_poll_us_        = poll_us;
      this->have_poll_baseline_  = true;
      if (gap_us > 0 && (uint32_t) gap_us > this->worst_poll_gap_us_)
        this->worst_poll_gap_us_ = (uint32_t) gap_us;

      // A copy is prepared or on the air: nothing to receive, and waiting for the mutex
      // would raise the send task to this task's priority while it spins for TxDone.
      if (this->tx_holds_radio_.load())
        return;

      if (this->radio_mutex_ != nullptr)
        xSemaphoreTake(this->radio_mutex_, portMAX_DELAY);
      this->readLocked_(poll_us, gap_us);
      if (this->radio_mutex_ != nullptr)
        xSemaphoreGive(this->radio_mutex_);
    }

    // The read itself, with the radio mutex HELD (by pollRadio_, or by preparePacket, which drains a
    // received frame before it idles the radio for a copy: both FIFO bases are 0, so the transmit
    // payload would overwrite it). No mode check: under the mutex the radio is not mid-transmit, and
    // a read while it idles just finds no RxDone flag. Everything that touches cnt_* and the ring's
    // producer side happens here, so the two callers never overlap.
    void LORATracker::readLocked_(int64_t poll_us, int64_t gap_us)
    {
      // Modem counters before the read (see cnt_* in the header): a packet the modem counted that
      // is never delivered was lost between the radio and here.
      uint16_t cnt_hdr_now = 0, cnt_pkt_now = 0;
      lora_rxCounters(&cnt_hdr_now, &cnt_pkt_now);
      uint8_t tmp[255];
      const int rxLen = lora_receive_packet(tmp, sizeof(tmp));
      int rssi = 0;
      float snr = 0.0f;
      if (rxLen > 0)
      {
        rssi = lora_packetRssi();
        snr  = lora_packetSnr();
      }

      const uint16_t d_hdr = (uint16_t) (cnt_hdr_now - this->cnt_last_hdr_);
      const uint16_t d_pkt = (uint16_t) (cnt_pkt_now - this->cnt_last_pkt_);
      this->cnt_hdr_prev_ = this->cnt_hdr_;   // what the previous look had counted
      if (this->cnt_have_ && d_hdr < 64 && d_pkt < 64)
      {
        this->cnt_hdr_ += d_hdr;
        this->cnt_pkt_ += d_pkt;
      }
      if (this->cnt_have_ && (d_hdr != 0 || d_pkt != 0) && rxLen <= 0)
        this->trace_('M', (uint8_t) d_hdr, d_pkt, 0, poll_us);
      this->cnt_have_ = true;
      this->cnt_last_hdr_ = cnt_hdr_now;
      this->cnt_last_pkt_ = cnt_pkt_now;
      this->last_gap_us_logged_ = (uint32_t) gap_us;
      if (rxLen <= 0)
        return;

      this->cnt_delivered_++;
      const int64_t isr_us = this->takeIsrStamp_(poll_us);
      if (isr_us != 0) this->rx_isr_reads_++; else this->rx_poll_reads_++;
      const uint32_t head = this->rx_head_.load(std::memory_order_relaxed);
      if (head - this->rx_tail_.load(std::memory_order_acquire) >= kRxSlots)
      {
        this->rx_ring_drops_++;   // the main loop is that far behind; report it from there
        return;
      }
      RxSlot &s = this->rx_ring_[head % kRxSlots];
      memcpy(s.data, tmp, (size_t) rxLen);
      s.len     = (uint16_t) rxLen;
      s.rssi    = (int16_t) rssi;
      s.snr     = snr;
      s.done_us = isr_us != 0 ? isr_us : poll_us - gap_us / 2;
      s.unc_us  = isr_us != 0 ? 200u : (uint32_t) (gap_us / 2);
      this->rx_head_.store(head + 1, std::memory_order_release);
    }

    // Counter and CRC reports, on the main loop (logging stays off the RX task).
    void LORATracker::reportRxCounters_()
    {
      const uint32_t gap = this->cnt_pkt_ > this->cnt_delivered_ ? this->cnt_pkt_ - this->cnt_delivered_ : 0;
      const uint32_t hgap = this->orphaned_headers();   // settled: see cnt_hdr_prev_
      if (gap > this->cnt_logged_gap_)
      {
        ESP_LOGW(TAG, "RX LOST IN HANDLING: modem counted %u packets, %u delivered (gap %u, last look gap %u us)",
                 (unsigned) this->cnt_pkt_, (unsigned) this->cnt_delivered_, (unsigned) gap, (unsigned) this->last_gap_us_logged_);
        this->cnt_logged_gap_ = gap;
      }
      if (hgap > this->cnt_logged_hdr_gap_)
      {
        ESP_LOGW(TAG, "RX header without packet: %u headers, %u packets (gap %u)",
                 (unsigned) this->cnt_hdr_, (unsigned) this->cnt_pkt_, (unsigned) hgap);
        this->cnt_logged_hdr_gap_ = hgap;
      }
      const uint32_t crc_errors = lora_rxCrcErrors();
      if (crc_errors != this->last_crc_errors_)
      {
        this->trace_('C', 0, (uint16_t) crc_errors, 0);
        ESP_LOGW(TAG, "RX CRC error (total %u)", (unsigned) crc_errors);
        this->last_crc_errors_ = crc_errors;
      }
      static uint32_t drops_logged = 0;
      if (this->rx_ring_drops_ != drops_logged)
      {
        ESP_LOGW(TAG, "RX ring full: %u frames dropped (main loop behind)", (unsigned) this->rx_ring_drops_);
        drops_logged = this->rx_ring_drops_;
      }
      static int64_t last_stat_us = 0;
      const int64_t now = esp_timer_get_time();
      if (now - last_stat_us > 60000000)
      {
        last_stat_us = now;
        ESP_LOGI(TAG, "RX path: %u edges, %u frames read on an edge, %u on the timeout poll, ring drops %u",
                 (unsigned) this->rx_isr_edges_, (unsigned) this->rx_isr_reads_, (unsigned) this->rx_poll_reads_,
                 (unsigned) this->rx_ring_drops_);
      }
    }

    // Main loop: hand the frames the RX task queued to the clients.
    void LORATracker::checkReception()
    {
      this->reportRxCounters_();
      for (;;)
      {
        const uint32_t tail = this->rx_tail_.load(std::memory_order_relaxed);
        if (tail == this->rx_head_.load(std::memory_order_acquire))
          return;
        const RxSlot &s = this->rx_ring_[tail % kRxSlots];
        const int rxLen = (int) s.len;
        memcpy(this->buf_, s.data, (size_t) rxLen);
        // F-11: cache link quality for this packet before dispatch so clients can publish it.
        this->last_packet_rssi_ = s.rssi;
        this->last_packet_snr_  = s.snr;
        this->last_rx_done_us_        = s.done_us;
        this->last_rx_uncertainty_us_ = s.unc_us;
        // T0 = SFD end, the single timing reference used at both ends. Never decomposed by hand;
        // LoraTiming.h owns the symbol arithmetic, and PL excludes the CRC.
        this->last_rx_t0_us_ = loratiming::t0FromRxDoneUs(this->last_rx_done_us_, (uint32_t) rxLen);
        this->trace_('R', buf_[3], (uint16_t) ((rxLen << 8) | buf_[9]), (int16_t) this->last_packet_rssi_, s.done_us);
        this->rx_tail_.store(tail + 1, std::memory_order_release);

        const float packetStrength = this->last_packet_rssi_ + this->last_packet_snr_ * 0.25f;
        ESP_LOGD(TAG, "Received packet: %d B, RSSI %d, SNR %.2f, estimated strength %.2f dBm",
                 rxLen, (int) this->last_packet_rssi_, this->last_packet_snr_, packetStrength);

        // MAC-0 demultiplexes by SRC once (UplinkDemux.h, review HB23): the frame reaches only the
        // listener it came from (a REGISTER, matched on the MAC in its body, reaches all of them).
        (void) uplinkdemux::dispatch(
            buf_, (size_t) rxLen, this->clients_,
            [](const LORAClient *c) { return c->short_address(); },
            [this, rxLen](LORAClient *c) { c->set_response(buf_, rxLen); });
      }
    }

    // B1a: drain the handoff queue into the reordering queue.
    //
    // data_queue is a FreeRTOS queue because producers run on other tasks and
    // need something they can write from anywhere. It is a FIFO, and a FIFO
    // cannot express "not before round n+2, and behind nothing else" — which
    // is what section 4.5's deferral requires and what B-1 left out on purpose
    // until there was a scheduler to honour it. So the queue is only a handoff:
    // ordering and eligibility are decided here.
    void LORATracker::drainHandoffQueue_()
    {
      tx_buffer_t *rx_buffer = nullptr;
      while (xQueueReceive(data_queue, &rx_buffer, 0) == pdTRUE)
      {
        // Validate before scheduling. Use continue, NOT return: this runs on
        // the persistent TX task, and returning early would leave the rest of
        // the handoff queue unread.
        if (!this->pool_.validate(rx_buffer))
        {
          ESP_LOGE(TAG, "Received invalid buffer, skipping");
          continue;
        }
        if (rx_buffer->length > loratx::kBufferSize)
        {
          ESP_LOGE(TAG, "Buffer length %u exceeds max %u",
                   (unsigned) rx_buffer->length, (unsigned) loratx::kBufferSize);
          this->pool_.put(rx_buffer);
          continue;
        }

        const uint8_t slot = this->pool_.slot_of(rx_buffer);
        if (slot >= loratx::kPoolSize)
        {
          // Not from the pool. Cannot be scheduled by index and cannot be
          // safely returned either; say so rather than corrupting the queue.
          ESP_LOGE(TAG, "Buffer %p is not from the pool, dropping", rx_buffer);
          continue;
        }

        const txqueue::Priority prio =
            (rx_buffer->tx_priority == 0) ? txqueue::Priority::Immediate
          : (rx_buffer->tx_priority >= 2) ? txqueue::Priority::Background
                                          : txqueue::Priority::Normal;

        // An unplaced burst tells the queue how long it would hold the channel.
        int64_t air_us = 0;
        if (rx_buffer->tx_earliest_us == 0 && rx_buffer->tx_copies != 1)
          air_us = this->burstEndUs_(0, rx_buffer->tx_copies, rx_buffer->tx_stride_ms,
                                     this->onAirLen_(rx_buffer->length, rx_buffer->tx_fire_stamp != 0),
                                     rx_buffer->tx_expects_reply != 0);

        // An urgent single copy says how long it needs in another burst's gap.
        int64_t gap_air_us = 0;
        if (rx_buffer->tx_urgent != 0 && rx_buffer->tx_copies == 1)
          gap_air_us = loratiming::downlinkTimeOnAirUs(
              this->onAirLen_(rx_buffer->length, false));   // a gap copy is unstamped

        if (!this->sched_.push(slot, rx_buffer->tx_earliest_us, prio, air_us, gap_air_us))
        {
          // The scheduler is full. Refuse loudly and return the buffer — the
          // alternative, silently sending it out of order, would defeat the
          // deferral the queue exists to provide.
          ESP_LOGW(TAG, "TX scheduler full (%u entries), dropping %d bytes",
                   (unsigned) this->sched_.queued(), (int) rx_buffer->length);
          this->pool_.put(rx_buffer);
        }
      }
    }

    int64_t LORATracker::nextTxEligibleUs(int64_t now_us) const
    {
      return this->sched_.next_eligible_us(now_us);
    }

    bool LORATracker::serviceTxQueue(int64_t now_us)
    {
      this->drainHandoffQueue_();

      // Released up to kPrepareLeadUs EARLY, and with the instant it was
      // scheduled for. A queue that hands a placed frame over only once its
      // instant has passed can never fire on it: the caller inherits the whole
      // prepare cost and B5's prepare/fire split has nothing left to hold back.
      // firePacket()'s not_before_us was written for exactly this and had one
      // call site, hardcoded to 0 — the split was built and never used.
      // Loop rather than one pop per call: a superseded frame is not work, and
      // returning as if it were would pace the next real frame a whole service
      // interval later — which for a tracked command is the round it was placed
      // on.
      int64_t      fire_at_us = 0;
      tx_buffer_t *rx_buffer  = nullptr;
      for (;;)
      {
        fire_at_us = 0;
        const uint8_t slot =
            this->sched_.pop_due(now_us, kPrepareLeadUs, fire_at_us);
        if (slot == txqueue::kInvalidSlot)
        {
          // Nothing due: down again if the wait for it raised the task.
          vTaskPrioritySet(nullptr, kTxTaskPriority);
          return false;
        }

        rx_buffer = this->pool_.at(slot);

        // Section 11b's "one gesture, two commands": the hub tracks exactly one
        // command per node, so a second arriving before the first has fired
        // means the hub has ALREADY stopped caring about the first — it will
        // not accept its ack and will not retry it. Transmitting it anyway is
        // what made the blind move twice, 1.5 s apart, from one gesture.
        const bool current = this->sched_.is_current(rx_buffer->tx_supersede_key,
                                                     rx_buffer->tx_supersede_gen);
        if (!current)
        {
          this->tx_superseded_drops_++;   // reported from loop() (HB8)
          this->pool_.put(rx_buffer);
          continue;   // the next entry may be the one that IS wanted
        }
        break;
      }

      // Declare the channel busy BEFORE transmitting, not after: a caller
      // deciding where to place a timed downlink must see the burst that is
      // about to run, not the one that just finished.
      const int copies = (rx_buffer->tx_copies > 0) ? rx_buffer->tx_copies
                                                    : this->txSlotsPerRound;
      const uint32_t stride_ms = (rx_buffer->tx_stride_ms > 0)
                                 ? rx_buffer->tx_stride_ms
                                 : (uint32_t) this->txIntervalMs;
      // From the instant the frame will actually LEAVE, not from now: with a
      // placed frame those differ by up to kPrepareLeadUs, and this number is
      // what another caller consults to decide whether the channel is free.
      const int64_t tx_start_us = (fire_at_us > now_us) ? fire_at_us : now_us;
      const bool expects_reply = rx_buffer->tx_expects_reply != 0;
      // A placed frame reserved its span in send(); an unplaced one only now.
      this->sched_.begin_burst(tx_start_us, rx_buffer->tx_earliest_us > 0, [&](int64_t start_us) {
        return this->burstEndUs_(start_us, copies, stride_ms, rx_buffer->length, expects_reply);
      });
      this->last_tx_expects_reply_ = expects_reply;

      lora_tx_busy_ = true;
      this->sending_queued_us_ = rx_buffer->tx_queued_us;
      this->sendPacketBurst(rx_buffer->data, rx_buffer->length,
                            rx_buffer->tx_copies, rx_buffer->tx_stride_ms,
                            fire_at_us, rx_buffer->tx_on_mark != 0,
                            rx_buffer->tx_sealer, rx_buffer->tx_seal_binding,
                            rx_buffer->tx_fire_stamp != 0,
                            rx_buffer->tx_supersede_key, rx_buffer->tx_supersede_gen);
      lora_tx_busy_ = false;

      this->pool_.put(rx_buffer);
      vTaskPrioritySet(nullptr, kTxTaskPriority);
      return true;
    }

    // A STOP must not wait for a whole burst (about 1.85 s with the listen after
    // it). Between two copies, send the urgent ones that fit: each leaves no
    // earlier than its instant and is off the air a stamp lead before the next
    // copy, so the burst keeps its geometry. One that does not fit waits for a
    // later gap or the burst's end.
    void LORATracker::sendUrgentInGap_(int64_t next_copy_us)
    {
      const int64_t deadline_us = next_copy_us - kGapEndMarginUs;
      for (;;)
      {
        this->drainHandoffQueue_();
        int64_t       at_us = 0;
        const uint8_t slot  = this->sched_.pop_in_gap(esp_timer_get_time(), kGapPrepareUs, deadline_us, at_us);
        if (slot != txqueue::kInvalidSlot)
        {
          this->sendGapCopy_(this->pool_.at(slot), at_us);
          this->after_gap_copy_us_ = next_copy_us;
          continue;
        }
        const int64_t left_us = deadline_us - esp_timer_get_time() - kGapPrepareUs;
        tx_buffer_t  *peeked  = nullptr;
        if (left_us < 1000)
          return;
        // Above the main loop, so the next copy is not late by a loop pass.
        vTaskPrioritySet(nullptr, kFirePriority);
        if (xQueuePeek(data_queue, &peeked, pdMS_TO_TICKS((uint32_t) (left_us / 1000))) != pdTRUE)
          return;
      }
    }

    // One urgent copy inside another burst's gap. The burst's own reply flag,
    // reservation and stamp report are left as they are; the radio is back in RX
    // afterwards.
    void LORATracker::sendGapCopy_(tx_buffer_t *b, int64_t at_us)
    {
      if (!this->sched_.is_current(b->tx_supersede_key, b->tx_supersede_gen))
      {
        this->tx_superseded_drops_++;
        this->pool_.put(b);
        return;
      }
      const int64_t wait_us = at_us - esp_timer_get_time() - kPrepareLeadUs;
      if (wait_us >= 1000)
        vTaskDelay(pdMS_TO_TICKS((uint32_t) (wait_us / 1000)));

      this->lora_tx_busy_ = true;
      vTaskPrioritySet(nullptr, kFirePriority);
      mac0::TxFrame frame(b->data, b->length);
      if (frame.ok())
      {
        bool       late = false;
        BurstCopy  spec;
        spec.encrypted    = frame.encrypted();
        // Unstamped: no node takes timing from it, the STAMP would cost 6 bytes of the gap,
        // and a stamped copy cannot leave before kStampLeadUs from now.
        spec.fire_stamp   = false;
        spec.on_mark      = this->burstClaimsMark_(b->tx_on_mark != 0, at_us, &late);
        if (late)
        {
          this->sending_queued_us_ = b->tx_queued_us;
          this->noteLate_(b->data, b->length, 1, at_us);
        }
        spec.sealer       = b->tx_sealer;
        spec.seal_binding = &b->tx_seal_binding;
        frame.setBurst(1, spec.on_mark);
        const StampedBurst burst_stamps = this->stamped_acc_;
        this->sendStampedCopy_(frame, 0, at_us, spec);
        this->stamped_acc_ = burst_stamps;
      }
      else
      {
        this->sendPacketAt(b->data, b->length, at_us);
      }
      vTaskPrioritySet(nullptr, kTxTaskPriority);
      this->pool_.put(b);

      if (this->radio_mutex_ != nullptr)
        xSemaphoreTake(this->radio_mutex_, portMAX_DELAY);
      lora_receive(0);
      this->trace_('A');
      if (this->radio_mutex_ != nullptr)
        xSemaphoreGive(this->radio_mutex_);
      this->lora_tx_busy_ = false;
    }

    // The listen after a burst, ended early when a STOP is due within it.
    bool LORATracker::holdAfterBurst_(uint32_t hold_ms)
    {
      const int64_t end_us = esp_timer_get_time() + (int64_t) hold_ms * 1000;
      for (;;)
      {
        this->drainHandoffQueue_();
        if (this->sched_.urgent_due_by(end_us))
          return true;
        const int64_t left_us = end_us - esp_timer_get_time();
        tx_buffer_t  *peeked  = nullptr;
        if (left_us < 1000 ||
            xQueuePeek(data_queue, &peeked, pdMS_TO_TICKS((uint32_t) (left_us / 1000))) != pdTRUE)
          return false;
      }
    }

    void LORATracker::sendTask(void *pvParameters)
    {
      (void)pvParameters;

      for (;;)
      {
        const int64_t now_us = esp_timer_get_time();

        if (this->serviceTxQueue(now_us))
        {
          // Post-burst response window.  The addressed node defers its reply
          // (ACK / position) until just after this burst ends, then transmits
          // into the clear channel.  Hold off dequeuing the next burst and keep
          // the radio in RX so that reply is heard instead of being stepped on
          // by the next burst.  lora_tx_busy_ is already false, so the main
          // loop's receive() reads any incoming packet during this window.
          //
          // This window is also why deferral is TWO rounds and not one: burst
          // plus window is ~1850 ms against a 1500 ms round, so a frame held
          // to round n+1 would land inside this very wait. See
          // txqueue::kDeferRounds.
          if (this->radio_mutex_ != nullptr)
            xSemaphoreTake(this->radio_mutex_, portMAX_DELAY);
          lora_receive(0);
          this->trace_('A', 1);
          if (this->radio_mutex_ != nullptr)
            xSemaphoreGive(this->radio_mutex_);
          // Only after a frame somebody answers. Held after a beacon, it sent the
          // next round's first mark 344 872 us late (measured 2026-09-15).
          const uint32_t hold_ms = this->postTxHoldMs();
          if (hold_ms > 0)
            this->holdAfterBurst_(hold_ms);
          continue;
        }

        this->waitForTxWork(now_us);
      }
    }

    // Nothing eligible. Sleep until either something becomes eligible or a
    // producer hands over a new frame, whichever comes first.
    //
    // This replaces an xQueueReceive(portMAX_DELAY): with a deferred frame
    // in the scheduler, blocking forever on the handoff queue would hold
    // that frame until some UNRELATED traffic happened to arrive and wake
    // the task. The peek is what makes the wait interruptible — the frame
    // it sees is drained at the top of the next pass, not here.
    void LORATracker::waitForTxWork(int64_t now_us)
    {
      const int64_t next_us = this->sched_.next_eligible_us(now_us);
      TickType_t wait_ticks;
      if (next_us == INT64_MAX)
      {
        wait_ticks = portMAX_DELAY;   // genuinely idle
      }
      else
      {
        // Wake kPrepareLeadUs early, or the frame is popped only after its
        // instant has passed and there is nothing left to place it with.
        const int64_t delta_us = next_us - now_us - kPrepareLeadUs;
        wait_ticks = (delta_us <= 0) ? 0
                                     : pdMS_TO_TICKS(delta_us / 1000 + 1);
        // Wake above the main loop, which shares this core. Not without a wait:
        // a pass that finds nothing due would spin above it.
        if (wait_ticks > 0)
          vTaskPrioritySet(nullptr, kFirePriority);
      }

      tx_buffer_t *peeked = nullptr;
      xQueuePeek(data_queue, &peeked, wait_ticks);
    }

    void LORATracker::receive()
    {
      // lora_receive(0);

      // Read the mode and (re)arm RX under the mutex.  checkReception() takes
      // the mutex itself, so call it AFTER releasing here to avoid re-entrancy
      // on the non-recursive mutex.
      if (this->radio_mutex_ != nullptr)
        xSemaphoreTake(this->radio_mutex_, portMAX_DELAY);
      uint8_t mode = lora_getDeviceMode();
      if (mode != DeviceMode::ReceiveSingle &&
          mode != DeviceMode::ReceiveContinous &&
          mode != DeviceMode::Transmit)
      {
        lora_receive(0); // put into receive mode
      }
      if (this->radio_mutex_ != nullptr)
        xSemaphoreGive(this->radio_mutex_);


      // ESP_LOGI(TAG, ". : %d", mode);
    }

    // -----------------------------------------------------------------------
    // B1: the grid anchor.
    // -----------------------------------------------------------------------
    void LORATracker::startGrid()
    {
      if (!this->grid_.start(esp_timer_get_time()))
        return;   // set once, never moved

      // The fleet key is the management plane's (mac_mgmt.h), minted WITH the
      // anchor because its lifetime is exactly the grid's.
      this->mgmt_.mintFleetKey();
      ESP_LOGI(TAG, "Grid anchor set at %lld us (%u slots of %u us in %u us)",
               (long long) this->grid_.anchor_us(),
               (unsigned) timedgrid::kSlotCount,
               (unsigned) timedgrid::kSlotPitchUs,
               (unsigned) timedgrid::kRoundUs);
    }

    uint32_t LORATracker::roundForSlotT0(uint8_t slot, int64_t t0_us) const
    {
      return this->grid_.round_for_slot_t0(slot, t0_us);
    }

    bool LORATracker::fireStampFor_(int64_t t0_us, uint32_t *round, uint32_t *offset_us) const
    {
      return this->grid_.fire_stamp_for(t0_us, round, offset_us);
    }

    uint32_t LORATracker::beaconRoundForT0(int64_t t0_us) const
    {
      return this->grid_.beacon_round_for_t0(t0_us);
    }

    int64_t LORATracker::nextBeaconT0Us(int64_t now_us) const
    {
      return this->grid_.next_beacon_t0(now_us);
    }

    // Section 4.4. The frame that keeps a node IN Mode B.
    //
    // Without it a node holds phase only for resyncMaxS after each addressed
    // frame — at 3.5 commands/day that is 2.9 % of the day on the grid, and no
    // measurable battery saving, so the mode would buy a narrower window for
    // nothing. Cost to the hub is FLAT IN NODE COUNT: one broadcast, 13.1 s of
    // air per day at the default cadence, against 80.1 s/day for today's
    // bursts.
    // Whether a beacon should be queued on this pass, and for which round.
    // False = nothing to do now (no grid, already placed for this round, or the
    // mark is not within the window where holding a buffer for it pays).
    bool LORATracker::beacon_due_(int64_t &now, int64_t &t0, uint32_t &round, int64_t &fire)
    {
      if (!this->grid_.started() || timedgrid::kBeaconEveryRounds == 0)
        return false;

      now = esp_timer_get_time();
      t0  = this->nextBeaconT0Us(now);
      if (t0 <= 0)
        return false;

      round = this->beaconRoundForT0(t0);
      if (round == this->beacon_round_queued_)
        return false;                 // already placed for this beacon

      // Queue only once the mark is close enough that a placed frame is worth
      // holding a buffer for, and no closer than the queue can fire on. The
      // buffer pool is five deep, so a beacon queued minutes ahead would hold a
      // fifth of it for the whole interval.
      fire = loratiming::fireInstantUs(t0, 0);
      const int64_t lead = fire - now;
      if (lead > (int64_t) timedgrid::kRoundUs || lead < txqueue::kPrepareLeadUs)
        return false;
      return true;
    }

    // Places the packed beacon on its mark. False = dropped (no pool buffer).
    bool LORATracker::queue_beacon_(std::vector<uint8_t> &buf, int64_t fire, uint32_t round)
    {
      TxPolicy p;
      p.copies      = 1;              // one broadcast, on one mark
      p.stride_ms   = 0;
      p.earliest_us = fire;
      p.priority    = 0;              // a beacon that slips its mark is useless
      p.expects_reply = false;        // a broadcast nobody answers: no hold after it
      p.fire_stamp  = false;          // declares its own round/slot; kBeaconPayloadBytes
      if (!this->send(buf.data(), buf.size(), p))
      {
        // Dropped rather than queued: no pool buffer. Say so, and let the next
        // beacon round try again — recording the round as queued would hide a
        // hub that has stopped beaconing entirely.
        ESP_LOGW(TAG, "beacon for round %u was dropped, not queued",
                 (unsigned) round);
        return false;
      }
      return true;
    }

    void LORATracker::serviceBeacon()
    {
      int64_t  now = 0, t0 = 0, fire = 0;
      uint32_t round = 0;
      if (!this->beacon_due_(now, t0, round, fire))
        return;

      // The management plane builds the frame (mac_mgmt.h); MAC-0 only places
      // the opaque bytes on the mark.
      (void) now;
      macmgmt::BeaconFrame frame;
      const macmgmt::BeaconBuild built = this->mgmt_.buildBeacon(round, loratx::kBufferSize, &frame);
      if (built == macmgmt::BeaconBuild::Unsigned)
        return;
      if (built == macmgmt::BeaconBuild::TooBig)
      {
        this->beacon_round_queued_ = round;   // do not retry it every loop
        return;
      }

      // Before the queueing: the send task may take the frame at once.
      this->beacon_fire_us_    = fire;
      this->beacon_fire_round_ = round;
      if (!this->queue_beacon_(frame.bytes, fire, round))
        return;

      this->beacon_round_queued_ = round;
      this->beacons_sent_++;
      ESP_LOGI(TAG, "beacon queued: round %u, slot %u, T0 %lld us, fire %lld us",
               (unsigned) round, (unsigned) timedgrid::kBeaconSlotIndex,
               (long long) t0, (long long) fire);
    }

    int64_t LORATracker::nextT0ForSlotUs(uint8_t slot, int64_t now_us) const
    {
      return this->grid_.next_t0_for_slot(slot, now_us);
    }

    uint32_t LORATracker::msUntilNextT0(uint8_t slot) const
    {
      if (!this->grid_.started())
        return 0;
      const int64_t now = esp_timer_get_time();
      const int64_t t0  = this->nextT0ForSlotUs(slot, now);
      const int64_t d   = t0 - now;
      return d <= 0 ? 0u : (uint32_t) ((d + 999) / 1000);
    }

    // When the channel is next free of the hub's own burst.
    //
    // A 17-copy burst denies 31 of the 32 slots in the round it runs in — the
    // 88 ms stride is 1.878 slot pitches, so copies walk ACROSS slot boundaries
    // rather than landing on them, and each copy's 42 ms shadow clips the slots
    // on both sides (measured; see section 4.5). There is no hole to interleave
    // a timed downlink into, so the only correct answer for a Mode B node whose
    // slot falls in that round is to move its frame out of the round entirely.
    //
    // The window extends past the last copy by responseWindowMs, because the
    // addressed node defers ITS reply into that gap and sendTask holds the
    // radio there. Burst plus window is ~1850 ms against a 1500 ms round, which
    // is why the deferral is two rounds and not one.
    int64_t LORATracker::busyUntilUs() const
    {
      return this->sched_.busy_until_us();
    }

    // When a burst of `copies` starting at `start_us` stops occupying the channel,
    // including the response window sendTask holds the radio in afterwards. One
    // expression for the burst on the air and for a frame merely placed.
    int64_t LORATracker::burstEndUs_(int64_t start_us, int copies, uint32_t stride_ms,
                                     size_t len, bool expects_reply) const
    {
      const int      n      = (copies > 0) ? copies : this->txSlotsPerRound;
      const uint32_t stride = (stride_ms > 0) ? stride_ms : (uint32_t) this->txIntervalMs;
      return start_us + (int64_t) (n - 1) * (int64_t) stride * 1000
           + (int64_t) loratiming::t0ToRxDoneUs((uint32_t) len)
           + (int64_t) loratiming::kDownlinkPreambleToT0Us
           + (expects_reply ? (int64_t) this->responseWindowMs * 1000 : 0);
    }

    // The length a frame will have ON THE AIR. A v1 frame is packed unstamped
    // and sendPacketBurst inserts the 6-byte STAMP when the grid runs and the
    // frame is stamped (burst_frame.h), so its airtime must be priced with it;
    // pricing the packed length ended its reservation up to a symbol block
    // early.
    size_t LORATracker::onAirLen_(size_t len, bool fire_stamp) const
    {
      return len + ((mac0::kTxFrameInsertsStamp && this->grid_.started() && fire_stamp)
                        ? macwire::kStampBytes : 0);
    }

    int64_t LORATracker::placedBusyUntilUs() const
    {
      return this->sched_.placed_busy_until_us();
    }

    int64_t LORATracker::txDrainUs() const
    {
      return this->sched_.drain_us(esp_timer_get_time());
    }

    // The next T0 for `slot` that is not inside a burst.
    //
    // Not simply "the next T0 after busyUntil": a caller wants the node's own
    // mark, and the node is only listening at its own marks. Skipping to the
    // first T0 at or after the channel clears is exactly that — the grid
    // arithmetic already spaces those a round apart.
    //
    // Clear of what is QUEUED too, not only of the burst on the air.
    // burst_busy_until_us_ is set when sendTask dequeues a frame, so frames placed
    // back to back all saw an idle channel. Measured 2026-09-14 on node 2 after a
    // login: TimeSync placed 1386 ms out (a 17-copy burst, ~1.9 s with its
    // response window), GridSync placed 2406 ms out — inside it. The queue fired
    // the GridSync when the TimeSync burst ended, ~320 ms after the mark it
    // declared; the node anchored to that arrival and every ModeTest mark read
    // phaseErr p50 -321 686 us. It never promoted (windows 0/0).
    int64_t LORATracker::nextClearT0ForSlotUs(uint8_t slot, int64_t now_us) const
    {
      return this->nextT0ForSlotUs(slot, this->sched_.clear_floor_us(now_us));
    }

    // Clear of every reservation, by interval. The two-argument form above
    // places after the END of the latest reservation, so a single-copy mark
    // 1.4 s before a queued beacon was skipped although the air was free —
    // measured 2026-09-15: two of node 2's marks never sent around a beacon, two
    // empty windows, one short of demotion.
    int64_t LORATracker::nextClearT0ForSlotUs(uint8_t slot, int64_t now_us, int copies,
                                              size_t len, bool expects_reply) const
    {
      if (!this->grid_.started())
        return now_us;

      // A mark is only usable if the frame can still be prepared and sent on it:
      // its preamble starts before T0, and the copy is stamped and written a
      // prepare lead before that.
      const int64_t reachable_us = now_us + kPrepareLeadUs + (int64_t) loratiming::kDownlinkPreambleToT0Us;
      int64_t t0 = this->nextT0ForSlotUs(slot, reachable_us);
      const auto span_of = [&](int64_t mark, int64_t *start, int64_t *end) {
        const int64_t fire = loratiming::fireInstantUs(mark, 0);
        // The node listens from a guard before T0: another frame starting inside
        // that guard would be the one it receives.
        *start = fire - (int64_t) timedgrid::kGuardUs;
        *end   = this->burstEndUs_(fire, copies, 0, this->onAirLen_(len, true), expects_reply);
      };
      if (this->sched_.first_clear(t0, now_us, kMaxClearSearchRounds, (int64_t) timedgrid::kRoundUs,
                                   span_of, /*respect_listen=*/copies != 1))
        return t0;
      ESP_LOGW(TAG, "no clear mark for slot %u in %u rounds", (unsigned) slot,
               (unsigned) kMaxClearSearchRounds);
      return t0;
    }

    uint32_t LORATracker::msUntilNextClearT0(uint8_t slot) const
    {
      if (!this->grid_.started())
        return 0;
      const int64_t now = esp_timer_get_time();
      const int64_t t0  = this->nextClearT0ForSlotUs(slot, now);
      const int64_t d   = t0 - now;
      return d <= 0 ? 0u : (uint32_t) ((d + 999) / 1000);
    }

    // An unplaced BURST is held past every live listen window (another node's
    // ack is due there and the hub is deaf while it transmits); a single copy,
    // or a frame a placement already put on a clear mark, goes as asked.
    TxPolicy LORATracker::deferPastListen_(const TxPolicy &in, size_t len) const
    {
      TxPolicy p = in;
      // An urgent frame (a STOP) goes now, window or not.
      if (p.copies == 1 || p.earliest_us != 0 || p.priority == 0)
        return p;
      const int64_t now_us = esp_timer_get_time();
      const int64_t dur_us =
          this->burstEndUs_(now_us, p.copies, p.stride_ms, this->onAirLen_(len, p.fire_stamp),
                            p.expects_reply) - now_us;
      const int64_t start_us = this->sched_.deferred_start(now_us, dur_us);
      if (start_us > now_us)
        p.earliest_us = start_us;
      return p;
    }

    bool LORATracker::send(uint8_t *data, size_t len, const TxPolicy &in_policy)
    {
      const TxPolicy policy = this->deferPastListen_(in_policy, len);
      // Validate inputs first
      if (!data || len == 0)
      {
        ESP_LOGW(TAG, "Invalid send parameters: data=%p, len=%zu", data, len);
        return false;
      }

      // Check queue initialization
      if (!this->pool_.ready() || data_queue == nullptr)
      {
        ESP_LOGE(TAG, "Queues not initialized. free_buffer_queue=%p, data_queue=%p",
                 this->pool_.free_queue(), data_queue);
        return false;
      }

      ESP_LOGV(TAG, "Free buffers available: %u",
               (unsigned) this->pool_.free_count());

      // A LoRa frame is at most 255 bytes. A longer one is refused, never
      // truncated: a prefix of a frame is a corrupt frame with a broken tag
      // (review HB17).
      if (len > macwire::kMaxFrameBytes)
      {
        ESP_LOGW(TAG, "refusing a %zu-byte frame (max %u)", len, (unsigned) macwire::kMaxFrameBytes);
        return false;
      }

      // Get a free buffer from pool
      tx_buffer_t *rx_buffer = this->pool_.get(10 / portTICK_PERIOD_MS);

      if (rx_buffer)
      {
        const size_t copy_len = len;   // <= 255 < loratx::kBufferSize, checked above
        memcpy(rx_buffer->data, data, copy_len);
        rx_buffer->length = copy_len;

        // The policy travels WITH the frame. Anything stored on the tracker
        // instead would be read by sendTask at dequeue, by which time the
        // caller that set it may be long gone and a different frame may be at
        // the head of the queue.
        rx_buffer->tx_copies      = policy.copies;
        rx_buffer->tx_stride_ms   = policy.stride_ms;
        rx_buffer->tx_earliest_us = policy.earliest_us;
        rx_buffer->tx_priority    = policy.priority;
        rx_buffer->tx_supersede_key = policy.supersede_key;
        rx_buffer->tx_supersede_gen = policy.supersede_gen;
        rx_buffer->tx_on_mark       = policy.on_mark ? 1 : 0;
        rx_buffer->tx_expects_reply = policy.expects_reply ? 1 : 0;
        rx_buffer->tx_sealer        = policy.sealer;
        rx_buffer->tx_seal_binding  = policy.seal_binding;
        rx_buffer->tx_fire_stamp    = policy.fire_stamp ? 1 : 0;
        rx_buffer->tx_urgent        = policy.urgent ? 1 : 0;
        rx_buffer->tx_queued_us     = esp_timer_get_time();

        // Recorded HERE, at the moment the frame is accepted, not when it
        // reaches the front. A second command queued while the first is still
        // waiting has to raise the mark immediately, or the first would look
        // current right up until the second overtook it.
        this->sched_.note_generation(policy.supersede_key, policy.supersede_gen);

        // Send buffer pointer to data queue
        if (xQueueSend(data_queue, &rx_buffer, 0) != pdTRUE)
        {
          ESP_LOGW(TAG, "Data queue full, dropping data");
          this->pool_.put(rx_buffer);
          return false;
        }

        // Price this frame into the queue: it leaves after whatever is on the air
        // and after every frame accepted before it. See txDrainUs().
        this->sched_.price_accepted(esp_timer_get_time(), policy.earliest_us, [&](int64_t start_us) {
          return this->burstEndUs_(start_us, policy.copies, policy.stride_ms,
                                   this->onAirLen_(copy_len, policy.fire_stamp),
                                   policy.expects_reply);
        });

        // A PLACED frame reserves the channel from the moment it is accepted, so
        // the next placement lands after it (see nextClearT0ForSlotUs). Frames
        // leave one after another on one radio, so this is the order they go out
        // in anyway.
        if (policy.earliest_us > 0)
        {
          const int64_t end_us = this->burstEndUs_(policy.earliest_us, policy.copies,
                                                   policy.stride_ms,
                                                   this->onAirLen_(copy_len, policy.fire_stamp),
                                                   policy.expects_reply);
          this->sched_.reserve_placed(policy.earliest_us, end_us);
        }
        return true;
      }

      ESP_LOGW(TAG, "No free buffers, dropped %zu bytes", len);
      return false;
    }

    void LORATracker::sendPacketBurst(uint8_t *data, size_t len, int copies,
                                      uint32_t stride_ms, int64_t not_before_us,
                                      bool on_mark, mac::CopySealer sealer,
                                      uint64_t seal_binding, bool fire_stamp,
                                      uint32_t supersede_key, uint32_t supersede_gen)
    {

      // const TickType_t xFrequency = pdMS_TO_TICKS(142); // For RX /TX config 3x RX + 7x TX
      // const TickType_t xFrequency = pdMS_TO_TICKS(59); // For RX /TX config 3x RX + 17x TX in 1sec
      // Both come from the FRAME, not from tracker state; 0 means "the default".
      const uint32_t stride_eff_ms = (stride_ms > 0) ? stride_ms : (uint32_t) this->txIntervalMs;
      const TickType_t xFrequency = pdMS_TO_TICKS(stride_eff_ms);
      const int burstCopies = (copies > 0) ? copies : this->txSlotsPerRound;

      // Nothing in this function logs or allocates (HB8): it runs per copy on
      // the send task, between a copy's stamp and its fire instant. Anomalies
      // are counted here and reported from loop() (drainTxAnomalyReport_).
      TickType_t xLastWakeTime = xTaskGetTickCount();
      int64_t    wake_us       = esp_timer_get_time();   // xLastWakeTime on the fire clock

      // WHERE EACH COPY GOES. The node backs a copy's arrival out to copy 0 as
      // arrival - burstIndex * 88 ms, so copy k must leave at copy 0 + k * stride.
      //
      // It did not, measured 2026-09-14 on node 2: a GridSync placed 571 ms out
      // made the node's whole grid 29 ms EARLY (every ModeTest mark then read
      // phaseErr p50 -29 242 us, outside the 14 080 us guard, so the node — rightly
      // — never promoted: windows 0/0). Copy 0 was placed; the rest were paced by
      // vTaskDelayUntil from xLastWakeTime, taken BEFORE copy 0 waited for its
      // instant. The first delays were therefore already overdue, copies 1, 2, ...
      // went out back to back (one air time, ~60 ms, apart) until the schedule
      // caught up, and a node that heard copy 1 put copy 0 ~28 ms early. Which copy
      // it heard decided the offset, which is why earlier runs read +5.6 ms instead.
      //
      // A placed burst now places EVERY copy on its own instant; an unplaced burst
      // paces from the moment copy 0 actually left.

      // Burst indexing: re-stamp header.burstIndex on every copy (and set
      // burstCount) so the node can compute when the burst ends and defer its
      // reply into the clear window afterwards.  Unpack once; each copy is
      // re-packed with its own index.  On unpack failure (should not happen for
      // our own freshly-packed frames) fall back to sending the raw bytes.
      mac0::TxFrame frame(data, len);   // S5/S8: the only frame access (burst_frame.h)
      const bool canStamp  = frame.ok();
      // Sealed once at pack time; every copy needs its own tag (below).
      const bool encrypted = frame.encrypted();
      // A placed frame that reaches the radio after its mark is no longer ON it.
      // Sending it is still better than dropping a command, but it must not claim
      // the mark, and it must be visible: the node anchors to arrival, so a late
      // GridSync moves every mark it will ever arm (measured 2026-09-14, -322 ms).
      bool late = false;
      const bool on_mark_eff = this->burstClaimsMark_(on_mark, not_before_us, &late);
      if (late)
        this->noteLate_(data, len, burstCopies, not_before_us);
      // A placed burst released LATE (behind a longer burst, a deferral) keeps its
      // 88 ms geometry from when copy 0 actually leaves: its placed instants
      // (not_before + k * stride) are all in the past, and firing every overdue
      // copy at once would break the node's burstIndex x stride arithmetic and
      // the Mode A window coverage (review rollout-3 F3).
      int64_t base_us = not_before_us;
      const int64_t burst_start_us = esp_timer_get_time();

      if (canStamp)
      {
        // burstCount, and whether copy 0 sits on the destination's grid mark —
        // the node's only licence to read this frame's arrival as a phase
        // sample. Never claimed for an unplaced frame, whatever the caller asked.
        frame.setBurst(burstCopies, on_mark_eff);
      }

      BurstCopy spec;
      spec.encrypted    = encrypted;
      spec.fire_stamp   = fire_stamp;
      spec.on_mark      = on_mark_eff;
      spec.sealer       = sealer;
      spec.seal_binding = &seal_binding;
      this->stamped_acc_ = StampedBurst{};
      this->after_gap_copy_us_ = 0;
      for (int cnt = 0; cnt < burstCopies; cnt++)
      {
        // A newer command for this key arrived while the burst was on the air (the hub no
        // longer tracks this one and would not take its ack): stop here and give the channel
        // back, so what superseded it (a STOP) is not queued behind copies nobody wants.
        // Between copies only; nothing here logs or allocates (HB8).
        if (cnt > 0 && supersede_key != 0 && !this->sched_.is_current(supersede_key, supersede_gen))
        {
          this->tx_superseded_drops_++;
          this->last_tx_expects_reply_ = false;   // no reply is owed to an unfinished burst
          this->sched_.abort_burst(esp_timer_get_time());
          break;
        }
        this->lora_tx_busy_ = true;

        // This copy's instant: copy 0's plus cnt strides, when copy 0 was placed.
        const int64_t copy_at_us = this->waitCopyInstant_(cnt, base_us, stride_eff_ms);

        // A copy with an instant (placed, or stamped) is prepared above the
        // main loop; firePacket comes down again after the TX write.
        if (copy_at_us > 0 || (canStamp && spec.fire_stamp && this->grid_.started()))
          vTaskPrioritySet(nullptr, kFirePriority);
        if (canStamp)
          this->sendStampedCopy_(frame, cnt, copy_at_us, spec);
        else
          this->sendPacketAt(data, len, copy_at_us);
        vTaskPrioritySet(nullptr, kTxTaskPriority);   // a dropped copy never reached firePacket

        // An unplaced burst paces from the instant copy 0 actually LEFT, not from
        // before whatever preceded it.
        if (cnt == 0)
        {
          xLastWakeTime = xTaskGetTickCount();
          wake_us       = esp_timer_get_time();
          if (late)
            base_us = (this->last_fire_us_ >= burst_start_us) ? this->last_fire_us_ + kRadioStartUs
                                                              : esp_timer_get_time();
        }

        // No gap after the final copy — the caller clears lora_tx_busy_ and the
        // loop returns to RX immediately.
        if (cnt + 1 < burstCopies)
        {
          // An unplaced stamped copy leaves kStampLeadUs after its wake.
          const bool    lead = not_before_us <= 0 && canStamp && spec.fire_stamp && this->grid_.started();
          const int64_t next_copy_us = (not_before_us > 0 ? base_us : wake_us) +
                                       (int64_t) (cnt + 1) * (int64_t) stride_eff_ms * 1000 +
                                       (lead ? kStampLeadUs : 0);
          this->rxGap_(not_before_us <= 0, &xLastWakeTime, xFrequency, next_copy_us);
        }
      }
      this->publishStampedBurst_();
    }

    // A placed frame that reaches the radio after its mark is no longer ON it.
    // Sending it is still better than dropping a command, but it must not claim
    // the mark, and it must be visible: the node anchors to arrival, so a late
    // GridSync moves every mark it will ever arm (measured 2026-09-14, -322 ms).
    bool LORATracker::burstClaimsMark_(bool on_mark, int64_t not_before_us, bool *late)
    {
      bool on_mark_eff = on_mark && not_before_us > 0;
      *late = false;
      if (not_before_us > 0)
      {
        const int64_t late_us = esp_timer_get_time() - not_before_us;
        if (late_us > (int64_t) timedgrid::kGuardUs)
        {
          *late = true;
          this->tx_late_placed_++;
          this->tx_last_late_us_ = late_us;
          on_mark_eff = false;   // sent, but no longer claims the mark
        }
      }
      return on_mark_eff;
    }

    // Records only; drainLateLog_ logs from the loop (HB8).
    void LORATracker::noteLate_(const uint8_t *frame, size_t len, int copies, int64_t due_us)
    {
      const uint8_t n = this->late_kept_.load(std::memory_order_relaxed);
      if (n >= kLateKept)
        return;
      macwire::WireHdr h;
      size_t off = 0, body = 0;
      const bool v1 = macwire::decode(frame, len, &h, &off, &body);
      this->late_log_[n] = LateFrame{this->sending_queued_us_, due_us, this->tx_last_late_us_,
                                     v1 ? h.dst : (uint8_t) 0, v1 ? h.port : (uint8_t) 0,
                                     (uint8_t) copies, (uint8_t) len};
      this->late_kept_.store(n + 1, std::memory_order_release);
    }

    void LORATracker::drainLateLog_()
    {
      const uint8_t n = this->late_kept_.load(std::memory_order_acquire);
      uint8_t from = this->late_logged_;
      if (!this->late_repeated_ && esp_timer_get_time() >= kLateRepeatUs)
      {
        this->late_repeated_ = true;
        from = 0;
      }
      for (uint8_t i = from; i < n; ++i)
      {
        const LateFrame &f = this->late_log_[i];
        ESP_LOGW(TAG, "late frame %u: to %u port %u, %u x %u B, due %lld ms, queued %lld ms, %lld us late",
                 (unsigned) i + 1, (unsigned) f.dst, (unsigned) f.port, (unsigned) f.copies, (unsigned) f.len,
                 (long long) (f.due_us / 1000), (long long) (f.queued_us / 1000), (long long) f.late_us);
      }
      this->late_logged_ = n;
    }

    // Copy `cnt`'s instant when copy 0 was placed (0 for an unplaced burst), after
    // yielding the bulk of the wait for it.
    int64_t LORATracker::waitCopyInstant_(int cnt, int64_t not_before_us, uint32_t stride_eff_ms)
    {
      int64_t copy_at_us = 0;
      if (not_before_us > 0)
      {
        copy_at_us = not_before_us + (int64_t) cnt * (int64_t) stride_eff_ms * 1000;
        // Yield the bulk of the wait; firePacket busy-waits only the last
        // prepare lead, and its ceiling (kMaxFireBusyWaitUs) is shorter than a
        // stride. Copy 0 was released by the queue a prepare lead early already.
        if (cnt > 0)
        {
          const int64_t wait_us = copy_at_us - esp_timer_get_time() - kPrepareLeadUs;
          if (wait_us >= 1000)
          {
            vTaskPrioritySet(nullptr, kFirePriority);   // wake above the main loop
            vTaskDelay(pdMS_TO_TICKS((uint32_t) (wait_us / 1000)));
          }
        }
      }
      return copy_at_us;
    }

    // One copy of a frame MAC-0 can stamp: its index, its fire stamp, its tag,
    // then the radio.
    void LORATracker::sendStampedCopy_(mac0::TxFrame &frame, int cnt, int64_t copy_at_us,
                                       const BurstCopy &spec)
    {
      frame.setIndex(cnt);
      int64_t fire_at_us = copy_at_us;
      const bool stamped = this->stampCopy_(frame, spec.fire_stamp, &fire_at_us);
      if (this->sealCopy_(frame, spec, cnt))
        this->fireCopy_(frame, cnt, copy_at_us, stamped ? fire_at_us : 0, spec.on_mark);
    }

    // THE DECLARED FIRE INSTANT. Every copy states where its own T0 is on
    // the hub grid, so every heard copy is a phase sample for the node —
    // placed or not, on time or late. A copy is stamped only with an
    // instant it can still reach: its placed instant, or kStampLeadUs from
    // now if that has passed or it has none. firePacket then waits to it.
    // Returns whether the copy was stamped; *fire_at_us is the stamped instant.
    bool LORATracker::stampCopy_(mac0::TxFrame &frame, bool fire_stamp, int64_t *fire_at_us)
    {
      // Not the broadcast beacon (fire_stamp false, TxPolicy): it already
      // declares its own round and slot, the node reads it on its own path,
      // and the stamp would take it past kBeaconPayloadBytes — the size its
      // fleet-wide airtime is budgeted on.
      if (!(this->grid_.started() && fire_stamp))
        return false;
      // After a gap copy the burst is released late: the next copy keeps its
      // instant (an unplaced one, the instant it would have had) on a shorter lead.
      int64_t lead_us = kStampLeadUs;
      if (this->after_gap_copy_us_ != 0)
      {
        lead_us = kAfterGapStampLeadUs;
        if (*fire_at_us == 0)
          *fire_at_us = this->after_gap_copy_us_;
        this->after_gap_copy_us_ = 0;
      }
      const int64_t reachable = esp_timer_get_time() + lead_us;
      if (*fire_at_us < reachable)
        *fire_at_us = reachable;
      uint32_t round = 0, offset = 0;
      const bool stamped = this->fireStampFor_(loratiming::t0FromFireInstantUs(*fire_at_us, 0),
                                               &round, &offset);
      frame.setFireStamp(stamped, round, offset);
      return stamped;
    }

    // Tier 3 (mac-separation-implementation-plan.md section 2(b)): the
    // ciphertext was sealed ONCE, at pack time; the tag was only a placeholder
    // then, because it must cover THIS copy's just-stamped burstIndex /
    // burstCount / onMark / fireStamped / fireRound / fireOffsetUs — fields
    // that do not exist until this point. Recompute it now, per copy, right
    // before packing. A copy whose session has no keys (or has gone stale) is
    // dropped rather than sent half-sealed.
    //
    // S4: through the frame's OWN sealer (TxPolicy::sealer), bound to the keys
    // this frame was sealed under — never a client looked up by address. A
    // frame sealed before a re-login is refused here (F4). False: drop the copy.
    bool LORATracker::sealCopy_(mac0::TxFrame &frame, const BurstCopy &spec, int cnt)
    {
      if (!spec.encrypted)
        return true;
      // H-1: the wall-clock cost of this call, whether it succeeds or not — a
      // session gone stale mid-burst is itself cheap to detect, but the
      // acceptance gate is about the ordinary case, which is the overwhelming
      // majority of samples.
      const int64_t seal_t0 = esp_timer_get_time();
      const bool sealed = frame.seal(spec.sealer, spec.seal_binding);
      const int64_t seal_t1 = esp_timer_get_time();
      this->noteTagWriteLatencyUs_((uint32_t) (seal_t1 - seal_t0), seal_t1, cnt);
      if (!sealed)
        this->tx_seal_drops_++;   // no session, or the keys changed since the frame was sealed
      return sealed;
    }

    // Pack the copy into the send task's own buffer (no heap per copy) and fire
    // it at its instant: the stamp (`stamp_at_us`, 0 = unstamped) or the placed
    // instant. Then the mark and stamp checks.
    void LORATracker::fireCopy_(mac0::TxFrame &frame, int cnt, int64_t copy_at_us,
                                int64_t stamp_at_us, bool on_mark)
    {
      const size_t clen = frame.packedSize();
      if (clen > sizeof(this->copy_buf_))
      {
        // A copy that would not fit the buffer, which a frame of at most 255 B
        // plus its stamp never is (counted, never sent half-built).
        this->tx_seal_drops_++;
        return;
      }
      frame.packInto(this->copy_buf_);
      this->last_tx_timed_ = false;
      this->sendPacketAt(this->copy_buf_, clen, (stamp_at_us != 0) ? stamp_at_us : copy_at_us);
      if (stamp_at_us != 0)
        this->noteStampedCopy_(frame, stamp_at_us);
      // The stamp check below compares against the stamp, which is moved
      // later when the frame was released late — so a mark that left 20 ms
      // after its instant, honestly stamped, was invisible. A Mode B node
      // listens at the MARK. Measured against it here.
      static constexpr int64_t kMarkLateToleranceUs = 3000;
      if (cnt == 0 && on_mark && this->last_fire_us_ - copy_at_us > kMarkLateToleranceUs)
      {
        this->tx_mark_late_++;
        this->tx_last_mark_late_us_ = this->last_fire_us_ - copy_at_us;
      }
      if (stamp_at_us != 0 && this->last_fire_us_ - stamp_at_us > kStampToleranceUs)
        this->tx_stamp_misses_++;
    }

    // Release the radio to RX during the idle gap between copies. Holding it
    // TX-busy for the whole 17-copy burst (~1.5 s) kept the hub deaf: it never
    // opened an RX window to hear the node's MAC ACK, and the node's CAD saw a
    // permanently busy channel and could not transmit the ACK either — so every
    // cover op retransmitted to 4/4. Clearing lora_tx_busy_ here lets the main
    // loop's receive() read any incoming reply (in the main task, where the
    // scheduler/NVS/publish are safe) during the gap.
    void LORATracker::rxGap_(bool paced, TickType_t *last_wake, TickType_t frequency,
                             int64_t next_copy_us)
    {
      // Arm RX under the mutex, then drop the busy hint so the main loop can
      // read the FIFO during the gap. The mutex (not the flag) guarantees the
      // next sendPacketBytes() cannot start until any in-progress read on the
      // main loop has finished.
      if (this->radio_mutex_ != nullptr)
        xSemaphoreTake(this->radio_mutex_, portMAX_DELAY);
      lora_receive(0);             // continuous RX for the duration of the gap
      this->trace_('A');
      if (this->radio_mutex_ != nullptr)
        xSemaphoreGive(this->radio_mutex_);

      this->lora_tx_busy_ = false; // allow loop()->receive() to read the FIFO
      this->sendUrgentInGap_(next_copy_us);
      // A placed burst waits for each copy's own instant at the top of the
      // loop; only an unplaced one is paced by the tick schedule.
      if (paced)
        vTaskDelayUntil(last_wake, frequency);
    }

    // Take the TxDone edge of the copy just sent and file how it was timed. The
    // edge is consumed here, so the RX path never mistakes it for a frame's.
    void LORATracker::noteTxAccuracy_(int64_t target_us)
    {
      const int64_t txdone_us = this->takeIsrStamp_(esp_timer_get_time());
      txaccuracy::Sample sample{};
      const bool timed = txaccuracy::measure(target_us, this->last_fire_us_, txdone_us,
                                             loratiming::downlinkTimeOnAirUs(this->tx_prepared_len_), sample);
      // A beacon is the one frame that goes out on exactly this instant.
      if (target_us > 0 && target_us == this->beacon_fire_us_)
      {
        this->beacon_late_us_  = (int32_t) (this->last_fire_us_ - target_us);
        this->beacon_radio_us_ = sample.radio_us;
        this->beacon_timed_    = timed;
        this->beacon_report_due_.store(true, std::memory_order_release);
      }
      this->last_tx_timed_    = timed;
      this->last_tx_radio_us_ = sample.radio_us;
      if (!timed)
        return;
      this->tx_acc_radio_.add(sample.radio_us);
      if (target_us > 0)
        this->tx_acc_late_.add(sample.late_us);
    }

    // A node takes its anchor from when a beacon arrives, and the frame carries no
    // stamp, so a late one reads there as clock error.
    void LORATracker::reportBeaconOnAir()
    {
      if (!this->beacon_report_due_.exchange(false, std::memory_order_acquire))
        return;
      if (this->beacon_timed_)
        ESP_LOGI(TAG, "beacon round %u on air %+d us after its mark (TX write %+d us, radio start %d us)",
                 (unsigned) this->beacon_fire_round_, (int) (this->beacon_late_us_ + this->beacon_radio_us_),
                 (int) this->beacon_late_us_, (int) this->beacon_radio_us_);
      else
        ESP_LOGI(TAG, "beacon round %u: TX write %+d us after its mark, no TxDone to time the radio",
                 (unsigned) this->beacon_fire_round_, (int) this->beacon_late_us_);
    }

    // Send task: one stamped copy that has just gone out.
    void LORATracker::noteStampedCopy_(const mac0::WireBurstFrame &frame, int64_t stamp_at_us)
    {
      StampedBurst &b = this->stamped_acc_;
      const int32_t write_us = (int32_t) (this->last_fire_us_ - stamp_at_us);
      if (b.copies == 0 || write_us > b.write_max_us)
        b.write_max_us = write_us;
      b.fcnt = frame.fcnt();
      b.dst  = frame.dst();
      b.port = frame.port();
      b.len  = (uint16_t) frame.packedSize();
      b.copies++;
      if (!this->last_tx_timed_)
        return;
      const int32_t on_air_us = write_us + this->last_tx_radio_us_;
      if (b.timed == 0)
        b.first_us = b.min_us = b.max_us = on_air_us;
      else if (on_air_us < b.min_us)
        b.min_us = on_air_us;
      else if (on_air_us > b.max_us)
        b.max_us = on_air_us;
      b.timed++;
    }

    void LORATracker::publishStampedBurst_()
    {
      if (this->stamped_acc_.copies == 0 || this->stamped_report_due_.load(std::memory_order_acquire))
        return;
      this->stamped_rep_ = this->stamped_acc_;
      this->stamped_report_due_.store(true, std::memory_order_release);
    }

    void LORATracker::reportStampedOnAir()
    {
      if (!this->stamped_report_due_.load(std::memory_order_acquire))
        return;
      const StampedBurst b = this->stamped_rep_;
      this->stamped_report_due_.store(false, std::memory_order_release);
      if (b.timed == 0)
        ESP_LOGI(TAG, "stamped frame fcnt %u to %u port %u (%u B): 0 of %u copies timed, latest TX write %+d us",
                 (unsigned) b.fcnt, (unsigned) b.dst, (unsigned) b.port, (unsigned) b.len, (unsigned) b.copies,
                 (int) b.write_max_us);
      else
        ESP_LOGI(TAG, "stamped frame fcnt %u to %u port %u (%u B): %u of %u copies timed, on air %+d..%+d us "
                      "after their stamps (first copy %+d), latest TX write %+d us",
                 (unsigned) b.fcnt, (unsigned) b.dst, (unsigned) b.port, (unsigned) b.len, (unsigned) b.timed,
                 (unsigned) b.copies, (int) b.min_us, (int) b.max_us, (int) b.first_us, (int) b.write_max_us);
    }

    // Send task, after TxDone: keeps the figures of a late transmit for loop().
    void LORATracker::noteLateTx_(int64_t target_us, int64_t written_us)
    {
      const int32_t write_us  = (int32_t) (this->last_fire_us_ - target_us);
      const int32_t on_air_us = write_us + (this->last_tx_timed_ ? this->last_tx_radio_us_ : 0);
      if (on_air_us <= kLateTxUs || this->late_tx_due_.load(std::memory_order_acquire))
        return;
      LateTx &l    = this->late_tx_;
      l.len        = (uint16_t) this->tx_prepared_len_;
      l.timed      = this->last_tx_timed_;
      l.on_air_us  = on_air_us;
      l.ready_us   = (int32_t) (this->tx_ready_us_ - target_us);
      l.write_us   = write_us;
      l.written_us = (int32_t) (written_us - target_us);
      l.polled_us  = (int32_t) (lora_lastTxDoneUs() - target_us -
                               (int64_t) loratiming::downlinkTimeOnAirUs(this->tx_prepared_len_));
      this->late_tx_due_.store(true, std::memory_order_release);
    }

    void LORATracker::reportLateTransmit()
    {
      if (!this->late_tx_due_.load(std::memory_order_acquire))
        return;
      const LateTx l = this->late_tx_;
      this->late_tx_due_.store(false, std::memory_order_release);
      // TxDone by interrupt, less the air time, is the on-air figure itself.
      ESP_LOGW(TAG, "late transmit, %u B, %+d us after its instant: ready %+d, TX write %+d, write done %+d, "
                    "TxDone polled %+d, interrupt %+d us%s",
               (unsigned) l.len, (int) l.on_air_us, (int) l.ready_us, (int) l.write_us, (int) l.written_us,
               (int) l.polled_us, (int) (l.timed ? l.on_air_us : 0), l.timed ? "" : " (none)");
    }

    void LORATracker::drainTxAccuracyReport_()
    {
      const uint32_t n = this->tx_acc_radio_.n;
      if (n == this->rep_acc_n_)
        return;
      const int64_t now = esp_timer_get_time();
      if (this->rep_acc_us_ != 0 && now - this->rep_acc_us_ < 60000000)
        return;
      this->rep_acc_us_ = now;
      this->rep_acc_n_  = n;
      ESP_LOGI(TAG, "tx accuracy (totals): radio start n %u mean %d min %d max %d us; software late n %u mean %d "
                    "min %d max %d us",
               (unsigned) n, (int) this->tx_acc_radio_.mean_us(), (int) this->tx_acc_radio_.min_us,
               (int) this->tx_acc_radio_.max_us, (unsigned) this->tx_acc_late_.n,
               (int) this->tx_acc_late_.mean_us(), (int) this->tx_acc_late_.min_us, (int) this->tx_acc_late_.max_us);
    }

    // The send task's anomaly counters, reported from the loop at most every
    // 10 s and only when one moved (HB8: nothing logs on the send task).
    void LORATracker::drainTxAnomalyReport_()
    {
      const uint32_t late   = this->tx_late_placed_;
      const uint32_t mark   = this->tx_mark_late_;
      const uint32_t stamp  = this->tx_stamp_misses_;
      const uint32_t seal   = this->tx_seal_drops_;
      const uint32_t supers = this->tx_superseded_drops_;
      if (late == this->rep_late_ && mark == this->rep_mark_ && stamp == this->rep_stamp_ &&
          seal == this->rep_seal_ && supers == this->rep_supers_)
        return;
      const int64_t now = esp_timer_get_time();
      if (this->rep_last_us_ != 0 && now - this->rep_last_us_ < 10000000)
        return;
      this->rep_last_us_ = now;
      ESP_LOGW(TAG, "tx anomalies (totals): placed late %u (last %lld us), on-mark late %u "
                    "(last %lld us), stamp misses %u, copies dropped unsealed %u, "
                    "superseded frames dropped %u",
               (unsigned) late, (long long) this->tx_last_late_us_, (unsigned) mark,
               (long long) this->tx_last_mark_late_us_, (unsigned) stamp, (unsigned) seal,
               (unsigned) supers);
      this->rep_late_   = late;
      this->rep_mark_   = mark;
      this->rep_stamp_  = stamp;
      this->rep_seal_   = seal;
      this->rep_supers_ = supers;
    }

    // H-1 acceptance gate: bucket one copy-sealer (BurstFrame::seal) latency sample and,
    // every kTagLatencyReportEvery samples, log a p50/p99/max/n summary
    // computed from the cumulative bucket counts, then reset for the next
    // window. Buckets rather than raw samples because the gate only needs
    // percentiles against a 1ms/3ms budget, not individual values.
    // Security review finding 8: this is called from inside sendPacketBurst's
    // per-copy retag loop — the exact interval H-1 measures — so it must
    // never do anything whose own cost could perturb that measurement or
    // push a copy's actual send past its declared fire instant. Bucketing a
    // sample is a few array writes, cheap and bounded; the synchronous
    // ESP_LOGW a full report used to do right here was not; it is now only
    // computed here and drained by loop() instead, off the hot path.
    void LORATracker::noteTagWriteLatencyUs_(uint32_t us, int64_t at_us, int copy)
    {
      uint32_t bucket = us / kTagLatencyBucketUs;
      if (bucket > kTagLatencyBuckets)
        bucket = kTagLatencyBuckets;
      this->tag_latency_hist_[bucket]++;
      this->tag_latency_n_++;
      if (us > this->tag_latency_max_us_)
      {
        // Which sample it was, so a bench log can line the max up with what
        // else ran then (2026-10-19: one 13.5 ms max, no way to place it).
        this->tag_latency_max_us_   = us;
        this->tag_latency_max_at_us_ = at_us;
        this->tag_latency_max_copy_  = copy;
      }

      if (this->tag_latency_n_ < kTagLatencyReportEvery)
        return;

      const uint32_t total = this->tag_latency_n_;
      const uint32_t p50_target = (total + 1) / 2;
      const uint32_t p99_target = (total * 99 + 99) / 100;
      uint32_t cum = 0;
      uint32_t p50_us = 0, p99_us = 0;
      bool have_p50 = false, have_p99 = false;
      bool p50_saturated = false, p99_saturated = false;
      for (uint32_t b = 0; b <= kTagLatencyBuckets; b++)
      {
        cum += this->tag_latency_hist_[b];
        const bool overflow = (b == kTagLatencyBuckets);
        const uint32_t bucket_us = overflow ? (kTagLatencyBuckets * kTagLatencyBucketUs)
                                             : ((b + 1) * kTagLatencyBucketUs);
        if (!have_p50 && cum >= p50_target)
        {
          p50_us = bucket_us;
          p50_saturated = overflow;
          have_p50 = true;
        }
        if (!have_p99 && cum >= p99_target)
        {
          p99_us = bucket_us;
          p99_saturated = overflow;
          have_p99 = true;
        }
      }

      // Security review finding 8: the overflow bucket's edge (4000us) is
      // numerically identical to the last real bucket's own edge, so a run
      // whose tail is entirely past the histogram's range used to print the
      // same "~4000us" a run with no tail at all would — max partly
      // compensated, but p50/p99 themselves gave no hint. Flagging each one
      // that landed there separately makes a saturated run visibly distinct
      // from a merely-at-the-edge one.
      this->tag_latency_report_n_          = total;
      this->tag_latency_report_p50_us_     = p50_us;
      this->tag_latency_report_p50_sat_    = p50_saturated;
      this->tag_latency_report_p99_us_     = p99_us;
      this->tag_latency_report_p99_sat_    = p99_saturated;
      this->tag_latency_report_max_us_     = this->tag_latency_max_us_;
      this->tag_latency_report_max_at_us_  = this->tag_latency_max_at_us_;
      this->tag_latency_report_max_copy_   = this->tag_latency_max_copy_;
      this->tag_latency_report_ready_      = true;

      this->tag_latency_hist_.fill(0);
      this->tag_latency_n_ = 0;
      this->tag_latency_max_us_ = 0;
    }

    // Drains a report noteTagWriteLatencyUs_() left waiting, from loop() —
    // never from inside the burst retag path. See that function's banner.
    void LORATracker::drainTagLatencyReport_()
    {
      if (!this->tag_latency_report_ready_)
        return;
      this->tag_latency_report_ready_ = false;
      ESP_LOGW(TAG, "H-1 tag-write latency: n=%u p50~%s%uus p99~%s%uus max=%uus "
                    "(copy %d, at uptime %lld ms)",
               this->tag_latency_report_n_,
               this->tag_latency_report_p50_sat_ ? ">" : "", this->tag_latency_report_p50_us_,
               this->tag_latency_report_p99_sat_ ? ">" : "", this->tag_latency_report_p99_us_,
               this->tag_latency_report_max_us_, this->tag_latency_report_max_copy_,
               (long long) (this->tag_latency_report_max_at_us_ / 1000));
    }

    // ---- B5: PREPARE / FIRE -------------------------------------------
    //
    // Everything a transmit does splits cleanly in two. PREPARE is idling the
    // radio, setting the TX preamble, arming the FIFO pointer and clocking the
    // payload in — SPI work whose duration varies with payload length and with
    // whatever else is on the bus. FIRE is one register write, and it is the
    // instant the frame actually starts going out.
    //
    // Doing them together means the fire instant inherits all of PREPARE's
    // variance, which is what B5's "p99 fire residual < 200 us" gate is about
    // and what Mode B's grid needs bounded. Separated, a caller can prepare
    // early — at leisure, whenever the radio is free — and fire at a computed
    // instant with only one register write in front of it.
    //
    // The radio mutex is taken by PREPARE and released by FIRE. That is
    // deliberate: between them the FIFO holds a half-built frame, and a
    // concurrent receive on the main loop would read it out from under us.
    // tx_prepared_ makes a missing FIRE detectable rather than a deadlock.
    // ---------------------------------------------------------------------

    bool LORATracker::preparePacket(uint8_t *data, size_t len)
    {
      if (this->tx_prepared_)
      {
        // A previous PREPARE was never fired. Its mutex is still held and its
        // bytes are still in the FIFO; overwriting them silently would send a
        // spliced frame. Abandon the old one explicitly.
        ESP_LOGE(TAG, "preparePacket called twice, discarding the first");
        this->abortPreparedPacket();
      }

      this->tx_holds_radio_.store(true);
      if (this->radio_mutex_ != nullptr)
        xSemaphoreTake(this->radio_mutex_, portMAX_DELAY);
      this->trace_('P');   // the radio leaves RX here, 15 ms (kPrepareLeadUs) before its copy fires

      // A frame that finished while this copy waited for the mutex is still in the FIFO, and the
      // payload written below would overwrite it (both FIFO bases are 0): read it first.
      if ((lora_readInterrupts() & LORA_IRQ_FLAG_RX_DONE) != 0)
      {
        const int64_t now_us = esp_timer_get_time();
        this->readLocked_(now_us, this->have_poll_baseline_ ? (now_us - this->last_poll_us_) : 0);
      }

      lora_idle();

      // Only the preamble length is per-packet.
      //
      // Spreading factor, coding rate, bandwidth, sync word and CRC were being
      // re-written before EVERY copy of every burst, each one a register
      // read-modify-write over SPI, none of them ever changing: setup() above
      // already writes exactly these values and nothing alters them at
      // runtime. Seventeen copies paid for it seventeen times, all of it
      // between the caller's decision to send and the radio actually firing.
      //
      // The preamble genuinely does alternate (the hub transmits the longer
      // downlink preamble and receives the uplink one, restored after the packet
      // in firePacket), so it stays.
      lora_setPreambleLength(loratiming::kDownlinkPreambleSymbols);
      // TxDone raises DIO0 while this copy is on the air (firePacket maps it back).
      lora_setInterruptMode(0 /* DIO0 */, LORA_IRQ_DIO0_TXDONE);
      this->tx_prepared_len_ = (uint32_t) len;

      const int status = lora_beginPacket();
      if (status == 0)
      {
        ESP_LOGW(TAG, "Already Xmitting");
      }

      lora_write(data, len);
      this->tx_ready_us_ = esp_timer_get_time();
      this->tx_prepared_ = true;
      return status != 0;
    }

    void LORATracker::abortPreparedPacket()
    {
      if (!this->tx_prepared_)
        return;

      // Leave the radio listening rather than half-armed for a transmit.
      lora_setPreambleLength(loratiming::kUplinkPreambleSymbols);
      lora_receive(0);
      this->tx_prepared_ = false;
      this->tx_holds_radio_.store(false);

      if (this->radio_mutex_ != nullptr)
        xSemaphoreGive(this->radio_mutex_);
    }

    bool LORATracker::firePacket(int64_t not_before_us)
    {
      if (!this->tx_prepared_)
      {
        ESP_LOGE(TAG, "firePacket with nothing prepared");
        return false;
      }

      // Above the main loop, which shares this core, until the TX write is done:
      // otherwise the tick can hand it the core just before the instant.
      // Given back as a constant: uxTaskPriorityGet() would report an inherited priority.
      vTaskPrioritySet(nullptr, kFirePriority);

      // Hold to the requested instant. A busy wait, deliberately: the whole
      // point of the split is that nothing schedulable stands between here and
      // the register write, and at these distances (a caller that prepared
      // early is waiting hundreds of microseconds, not milliseconds) yielding
      // would reintroduce exactly the variance being removed. A caller that
      // wants to wait longer should prepare later.
      if (not_before_us > 0)
      {
        // The cap has to bound the DEADLINE, not the first sleep. Capping
        // `remaining` and then recomputing it from not_before_us inside the
        // loop put the ceiling back where it started on every iteration: the
        // loop spun to not_before_us however far away that was. Since
        // preparePacket() takes the radio mutex and only firePacket() gives it,
        // an uncapped spin here holds the mutex — and so blocks the main
        // ESPHome loop, which takes it in checkReception() — until the task
        // watchdog fires, with nothing logged to say why.
        const int64_t write_at = not_before_us - kRadioStartUs;
        const int64_t deadline =
            std::min(write_at,
                     esp_timer_get_time() + (int64_t) kMaxFireBusyWaitUs);
        if (deadline < write_at)
        {
          ESP_LOGW(TAG, "firePacket asked to wait %lld us, capping at %d",
                   (long long) (not_before_us - esp_timer_get_time()),
                   (int) kMaxFireBusyWaitUs);
        }
        int64_t remaining = deadline - esp_timer_get_time();
        while (remaining > 0)
        {
          esphome::delayMicroseconds((uint32_t) remaining);
          remaining = deadline - esp_timer_get_time();
        }
      }

      this->last_fire_us_ = esp_timer_get_time();   // checked against the stamp
      lora_tx();   // THE fire instant
      const int64_t written_us = esp_timer_get_time();
      vTaskPrioritySet(nullptr, kTxTaskPriority);
      this->trace_('T', 0, 0, 0, this->last_fire_us_);

      const int ok = lora_waitTxDone();
      this->trace_('E');
      if (ok == 0)
      {
        ESP_LOGW(TAG, "TX timeout");
      }
      this->noteTxAccuracy_(not_before_us);
      if (ok != 0 && not_before_us > 0)
        this->noteLateTx_(not_before_us, written_us);
      lora_setInterruptMode(0 /* DIO0 */, LORA_IRQ_DIO0_RXDONE);

      lora_setPreambleLength(loratiming::kUplinkPreambleSymbols);
      this->tx_prepared_ = false;
      this->tx_holds_radio_.store(false);

      if (this->radio_mutex_ != nullptr)
        xSemaphoreGive(this->radio_mutex_);

      // Outside the mutex: ESP_LOGI formats and writes to the UART, and at
      // 115200 baud a 40-character line is ~3.5 ms of the radio held idle.
      ESP_LOGI(TAG, "Packet sent");
      return ok != 0;
    }

    void LORATracker::sendPacketBytes(uint8_t *data, size_t len)
    {
      this->sendPacketAt(data, len, /*not_before_us=*/0);
    }

    void LORATracker::sendPacketAt(uint8_t *data, size_t len, int64_t not_before_us)
    {
      // Logging BEFORE the mutex, for the same reason as in firePacket — and
      // VERBOSE, because a stamped copy's fire instant is already chosen when
      // this runs: a UART line here (~3.5 ms at 115200 baud, 17 per burst) is
      // spent out of kStampLeadUs.
      ESP_LOGV(TAG, "Sending packet of length %u", (unsigned) len);

      this->preparePacket(data, len);
      this->firePacket(not_before_us);
    }

    // Every node's listener: it sends through this tracker and receives every
    // uplink (checkReception's fan-out).
    void LORATracker::register_client(LORAClient *client)
    {
      this->register_listener(client);
      this->clients_.push_back(client);
    }

    void LORATracker::register_listener(LORAListener *listener)
    {
      listener->set_parent(this);   // lets the listener send via the radio
    }

    // Initialize the handoff queue and the buffer pool
    esp_err_t LORATracker::init_memory_pool(void)
    {
      // Create the handoff queue - use queue registry for debugging
      data_queue = xQueueCreate(loratx::kQueueDepth, sizeof(tx_buffer_t *));
      if (!data_queue)
      {
        ESP_LOGE(TAG, "Failed to create queues");
        return ESP_FAIL;
      }
      vQueueAddToRegistry(data_queue, "DataQueue");
      return this->pool_.init();
    }

    esp_err_t TxPool::init()
    {
      // Create queues - use queue registry for debugging
      this->free_queue_ = xQueueCreate(loratx::kPoolSize, sizeof(tx_buffer_t *));
      if (!this->free_queue_)
      {
        ESP_LOGE(TAG, "Failed to create queues");
        return ESP_FAIL;
      }

      vQueueAddToRegistry(this->free_queue_, "FreeBuffers");

      // Create mutex for pool protection
      this->mutex_ = xSemaphoreCreateMutex();
      if (!this->mutex_)
      {
        ESP_LOGE(TAG, "Failed to create mutex");
        return ESP_FAIL;
      }

      // Initialize all buffers in pool
      for (int i = 0; i < loratx::kPoolSize; i++)
      {
        memset(&this->buffers_[i], 0, sizeof(tx_buffer_t));
        this->buffers_[i].magic = loratx::kBufferMagic;
        this->buffers_[i].in_use = 0;
        this->buffers_[i].ref_count = 0;

        tx_buffer_t *buffer = &this->buffers_[i];
        if (xQueueSend(this->free_queue_, &buffer, 0) != pdTRUE)
        {
          ESP_LOGE(TAG, "Failed to initialize free buffer queue");
          return ESP_FAIL;
        }
      }

      ESP_LOGI(TAG, "Memory pool initialized with %d buffers", loratx::kPoolSize);
      return ESP_OK;
    }

    uint32_t LORATracker::poolAllocationFailures() const
    {
      return this->pool_.allocation_failures();
    }

    // Get a free buffer from the pool (thread-safe)

    tx_buffer_t *TxPool::get(TickType_t timeout)
    {
      tx_buffer_t *buffer = NULL;

      if (xQueueReceive(this->free_queue_, &buffer, timeout) != pdTRUE)
      {
        this->stats_.allocation_failures++;
        return NULL;
      }

      // Take mutex to safely modify buffer state
      if (xSemaphoreTake(this->mutex_, portMAX_DELAY) == pdTRUE)
      {
        // Validate buffer
        if (!this->validate(buffer))
        {
          xSemaphoreGive(this->mutex_);
          return NULL;
        }

        // Check if buffer is already in use (should never happen)
        if (buffer->in_use)
        {
          ESP_LOGE(TAG, "Buffer %p already in use!", buffer);
          xSemaphoreGive(this->mutex_);
          this->stats_.invalid_buffer_errors++;
          return NULL;
        }

        // Mark buffer as in use
        buffer->in_use = 1;
        buffer->ref_count = 1;
        buffer->length = 0;
        buffer->timestamp = xTaskGetTickCount();
        memset(buffer->data, 0, loratx::kBufferSize);

        this->stats_.buffers_allocated++;

        xSemaphoreGive(this->mutex_);
        return buffer;
      }

      ESP_LOGE(TAG, "Failed to take mutex in get_free_buffer");
      return NULL;
    }

    // Return a buffer to the free pool (thread-safe)
    esp_err_t TxPool::put(tx_buffer_t *buffer)
    {
      if (!this->validate(buffer))
      {
        return ESP_ERR_INVALID_ARG;
      }

      // Take mutex to safely modify buffer state
      if (xSemaphoreTake(this->mutex_, portMAX_DELAY) != pdTRUE)
      {
        ESP_LOGE(TAG, "Failed to take mutex in return_buffer_to_pool");
        return ESP_FAIL;
      }

      // Check for double-free
      if (!buffer->in_use)
      {
        ESP_LOGE(TAG, "Double-free detected for buffer %p", buffer);
        this->stats_.double_free_attempts++;
        xSemaphoreGive(this->mutex_);
        return ESP_ERR_INVALID_STATE;
      }

      // Decrement reference count
      if (buffer->ref_count > 0)
      {
        buffer->ref_count--;
      }

      // Only return to pool if no more references
      if (buffer->ref_count == 0)
      {
        buffer->in_use = 0;
        buffer->length = 0;

        // Clear sensitive data
        memset(buffer->data, 0, loratx::kBufferSize);

        xSemaphoreGive(this->mutex_);

        // Return to free pool
        if (xQueueSend(this->free_queue_, &buffer, 0) != pdTRUE)
        {
          ESP_LOGE(TAG, "Failed to return buffer to pool (queue full)");
          return ESP_FAIL;
        }

        this->stats_.buffers_freed++;
      }
      else
      {
        xSemaphoreGive(this->mutex_);
      }

      return ESP_OK;
    }

    // Validate buffer belongs to pool and has correct magic number
    bool TxPool::validate(tx_buffer_t *buffer)
    {
      if (!buffer)
      {
        ESP_LOGE(TAG, "NULL buffer pointer");
        return false;
      }

      // Check if pointer is within pool bounds
      if (buffer < this->buffers_ || buffer >= &this->buffers_[loratx::kPoolSize])
      {
        ESP_LOGE(TAG, "Buffer pointer %p outside pool range", buffer);
        this->stats_.invalid_buffer_errors++;
        return false;
      }

      // Check magic number
      if (buffer->magic != loratx::kBufferMagic)
      {
        ESP_LOGE(TAG, "Buffer %p has invalid magic: 0x%08lX", buffer, buffer->magic);
        this->stats_.invalid_buffer_errors++;
        return false;
      }

      return true;
    }

  } // namespace esphome::lora_tracker
}
