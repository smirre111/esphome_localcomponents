// GroupHubHost.cpp -- see GroupHubHost.h.
#include "lora_client_internal.h"

#include "esphome/components/lora_client/GroupHubHost.h"
#include "esphome/components/lora_client/LoraTiming.h"

namespace esphome
{
  namespace lora_tracker
  {
    namespace
    {
      const char *const kGroupTag = "lora_group";
      // The hub holds the channel in RX this long after a frame a node answers
      // (LORATracker::responseWindowMs). GroupKeyBook's listen window is at most this.
      constexpr int64_t kReplyWindowUs = 400'000;
    }  // namespace

    class GroupHubHost::Impl : public GroupHost
    {
    public:
      Impl() : coordinator(*this, kHubAddress) {}

      GroupCoordinator coordinator;
      LORATracker     *tracker{nullptr};

      // ---- GroupHost ---------------------------------------------------------------
      bool member(uint8_t addr, MemberView *out) override
      {
        LORAListener *l = LORAListener::by_address(addr);
        if (l == nullptr)
          return false;
        if (this->tracker == nullptr)
          this->tracker = l->tracker();
        const LORAListener::GroupView v = l->group_view();
        out->awake         = v.awake;
        out->session_ok    = v.session_ok;
        out->key_installed = v.key_installed;
        out->placeable     = v.placeable;
        out->aligned       = v.aligned;
        out->slot          = v.slot;
        return true;
      }
      bool gridStarted() override { return this->tracker != nullptr && this->tracker->gridStarted(); }
      int64_t nowUs() override { return esp_timer_get_time(); }
      bool wallClock(uint32_t *epoch_s) override
      {
        // Any member's clock is the hub's.
        for (uint8_t a : this->members_)
          if (LORAListener *l = LORAListener::by_address(a))
            return l->group_wall_clock(epoch_s);
        return false;
      }
      bool gridStamp(int64_t t_us, uint32_t *round, uint32_t *offset_us) override
      {
        if (!this->gridStarted())
          return false;
        const int64_t rel = t_us - this->tracker->gridAnchorUs();
        if (rel < 0)
          return false;
        *round     = (uint32_t) (rel / (int64_t) timedgrid::kRoundUs);
        *offset_us = (uint32_t) (rel % (int64_t) timedgrid::kRoundUs);
        return true;
      }
      static size_t onAir_(size_t len) { return len + macwire::kStampBytes; }
      int64_t burstStartUs() override
      {
        return esp_timer_get_time() + (this->tracker != nullptr ? this->tracker->txDrainUs() : 0);
      }
      int64_t burstAirEndUs(int64_t start_us, size_t len) override
      {
        return start_us + (int64_t) (loratiming::kBurstCopies - 1) * loratiming::kBurstCopyStrideUs +
               (int64_t) loratiming::downlinkTimeOnAirUs((uint32_t) onAir_(len));
      }
      int64_t placedAirUs(size_t len) override
      {
        return (int64_t) loratiming::downlinkTimeOnAirUs((uint32_t) onAir_(len));
      }
      int64_t replyWindowUs() override { return kReplyWindowUs; }
      int64_t nextClearT0(uint8_t member, int64_t not_before_us, size_t len, bool expects_reply) override
      {
        // Through the member's own listener: its slot, and its own last placement is
        // cleared too (slots are not unique, so never look a member up by slot).
        LORAListener *l = LORAListener::by_address(member);
        return l != nullptr ? l->group_next_mark(not_before_us, len, expects_reply) : not_before_us;
      }

      bool sendBurst(const uint8_t *frame, size_t len, uint32_t skey, uint32_t gen,
                     const mac2::FrameSeal &seal, bool expects_reply, bool urgent) override
      {
        if (this->tracker == nullptr)
          return false;
        TxPolicy p;
        p.supersede_key = skey;
        p.supersede_gen = gen;
        p.on_mark       = false;
        p.expects_reply = expects_reply;
        if (urgent)
          p.priority = 0;   // a STOP goes first
        p.sealer        = seal.sealed ? &mac2::LinkSecurity::copySealerV1 : nullptr;
        p.seal_binding  = seal.binding();
        return this->tracker->send(const_cast<uint8_t *>(frame), len, p);
      }
      bool sendPlaced(uint8_t member, const uint8_t *frame, size_t len, int64_t t0_us,
                      uint32_t skey, uint32_t gen, const mac2::FrameSeal &seal,
                      bool expects_reply, bool urgent) override
      {
        LORAListener *l = LORAListener::by_address(member);
        const bool ok = l != nullptr && l->group_send_placed(frame, len, t0_us, skey, gen, seal, expects_reply, urgent);
        // The slot plan, one line per copy: where on the hub clock it is placed, relative to now.
        ESP_LOGI(kGroupTag, "placed copy cmd %u for node %u at +%lld ms (%s)%s", (unsigned) gen,
                 (unsigned) member, (long long) ((t0_us - esp_timer_get_time()) / 1000),
                 expects_reply ? "answered" : "repeat", ok ? "" : " REFUSED: no free buffer");
        return ok;
      }
      bool sendUnicast(uint8_t member, const GroupCommand &cmd) override
      {
        LORAListener *l = LORAListener::by_address(member);
        return l != nullptr && l->group_send_cover_op(cmd.is_position, cmd.position, cmd.operation);
      }

      bool sendFallback(uint8_t member, const GroupCommand &cmd, uint32_t cmd_id,
                        uint32_t floor_fcnt) override
      {
        LORAListener *l = LORAListener::by_address(member);
        return l != nullptr && l->group_send_fallback(cmd.is_position, cmd.position, cmd.operation,
                                                      cmd_id, floor_fcnt);
      }

      void purgeCover(uint8_t member, uint32_t cmd_id) override
      {
        if (LORAListener *l = LORAListener::by_address(member))
          l->group_purge_cover_op(cmd_id);
      }

      void refreshClock(uint8_t member) override
      {
        if (LORAListener *l = LORAListener::by_address(member))
          l->send_timesync();
      }

      std::vector<uint8_t> members_;   // the room being commanded (set by command())
    };

    GroupHubHost::GroupHubHost() : impl_(new Impl()) {}

    GroupHubHost &GroupHubHost::hub()
    {
      static GroupHubHost h;
      return h;
    }

    GroupHost &GroupHubHost::host() { return *this->impl_; }

    GroupHubHost::Issued GroupHubHost::issue(uint8_t group_id, const GroupCommand &cmd)
    {
      Issued out;
      out.result = this->command(group_id, cmd);
      if (out.result.status == GroupCoordinator::Status::Sent ||
          out.result.status == GroupCoordinator::Status::UnknownRoom)
        return out;   // sent as a room command; or no such room: nothing to fall back to
      out.fell_back = true;
      std::vector<uint8_t> members;
      groupbook::GroupKeyBook::hub().room(group_id, &members, nullptr);
      for (uint8_t a : members)
        if (LORAListener *l = LORAListener::by_address(a))
          if (l->group_send_cover_op(cmd.is_position, cmd.position, cmd.operation))
            ++out.unicast_sent;
      ESP_LOGW(kGroupTag, "room %u: no group frame (status %d, refused %d) — ordinary op to %u of %u members",
               (unsigned) group_id, (int) out.result.status, (int) out.result.refused,
               out.unicast_sent, (unsigned) members.size());
      return out;
    }

    bool GroupHubHost::has_pending(uint8_t addr) const
    {
      return this->impl_->coordinator.hasPending(addr);
    }

    bool GroupHubHost::note_ack(uint8_t addr, uint32_t key_id, uint32_t fcnt, bool ok)
    {
      const bool ours = this->impl_->coordinator.onAck(addr, key_id, fcnt, ok);
      if (ours)
      {
        // For the hardware measurements: where in its slot window each ack lands, against
        // the planned start (an ack is due between ~370 ms and ~130 ms before it).
        const int64_t start = this->impl_->coordinator.startAtFor(key_id, fcnt);
        ESP_LOGI(kGroupTag, "ack %s from node %u for group frame %u, %lld ms before the planned start",
                 ok ? "OK" : "ERROR", (unsigned) addr, (unsigned) fcnt,
                 (long long) (start != 0 ? (start - esp_timer_get_time()) / 1000 : 0));
      }
      return ours;
    }

    void GroupHubHost::clearForTest() { this->impl_->coordinator.clearForTest(); }


    void GroupHubHost::tick()
    {
      Impl &im = *this->impl_;
      // An ack the RX task already read but the main loop has not dispatched yet must count before a
      // fallback is judged late: hand the queued frames over first (this runs on the main task).
      if (im.tracker != nullptr)
        im.tracker->checkReception();
      for (const GroupCoordinator::Event &e : im.coordinator.tick(esp_timer_get_time()))
        ESP_LOGW(kGroupTag, "room %u cmd %u: node %u did not confirm the group frame — %s",
                 (unsigned) e.group_id, (unsigned) e.cmd_id, (unsigned) e.addr,
                 e.queued ? "unicast fallback sent (same cmd_id)"
                          : "no fallback (it has a newer command of its own, or sleeps)");
    }

    GroupCoordinator::Result GroupHubHost::command(uint8_t group_id, const GroupCommand &cmd)
    {
      Impl &im = *this->impl_;
      im.tracker = nullptr;
      im.members_.clear();
      groupbook::GroupKeyBook::hub().room(group_id, &im.members_, nullptr);
      for (uint8_t a : im.members_)
        if (LORAListener *l = LORAListener::by_address(a))
          if (l->tracker() != nullptr)
          {
            im.tracker = l->tracker();
            break;
          }

      const GroupCoordinator::Result r = im.coordinator.command(group_id, cmd);

      if (r.status != GroupCoordinator::Status::Sent)
      {
        ESP_LOGW(kGroupTag, "room %u: command not sent (status %d, refused %d)", (unsigned) group_id,
                 (int) r.status, (int) r.refused);
        return r;
      }
      unsigned n[5] = {0, 0, 0, 0, 0};
      for (const auto &m : r.members)
      {
        ++n[(int) m.disp];
        if (!m.queued && m.disp != groupplan::Disp::Asleep && m.disp != groupplan::Disp::NoSession)
          ESP_LOGW(kGroupTag, "room %u: node %u not queued (%d); ordinary op %s", (unsigned) group_id,
                   (unsigned) m.addr, (int) m.disp, m.fell_back ? "sent instead" : "NOT sent");
      }
      ESP_LOGI(kGroupTag,
               "room %u cmd %u fcnt %u: burst %u, placed %u, ordinary op %u, not reached %u; start in %lld ms",
               (unsigned) group_id, (unsigned) r.cmd_id, (unsigned) r.fcnt,
               n[(int) groupplan::Disp::Burst], n[(int) groupplan::Disp::Placed],
               n[(int) groupplan::Disp::Unicast],
               n[(int) groupplan::Disp::Asleep] + n[(int) groupplan::Disp::NoSession],
               (long long) (r.start_at_us != 0 ? (r.start_at_us - esp_timer_get_time()) / 1000 : 0));
      return r;
    }
  }  // namespace lora_tracker
}  // namespace esphome
