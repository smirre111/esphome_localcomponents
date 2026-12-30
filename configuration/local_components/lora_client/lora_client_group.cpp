// lora_client_group.cpp -- what a listener tells and does for a ROOM command
// (GroupHubHost.h). The decisions are GroupPlan's and the coordinator's; this is
// the listener's side of it: its state as the unicast path reads it, placing one
// copy at its own mark, the ordinary op, and giving way to a newer room command.
// Loop task only (docs/threading-model.md).
#include "lora_client_internal.h"

namespace esphome
{
  namespace lora_tracker
  {
    LORAListener *LORAListener::by_address(uint8_t addr)
    {
      for (LORAListener *l : group_registry_())
        if (l->short_address() == addr)
          return l;
      return nullptr;
    }

    LORAListener::GroupView LORAListener::group_view() const
    {
      GroupView v;
      v.awake         = !this->node_asleep_();
      v.session_ok    = this->session_.confirmed() && !this->session_.relogin_pending();
      v.key_installed = this->group_key_installed_;
      v.slot          = this->grid_slot_;
      v.aligned       = this->grid_aligned_ && this->parent_ != nullptr && this->parent_->gridStarted();
      v.placeable     = v.aligned &&
                        this->link_.tx_policy_now() == timedmode::TxPolicy::SingleShot;
      return v;
    }

    int64_t LORAListener::group_next_mark(int64_t not_before_us, size_t len, bool expects_reply) const
    {
      return this->link_.next_placement_t0(not_before_us, 1, len, expects_reply);
    }

    bool LORAListener::group_send_placed(const uint8_t *frame, size_t len, int64_t t0_us,
                                         uint32_t supersede_key, uint32_t supersede_gen,
                                         const mac2::FrameSeal &seal, bool expects_reply, bool urgent)
    {
      if (this->parent_ == nullptr)
        return false;
      TxPolicy p;
      p.copies        = 1;
      p.expects_reply = expects_reply;
      p.earliest_us   = loratiming::fireInstantUs(t0_us, 0);
      p.supersede_key = supersede_key;
      p.supersede_gen = supersede_gen;
      // The node takes no timing from a group frame, so the mark is not a phase sample.
      p.on_mark = false;
      p.urgent  = urgent;   // a STOP copy may go into a running burst's gap
      if (!this->mac0_send_(frame, len, p, seal))
        return false;
      this->link_.note_placed_t0(t0_us);
      return true;
    }

    bool LORAListener::group_send_cover_op(bool is_position, float position, int32_t operation)
    {
      return is_position
                 ? this->send_cover_operation(LORA_COVER_OPERATION__COVOP_POSITION, 0, position)
                 : this->send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, operation, 0.0f);
    }

    bool LORAListener::group_send_fallback(bool is_position, float position, int32_t operation,
                                           uint32_t cmd_id, uint32_t floor_fcnt)
    {
      // Any cover op of this node's own that is still alive was issued after the room
      // command (the purge forgot the older ones) and is what the blind should do.
      if ((this->ctl_cmd_.kind == ControlCommand::Kind::COVER && this->ctl_busy_()) ||
          this->ctl_queue_.hasCover())
        return false;
      deliverypolicy::ControlCmd c{};
      c.is_cover     = true;
      c.covop_case   = is_position ? LORA_COVER_OPERATION__COVOP_POSITION
                                   : LORA_COVER_OPERATION__COVOP_OPERATION;
      c.operation    = is_position ? 0 : operation;
      c.position     = is_position ? position : 0.0f;
      c.forced_cmd_id = cmd_id;
      c.floor_fcnt   = floor_fcnt;
      c.keep_session = true;
      return this->ctl_submit_(c);
    }

    void LORAListener::group_purge_cover_op(uint32_t cmd_id)
    {
      // A cover op waiting behind the one in flight is simply forgotten.
      this->ctl_queue_.dropCover();
      if (this->ctl_cmd_.kind != ControlCommand::Kind::COVER || !this->ctl_busy_())
        return;
      // The one in flight: its ladder stops (timer, wait, ack ids) and a copy still
      // queued under this node's key is stale. This is the ORDERING guarantee, not only
      // hygiene: the node's unicast guard is the session's, which a group command does not
      // advance (a forged group id must not shut the session out), so an older unicast
      // heard after the room command WOULD run. Purging it here is what prevents that.
      this->dlv_.cancel(CH_CONTROL);
      this->ctl_cmd_.deferred_until_login = false;
      if (this->parent_ != nullptr)
      {
        this->parent_->releaseListen(this->short_address_);
        this->parent_->supersede(this->short_address_, cmd_id);
      }
      ESP_LOGI(TAG, "[%s] cover op given way to room command %u", this->get_name().c_str(),
               (unsigned) cmd_id);
      // What waited behind it (a sysop) goes on.
      this->ctl_next_();
    }

    bool LORAListener::group_wall_clock(uint32_t *epoch_s) const
    {
      if (this->time == nullptr || !this->time->now().is_valid())
        return false;
      *epoch_s = static_cast<uint32_t>(this->time->now().timestamp);
      return true;
    }
  }  // namespace lora_tracker
}  // namespace esphome
