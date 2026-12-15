#include "esphome/components/lora_group/lora_group_cover.h"

#include "esphome/components/blindsproto/blinds.pb-c.h"
#include "esphome/components/lora_client/GroupHubHost.h"
#include "esphome/core/log.h"

namespace esphome
{
  namespace lora_group
  {
    static const char *const TAG = "lora_group_cover";

    using namespace esphome::cover;
    using esphome::lora_tracker::GroupCommand;
    using esphome::lora_tracker::GroupCoordinator;
    using esphome::lora_tracker::GroupHubHost;

    void LoraGroupCoverComponent::dump_config()
    {
      LOG_COVER("", "Lora Room Cover", this);
      ESP_LOGCONFIG(TAG, "  Room: %u (%u members)  Invert Position: %d",
                    this->group_ != nullptr ? (unsigned) this->group_->group_id() : 0u,
                    this->group_ != nullptr ? (unsigned) this->group_->members().size() : 0u,
                    (int) this->invert_position_);
    }

    void LoraGroupCoverComponent::setup()
    {
      auto restore = this->restore_state_();
      if (restore.has_value())
        restore->apply(this);
      else
        this->position = 0.5f;
    }

    CoverTraits LoraGroupCoverComponent::get_traits()
    {
      auto traits = CoverTraits();
      traits.set_supports_stop(true);
      traits.set_supports_position(true);
      traits.set_supports_tilt(false);
      traits.set_is_assumed_state(true);
      return traits;
    }

    // One room command. When it cannot go as a group frame the members get the
    // ordinary op instead (GroupHubHost::issue), so the room still moves.
    void LoraGroupCoverComponent::issue_(bool is_position, float position, int32_t operation)
    {
      if (this->group_ == nullptr)
        return;
      GroupCommand cmd;
      cmd.is_position = is_position;
      cmd.position    = position;
      cmd.operation   = operation;
      const auto is = GroupHubHost::hub().issue(this->group_->group_id(), cmd);
      if (is.result.status != GroupCoordinator::Status::Sent && is.unicast_sent == 0)
      {
        // Nobody was told: nothing moves, so the entity stays where it was and the
        // unchanged state is re-published, so the UI snaps back.
        this->publish_state(false);
      }
    }

    void LoraGroupCoverComponent::control(const CoverCall &call)
    {
      if (call.get_stop())
      {
        this->issue_(false, 0.0f, COV_OPERATION__CMD_STOP);
        this->publish_state(true);
      }
      if (!call.get_position().has_value())
        return;
      float pos = *call.get_position();
      if (this->invert_position_)
        pos = 1 - pos;
      if (pos == COVER_OPEN)
        this->issue_(false, 0.0f, COV_OPERATION__CMD_OPEN);
      else if (pos == COVER_CLOSED)
        this->issue_(false, 0.0f, COV_OPERATION__CMD_CLOSE);
      else
        this->issue_(true, pos, 0);
    }

    // A member's report: the room shows the average of the members that have reported.
    void LoraGroupCoverComponent::on_app_indication(const esphome::lora_tracker::AppIndication &ind)
    {
      if (ind.msg == nullptr || ind.msg->proto_case != hubframes::UL_POSITION || ind.msg->position == nullptr)
        return;
      this->positions_.note((uint8_t) ind.hdr.src, ind.msg->position->position);
      float avg = 0.0f;
      if (!this->positions_.average(&avg))
        return;
      this->position = this->invert_position_ ? 1.0f - avg : avg;
      this->publish_state(true);
    }
  }  // namespace lora_group
}  // namespace esphome
