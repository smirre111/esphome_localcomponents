#pragma once

#include "esphome/core/component.h"
#include "esphome/components/cover/cover.h"
#include "esphome/components/lora_client/lora_client.h"
#include "esphome/components/lora_client/GroupPositions.h"
#include "esphome/components/lora_group/lora_group.h"

namespace esphome
{
  namespace lora_group
  {
    // The cover entity of a ROOM (group concept section 9): one command moves every
    // member together (GroupHubHost::issue), and the position shown is the average of
    // the members' reports (Home Assistant has no "mixed" state). The members' own
    // cover entities stay the source of truth for each blind.
    //
    // It registers itself as an application child of EVERY member client, so it sees
    // each member's POSITION uplink; commands do not go through the clients.
    class LoraGroupCoverComponent : public cover::Cover, public esphome::lora_tracker::LORAClientNode,
                                    public Component
    {
    public:
      void setup() override;
      void dump_config() override;
      cover::CoverTraits get_traits() override;

      void set_group(LoraGroup *g) { this->group_ = g; }
      // Must equal the members' own invert_position (checked at config time).
      void set_invert_position(bool v) { this->invert_position_ = v; }

      void on_app_indication(const esphome::lora_tracker::AppIndication &ind) override;

    protected:
      void control(const cover::CoverCall &call) override;
      void issue_(bool is_position, float position, int32_t operation);

      LoraGroup *group_{nullptr};
      bool invert_position_{false};
      esphome::lora_tracker::grouppos::Positions positions_;
    };
  }  // namespace lora_group
}  // namespace esphome
