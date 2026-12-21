#pragma once

#include <vector>

#include "esphome/core/component.h"
#include "esphome/components/lora_client/lora_client.h"

namespace esphome
{
  namespace lora_group
  {
    // A room: 2..6 blinds that one command moves together (group concept section 9).
    // Declares the room with the hub's GroupKeyBook at setup (a random key per room,
    // members in ack order); everything after that is lora_client's (key install,
    // GroupHubHost). The room's cover entity holds a pointer to this for the address
    // and the members.
    class LoraGroup : public Component
    {
    public:
      void set_group_id(uint8_t id) { this->group_id_ = id; }
      void add_member(lora_tracker::LORAListener *m) { this->members_.push_back(m); }
      // Optional (YAML `immediate_stop`): also send a room STOP at once, for nodes built
      // with CONFIG_BLINDS_RX_WHILE_MOVING. Hub-wide; see GroupHubHost::set_immediate_stop.
      void set_immediate_stop(bool on);
      uint8_t group_id() const { return this->group_id_; }
      const std::vector<lora_tracker::LORAListener *> &members() const { return this->members_; }

      void setup() override;
      void dump_config() override;
      // After the clients have their addresses and before anything talks.
      float get_setup_priority() const override { return setup_priority::HARDWARE; }

    protected:
      uint8_t group_id_{0};
      std::vector<lora_tracker::LORAListener *> members_;
    };
  }  // namespace lora_group
}  // namespace esphome
