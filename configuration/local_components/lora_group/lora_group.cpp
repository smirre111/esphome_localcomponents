#include "esphome/components/lora_group/lora_group.h"

#include "esphome/components/lora_client/GroupHubHost.h"
#include "esphome/components/lora_client/GroupKeyBook.h"
#include "esphome/core/log.h"

namespace esphome
{
  namespace lora_group
  {
    static const char *const TAG = "lora_group";

    void LoraGroup::setup()
    {
      std::vector<uint8_t> addrs;
      for (lora_tracker::LORAListener *m : this->members_)
        addrs.push_back(m->short_address());
      const auto r = lora_tracker::groupbook::GroupKeyBook::hub().declare(this->group_id_, addrs);
      if (r != lora_tracker::groupbook::Declare::Ok)
      {
        // The YAML checks make this unreachable; a failure here is a bug, not a setting.
        ESP_LOGE(TAG, "room %u could not be declared (%d)", (unsigned) this->group_id_, (int) r);
        this->mark_failed();
      }
    }

    void LoraGroup::set_immediate_stop(bool on)
    {
      if (on)
        lora_tracker::GroupHubHost::hub().set_immediate_stop(true);
    }

    void LoraGroup::dump_config()
    {
      ESP_LOGCONFIG(TAG, "Room group %u, %u members:", (unsigned) this->group_id_,
                    (unsigned) this->members_.size());
      for (lora_tracker::LORAListener *m : this->members_)
        ESP_LOGCONFIG(TAG, "  node %u (%s)", (unsigned) m->short_address(), m->get_name().c_str());
    }
  }  // namespace lora_group
}  // namespace esphome
