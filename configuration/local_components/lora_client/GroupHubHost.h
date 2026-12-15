#pragma once

#include "esphome/components/lora_client/GroupCoordinator.h"

// ---------------------------------------------------------------------------
// GroupHubHost -- the production GroupHost: the room's member listeners and the hub's
// tracker (group concept section 7). One per hub, no state of its own beyond the
// tracker it last used.
//
// command() is what the room's cover entity calls. It runs the coordinator and then
// does what only this side can do: a member that the room command reaches gives way
// in its own Control channel (review F9: its in-flight or waiting cover op is
// forgotten, a copy queued for it is stale), and one line says what each member got.
// Loop task only.
// ---------------------------------------------------------------------------
namespace esphome
{
  namespace lora_tracker
  {
    class LORATracker;

    class GroupHubHost
    {
    public:
      // The hub's one host and coordinator.
      static GroupHubHost &hub();

      GroupCoordinator::Result command(uint8_t group_id, const GroupCommand &cmd);

      // The coordinator's host half; public so a test can drive the interface directly.
      GroupHost &host();

    private:
      GroupHubHost();
      class Impl;
      Impl *impl_;   // lives for the process, like the singleton
    };
  }  // namespace lora_tracker
}  // namespace esphome
