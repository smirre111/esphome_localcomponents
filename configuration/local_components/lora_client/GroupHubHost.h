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

      // What the room's cover calls: command(), and when the room command cannot go as
      // a group frame (no clock, no grid yet, a Mode B room too spread out, the counter
      // spent, ...) each member gets the ordinary unicast cover op instead, so the room
      // still moves, only not at the same instant. `unicast_sent` counts the members the
      // ordinary op was accepted for.
      struct Issued
      {
        GroupCoordinator::Result result;
        bool     fell_back{false};
        unsigned unicast_sent{0};
      };
      Issued issue(uint8_t group_id, const GroupCommand &cmd);

      // A node's ack that names a group key (the listener hands every such ack here).
      // True when it belongs to a pending room command.
      bool note_ack(uint8_t addr, uint32_t key_id, uint32_t fcnt, bool ok);
      // Sends the unicast fallbacks that are due. Called from the listeners' interval;
      // idempotent, cheap when nothing is pending.
      void tick();
      void clearForTest();

      // WP6, optional (YAML `immediate_stop` of a lora_group, default false): a room STOP is
      // also sent at once to each placed member, for nodes built with
      // CONFIG_BLINDS_RX_WHILE_MOVING. Hub-wide: any room that asks for it turns it on.
      void set_immediate_stop(bool on);

      // The coordinator's host half; public so a test can drive the interface directly.
      GroupHost &host();

    private:
      GroupHubHost();
      class Impl;
      Impl *impl_;   // lives for the process, like the singleton
    };
  }  // namespace lora_tracker
}  // namespace esphome
