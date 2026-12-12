#pragma once

#include <atomic>
#include <stdint.h>

// ---------------------------------------------------------------------------
// CmdIdSource -- the hub-wide command identity (group concept D8).
//
// Every Control command (cover op, sysop) takes its cmd_id from ONE counter for
// the whole hub, so a larger id is a later decision whichever node or group it
// went to. That is what lets a node refuse to run a command that a newer one
// has already overtaken (FrameAdmission.h cmdIdAlreadyHandled on the node).
//
// Starts over at a hub restart; the node forgets its last executed id when a
// LOGIN says the hub rebooted. 0 is "no identity" and is never handed out.
// ---------------------------------------------------------------------------
namespace esphome
{
  namespace lora_tracker
  {
    inline std::atomic<uint32_t> &cmd_id_counter()
    {
      static std::atomic<uint32_t> counter{1};   // the first command is 2, as before
      return counter;
    }

    inline uint32_t next_cmd_id()
    {
      uint32_t id = ++cmd_id_counter();
      if (id == 0)   // wrapped (never in practice): skip "no identity"
        id = ++cmd_id_counter();
      return id;
    }
  }  // namespace lora_tracker
}  // namespace esphome
