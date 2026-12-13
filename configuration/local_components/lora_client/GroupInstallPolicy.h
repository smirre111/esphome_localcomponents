#pragma once

#include <stdint.h>

// ---------------------------------------------------------------------------
// GroupInstallPolicy -- when the hub installs a room key on a member (group
// concept section 6, review F5).
//
// The node keeps the key in RAM only. It loses it on a LOGIN from "a rebooted hub"
// (every relogin says so, the hub cannot tell the node otherwise), on a reboot and
// on a deep sleep; the last two give no LOGIN, so the node reports the key id it
// holds in its wake beacon.
// ---------------------------------------------------------------------------
namespace esphome
{
  namespace lora_tracker
  {
    namespace groupinstall
    {
      // book_key_id: the key id the hub holds for the node's room (0 = in no room).
      // node_key_id: what the node says it holds (0 = none), ignored after a LOGIN.
      // refused:     the node answered an earlier install with ACK_ERROR (firmware
      //              without the case); asking again changes nothing.
      constexpr bool wantInstall(uint32_t book_key_id, uint32_t node_key_id, bool refused,
                                 bool after_login)
      {
        if (book_key_id == 0 || refused)
          return false;
        return after_login || node_key_id != book_key_id;
      }
    }  // namespace groupinstall
  }    // namespace lora_tracker
}  // namespace esphome
