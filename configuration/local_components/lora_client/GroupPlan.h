#pragma once

#include <stddef.h>
#include <stdint.h>

// ---------------------------------------------------------------------------
// GroupPlan -- who a room command reaches how, and when the room starts moving
// (group concept sections 7 and 15). Pure, dependency-free, host-tested; the
// GroupCoordinator gathers the inputs from the member listeners and the tracker
// and performs what this decides.
//
// Per member:
//   Burst    the one 17-copy burst (Mode A, and a Mode B node the hub may not yet
//            single-shot: the same fall-back rule the unicast path uses);
//   Placed   one single copy of the same sealed frame in the member's own slot
//            (Mode B: one 29 ms window per round at the node's own mark);
//   Unicast  awake with a session but without the current room key: it gets the
//            ordinary cover op, at once, not in step with the room;
//   Asleep / NoSession   not reached, reported, nothing queued.
//
// The common start. Every member computes it from the copy it heard (section 15), so
// the hub only has to pick an instant after the LAST member has had a chance to hear
// the frame AND after the replies are over: the node's motor supply switches on
// kMotorLeadUs before the start, and a supply step during a reply's transmission is
// not worth risking. So
//     start_at >= burst end + reply window + lead
//     start_at >= every placed copy's end + reply window + lead.
// A node accepts a start at most kMaxHoldUs after its copy's stamp, so a plan whose
// first copy is further from the start than that is refused.
//
// All instants are on the hub's esp_timer clock, microseconds.
// ---------------------------------------------------------------------------
namespace esphome
{
  namespace lora_tracker
  {
    namespace groupplan
    {
      static constexpr size_t kMaxMembers = 6;

      // Mirror of the node's groupstart:: constants (GroupStart.h); the node repository
      // owns them, a test compiled against both pins these.
      static constexpr int64_t kMotorLeadUs = 130'000;
      static constexpr int64_t kMaxHoldUs   = 5'000'000;
      // What is kept in hand under kMaxHoldUs: the hub's send task may fire a copy a
      // little after the instant the plan assumed.
      static constexpr int64_t kHoldMarginUs = 500'000;

      struct Member
      {
        bool    awake{false};          // not asleep, not in deep sleep
        bool    session_ok{false};     // a confirmed session (no relogin pending)
        bool    key_current{false};    // holds the room's CURRENT key (installed + acked)
        bool    placeable{false};      // Mode B and the hub may single-shot it now
        int64_t placed_t0_us{0};       // when its next clear mark is (valid when placeable)
      };

      enum class Disp : uint8_t
      {
        Burst,
        Placed,
        Unicast,
        Asleep,
        NoSession,
      };

      enum class Refuse : uint8_t
      {
        None,
        NoGrid,          // a copy that cannot be stamped is never sent as a group frame
        NoneReachable,   // nobody to move
        TooSpread,       // first copy to start would exceed what a node accepts
        BadRoom,         // not 2..6 members
      };

      struct Input
      {
        bool    grid_started{false};
        size_t  room_size{0};
        Member  member[kMaxMembers]{};
        // The burst, if one is sent now: first copy fire and the end of the last copy
        // on the air (before any reply window).
        int64_t burst_start_us{0};
        int64_t burst_air_end_us{0};
        // One placed copy: from its T0 to its end on the air.
        int64_t placed_air_us{0};
        // The silence the replies need after a burst (room-size dependent) and after a
        // placed copy.
        int64_t burst_reply_us{0};
        int64_t placed_reply_us{0};
      };

      struct Plan
      {
        Refuse  refused{Refuse::None};
        Disp    disp[kMaxMembers]{};
        uint8_t burst{0};
        uint8_t placed{0};
        uint8_t unicast{0};
        uint8_t not_reached{0};
        int64_t start_at_us{0};   // hub clock; 0 when refused
      };

      constexpr Disp classify(const Member &m)
      {
        if (!m.awake)
          return Disp::Asleep;
        if (!m.session_ok)
          return Disp::NoSession;
        if (!m.key_current)
          return Disp::Unicast;
        return m.placeable ? Disp::Placed : Disp::Burst;
      }

      inline Plan plan(const Input &in)
      {
        Plan p;
        if (in.room_size < 2 || in.room_size > kMaxMembers)
        {
          p.refused = Refuse::BadRoom;
          return p;
        }
        if (!in.grid_started)
        {
          p.refused = Refuse::NoGrid;
          return p;
        }

        int64_t start     = 0;
        int64_t first     = 0;   // the earliest copy the plan will transmit
        bool    have_copy = false;
        auto note_first = [&](int64_t t) {
          if (!have_copy || t < first)
            first = t;
          have_copy = true;
        };
        auto note_start = [&](int64_t t) {
          if (t > start)
            start = t;
        };

        for (size_t i = 0; i < in.room_size; ++i)
        {
          p.disp[i] = classify(in.member[i]);
          switch (p.disp[i])
          {
          case Disp::Burst:
            if (p.burst++ == 0)
            {
              note_first(in.burst_start_us);
              note_start(in.burst_air_end_us + in.burst_reply_us + kMotorLeadUs);
            }
            break;
          case Disp::Placed:
            ++p.placed;
            note_first(in.member[i].placed_t0_us);
            note_start(in.member[i].placed_t0_us + in.placed_air_us + in.placed_reply_us +
                       kMotorLeadUs);
            break;
          case Disp::Unicast:
            ++p.unicast;
            break;
          case Disp::Asleep:
          case Disp::NoSession:
            ++p.not_reached;
            break;
          }
        }

        if (p.burst + p.placed + p.unicast == 0)
        {
          p.refused = Refuse::NoneReachable;
          return p;
        }
        // Only the copies the room's start depends on bound the hold. A room that is
        // all-Unicast has no common start to compute.
        if (have_copy)
        {
          if (start - first > kMaxHoldUs - kHoldMarginUs)
          {
            p.refused = Refuse::TooSpread;
            return p;
          }
          p.start_at_us = start;
        }
        return p;
      }
    }  // namespace groupplan
  }    // namespace lora_tracker
}  // namespace esphome
