#pragma once

#include <stddef.h>
#include <stdint.h>

#include <vector>

#include "esphome/components/lora_client/GroupKeyBook.h"
#include "esphome/components/lora_client/GroupPlan.h"
#include "esphome/components/lora_client/HubLinkSecurity.h"

// ---------------------------------------------------------------------------
// GroupCoordinator -- one room command from decision to the air (group concept
// sections 7 and 15). Hub-wide, like ModeBSupervisor: a room is several listeners,
// so no one listener (and no per-node DeliveryService channel) can own it.
//
// What it does for one command:
//   1. looks the room and its key up in the GroupKeyBook;
//   2. asks the host for each member's state and decides, with GroupPlan, who gets a
//      burst, a placed copy, the ordinary op, or nothing;
//   3. draws the command's identity (cmd_id from the hub-wide counter) and the room's
//      next group FCNT AT DECISION TIME;
//   4. fills the start instant (grid round and offset), the wall-clock epoch and the
//      counter floor, assembles and seals ONE group frame (AUTH = GROUP);
//   5. hands that frame to the host as one burst and as one placed copy per Mode B
//      member, and the ordinary op to a member without the key.
//
// The host is the radio side (tracker, listeners). It is an interface so the
// decisions are tested without a tracker and so no listener owns room state.
// Loop task only. No logging in here beyond what the host does.
// ---------------------------------------------------------------------------
namespace esphome
{
  namespace lora_tracker
  {
    // What the hub asks of a room command (the same shapes a unicast cover op has).
    struct GroupCommand
    {
      bool    is_position{false};
      float   position{0.0f};   // 0 closed .. 1 open, when is_position
      int32_t operation{0};     // CovOperation (OPEN / CLOSE / STOP), otherwise
    };

    class GroupHost
    {
    public:
      virtual ~GroupHost() = default;

      struct MemberView
      {
        bool     awake{false};
        bool     session_ok{false};
        uint32_t key_installed{0};   // the key id the node acked (0 = none)
        bool     placeable{false};   // Mode B and the hub may single-shot it now
        uint8_t  slot{0};
      };
      // False for a member that has no listener (a configuration error).
      virtual bool member(uint8_t addr, MemberView *out) = 0;

      virtual bool    gridStarted() = 0;
      virtual int64_t nowUs() = 0;
      // The hub wall clock in seconds; false while it is not valid.
      virtual bool    wallClock(uint32_t *epoch_s) = 0;
      // A hub-clock instant as the grid's (round, offset); false without a grid.
      virtual bool    gridStamp(int64_t t_us, uint32_t *round, uint32_t *offset_us) = 0;

      // Timing of a frame of `len` bytes as packed (the tracker adds the stamp).
      // When a burst queued now would fire, and when its last copy ends on the air.
      virtual int64_t burstStartUs() = 0;
      virtual int64_t burstAirEndUs(int64_t start_us, size_t len) = 0;
      virtual int64_t placedAirUs(size_t len) = 0;
      virtual int64_t replyWindowUs() = 0;
      // The first mark of `member`'s slot at or after `not_before_us` that is clear of what
      // is already reserved (and of the member's own last placement), for ONE copy of
      // `len` bytes that is answered. By member, not slot: slots are not unique.
      virtual int64_t nextClearT0(uint8_t member, int64_t not_before_us, size_t len) = 0;

      // The supersession key and generation the frame is queued under (so a newer
      // command for the room replaces it; concept section 7).
      virtual bool sendBurst(const uint8_t *frame, size_t len, uint32_t supersede_key,
                             uint32_t supersede_gen, const mac2::FrameSeal &seal) = 0;
      virtual bool sendPlaced(uint8_t member, const uint8_t *frame, size_t len, int64_t t0_us,
                              uint32_t supersede_key, uint32_t supersede_gen,
                              const mac2::FrameSeal &seal) = 0;
      virtual bool sendUnicast(uint8_t member, const GroupCommand &cmd) = 0;
    };

    // Group supersession keys live above the node addresses (1..254).
    static constexpr uint32_t kGroupSupersedeBase = 0x100;

    class GroupCoordinator
    {
    public:
      GroupCoordinator(GroupHost &host, uint8_t hub_addr) : host_(host), hub_addr_(hub_addr) {}

      enum class Status : uint8_t
      {
        Sent,           // the plan was carried out (see members for what each got)
        UnknownRoom,    // no such room in the book
        Refused,        // GroupPlan refused (see refused)
        NoClock,        // the hub wall clock is not valid: epoch_s cannot be stated
        CounterSpent,   // the room's group counter is used up: rotate the key
        NoKey,          // the room's key could not be set up for sealing
        BuildFailed,    // the frame could not be assembled or sealed
      };

      struct MemberOutcome
      {
        uint8_t        addr{0};
        groupplan::Disp disp{groupplan::Disp::Asleep};
        bool           queued{false};   // the host took the frame / op
        int64_t        t0_us{0};        // a placed copy's mark
      };

      struct Result
      {
        Status          status{Status::UnknownRoom};
        groupplan::Refuse refused{groupplan::Refuse::None};
        uint8_t         group_id{0};
        uint32_t        cmd_id{0};
        uint32_t        fcnt{0};
        uint32_t        key_id{0};
        int64_t         start_at_us{0};   // hub clock; 0 = on receipt
        std::vector<MemberOutcome> members;
      };

      Result command(uint8_t group_id, const GroupCommand &cmd);

    private:
      GroupHost &host_;
      uint8_t    hub_addr_;
    };
  }  // namespace lora_tracker
}  // namespace esphome
