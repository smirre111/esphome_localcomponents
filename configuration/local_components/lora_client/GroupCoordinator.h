#pragma once

#include <stddef.h>
#include <stdint.h>

#include <vector>

#include "esphome/components/lora_client/GroupKeyBook.h"
#include "esphome/components/lora_client/GroupPlan.h"
#include "esphome/components/lora_client/TimedGrid.h"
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
        bool     aligned{false};     // Mode B grid in place, even if the hub has downgraded it to bursts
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
      // `expects_reply` false: the span is the copy's air only (a placed TRAIN: the replies
      // of the whole room are held until after the last copy, concept review P5/P6).
      virtual int64_t nextClearT0(uint8_t member, int64_t not_before_us, size_t len,
                                  bool expects_reply) = 0;

      // The supersession key and generation the frame is queued under (so a newer
      // command for the room replaces it; concept section 7).
      // `expects_reply` false: the tracker holds no response window after this frame (more
      // copies of the same room command follow and the replies come after them).
      virtual bool sendBurst(const uint8_t *frame, size_t len, uint32_t supersede_key,
                             uint32_t supersede_gen, const mac2::FrameSeal &seal,
                             bool expects_reply) = 0;
      virtual bool sendPlaced(uint8_t member, const uint8_t *frame, size_t len, int64_t t0_us,
                              uint32_t supersede_key, uint32_t supersede_gen,
                              const mac2::FrameSeal &seal, bool expects_reply) = 0;
      virtual bool sendUnicast(uint8_t member, const GroupCommand &cmd) = 0;
      // The unicast fallback for a member that never confirmed the group frame (D12): the
      // ordinary cover op under the room command's own `cmd_id` (a node that already ran the
      // group command acks it and does not move) and carrying `floor_fcnt`. It must not
      // tear the member's session down when it goes unanswered (FailKeep): a node that ran
      // the command and lost its ack is deaf while its motor runs. False: not sent (the
      // member has a newer cover op of its own, or sleeps).
      virtual bool sendFallback(uint8_t member, const GroupCommand &cmd, uint32_t cmd_id,
                                uint32_t floor_fcnt) = 0;
      // The room command supersedes every cover op the member had of its own before it
      // (they were issued earlier, so the room command is what the blind should do), and an
      // older unicast heard AFTER the room command would run over it. Called for every
      // member the command frames, queued or not, BEFORE any immediate fallback is tried:
      // otherwise the fallback is skipped as "a newer op of its own" and a STOP is lost.
      virtual void purgeCover(uint8_t member, uint32_t cmd_id) = 0;
      // A member answered the group frame with an error. The usual cause is a wall clock that
      // has drifted past the node's tolerance, which only a TimeSync repairs (HW 2026-12-17).
      virtual void refreshClock(uint8_t member) = 0;
    };

    // How long after the last expected ack the fallback goes out, and how long the
    // completion record is kept for a late ack.
    static constexpr int64_t kFallbackGraceUs = 1'000'000;
    // A move's ack is not slotted: the node queues it ~0.7 s after the command and sends it
    // 1.1-1.7 s after receiving (hardware 2026-12-22, 34 moves), so the 1 s grace fell 15-20 ms
    // short and queued a pointless fallback. A STOP keeps the short grace: it is the safety path.
    static constexpr int64_t kMoveFallbackGraceUs = 2'000'000;
    // A STOP is a safety command: each placed copy goes out this many times, one round apart
    // (HW 2026-12-17: a single copy lost to a CRC failure under the running motor left a blind
    // moving for 13 s). The node acks and ignores a repeat of a cmd_id it has handled.
    static constexpr int kStopCopies = 3;
    static constexpr int64_t kPendingKeepUs   = 60'000'000;
    // The gap between two consecutive copies of a placed train: the node opens its window a
    // guard before T0, so the next copy may not start sooner than that after the last ends.
    static constexpr int64_t kTrainGuardUs = (int64_t) timedgrid::kGuardUs + 1'000;
    // An immediate STOP copy leaves this long after the command (the tracker needs a moment).
    static constexpr int64_t kImmediateLeadUs = 30'000;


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
        bool           fell_back{false};   // a framed member the pool refused: ordinary op sent at once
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

      // WP6, optional (default off): a STOP is also sent at once, one copy per placed member
      // ahead of the train, for nodes that keep their receiver open while the motor runs
      // (node CONFIG_BLINDS_RX_WHILE_MOVING). A node without it misses that copy and hears the
      // train as before, a little later (the train starts after the immediate copies).
      void setImmediateStop(bool on) { immediate_stop_ = on; }
      bool immediateStop() const { return immediate_stop_; }

      // ---- completion (what each group-framed member answered, and the fallback) ----
      //
      // One record per room: a newer command for the room replaces it (its fallback is
      // never sent: the newer command is what the room should do).
      struct PendingMember
      {
        uint8_t addr{0};
        bool    expected{false};   // got the group frame (burst or placed copy) queued
        bool    acked{false};      // answered ACK_OK for THIS command's (key, FCNT)
        bool    refused{false};    // answered with an error: heard, will not run it
        bool    fallback{false};   // the unicast fallback was queued
        bool    fallback_skipped{false};   // not queued (newer own op, or asleep)
      };
      struct Pending
      {
        uint8_t     group_id{0};
        uint32_t    cmd_id{0};
        uint32_t    fcnt{0};
        uint32_t    key_id{0};
        GroupCommand cmd;
        int64_t     start_at_us{0};   // the common start (0: none), for the hub's timing log
        int64_t     fallback_at_us{0};
        int64_t     expire_at_us{0};
        bool        fallback_done{false};
        std::vector<PendingMember> members;
      };
      // What tick() did, for the host to log.
      struct Event
      {
        uint8_t  group_id{0};
        uint8_t  addr{0};
        uint32_t cmd_id{0};
        bool     queued{false};   // the fallback was queued (else skipped)
      };

      // An ack from `addr` for (key_id, fcnt). True when it belongs to a pending room
      // command (whether or not it changed anything); false for any other ack.
      bool onAck(uint8_t addr, uint32_t key_id, uint32_t fcnt, bool ok);
      // Sends the fallbacks that are due and forgets what is old. Cheap when idle.
      std::vector<Event> tick(int64_t now_us);
      const Pending *pending(uint8_t group_id) const;
      // The planned start of the command a (key, FCNT) ack answers; 0 when unknown.
      int64_t startAtFor(uint32_t key_id, uint32_t fcnt) const;
      void clearForTest() { pending_.clear(); }

    private:
      // The steps of command(), in order. Work is what they hand on.
      struct Work;
      bool    open_(Work &w, Result &r);
      void    gatherMembers_(Work &w);
      bool    plan_(Work &w, Result &r);
      void    planImmediate_(Work &w, int64_t now, int64_t *not_before);
      void    planPlaced_(Work &w, int64_t not_before);
      bool    buildFrame_(Work &w, Result &r);
      bool    stampInstant_(Work &w, Result &r);
      int64_t send_(Work &w, Result &r);
      void    sendBurstCopies_(Work &w, Result &r);
      void    sendTrain_(Work &w, Result &r);
      int64_t repeatStop_(Work &w, const Result &r);
      void    record_(const Work &w, Result &r, int64_t repeat_end_us);
      void    recordMember_(const Work &w, Result &r, size_t i, PendingMember &pm);

      GroupHost &host_;
      uint8_t    hub_addr_;
      bool       immediate_stop_{false};
      std::vector<Pending> pending_;
    };
  }  // namespace lora_tracker
}  // namespace esphome
