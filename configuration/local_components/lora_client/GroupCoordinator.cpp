// GroupCoordinator.cpp -- see GroupCoordinator.h.
#include "esphome/components/lora_client/GroupCoordinator.h"

#include <algorithm>

#include "esphome/components/blindsproto/blinds.pb-c.h"
#include "esphome/components/lora_client/CmdIdSource.h"
#include "esphome/components/lora_client/HubWire.h"

namespace esphome
{
  namespace lora_tracker
  {
    namespace
    {
      // The offset a probe frame carries: the widest varint a real offset can need, so
      // the planned airtime is the real frame's.
      constexpr uint32_t kProbeOffsetUs = 1'499'999;

      bool isStop(const GroupCommand &c)
      {
        return !c.is_position && c.operation == COV_OPERATION__CMD_STOP;
      }

      void fillOp(const GroupCommand &c, LoraCoverOperation *op)
      {
        if (c.is_position)
        {
          op->covop_case = LORA_COVER_OPERATION__COVOP_POSITION;
          op->position   = c.position;
        }
        else
        {
          op->covop_case = LORA_COVER_OPERATION__COVOP_OPERATION;
          op->operation  = static_cast<CovOperation>(c.operation);
        }
      }

      struct Span { int64_t from, to; };

      bool clashes(const std::vector<Span> &busy, const Span &me)
      {
        for (const Span &b : busy)
          if (me.from < b.to && b.from < me.to)
            return true;
        return false;
      }
    }  // namespace

    // Everything one room command carries from step to step.
    struct GroupCoordinator::Work
    {
      uint8_t                  group_id{0};
      const GroupCommand      *cmd{nullptr};
      bool                     stop{false};
      std::vector<uint8_t>     addrs;
      groupbook::Install       key;
      groupplan::Input         in;
      LoraCoverOperation       op = LORA_COVER_OPERATION__INIT;
      std::vector<uint8_t>     frame;
      groupplan::Plan          plan;
      mac2::FrameSeal          seal;
      std::vector<size_t>      placed_order;   // member indices in the order their copies go out
      // The immediate copies of a STOP, one per placed member, back to back from now.
      struct Imm { size_t idx; int64_t t0; };
      std::vector<Imm>         immediate;
      // The supersession key the room's frames are queued under.
      uint32_t skey() const { return kGroupSupersedeBase + group_id; }
    };

    GroupCoordinator::Result GroupCoordinator::command(uint8_t group_id, const GroupCommand &cmd)
    {
      Result r;
      r.group_id = group_id;
      Work w;
      w.group_id = group_id;
      w.cmd      = &cmd;
      w.stop     = isStop(cmd);
      if (!this->open_(w, r) || !this->plan_(w, r) || !this->buildFrame_(w, r))
        return r;
      const int64_t repeat_end_us = this->send_(w, r);
      this->record_(w, r, repeat_end_us);
      return r;
    }

    // The room, the clock and the command's identity; then the probe frame, whose
    // length is what the airtime is priced with.
    bool GroupCoordinator::open_(Work &w, Result &r)
    {
      if (!groupbook::GroupKeyBook::hub().room(w.group_id, &w.addrs, &w.key))
        return false;   // UnknownRoom
      r.key_id = w.key.key_id;

      // The wall clock before anything is drawn: without it a node that has a clock would
      // refuse every frame (epoch 0 is never fresh), and the caller falls back to unicast.
      uint32_t epoch_s = 0;
      if (!this->host_.wallClock(&epoch_s))
      {
        r.status = Status::NoClock;
        return false;
      }
      // The command's identity is drawn at decision time (review F9): it orders this
      // command against every other one the hub issues, whichever node it goes to.
      r.cmd_id = next_cmd_id();
      this->gatherMembers_(w);

      fillOp(*w.cmd, &w.op);
      w.op.epoch_s = epoch_s;
      // A STOP carries an instant too (the anchor of the room's ack window), so it is
      // priced with the same two fields.
      uint32_t round = 0, offset = 0;
      this->host_.gridStamp(this->host_.nowUs(), &round, &offset);
      w.op.start_round     = round;
      w.op.start_offset_us = kProbeOffsetUs;
      if (hubwire::assembleGroupCover(w.group_id, this->hub_addr_, 1, &w.op, r.cmd_id, &w.frame))
        return true;
      r.status = Status::BuildFailed;
      return false;
    }

    // Who gets what.
    void GroupCoordinator::gatherMembers_(Work &w)
    {
      w.in.grid_started = this->host_.gridStarted();
      w.in.room_size    = w.addrs.size();
      for (size_t i = 0; i < w.addrs.size() && i < groupplan::kMaxMembers; ++i)
      {
        GroupHost::MemberView v;
        groupplan::Member    &m = w.in.member[i];
        if (!this->host_.member(w.addrs[i], &v))
          continue;   // no listener: reported as not reached (asleep)
        m.awake       = v.awake;
        m.session_ok  = v.session_ok;
        m.key_current = w.key.key_id != 0 && v.key_installed == w.key.key_id;
        // A STOP is placed for any member whose grid is in place: the hub's downgrade to bursts
        // (an unacked single shot) leaves a 17-copy burst that meets the node's one 29 ms window
        // per round only about a third of the time.
        m.placeable   = v.placeable || (w.stop && v.aligned);
      }
    }

    static bool anyBurst(const groupplan::Input &in, size_t members)
    {
      bool any = false;
      for (size_t i = 0; i < members; ++i)
        any = any || groupplan::classify(in.member[i]) == groupplan::Disp::Burst;
      return any;
    }

    // When each placed copy goes out, and what the plan makes of it.
    bool GroupCoordinator::plan_(Work &w, Result &r)
    {
      const int64_t now = this->host_.nowUs();
      const size_t  len = w.frame.size();
      w.in.burst_start_us   = this->host_.burstStartUs();
      w.in.burst_air_end_us = this->host_.burstAirEndUs(w.in.burst_start_us, len);
      w.in.placed_air_us    = this->host_.placedAirUs(len);
      // A command is sent as a TRAIN (review P5/P6, prior-art #1): the placed copies go back to
      // back, earliest mark first, and nobody replies until the last one is out. Every member
      // then answers in its rank's slot of ONE window that ends kMotorLead before the start
      // (the node derives it from the authenticated start; GroupStagger.h). Reserving a full
      // reply window after every copy, as an ordinary command does, put the members a round
      // apart and made a Mode B room of four or more TooSpread.
      // A STOP is a train as well (HW 2026-12-18): per-copy reply windows put the second member's
      // copy a round behind the first, so a blind halted up to 3 s after the command. Its acks
      // follow in rank slots of one window anchored by an instant the STOP carries (the node
      // never delays a STOP by it).
      w.in.burst_reply_us  = (int64_t) groupbook::listenWindowMs((unsigned) w.addrs.size()) * 1000;
      w.in.placed_reply_us = w.in.burst_reply_us;

      int64_t not_before = anyBurst(w.in, w.addrs.size()) ? w.in.burst_air_end_us : now;
      this->planImmediate_(w, now, &not_before);
      this->planPlaced_(w, not_before);

      w.plan = groupplan::plan(w.in);
      // A STOP is never held, so how far apart its copies are does not matter to it.
      if (w.plan.refused != groupplan::Refuse::None &&
          !(w.stop && w.plan.refused == groupplan::Refuse::TooSpread))
      {
        r.status  = Status::Refused;
        r.refused = w.plan.refused;
        return false;
      }
      r.status = Status::Sent;
      r.start_at_us = w.stop ? 0 : w.plan.start_at_us;
      return true;
    }

    // A STOP is also sent at once: a member whose motor runs is listening and needs no
    // mark. The train begins after these copies.
    void GroupCoordinator::planImmediate_(Work &w, int64_t now, int64_t *not_before)
    {
      if (!w.stop)
        return;
      int64_t t = now + kImmediateLeadUs;
      for (size_t i = 0; i < w.addrs.size(); ++i)
        if (groupplan::classify(w.in.member[i]) == groupplan::Disp::Placed)
        {
          w.immediate.push_back({i, t});
          t += w.in.placed_air_us + kTrainGuardUs;
        }
      if (!w.immediate.empty())
        *not_before = std::max(*not_before, t);
    }

    // The train: each placed member on its next clear mark, earliest first.
    void GroupCoordinator::planPlaced_(Work &w, int64_t not_before)
    {
      std::vector<size_t> todo;
      for (size_t i = 0; i < w.addrs.size(); ++i)
        if (groupplan::classify(w.in.member[i]) == groupplan::Disp::Placed)
          todo.push_back(i);
      while (!todo.empty())
      {
        size_t  pick   = 0;
        int64_t pick_t = 0;
        for (size_t k = 0; k < todo.size(); ++k)
        {
          const int64_t t = this->host_.nextClearT0(w.addrs[todo[k]], not_before, w.frame.size(), false);
          if (k == 0 || t < pick_t)
          {
            pick   = k;
            pick_t = t;
          }
        }
        const size_t idx = todo[pick];
        w.in.member[idx].placed_t0_us = pick_t;
        w.placed_order.push_back(idx);
        todo.erase(todo.begin() + (long) pick);
        not_before = pick_t + w.in.placed_air_us + kTrainGuardUs;
      }
    }

    // The frame the members get, stamped and sealed under the room's key. Nothing to
    // build when no member takes the group frame.
    bool GroupCoordinator::buildFrame_(Work &w, Result &r)
    {
      if (w.plan.burst + w.plan.placed <= 0)
        return true;
      if (!this->stampInstant_(w, r))
        return false;
      r.fcnt = groupbook::GroupKeyBook::hub().nextFcnt(w.group_id);
      if (r.fcnt == 0)
      {
        r.status = Status::CounterSpent;
        return false;
      }
      auto &sec = mac2::LinkSecurity::hub();
      if (sec.groupKeyId(w.group_id) != w.key.key_id &&
          !sec.installGroupKey(w.group_id, w.key.key_id, w.key.key))
      {
        r.status = Status::NoKey;
        return false;
      }
      if (hubwire::assembleGroupCover(w.group_id, this->hub_addr_, r.fcnt, &w.op, r.cmd_id, &w.frame) &&
          sec.sealGroupFrameV1(w.frame.data(), w.frame.size(), &w.seal) == mac2::LinkSecurity::Seal::Ok)
        return true;
      r.status = Status::BuildFailed;
      return false;
    }

    // The instant on the frame: the common start of a move, or for a STOP the anchor of the
    // ack window (where the last copy's reply window begins). A STOP without a stampable
    // anchor goes without one and is answered at once, never refused for it.
    bool GroupCoordinator::stampInstant_(Work &w, Result &r)
    {
      const int64_t instant = w.stop ? w.plan.start_at_us : r.start_at_us;
      uint32_t      round = 0, offset = 0;
      if (instant != 0 && this->host_.gridStamp(instant, &round, &offset))
      {
        w.op.start_round     = round;
        w.op.start_offset_us = offset;
        return true;
      }
      if (instant != 0 && !w.stop)
      {
        r.status  = Status::Refused;
        r.refused = groupplan::Refuse::NoGrid;
        return false;
      }
      w.op.start_round = w.op.start_offset_us = 0;
      return true;
    }

    // Burst, immediate copies, train, STOP repeats and unicasts, in queue (time) order.
    // Returns when the last repeat has left the air (0: none).
    int64_t GroupCoordinator::send_(Work &w, Result &r)
    {
      r.members.resize(w.addrs.size());
      for (size_t i = 0; i < w.addrs.size(); ++i)
      {
        r.members[i].addr = w.addrs[i];
        r.members[i].disp = w.plan.disp[i];
      }
      this->sendBurstCopies_(w, r);
      // Immediate copies first (queue order is time order). Never answered: the train's
      // last copy holds the room's response window. A refusal costs only that extra copy.
      for (const Work::Imm &m : w.immediate)
        this->host_.sendPlaced(w.addrs[m.idx], w.frame.data(), w.frame.size(), m.t0, w.skey(), r.cmd_id,
                               w.seal, /*expects_reply=*/false, /*urgent=*/true);
      this->sendTrain_(w, r);
      const int64_t repeat_end_us = this->repeatStop_(w, r);
      for (size_t i = 0; i < w.addrs.size(); ++i)
        if (w.plan.disp[i] == groupplan::Disp::Unicast)
          r.members[i].queued = this->host_.sendUnicast(w.addrs[i], *w.cmd);
      return repeat_end_us;
    }

    void GroupCoordinator::sendBurstCopies_(Work &w, Result &r)
    {
      if (w.plan.burst <= 0)
        return;
      // Copies of the same command follow: no response window after the burst.
      const bool placed_follow = w.plan.placed > 0;
      const bool ok = this->host_.sendBurst(w.frame.data(), w.frame.size(), w.skey(), r.cmd_id, w.seal,
                                            /*expects_reply=*/!placed_follow, /*urgent=*/w.stop);
      for (size_t i = 0; i < w.addrs.size(); ++i)
        if (w.plan.disp[i] == groupplan::Disp::Burst)
          r.members[i].queued = ok;
    }

    // Placed copies in the order they go out: the tracker's queue is in order, so a copy
    // queued before an earlier mark would hold that one back. Only the LAST of a train is
    // answered (the others reserve their own air only).
    void GroupCoordinator::sendTrain_(Work &w, Result &r)
    {
      for (size_t k = 0; k < w.placed_order.size(); ++k)
      {
        const size_t i = w.placed_order[k];
        r.members[i].t0_us = w.in.member[i].placed_t0_us;
        r.members[i].queued = this->host_.sendPlaced(w.addrs[i], w.frame.data(), w.frame.size(),
                                                     w.in.member[i].placed_t0_us, w.skey(), r.cmd_id, w.seal,
                                                     /*expects_reply=*/k + 1 == w.placed_order.size(), /*urgent=*/w.stop);
      }
    }

    // A STOP is repeated on the same members' marks, one round apart per repeat. The queue is
    // ordered by time, so a repeat may sit between later primaries; it is only dropped where it
    // would overlap a primary copy and its reply window, or another repeat. A repeat is not
    // answered (a reply to it could land while the hub sends the next copy), and it is the same
    // sealed frame under the same command generation, so none supersedes another.
    int64_t GroupCoordinator::repeatStop_(Work &w, const Result &r)
    {
      if (!w.stop)
        return 0;
      std::vector<Span> busy;
      for (size_t i : w.placed_order)
        busy.push_back({w.in.member[i].placed_t0_us,
                        w.in.member[i].placed_t0_us + w.in.placed_air_us + w.in.placed_reply_us});
      // Round by round, every member's repeat of one round before any of the next: when the
      // transmit pool runs out, each member has had the same number of chances (the pool
      // refusing one is the end of the repeats, not a reason to try the rest).
      int64_t repeat_end_us = 0;
      for (int rep = 1; rep < kStopCopies; ++rep)
        for (size_t i : w.placed_order)
        {
          const int64_t t0 = w.in.member[i].placed_t0_us + (int64_t) rep * (int64_t) timedgrid::kRoundUs;
          const Span    me = {t0, t0 + w.in.placed_air_us + kTrainGuardUs};
          if (clashes(busy, me))
            continue;
          if (!this->host_.sendPlaced(w.addrs[i], w.frame.data(), w.frame.size(), t0, w.skey(), r.cmd_id,
                                      w.seal, /*expects_reply=*/false, /*urgent=*/true))
            return repeat_end_us;
          busy.push_back(me);
          repeat_end_us = std::max(repeat_end_us, me.to);
        }
      return repeat_end_us;
    }

    // The completion record: who must answer, and when the fallback is due.
    void GroupCoordinator::record_(const Work &w, Result &r, int64_t repeat_end_us)
    {
      const int64_t now = this->host_.nowUs();
      this->pending_.erase(std::remove_if(this->pending_.begin(), this->pending_.end(),
                                          [&w](const Pending &p) { return p.group_id == w.group_id; }),
                           this->pending_.end());
      if (w.plan.burst + w.plan.placed <= 0)
        return;
      int64_t ack_due = now;
      if (w.plan.burst > 0)
        ack_due = std::max(ack_due, w.in.burst_air_end_us + w.in.burst_reply_us);
      Pending p;
      p.group_id = w.group_id;
      p.cmd_id   = r.cmd_id;
      p.fcnt     = r.fcnt;
      p.key_id   = r.key_id;
      p.cmd      = *w.cmd;
      p.members.resize(w.addrs.size());
      for (size_t i = 0; i < w.addrs.size(); ++i)
      {
        this->recordMember_(w, r, i, p.members[i]);
        if (w.plan.disp[i] == groupplan::Disp::Placed && r.members[i].queued)
          ack_due = std::max(ack_due, r.members[i].t0_us + w.in.placed_air_us + w.in.placed_reply_us);
      }
      ack_due = std::max(ack_due, repeat_end_us);
      p.start_at_us    = r.start_at_us;
      p.fallback_at_us = ack_due + (w.stop ? kFallbackGraceUs : kMoveFallbackGraceUs);
      p.expire_at_us   = p.fallback_at_us + kPendingKeepUs;
      this->pending_.push_back(std::move(p));
    }

    void GroupCoordinator::recordMember_(const Work &w, Result &r, size_t i, PendingMember &pm)
    {
      pm.addr = w.addrs[i];
      const bool framed = w.plan.disp[i] == groupplan::Disp::Burst || w.plan.disp[i] == groupplan::Disp::Placed;
      pm.expected = framed;
      if (framed)
        this->host_.purgeCover(w.addrs[i], r.cmd_id);
      if (framed && !r.members[i].queued)
      {
        // The pool or queue refused the frame (review I-2): nothing is on the air for
        // this member, so no ack will come and none is awaited. Give it the ordinary
        // op now (same cmd_id, so it can never run twice) rather than lose the command.
        const bool fb = this->host_.sendFallback(w.addrs[i], *w.cmd, r.cmd_id, r.fcnt);
        r.members[i].fell_back          = fb;
        pm.fallback           = fb;
        pm.fallback_skipped   = !fb;
        pm.expected           = false;   // nothing to wait for either way
      }
    }

    bool GroupCoordinator::onAck(uint8_t addr, uint32_t key_id, uint32_t fcnt, bool ok)
    {
      for (Pending &p : this->pending_)
      {
        // The group counter is its own number space: only the key id says which command
        // an FCNT belongs to (the same number under a session key is a different frame).
        if (p.key_id != key_id || p.fcnt != fcnt)
          continue;
        for (PendingMember &m : p.members)
        {
          if (m.addr != addr || !m.expected)
            continue;
          if (ok)
            m.acked = true;
          else
          {
            m.refused = true;
            this->host_.refreshClock(addr);
          }
          return true;
        }
      }
      return false;
    }

    std::vector<GroupCoordinator::Event> GroupCoordinator::tick(int64_t now_us)
    {
      std::vector<Event> events;
      for (Pending &p : this->pending_)
      {
        if (p.fallback_done || now_us < p.fallback_at_us)
          continue;
        p.fallback_done = true;
        for (PendingMember &m : p.members)
        {
          if (!m.expected || m.acked)
            continue;
          Event e;
          e.group_id = p.group_id;
          e.addr     = m.addr;
          e.cmd_id   = p.cmd_id;
          e.queued   = this->host_.sendFallback(m.addr, p.cmd, p.cmd_id, p.fcnt);
          m.fallback         = e.queued;
          m.fallback_skipped = !e.queued;
          events.push_back(e);
        }
      }
      this->pending_.erase(std::remove_if(this->pending_.begin(), this->pending_.end(),
                                          [now_us](const Pending &p) {
                                            return p.fallback_done && now_us >= p.expire_at_us;
                                          }),
                           this->pending_.end());
      return events;
    }

    int64_t GroupCoordinator::startAtFor(uint32_t key_id, uint32_t fcnt) const
    {
      for (const Pending &p : this->pending_)
        if (p.key_id == key_id && p.fcnt == fcnt)
          return p.start_at_us;
      return 0;
    }

    const GroupCoordinator::Pending *GroupCoordinator::pending(uint8_t group_id) const
    {
      for (const Pending &p : this->pending_)
        if (p.group_id == group_id)
          return &p;
      return nullptr;
    }
  }  // namespace lora_tracker
}  // namespace esphome
