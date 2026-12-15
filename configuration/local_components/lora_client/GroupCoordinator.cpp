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
    }  // namespace

    GroupCoordinator::Result GroupCoordinator::command(uint8_t group_id, const GroupCommand &cmd)
    {
      Result r;
      r.group_id = group_id;

      std::vector<uint8_t>  addrs;
      groupbook::Install    key;
      if (!groupbook::GroupKeyBook::hub().room(group_id, &addrs, &key))
        return r;   // UnknownRoom
      r.key_id = key.key_id;

      // The wall clock before anything is drawn: without it a node that has a clock would
      // refuse every frame (epoch 0 is never fresh), and the caller falls back to unicast.
      uint32_t epoch_s = 0;
      if (!this->host_.wallClock(&epoch_s))
      {
        r.status = Status::NoClock;
        return r;
      }
      const bool stop = isStop(cmd);

      // The command's identity is drawn at decision time (review F9): it orders this
      // command against every other one the hub issues, whichever node it goes to.
      r.cmd_id = next_cmd_id();

      // ---- who gets what -------------------------------------------------------------
      groupplan::Input in;
      in.grid_started = this->host_.gridStarted();
      in.room_size    = addrs.size();
      uint8_t slot[groupplan::kMaxMembers] = {};
      for (size_t i = 0; i < addrs.size() && i < groupplan::kMaxMembers; ++i)
      {
        GroupHost::MemberView v;
        groupplan::Member    &m = in.member[i];
        if (!this->host_.member(addrs[i], &v))
          continue;   // no listener: reported as not reached (asleep)
        slot[i]       = v.slot;
        m.awake       = v.awake;
        m.session_ok  = v.session_ok;
        m.key_current = key.key_id != 0 && v.key_installed == key.key_id;
        m.placeable   = v.placeable;
      }

      // ---- the probe frame: its length is what the airtime is priced with ------------
      const int64_t now = this->host_.nowUs();
      LoraCoverOperation op = LORA_COVER_OPERATION__INIT;
      fillOp(cmd, &op);
      op.epoch_s = epoch_s;
      if (!stop)
      {
        uint32_t round = 0, offset = 0;
        this->host_.gridStamp(now, &round, &offset);
        op.start_round     = round;
        op.start_offset_us = kProbeOffsetUs;
      }
      std::vector<uint8_t> frame;
      if (!hubwire::assembleGroupCover(group_id, this->hub_addr_, 1, &op, r.cmd_id, &frame))
      {
        r.status = Status::BuildFailed;
        return r;
      }
      const size_t len = frame.size();

      in.burst_start_us   = this->host_.burstStartUs();
      in.burst_air_end_us = this->host_.burstAirEndUs(in.burst_start_us, len);
      in.placed_air_us    = this->host_.placedAirUs(len);
      in.placed_reply_us  = this->host_.replyWindowUs();
      in.burst_reply_us   = (int64_t) groupbook::listenWindowMs((unsigned) addrs.size()) * 1000;

      // The placed copies one after another: each is answered, so the next mark is the
      // first clear one after the previous copy's reply window (and after the burst's).
      bool any_burst = false;
      for (size_t i = 0; i < addrs.size(); ++i)
        any_burst = any_burst || groupplan::classify(in.member[i]) == groupplan::Disp::Burst;
      int64_t not_before =
          any_burst ? in.burst_air_end_us + std::max(in.burst_reply_us, in.placed_reply_us) : now;
      for (size_t i = 0; i < addrs.size(); ++i)
      {
        if (groupplan::classify(in.member[i]) != groupplan::Disp::Placed)
          continue;
        const int64_t t0 = this->host_.nextClearT0(slot[i], not_before, len);
        in.member[i].placed_t0_us = t0;
        not_before = t0 + in.placed_air_us + in.placed_reply_us;
      }

      const groupplan::Plan plan = groupplan::plan(in);
      // A STOP is never held, so how far apart its copies are does not matter to it.
      if (plan.refused != groupplan::Refuse::None &&
          !(stop && plan.refused == groupplan::Refuse::TooSpread))
      {
        r.status  = Status::Refused;
        r.refused = plan.refused;
        return r;
      }
      r.status = Status::Sent;
      r.start_at_us = stop ? 0 : plan.start_at_us;

      // ---- the frame -----------------------------------------------------------------
      const bool group_frame = plan.burst + plan.placed > 0;
      mac2::FrameSeal seal;
      if (group_frame)
      {
        if (!stop && r.start_at_us != 0)
        {
          uint32_t round = 0, offset = 0;
          if (!this->host_.gridStamp(r.start_at_us, &round, &offset))
          {
            r.status  = Status::Refused;
            r.refused = groupplan::Refuse::NoGrid;
            return r;
          }
          op.start_round     = round;
          op.start_offset_us = offset;
        }
        else
        {
          op.start_round = op.start_offset_us = 0;
        }
        r.fcnt = groupbook::GroupKeyBook::hub().nextFcnt(group_id);
        if (r.fcnt == 0)
        {
          r.status = Status::CounterSpent;
          return r;
        }
        auto &sec = mac2::LinkSecurity::hub();
        if (sec.groupKeyId(group_id) != key.key_id &&
            !sec.installGroupKey(group_id, key.key_id, key.key))
        {
          r.status = Status::NoKey;
          return r;
        }
        if (!hubwire::assembleGroupCover(group_id, this->hub_addr_, r.fcnt, &op, r.cmd_id, &frame) ||
            sec.sealGroupFrameV1(frame.data(), frame.size(), &seal) != mac2::LinkSecurity::Seal::Ok)
        {
          r.status = Status::BuildFailed;
          return r;
        }
      }

      // ---- out -----------------------------------------------------------------------
      const uint32_t skey = kGroupSupersedeBase + group_id;
      r.members.resize(addrs.size());
      for (size_t i = 0; i < addrs.size(); ++i)
      {
        r.members[i].addr = addrs[i];
        r.members[i].disp = plan.disp[i];
      }
      if (plan.burst > 0)
      {
        const bool ok = this->host_.sendBurst(frame.data(), frame.size(), skey, r.cmd_id, seal);
        for (size_t i = 0; i < addrs.size(); ++i)
          if (plan.disp[i] == groupplan::Disp::Burst)
            r.members[i].queued = ok;
      }
      for (size_t i = 0; i < addrs.size(); ++i)
      {
        if (plan.disp[i] == groupplan::Disp::Placed)
        {
          r.members[i].t0_us = in.member[i].placed_t0_us;
          r.members[i].queued = this->host_.sendPlaced(addrs[i], frame.data(), frame.size(),
                                                       in.member[i].placed_t0_us, skey, r.cmd_id, seal);
        }
        else if (plan.disp[i] == groupplan::Disp::Unicast)
        {
          r.members[i].queued = this->host_.sendUnicast(addrs[i], cmd);
        }
      }
      return r;
    }
  }  // namespace lora_tracker
}  // namespace esphome
