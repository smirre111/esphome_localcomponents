#pragma once

#include <stdint.h>
#include <string.h>

#include <mutex>
#include <vector>

#include "esp_random.h"

// ---------------------------------------------------------------------------
// GroupKeyBook -- the hub's room groups and their keys (group concept sections
// 5 and 6; a blind belongs to at most one room, D14).
//
// One book for the whole hub. Each group has a random key K_gmac minted here (not
// derived from the public K_root), a non-zero key_id, and its own group counter.
// The book is RAM only: a hub restart mints new keys, so a key and its counter
// are never reused together.
//
// What a member node needs to be told is `install()`: the key, the counter FLOOR
// (the last group FCNT the hub has issued, so re-installing the same key never
// reopens frames the node already saw), its rank (ack order) and the room's size.
// ---------------------------------------------------------------------------
namespace esphome
{
  namespace lora_tracker
  {
    namespace groupbook
    {
      static constexpr size_t   kKeyBytes   = 16;
      static constexpr unsigned kMinMembers = 2;
      static constexpr unsigned kMaxMembers = 6;   // the ack stagger has 7 slots

      struct Install
      {
        uint8_t  group_id{0};
        uint32_t key_id{0};
        uint8_t  key[kKeyBytes]{};
        uint32_t fcnt_floor{0};
        uint8_t  rank{0};
        uint8_t  size{0};
      };

      // How long the hub must stay in RX after a group burst for the staggered acks (review
      // F1): the node's reply margin 40 ms (burst end + 40) + one 50 ms slot per member +
      // an ack's airtime (~38 ms on air, 40 with margin) + 20 ms of clock slack. Mirrors
      // the node's groupstagger constants (GroupStagger.h); the tracker's response window
      // (responseWindowMs) must be at least this for the largest room.
      static constexpr uint32_t kReplyMarginMs = 40;
      static constexpr uint32_t kSlotMs        = 50;
      static constexpr uint32_t kAckAirMs      = 40;
      static constexpr uint32_t kSlackMs       = 20;
      // TWO rounds of slots: a member that found the channel busy sends again in its own
      // slot of the second. Capped at the tracker's response window (rooms of up to three
      // get the whole second round).
      static constexpr uint32_t kMaxListenMs = 400;
      constexpr uint32_t listenWindowMs(unsigned members)
      {
        const uint32_t two_rounds = kReplyMarginMs + 2 * members * kSlotMs + kAckAirMs + kSlackMs;
        return two_rounds < kMaxListenMs ? two_rounds : kMaxListenMs;
      }

      enum class Declare : uint8_t
      {
        Ok,
        BadGroupId,      // not 1..254, or already declared
        BadSize,         // not 2..6 members
        MemberInGroup,   // a blind is in at most one room (D14), or listed twice
      };

      class GroupKeyBook
      {
      public:
        static GroupKeyBook &hub()
        {
          static GroupKeyBook book;
          return book;
        }

        // Members in ack order (their short addresses).
        Declare declare(uint8_t group_id, const std::vector<uint8_t> &members)
        {
          std::lock_guard<std::mutex> lk(this->mutex_);
          if (group_id < 1 || group_id > 254 || this->find_(group_id) != nullptr)
            return Declare::BadGroupId;
          if (members.size() < kMinMembers || members.size() > kMaxMembers)
            return Declare::BadSize;
          for (size_t i = 0; i < members.size(); ++i)
          {
            if (this->groupOf_(members[i]) != nullptr)
              return Declare::MemberInGroup;
            for (size_t j = 0; j < i; ++j)
              if (members[j] == members[i])
                return Declare::MemberInGroup;
          }
          Group g;
          g.group_id = group_id;
          g.members  = members;
          // The key is NOT minted here: declare() runs at setup, before WiFi is up, when
          // esp_random() is only pseudo-random (review I-9). First use mints it.
          this->groups_.push_back(g);
          return Declare::Ok;
        }

        // The key and place of `node` in its room; false when it is in none.
        bool install(uint8_t node, Install *out) const
        {
          std::lock_guard<std::mutex> lk(this->mutex_);
          const Group *g = this->groupOf_(node);
          if (g == nullptr)
            return false;
          this->ensureKey_(g);
          *out            = Install{};
          out->group_id   = g->group_id;
          out->key_id     = g->key_id;
          memcpy(out->key, g->key, kKeyBytes);
          out->fcnt_floor = g->last_fcnt;
          for (size_t i = 0; i < g->members.size(); ++i)
            if (g->members[i] == node)
              out->rank = (uint8_t) i;
          out->size = (uint8_t) g->members.size();
          return true;
        }

        // A room's members (ack order) and its key, for the coordinator. False when the
        // room is not declared. `in->rank`/`size` describe the first member's place only.
        bool room(uint8_t group_id, std::vector<uint8_t> *members, Install *in) const
        {
          std::lock_guard<std::mutex> lk(this->mutex_);
          for (const auto &g : this->groups_)
          {
            if (g.group_id != group_id)
              continue;
            this->ensureKey_(&g);
            if (members != nullptr)
              *members = g.members;
            if (in != nullptr)
            {
              *in            = Install{};
              in->group_id   = g.group_id;
              in->key_id     = g.key_id;
              memcpy(in->key, g.key, kKeyBytes);
              in->fcnt_floor = g.last_fcnt;
              in->size       = (uint8_t) g.members.size();
            }
            return true;
          }
          return false;
        }

        // The key id the node SHOULD hold; 0 when it is in no room.
        uint32_t keyIdOf(uint8_t node) const
        {
          std::lock_guard<std::mutex> lk(this->mutex_);
          const Group *g = this->groupOf_(node);
          if (g == nullptr)
            return 0u;
          this->ensureKey_(g);
          return g->key_id;
        }

        // Has the room's key been minted yet (for the test of review I-9)?
        bool keyMinted(uint8_t group_id) const
        {
          std::lock_guard<std::mutex> lk(this->mutex_);
          for (const auto &g : this->groups_)
            if (g.group_id == group_id)
              return g.key_id != 0;
          return false;
        }

        // The next group FCNT of a room (never 0); 0 for an unknown room or when the
        // counter is spent (the caller mints a new key with rotate()).
        uint32_t nextFcnt(uint8_t group_id)
        {
          std::lock_guard<std::mutex> lk(this->mutex_);
          Group *g = this->find_(group_id);
          if (g == nullptr)
            return 0;
          this->ensureKey_(g);
          if (g->last_fcnt >= kFcntLimit)
            return 0;
          return ++g->last_fcnt;
        }

        // A new key and a counter from zero. Every member must be re-installed.
        bool rotate(uint8_t group_id)
        {
          std::lock_guard<std::mutex> lk(this->mutex_);
          Group *g = this->find_(group_id);
          if (g == nullptr)
            return false;
          this->mint_(g);
          return true;
        }

        void setLastFcntForTest(uint8_t group_id, uint32_t v)
        {
          std::lock_guard<std::mutex> lk(this->mutex_);
          if (Group *g = this->find_(group_id))
            g->last_fcnt = v;
        }
        void clearForTest()
        {
          std::lock_guard<std::mutex> lk(this->mutex_);
          this->groups_.clear();
        }

      private:
        // The same bit-31 rule as the session counters: stop below it.
        static constexpr uint32_t kFcntLimit = 0x7FFFFFF0u;

        struct Group
        {
          uint8_t              group_id{0};
          uint32_t             key_id{0};
          uint8_t              key[kKeyBytes]{};
          uint32_t             last_fcnt{0};
          std::vector<uint8_t> members;
        };

        // Mint on first use, under the lock the caller holds.
        void ensureKey_(const Group *g) const
        {
          if (g->key_id == 0)
            mint_(const_cast<Group *>(g));  // groups_ is mutable and not const
        }

        static void mint_(Group *g)
        {
          uint32_t id = 0;
          do
          {
            id = esp_random();
          } while (id == 0 || id == g->key_id);
          g->key_id = id;
          for (size_t i = 0; i < kKeyBytes; i += 4)
          {
            const uint32_t r = esp_random();
            memcpy(g->key + i, &r, 4);
          }
          g->last_fcnt = 0;
        }
        Group *find_(uint8_t group_id)
        {
          for (auto &g : this->groups_)
            if (g.group_id == group_id)
              return &g;
          return nullptr;
        }
        const Group *groupOf_(uint8_t node) const
        {
          for (const auto &g : this->groups_)
            for (uint8_t m : g.members)
              if (m == node)
                return &g;
          return nullptr;
        }

        mutable std::mutex mutex_;
        mutable std::vector<Group> groups_;   // mutable: the key is minted on first use
      };
    }  // namespace groupbook
  }    // namespace lora_tracker
}  // namespace esphome
