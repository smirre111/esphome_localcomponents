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
          this->mint_(&g);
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

        // The key id the node SHOULD hold; 0 when it is in no room.
        uint32_t keyIdOf(uint8_t node) const
        {
          std::lock_guard<std::mutex> lk(this->mutex_);
          const Group *g = this->groupOf_(node);
          return g != nullptr ? g->key_id : 0u;
        }

        // The next group FCNT of a room (never 0); 0 for an unknown room or when the
        // counter is spent (the caller mints a new key with rotate()).
        uint32_t nextFcnt(uint8_t group_id)
        {
          std::lock_guard<std::mutex> lk(this->mutex_);
          Group *g = this->find_(group_id);
          if (g == nullptr || g->last_fcnt >= kFcntLimit)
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
        std::vector<Group> groups_;
      };
    }  // namespace groupbook
  }    // namespace lora_tracker
}  // namespace esphome
