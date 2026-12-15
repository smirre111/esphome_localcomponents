#pragma once

#include <stddef.h>
#include <stdint.h>

// ---------------------------------------------------------------------------
// GroupPositions -- what a room's cover entity shows (group concept section 9).
// Home Assistant has no "mixed" state, so the room's position is the average of
// its members' last reported positions (0 closed .. 1 open, in node coordinates;
// the cover mirrors it if it is inverted). A member that has not reported yet
// takes no part: a room with one known blind shows that blind. Nothing known:
// no position. Pure; no dependencies.
// ---------------------------------------------------------------------------
namespace esphome
{
  namespace lora_tracker
  {
    namespace grouppos
    {
      constexpr size_t kMaxMembers = 6;

      class Positions
      {
      public:
        // A member's report. Out-of-range values (NaN, <0, >1) are not a position.
        void note(uint8_t addr, float position)
        {
          if (!(position >= 0.0f && position <= 1.0f))
            return;
          for (size_t i = 0; i < this->n_; ++i)
            if (this->addr_[i] == addr)
            {
              this->pos_[i] = position;
              return;
            }
          if (this->n_ < kMaxMembers)
          {
            this->addr_[this->n_] = addr;
            this->pos_[this->n_]  = position;
            ++this->n_;
          }
        }
        // False until at least one member has reported.
        bool average(float *out) const
        {
          if (this->n_ == 0)
            return false;
          float sum = 0.0f;
          for (size_t i = 0; i < this->n_; ++i)
            sum += this->pos_[i];
          *out = sum / (float) this->n_;
          return true;
        }
        size_t known() const { return this->n_; }

      private:
        uint8_t addr_[kMaxMembers]{};
        float   pos_[kMaxMembers]{};
        size_t  n_{0};
      };
    }  // namespace grouppos
  }  // namespace lora_tracker
}  // namespace esphome
