// GroupPlan.h: who a room command reaches how, and the common start (concept
// sections 7 and 15). Compiled against the node tree so the mirrored constants
// can be pinned to the node's own.

#include <gtest/gtest.h>

#include "GroupPlan.h"
#include "GroupStart.h"   // node

using namespace esphome::lora_tracker::groupplan;

static_assert(kMotorLeadUs == groupstart::kMotorLeadUs, "hub mirror of the node's motor lead");
static_assert(kMaxHoldUs == groupstart::kMaxHoldUs, "hub mirror of the node's longest hold");

namespace {
constexpr int64_t kNow = 10'000'000;

Member awake(bool placeable = false, int64_t t0 = 0) {
    Member m;
    m.awake = m.session_ok = m.key_current = true;
    m.placeable = placeable;
    m.placed_t0_us = t0;
    return m;
}

Input room(size_t n) {
    Input in;
    in.grid_started     = true;
    in.room_size        = n;
    in.burst_start_us   = kNow;
    in.burst_air_end_us = kNow + 1'500'000;
    in.placed_air_us    = 60'000;
    in.burst_reply_us   = 370'000;
    in.placed_reply_us  = 400'000;
    for (size_t i = 0; i < n; ++i)
        in.member[i] = awake();
    return in;
}
}  // namespace

TEST(GroupPlan, ClassifyFollowsTheListOfReasons) {
    Member m = awake();
    EXPECT_EQ(classify(m), Disp::Burst);
    m.placeable = true;
    EXPECT_EQ(classify(m), Disp::Placed);
    m.key_current = false;
    EXPECT_EQ(classify(m), Disp::Unicast) << "awake, session, no current key: the ordinary op";
    m.session_ok = false;
    EXPECT_EQ(classify(m), Disp::NoSession);
    m.awake = false;
    EXPECT_EQ(classify(m), Disp::Asleep) << "asleep wins over every other reason";
}

TEST(GroupPlan, AllModeAIsOneBurstAndTheStartFollowsItsReplies) {
    const Plan p = plan(room(3));
    ASSERT_EQ(p.refused, Refuse::None);
    EXPECT_EQ(p.burst, 3);
    EXPECT_EQ(p.placed, 0);
    EXPECT_EQ(p.start_at_us, kNow + 1'500'000 + 370'000 + kMotorLeadUs);
}

TEST(GroupPlan, AllModeBIsPlacedCopiesAndTheStartFollowsTheLastOne) {
    Input in = room(2);
    in.member[0] = awake(true, kNow + 200'000);
    in.member[1] = awake(true, kNow + 900'000);
    const Plan p = plan(in);
    ASSERT_EQ(p.refused, Refuse::None);
    EXPECT_EQ(p.placed, 2);
    EXPECT_EQ(p.burst, 0);
    EXPECT_EQ(p.start_at_us, kNow + 900'000 + 60'000 + 400'000 + kMotorLeadUs);
}

TEST(GroupPlan, PlacedMemberOrderDoesNotMatter) {
    Input in = room(2);
    in.member[0] = awake(true, kNow + 900'000);
    in.member[1] = awake(true, kNow + 200'000);
    EXPECT_EQ(plan(in).start_at_us, kNow + 900'000 + 60'000 + 400'000 + kMotorLeadUs);
}

TEST(GroupPlan, MixedRoomStartsAfterTheLaterOfTheTwoPaths) {
    Input in = room(3);
    in.member[2] = awake(true, kNow + 300'000);
    const Plan p = plan(in);
    ASSERT_EQ(p.refused, Refuse::None);
    EXPECT_EQ(p.burst, 2);
    EXPECT_EQ(p.placed, 1);
    EXPECT_EQ(p.start_at_us, kNow + 1'500'000 + 370'000 + kMotorLeadUs) << "the burst is later";

    in.member[2] = awake(true, kNow + 1'800'000);   // the placed copy is the later one
    EXPECT_EQ(plan(in).start_at_us, kNow + 1'800'000 + 60'000 + 400'000 + kMotorLeadUs);
}

TEST(GroupPlan, NobodyAfterTheBurstOrAPlacedCopyNeedsNoWait) {
    // A placed-only room must not be held to a burst that is never sent.
    Input in = room(2);
    in.member[0] = awake(true, kNow + 100'000);
    in.member[1] = awake(true, kNow + 150'000);
    in.burst_air_end_us = kNow + 60'000'000;   // would blow the hold bound if it counted
    EXPECT_EQ(plan(in).refused, Refuse::None);
}

TEST(GroupPlan, AsleepAndWithoutSessionAreReportedNotQueued) {
    Input in = room(4);
    in.member[1].awake = false;
    in.member[2].session_ok = false;
    const Plan p = plan(in);
    ASSERT_EQ(p.refused, Refuse::None);
    EXPECT_EQ(p.disp[1], Disp::Asleep);
    EXPECT_EQ(p.disp[2], Disp::NoSession);
    EXPECT_EQ(p.not_reached, 2);
    EXPECT_EQ(p.burst, 2);
}

TEST(GroupPlan, AMemberWithoutTheKeyGetsTheOrdinaryOpAndDoesNotSetTheStart) {
    Input in = room(2);
    in.member[1].key_current = false;
    in.burst_air_end_us = kNow + 100;   // the burst serves member 0 only
    const Plan p = plan(in);
    ASSERT_EQ(p.refused, Refuse::None);
    EXPECT_EQ(p.unicast, 1);
    EXPECT_EQ(p.burst, 1);

    in.member[0].awake = false;   // only the unicast member is left
    const Plan q = plan(in);
    ASSERT_EQ(q.refused, Refuse::None);
    EXPECT_EQ(q.unicast, 1);
    EXPECT_EQ(q.start_at_us, 0) << "no group frame, so no common start";
}

TEST(GroupPlan, RefusesWithoutAGridBecauseACopyCannotBeStamped) {
    Input in = room(2);
    in.grid_started = false;
    EXPECT_EQ(plan(in).refused, Refuse::NoGrid);
}

TEST(GroupPlan, RefusesWhenNobodyCanBeReached) {
    Input in = room(2);
    in.member[0].awake = false;
    in.member[1].session_ok = false;
    EXPECT_EQ(plan(in).refused, Refuse::NoneReachable);
}

TEST(GroupPlan, RefusesARoomOutsideTwoToSix) {
    EXPECT_EQ(plan(room(1)).refused, Refuse::BadRoom);
    Input in = room(6);
    in.room_size = 7;
    EXPECT_EQ(plan(in).refused, Refuse::BadRoom);
    EXPECT_EQ(plan(room(6)).refused, Refuse::None);
}

TEST(GroupPlan, RefusesAPlanWhoseFirstCopyIsTooFarFromTheStart) {
    // A burst now plus a placed copy 4 s out: start - first = 4 + .06 + .4 + .13 > 4.5 s.
    Input in = room(3);
    in.member[2] = awake(true, kNow + 4'000'000);
    EXPECT_EQ(plan(in).refused, Refuse::TooSpread);
}

TEST(GroupPlan, TheHoldBoundIsInclusiveAtTheMargin) {
    Input in = room(2);
    in.member[0] = awake(true, kNow);
    in.member[1] = awake(true, kNow);
    const int64_t fixed = in.placed_air_us + in.placed_reply_us + kMotorLeadUs;
    // The first copy is at kNow; push the second so start - first == the bound exactly.
    in.member[1].placed_t0_us = kNow + (kMaxHoldUs - kHoldMarginUs) - fixed;
    EXPECT_EQ(plan(in).refused, Refuse::None);
    in.member[1].placed_t0_us += 1;
    EXPECT_EQ(plan(in).refused, Refuse::TooSpread);
}

TEST(GroupPlan, AUnicastMemberDoesNotBoundTheHold) {
    // No group copy goes to member 1, so the burst's start says nothing about the hold.
    Input in = room(2);
    in.member[0]          = awake(true, kNow + 1'000'000);
    in.member[1].key_current = false;
    in.burst_start_us     = kNow - 10'000'000;
    const Plan p = plan(in);
    EXPECT_EQ(p.refused, Refuse::None);
    EXPECT_EQ(p.unicast, 1);
    EXPECT_EQ(p.placed, 1);
}
