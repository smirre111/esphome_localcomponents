// GroupPositions: what the room's cover entity shows.
#include "GroupPositions.h"

#include <gtest/gtest.h>
#include <cmath>

using esphome::lora_tracker::grouppos::Positions;

TEST(GroupPositions, NothingKnownIsNoPosition) {
    Positions p;
    float v = -1;
    EXPECT_FALSE(p.average(&v));
    EXPECT_EQ(p.known(), 0u);
}

TEST(GroupPositions, TheRoomShowsTheAverageOfTheMembersThatReported) {
    Positions p;
    float v = -1;
    p.note(17, 1.0f);
    ASSERT_TRUE(p.average(&v));
    EXPECT_FLOAT_EQ(v, 1.0f) << "one known blind is the room";
    p.note(18, 0.5f);
    ASSERT_TRUE(p.average(&v));
    EXPECT_FLOAT_EQ(v, 0.75f);
}

TEST(GroupPositions, ANewReportReplacesTheMembersOldOne) {
    Positions p;
    p.note(17, 1.0f);
    p.note(18, 0.0f);
    p.note(17, 0.0f);
    float v = -1;
    ASSERT_TRUE(p.average(&v));
    EXPECT_FLOAT_EQ(v, 0.0f);
    EXPECT_EQ(p.known(), 2u);
}

TEST(GroupPositions, ANonsensePositionIsIgnored) {
    Positions p;
    p.note(17, 0.4f);
    p.note(18, NAN);
    p.note(19, -0.1f);
    p.note(20, 1.5f);
    float v = -1;
    ASSERT_TRUE(p.average(&v));
    EXPECT_FLOAT_EQ(v, 0.4f);
    EXPECT_EQ(p.known(), 1u);
}

TEST(GroupPositions, AtMostSixMembersAreTracked) {
    Positions p;
    for (uint8_t a = 1; a <= 8; ++a) p.note(a, a <= 6 ? 0.0f : 1.0f);
    float v = -1;
    ASSERT_TRUE(p.average(&v));
    EXPECT_EQ(p.known(), 6u);
    EXPECT_FLOAT_EQ(v, 0.0f);
}
