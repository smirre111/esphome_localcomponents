// GroupCoordinator (concept sections 7 and 15): one room command from decision to
// the host's radio calls. The host here is a recorder with a grid anchored at 0, so
// what the coordinator decided can be read back from the frames it handed over and
// decoded exactly as a node would.

#include "esphome/components/lora_client/GroupCoordinator.h"
#include "esphome/components/lora_client/CmdIdSource.h"

#include "blinds.pb-c.h"
#include "MacWire.h"
#include "TimedGrid.h"
#include "GroupStagger.h"   // node
#include "sim/crypto.h"

#include <psa/crypto.h>

#include <gtest/gtest.h>

#include <map>
#include <string>
#include <vector>

using namespace esphome::lora_tracker;
using esphome::lora_tracker::groupbook::GroupKeyBook;
using groupplan::Disp;
using groupplan::Refuse;

// The node derives its ack slot from the start with its OWN copy of the hub's window; pin them.
static_assert(groupstagger::kReplyMarginUs == 1000 * (int64_t) groupbook::kReplyMarginMs, "ack margin");
static_assert(groupstagger::kSlotUs == 1000 * (int64_t) groupbook::kSlotMs, "ack slot");
static_assert(groupstagger::kAckAirUs == 1000 * (int64_t) groupbook::kAckAirMs, "ack air");
static_assert(groupstagger::kSlackUs == 1000 * (int64_t) groupbook::kSlackMs, "slack");
static_assert(groupstagger::listenWindowUs(5) == 1000 * (int64_t) groupbook::listenWindowMs(5),
              "the listen window the node derives is the hub's");

namespace {
constexpr int64_t kNow = 10'000'000;
constexpr uint8_t kRoom = 3;

struct Sent {
    enum Kind { Burst, Placed, Unicast } kind;
    uint8_t member{0};
    std::vector<uint8_t> bytes;
    int64_t t0{0};
    uint32_t skey{0}, gen{0};
    mac2::FrameSeal seal;
    GroupCommand cmd;
    bool expects_reply{true};
    bool urgent{false};
};

struct FakeHost : GroupHost {
    std::map<uint8_t, MemberView> members;
    bool grid{true};
    bool clock{true};
    uint32_t epoch{1'797'000'000};
    int64_t now{kNow};
    std::vector<Sent> sent;
    bool accept{true};
    size_t priced_len{0};   // the length the coordinator priced the airtime with

    bool member(uint8_t a, MemberView *o) override {
        auto it = members.find(a);
        if (it == members.end()) return false;
        *o = it->second;
        return true;
    }
    bool gridStarted() override { return grid; }
    int64_t nowUs() override { return now; }
    bool wallClock(uint32_t *e) override { *e = epoch; return clock; }
    bool gridStamp(int64_t t, uint32_t *r, uint32_t *o) override {
        if (!grid || t < 0) return false;
        *r = (uint32_t) (t / timedgrid::kRoundUs);
        *o = (uint32_t) (t % timedgrid::kRoundUs);
        return true;
    }
    int64_t burstStartUs() override { return now + 20'000; }
    int64_t burstAirEndUs(int64_t start, size_t len) override {
        priced_len = len; return start + 16 * 88'000 + 70'000; }
    int64_t placedAirUs(size_t) override { return 70'000; }
    int64_t replyWindowUs() override { return 400'000; }
    bool last_expects_reply_probe{true};
    int64_t nextClearT0(uint8_t member, int64_t nb, size_t, bool expects_reply) override {
        last_expects_reply_probe = expects_reply;
        const uint8_t slot = members.at(member).slot;
        const int64_t base = (int64_t) slot * timedgrid::kSlotPitchUs;
        if (nb <= base) return base;
        const int64_t k = (nb - base + timedgrid::kRoundUs - 1) / timedgrid::kRoundUs;
        return base + k * timedgrid::kRoundUs;
    }
    bool sendBurst(const uint8_t *f, size_t n, uint32_t sk, uint32_t g, const mac2::FrameSeal &s,
                   bool expects_reply, bool urgent) override {
        Sent x; x.kind = Sent::Burst; x.urgent = urgent; x.bytes.assign(f, f + n); x.skey = sk; x.gen = g; x.seal = s;
        x.expects_reply = expects_reply;
        sent.push_back(x);
        return accept;
    }
    int placed_limit{-1};      // the transmit pool: accepts this many placed frames, then refuses
    int placed_attempts{0};
    bool sendPlaced(uint8_t m, const uint8_t *f, size_t n, int64_t t0, uint32_t sk, uint32_t g,
                    const mac2::FrameSeal &s, bool expects_reply, bool urgent) override {
        ++placed_attempts;
        if (placed_limit >= 0 && count(Sent::Placed) >= placed_limit) return false;
        Sent x; x.kind = Sent::Placed; x.member = m; x.bytes.assign(f, f + n); x.t0 = t0;
        x.expects_reply = expects_reply; x.urgent = urgent;
        x.skey = sk; x.gen = g; x.seal = s;
        sent.push_back(x);
        return accept;
    }
    bool sendUnicast(uint8_t m, const GroupCommand &c) override {
        Sent x; x.kind = Sent::Unicast; x.member = m; x.cmd = c;
        sent.push_back(x);
        return accept;
    }
    struct Fb { uint8_t member; GroupCommand cmd; uint32_t cmd_id, floor; };
    std::vector<Fb> fallbacks;
    bool fallback_ok{true};
    std::vector<std::string> order;   // "purge<addr>" / "fallback<addr>" in call order
    struct Purge { uint8_t member; uint32_t cmd_id; };
    std::vector<Purge> purges;
    bool sendFallback(uint8_t m, const GroupCommand &c, uint32_t id, uint32_t floor) override {
        order.push_back("fallback" + std::to_string(m));
        fallbacks.push_back({m, c, id, floor});
        return fallback_ok;
    }
    void purgeCover(uint8_t m, uint32_t id) override {
        order.push_back("purge" + std::to_string(m));
        purges.push_back({m, id});
    }
    std::vector<uint8_t> clock_refreshes;
    void refreshClock(uint8_t m) override { clock_refreshes.push_back(m); }
    int count(Sent::Kind k) const {
        int n = 0;
        for (const auto &s : sent) n += s.kind == k;
        return n;
    }
};

struct Decoded {
    macwire::WireHdr hdr;
    LoraCoverOperation op{};
    bool ok{false};
    uint8_t tag[8];
    uint8_t want_tag[8];
};

Decoded decode(const std::vector<uint8_t> &frame, const groupbook::Install &key) {
    Decoded d;
    size_t off = 0, blen = 0;
    if (!macwire::decode(frame.data(), frame.size(), &d.hdr, &off, &blen)) return d;
    HubAppPdu *pdu = hub_app_pdu__unpack(nullptr, blen, frame.data() + off);
    if (pdu == nullptr || pdu->pdu_case != HUB_APP_PDU__PDU_OPERATION) return d;
    d.op = *pdu->operation;   // plain scalars only are read afterwards
    hub_app_pdu__free_unpacked(pdu, nullptr);
    memcpy(d.tag, frame.data() + frame.size() - 8, 8);
    proto_sim::v1_tag(key.key, true, key.key_id, frame.data(), frame.size() - 8, d.want_tag);
    d.ok = true;
    return d;
}

GroupHost::MemberView mode_a() {
    GroupHost::MemberView v;
    v.awake = v.session_ok = true;
    v.key_installed = GroupKeyBook::hub().keyIdOf(17);
    return v;
}
GroupHost::MemberView mode_b(uint8_t slot) {
    GroupHost::MemberView v = mode_a();
    v.placeable = true;
    v.slot = slot;
    return v;
}

struct Rig : ::testing::Test {
    FakeHost host;
    GroupCoordinator coord{host, 0x01};
    groupbook::Install key;
    void SetUp() override {
        ASSERT_EQ(psa_crypto_init(), PSA_SUCCESS);
        GroupKeyBook::hub().clearForTest();
        ASSERT_EQ(GroupKeyBook::hub().declare(kRoom, {17, 18}), groupbook::Declare::Ok);
        ASSERT_TRUE(GroupKeyBook::hub().room(kRoom, nullptr, &key));
        host.members[17] = mode_a();
        host.members[18] = mode_a();
    }
    void TearDown() override {
        GroupKeyBook::hub().clearForTest();
        mac2::LinkSecurity::hub().removeGroupKey(kRoom);
    }
};
}  // namespace

TEST_F(Rig, ModeARoomIsOneSealedBurstWithTheStartAndTheIdentityFilledIn) {
    const GroupCommand c{true, 0.25f, 0};
    const auto r = coord.command(kRoom, c);
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    ASSERT_EQ(host.sent.size(), 1u);
    const Sent &s = host.sent[0];
    EXPECT_EQ(s.kind, Sent::Burst);
    EXPECT_EQ(s.skey, kGroupSupersedeBase + kRoom);
    EXPECT_EQ(s.gen, r.cmd_id) << "a newer command for the room supersedes this one";

    const Decoded d = decode(s.bytes, key);
    ASSERT_TRUE(d.ok);
    EXPECT_TRUE(d.hdr.group());
    EXPECT_EQ(d.hdr.subnet, kRoom);
    EXPECT_EQ(d.hdr.dst, macwire::kBroadcast);
    EXPECT_EQ(d.hdr.fcnt, r.fcnt);
    EXPECT_EQ(r.fcnt, 1u);
    EXPECT_EQ(d.op.cmd_id, r.cmd_id);
    EXPECT_EQ(d.op.epoch_s, host.epoch);
    EXPECT_EQ(d.op.covop_case, LORA_COVER_OPERATION__COVOP_POSITION);
    EXPECT_FLOAT_EQ(d.op.position, 0.25f);
    EXPECT_EQ(0, memcmp(d.tag, d.want_tag, 8)) << "sealed under the room's key";
    EXPECT_TRUE(s.seal.sealed && s.seal.group);
    EXPECT_EQ(s.seal.peer, kRoom);
    EXPECT_EQ(s.seal.key_epoch, key.key_id);

    // The start travels in the hub grid's coordinates and equals the plan's instant.
    const int64_t start = (int64_t) d.op.start_round * timedgrid::kRoundUs + d.op.start_offset_us;
    EXPECT_EQ(start, r.start_at_us);
    // After the last copy, the replies (370 ms for two members) and the motor lead.
    const int64_t burst_end = kNow + 20'000 + 16 * 88'000 + 70'000;
    EXPECT_EQ(r.start_at_us, burst_end + groupbook::listenWindowMs(2) * 1000 + groupplan::kMotorLeadUs);
    // Priced with the probe frame: never shorter than the real one, at most the widest start fields.
    EXPECT_GE(host.priced_len, s.bytes.size());
    EXPECT_LE(host.priced_len, s.bytes.size() + 3);
    for (const auto &m : r.members) {
        EXPECT_EQ(m.disp, Disp::Burst);
        EXPECT_TRUE(m.queued);
    }
}

TEST_F(Rig, EachCommandDrawsANewIdentityAndTheNextGroupCounter) {
    const auto a = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    const auto b = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_CLOSE});
    ASSERT_EQ(a.status, GroupCoordinator::Status::Sent);
    ASSERT_EQ(b.status, GroupCoordinator::Status::Sent);
    EXPECT_GT(b.cmd_id, a.cmd_id) << "the hub-wide counter orders the commands";
    EXPECT_EQ(b.fcnt, a.fcnt + 1);
    // The counter is the hub's, not the room's: a unicast command in between moves it.
    const uint32_t mid = next_cmd_id();
    const auto c = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    EXPECT_GT(c.cmd_id, mid);
}

// A placed TRAIN (review prior-art #1, perf P5/P6): back to back, earliest mark first, one
// reply window after the last copy for the whole room.
TEST_F(Rig, ModeBMembersGetOnePlacedCopyEachBackToBackAndTheStartFollowsTheLastOne) {
    host.members[17] = mode_b(5);
    host.members[18] = mode_b(3);
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    ASSERT_EQ(host.count(Sent::Placed), 2);
    EXPECT_EQ(host.count(Sent::Burst), 0);
    const Sent &a = host.sent[0];   // the earlier mark goes first, whoever the member is
    const Sent &b = host.sent[1];
    EXPECT_EQ(a.member, 18);
    EXPECT_EQ(b.member, 17);
    EXPECT_EQ(a.bytes, b.bytes) << "the same sealed frame, restamped per copy by MAC-0";
    EXPECT_EQ(a.skey, b.skey);
    EXPECT_EQ(a.gen, b.gen);
    EXPECT_EQ(a.t0, 3 * (int64_t) timedgrid::kSlotPitchUs + 7 * (int64_t) timedgrid::kRoundUs);
    EXPECT_EQ(b.t0, a.t0 + 2 * (int64_t) timedgrid::kSlotPitchUs) << "the same round: no reply window between";
    EXPECT_GE(b.t0, a.t0 + 70'000 + kTrainGuardUs);
    EXPECT_FALSE(a.expects_reply) << "more copies follow: the tracker holds no response window";
    EXPECT_TRUE(b.expects_reply) << "the last copy is answered";
    // One window for the room after the last copy, then the motor lead.
    EXPECT_EQ(r.start_at_us, b.t0 + 70'000 + groupbook::listenWindowMs(2) * 1000 + groupplan::kMotorLeadUs);
    EXPECT_EQ(r.members[0].t0_us, b.t0) << "member 17";
    EXPECT_EQ(r.members[1].t0_us, a.t0) << "member 18";
}

// Adjacent slots are 46.9 ms apart: too close for two copies, so the second waits a round.
TEST_F(Rig, AdjacentSlotsCannotBeBackToBackSoTheLaterCopyTakesTheNextRound) {
    host.members[17] = mode_b(3);
    host.members[18] = mode_b(4);
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(host.sent[1].t0, host.sent[0].t0 + (int64_t) timedgrid::kRoundUs + (int64_t) timedgrid::kSlotPitchUs);
}

// HW 2026-12-18: a STOP is a train like a move. Every member's first copy goes on its next mark,
// back to back (a reply window after each put the second blind a round behind the first, halting
// it up to 3 s after the command); only the last copy of the train holds the response window.
TEST_F(Rig, AStopIsATrainOfFirstCopiesBackToBack) {
    host.members[17] = mode_b(3);
    host.members[18] = mode_b(5);
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    ASSERT_EQ(host.count(Sent::Placed), 2 + 2 * kStopCopies);   // two at once, then the marks
    EXPECT_GE(host.sent[3].t0, host.sent[2].t0 + 70'000);
    EXPECT_LT(host.sent[3].t0, host.sent[2].t0 + 400'000) << "the second copy does not wait for a reply window";
    EXPECT_LT(host.sent[3].t0 - host.now, (int64_t) timedgrid::kRoundUs + 100'000)
        << "both first copies inside one round";
    EXPECT_FALSE(host.sent[2].expects_reply);
    EXPECT_TRUE(host.sent[3].expects_reply);
}

// The STOP carries the instant of the room's ack window (where the last copy's reply window
// begins), stamped like a start, so the nodes answer in rank slots; the command itself reports
// no start.
TEST_F(Rig, AStopCarriesTheInstantOfTheAckWindowAndReportsNoStart) {
    host.members[17] = mode_b(3);
    host.members[18] = mode_b(5);
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(r.start_at_us, 0);
    const Decoded d = decode(host.sent[0].bytes, key);
    ASSERT_TRUE(d.ok);
    const int64_t anchor = (int64_t) d.op.start_round * (int64_t) timedgrid::kRoundUs + d.op.start_offset_us;
    const int64_t last_end = std::max(host.sent[2].t0, host.sent[3].t0) + 70'000;
    EXPECT_EQ(anchor, last_end + groupbook::listenWindowMs(2) * 1000 + groupplan::kMotorLeadUs);
}

// HW 2026-12-17: a STOP is the one command whose delivery is a safety property, and one placed
// copy that meets a CRC failure (the node's motor is running) or a stale phase left a blind
// moving for 13 s. Each placed copy is repeated on the member's next marks, exactly a round
// apart, so the member has several chances inside about 3 s.
TEST_F(Rig, AStopIsRepeatedOnEachPlacedMembersNextMarks) {
    host.members[17] = mode_b(3);
    host.members[18] = mode_b(5);
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    ASSERT_EQ(host.count(Sent::Placed), 8);
    for (int k = 1; k < kStopCopies; ++k)
        for (int m = 0; m < 2; ++m)
            EXPECT_EQ(host.sent[2 + 2 * k + m].t0, host.sent[2 + m].t0 + k * (int64_t) timedgrid::kRoundUs)
                << "copy " << k << " of member " << m << " is one round per repeat after its first";
    for (int i = 0; i < 8; ++i) {
        EXPECT_EQ(host.sent[i].skey, host.sent[0].skey);
        EXPECT_EQ(host.sent[i].gen, host.sent[0].gen) << "one command: the repeats are not a newer one";
        EXPECT_EQ(host.sent[i].bytes, host.sent[0].bytes) << "the same sealed frame";
    }
    for (int i = 4; i < 8; ++i)
        EXPECT_FALSE(host.sent[i].expects_reply) << "a repeat is not answered: the hub may be sending the next copy";
}

// HW 2026-12-18: the transmit pool held five frames and a two-member STOP wants six, so one
// copy was refused on every STOP. The repeats go round by round and end at the first refusal:
// every member keeps the same number of chances and the hub does not keep knocking.
TEST_F(Rig, AFullPoolEndsTheRepeatsAtTheFirstRefusal) {
    host.members[17] = mode_b(3);
    host.members[18] = mode_b(5);
    host.placed_limit = 5;                      // two at once, both primaries, one repeat
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(host.count(Sent::Placed), 5);
    EXPECT_EQ(host.placed_attempts, 6) << "one refused attempt, then it stops asking";
    EXPECT_EQ(host.sent[4].t0, host.sent[2].t0 + (int64_t) timedgrid::kRoundUs);
    EXPECT_TRUE(r.members[0].queued) << "the primaries are not affected";
    EXPECT_TRUE(r.members[1].queued);
}

// Only a STOP is repeated: an ordinary move is idempotent only by its cmd_id and its start is held.
TEST_F(Rig, AMoveIsNotRepeated) {
    host.members[17] = mode_b(3);
    host.members[18] = mode_b(5);
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(host.count(Sent::Placed), 2);
}

// A node keeps its receiver open while its motor runs and needs no mark, so a STOP is also sent at
// once, one copy per placed member, back to back, ahead of the train.
TEST_F(Rig, AnImmediateStopCopyGoesOutAtOnceAheadOfTheTrain) {
    host.members[17] = mode_b(3);
    host.members[18] = mode_b(5);
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    ASSERT_EQ(host.count(Sent::Placed), 2 + 2 * kStopCopies);
    // One per member, first in the queue, no mark: now plus a short lead, back to back.
    EXPECT_NE(host.sent[0].member, host.sent[1].member);
    EXPECT_GE(host.sent[0].t0, host.now);
    EXPECT_LT(host.sent[0].t0, host.now + 100'000) << "at once, not at a mark";
    EXPECT_GE(host.sent[1].t0, host.sent[0].t0 + 70'000);
    EXPECT_LT(host.sent[1].t0, host.sent[0].t0 + 200'000);
    EXPECT_FALSE(host.sent[0].expects_reply);
    EXPECT_FALSE(host.sent[1].expects_reply) << "the train's last copy still holds the response window";
    for (int i = 0; i < 2; ++i) {
        EXPECT_EQ(host.sent[i].bytes, host.sent[2].bytes) << "the same sealed frame as the train's";
        EXPECT_EQ(host.sent[i].gen, host.sent[2].gen) << "one command";
        EXPECT_EQ(host.sent[i].skey, host.sent[2].skey);
    }
    // The train begins after the immediate copies have left the air.
    for (int i = 2; i < (int) host.sent.size(); ++i)
        EXPECT_GE(host.sent[i].t0, host.sent[1].t0 + 70'000) << "copy " << i;
    int answered = 0;
    for (const auto &s : host.sent) answered += s.expects_reply ? 1 : 0;
    EXPECT_EQ(answered, 1) << "exactly one copy of the whole STOP is answered";
}

// A member whose mark falls inside the immediate copies' air gets its train copy after them, not
// on top of them (the hub has one transmitter).
TEST_F(Rig, ATrainCopyNeverOverlapsAnImmediateOne) {
    host.now = 10'400'000;                       // the next round starts 100 ms from now
    host.members[17] = mode_b(0);
    host.members[18] = mode_b(1);
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    ASSERT_GE(host.count(Sent::Placed), 4);   // marks 47 ms apart: some repeats clash and are dropped
    for (int i = 2; i < (int) host.sent.size(); ++i)
        EXPECT_GE(host.sent[i].t0, host.sent[1].t0 + 70'000) << "copy " << i << " starts after the immediate ones";
}

TEST_F(Rig, AnImmediateStopCopyIsOnlyForAStopToPlacedMembers) {
    host.members[17] = mode_b(3);
    host.members[18] = mode_b(5);
    const auto mv = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(mv.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(host.count(Sent::Placed), 2) << "a move is not sent at once";

    FakeHost h2;
    GroupCoordinator c2{h2, 0x01};
    h2.members[17] = mode_a();
    h2.members[18] = mode_a();
    const auto st = c2.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    ASSERT_EQ(st.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(h2.count(Sent::Placed), 0) << "a Mode A member gets its burst, nothing placed";
    EXPECT_EQ(h2.count(Sent::Burst), 1);
}

// The fallback waits for the last repeat, or it would run beside copies still to come.
TEST_F(Rig, TheFallbackOfAStopWaitsForItsLastRepeat) {
    host.members[17] = mode_b(3);
    host.members[18] = mode_b(5);
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    ASSERT_NE(coord.pending(kRoom), nullptr);
    int64_t last = 0;
    for (const auto &s : host.sent) last = std::max(last, s.t0);
    EXPECT_GE(coord.pending(kRoom)->fallback_at_us, last + 70'000 + kFallbackGraceUs);
}

// The hub downgrades a member to bursts after an unacked single shot, but a burst of 17 copies
// 88 ms apart meets a node's one 29 ms window per round only about a third of the time. For a STOP
// a member that is on the grid is still placed (HW 2026-12-17: the node that missed the STOP).
TEST_F(Rig, AStopIsPlacedForAMemberThatIsOnTheGridEvenAfterTheHubDowngradedIt) {
    host.members[17] = mode_b(3);
    host.members[18] = mode_b(5);
    host.members[18].placeable = false;   // downgraded: the last single shot was unacked
    host.members[18].aligned   = true;    // but its Mode B grid is still in place
    const auto stop = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    ASSERT_EQ(stop.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(stop.members[1].disp, groupplan::Disp::Placed);
    EXPECT_EQ(host.count(Sent::Burst), 0);

    host.sent.clear();
    const auto move = coord.command(kRoom, GroupCommand{true, 0.4f, 0});
    ASSERT_EQ(move.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(move.members[1].disp, groupplan::Disp::Burst) << "a move keeps the downgrade";
}

// Six members, every other slot: one train, no TooSpread.
TEST_F(Rig, ASixMemberModeBRoomIsOneTrainNotTooSpread) {
    GroupKeyBook::hub().declare(9, {30, 31, 32, 33, 34, 35});
    for (uint8_t k = 0; k < 6; ++k) {
        host.members[30 + k] = mode_b((uint8_t) (2 * k));
        host.members[30 + k].key_installed = GroupKeyBook::hub().keyIdOf(30 + k);
    }
    const auto r = coord.command(9, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent) << "refused " << (int) r.refused;
    ASSERT_EQ(host.count(Sent::Placed), 6);
    for (int k = 1; k < 6; ++k)
        EXPECT_EQ(host.sent[k].t0 - host.sent[k - 1].t0, 2 * (int64_t) timedgrid::kSlotPitchUs);
    EXPECT_LT(r.start_at_us - host.sent[0].t0, 1'200'000) << "about a second from the first copy, far inside the 4.5 s hold";
}

TEST_F(Rig, AMixedRoomPlacesAfterTheBurstAndTheBurstSetsTheStartIfLater) {
    host.members[18] = mode_b(4);
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    ASSERT_EQ(host.count(Sent::Burst), 1);
    ASSERT_EQ(host.count(Sent::Placed), 1);
    const int64_t burst_end = kNow + 20'000 + 16 * 88'000 + 70'000;
    const Sent &placed = host.sent[1];
    EXPECT_GE(placed.t0, burst_end) << "not inside the burst";
    EXPECT_FALSE(host.sent[0].expects_reply) << "a placed copy follows the burst: no window after it";
    EXPECT_EQ(r.members[0].disp, Disp::Burst);
    EXPECT_EQ(r.members[1].disp, Disp::Placed);
}

TEST_F(Rig, AMemberWithoutTheKeyGetsTheOrdinaryOpAndASleepingOneNothing) {
    GroupKeyBook::hub().declare(9, {30, 31, 32});
    host.members[30] = mode_a();
    host.members[30].key_installed = 0;   // no key
    host.members[31] = mode_a();
    host.members[31].awake = false;
    host.members[32] = mode_a();
    host.members[32].key_installed = GroupKeyBook::hub().keyIdOf(32);
    const auto r = coord.command(9, GroupCommand{true, 0.5f, 0});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    ASSERT_EQ(r.members.size(), 3u);
    EXPECT_EQ(r.members[0].disp, Disp::Unicast);
    EXPECT_TRUE(r.members[0].queued);
    EXPECT_EQ(r.members[1].disp, Disp::Asleep);
    EXPECT_FALSE(r.members[1].queued);
    EXPECT_EQ(r.members[2].disp, Disp::Burst);
    EXPECT_EQ(host.count(Sent::Unicast), 1);
    EXPECT_EQ(host.count(Sent::Burst), 1);
    for (const auto &s : host.sent)
        if (s.kind == Sent::Unicast) {
            EXPECT_EQ(s.member, 30);
            EXPECT_TRUE(s.cmd.is_position);
            EXPECT_FLOAT_EQ(s.cmd.position, 0.5f);
        }
    mac2::LinkSecurity::hub().removeGroupKey(9);
}

TEST_F(Rig, ARoomOfOnlyUnkeyedMembersSendsNoGroupFrameAndNoStart) {
    host.members[17].key_installed = 0;
    host.members[18].key_installed = 0;
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(host.count(Sent::Unicast), 2);
    EXPECT_EQ(host.count(Sent::Burst) + host.count(Sent::Placed), 0);
    EXPECT_EQ(r.start_at_us, 0);
    EXPECT_EQ(r.fcnt, 0u) << "no group frame, no group counter spent";
}

TEST_F(Rig, AStopIsNeverHeldAndNeverRefusedForSpread) {
    host.members[17] = mode_b(3);
    host.members[18] = mode_b(4);
    // Mode A member as well, so a far placed copy would make the plan TooSpread.
    GroupKeyBook::hub().declare(8, {40, 41, 42});
    host.members[40] = mode_a();
    host.members[41] = mode_b(20);
    host.members[42] = mode_b(21);
    for (uint8_t a : {40, 41, 42}) host.members[a].key_installed = GroupKeyBook::hub().keyIdOf(a);
    host.now = 3'000'000;
    const auto r = coord.command(8, GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(r.start_at_us, 0);
    ASSERT_GE(host.sent.size(), 1u);
    groupbook::Install k8;
    ASSERT_TRUE(GroupKeyBook::hub().room(8, nullptr, &k8));
    const Decoded d = decode(host.sent[0].bytes, k8);
    ASSERT_TRUE(d.ok);
    EXPECT_EQ(d.op.operation, COV_OPERATION__CMD_STOP);
    mac2::LinkSecurity::hub().removeGroupKey(8);
}

TEST_F(Rig, RefusalsSendNothingAndSpendNoGroupCounter) {
    host.grid = false;
    auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    EXPECT_EQ(r.status, GroupCoordinator::Status::Refused);
    EXPECT_EQ(r.refused, Refuse::NoGrid);
    host.grid = true;
    host.members[17].awake = host.members[18].awake = false;
    r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    EXPECT_EQ(r.status, GroupCoordinator::Status::Refused);
    EXPECT_EQ(r.refused, Refuse::NoneReachable);
    EXPECT_TRUE(host.sent.empty());
    host.members[17] = mode_a();
    r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    EXPECT_EQ(r.fcnt, 1u) << "the refused commands burned no counter value";
}

TEST_F(Rig, WithoutAWallClockNothingIsDrawnOrSent) {
    host.clock = false;
    const uint32_t before = cmd_id_counter().load();
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    EXPECT_EQ(r.status, GroupCoordinator::Status::NoClock);
    EXPECT_TRUE(host.sent.empty());
    EXPECT_EQ(cmd_id_counter().load(), before);
}

TEST_F(Rig, UnknownRoomAndAMemberWithoutAListener) {
    EXPECT_EQ(coord.command(77, GroupCommand{}).status, GroupCoordinator::Status::UnknownRoom);
    host.members.erase(18);
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(r.members[1].disp, Disp::Asleep) << "reported as not reached";
}

TEST_F(Rig, TheRoomKeyIsInstalledForSealingAndFollowsARotation) {
    auto &sec = mac2::LinkSecurity::hub();
    ASSERT_EQ(sec.groupKeyId(kRoom), 0u);
    ASSERT_EQ(coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN}).status,
              GroupCoordinator::Status::Sent);
    EXPECT_EQ(sec.groupKeyId(kRoom), key.key_id);

    ASSERT_TRUE(GroupKeyBook::hub().rotate(kRoom));
    groupbook::Install k2;
    ASSERT_TRUE(GroupKeyBook::hub().room(kRoom, nullptr, &k2));
    ASSERT_NE(k2.key_id, key.key_id);
    // The members still hold the old key, so the room runs as unkeyed until reinstalled...
    host.sent.clear();
    auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    EXPECT_EQ(r.members[0].disp, Disp::Unicast);
    // ...and once they hold the new one, frames are sealed under it.
    host.members[17].key_installed = host.members[18].key_installed = k2.key_id;
    host.sent.clear();
    r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(sec.groupKeyId(kRoom), k2.key_id);
    const Decoded d = decode(host.sent[0].bytes, k2);
    ASSERT_TRUE(d.ok);
    EXPECT_EQ(0, memcmp(d.tag, d.want_tag, 8));
    EXPECT_EQ(r.fcnt, 1u) << "a new key restarts the counter";
}

TEST_F(Rig, ARefusedQueueIsReportedPerMember) {
    host.accept = false;
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    for (const auto &m : r.members) EXPECT_FALSE(m.queued);
}

TEST_F(Rig, ACounterThatIsSpentRefusesInsteadOfWrapping) {
    GroupKeyBook::hub().clearForTest();
    ASSERT_EQ(GroupKeyBook::hub().declare(kRoom, {17, 18}), groupbook::Declare::Ok);
    host.members[17].key_installed = host.members[18].key_installed = GroupKeyBook::hub().keyIdOf(17);
    GroupKeyBook::hub().setLastFcntForTest(kRoom, 0x7FFFFFF0u);
    ASSERT_EQ(GroupKeyBook::hub().nextFcnt(kRoom), 0u);
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    EXPECT_EQ(r.status, GroupCoordinator::Status::CounterSpent);
    EXPECT_TRUE(host.sent.empty());
}

TEST_F(Rig, APlainStopReportsNoStartInstantEvenThoughTheRoomIsReachable) {
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(r.start_at_us, 0) << "no start: the instant on the frame is only the ack window's";
    const Decoded d = decode(host.sent[0].bytes, key);
    ASSERT_TRUE(d.ok);
}

// With a start, nobody replies between the burst and the train: the placed copy follows the
// burst's last copy at once (no 400 ms gap), and the room's one window comes after it.
TEST_F(Rig, APlacedCopyFollowsTheBurstWithoutAReplyWindowBetween) {
    host.now = 11'000'000;
    host.members[18] = mode_b(19);
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    const int64_t burst_end = host.now + 20'000 + 16 * 88'000 + 70'000;
    ASSERT_EQ(host.count(Sent::Placed), 1);
    EXPECT_GE(host.sent[1].t0, burst_end);
    EXPECT_LT(host.sent[1].t0, burst_end + 400'000) << "slot 19's mark is in what used to be the gap";
}

// A STOP is a train too: its placed copy follows the burst's last copy at once.
TEST_F(Rig, APlacedCopyOfAStopFollowsTheBurstWithoutAReplyWindowBetween) {
    host.now = 11'000'000;
    host.members[18] = mode_b(19);
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    const int64_t burst_end = host.now + 20'000 + 16 * 88'000 + 70'000;
    ASSERT_EQ(host.count(Sent::Placed), 1 + kStopCopies);
    EXPECT_GE(host.sent[2].t0, burst_end);
    EXPECT_LT(host.sent[2].t0, burst_end + 400'000);
}

// ---- completion: acks by (key, FCNT), and the fallback (concept D12) ------------------

namespace {
// What the last unacked burst copy's replies are over by, plus the grace: when the fallback is due.
int64_t fallbackDue(const GroupCoordinator::Result &r) {
    return r.start_at_us - groupplan::kMotorLeadUs + kMoveFallbackGraceUs;   // a move; a STOP has the shorter grace
}
}  // namespace

TEST_F(Rig, TheStartOfACommandIsKnownByItsKeyAndCounterForTheTimingLog) {
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(coord.startAtFor(r.key_id, r.fcnt), r.start_at_us);
    EXPECT_NE(r.start_at_us, 0);
    EXPECT_EQ(coord.startAtFor(r.key_id, r.fcnt + 1), 0) << "another frame";
}

TEST_F(Rig, AMemberThatAckedTheGroupFrameGetsNoFallbackTheOtherOneDoes) {
    const auto r = coord.command(kRoom, GroupCommand{true, 0.4f, 0});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    EXPECT_TRUE(coord.onAck(17, r.key_id, r.fcnt, true));
    EXPECT_TRUE(coord.tick(fallbackDue(r) - 1).empty()) << "not before the grace is over";
    EXPECT_TRUE(host.fallbacks.empty());

    const auto ev = coord.tick(fallbackDue(r));
    ASSERT_EQ(ev.size(), 1u);
    EXPECT_EQ(ev[0].addr, 18);
    EXPECT_TRUE(ev[0].queued);
    ASSERT_EQ(host.fallbacks.size(), 1u);
    const auto &f = host.fallbacks[0];
    EXPECT_EQ(f.member, 18);
    EXPECT_EQ(f.cmd_id, r.cmd_id) << "the same identity: a node that ran the group frame acks and stays put";
    EXPECT_EQ(f.floor, r.fcnt) << "the group counter at issue";
    EXPECT_TRUE(f.cmd.is_position);
    EXPECT_FLOAT_EQ(f.cmd.position, 0.4f);
    EXPECT_TRUE(coord.tick(fallbackDue(r) + 5'000'000).empty()) << "once only";
    EXPECT_EQ(host.fallbacks.size(), 1u);
}

TEST_F(Rig, WhenEveryMemberAckedThereIsNoFallbackAtAll) {
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    EXPECT_TRUE(coord.onAck(17, r.key_id, r.fcnt, true));
    EXPECT_TRUE(coord.onAck(18, r.key_id, r.fcnt, true));
    EXPECT_TRUE(coord.tick(fallbackDue(r) + 1'000'000).empty());
    EXPECT_TRUE(host.fallbacks.empty());
}

TEST_F(Rig, AnAckCountsOnlyUnderTheCommandsKeyAndCounter) {
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    // The same number in another key's space, or another number in this key's, is not it.
    EXPECT_FALSE(coord.onAck(17, r.key_id + 1, r.fcnt, true));
    EXPECT_FALSE(coord.onAck(17, r.key_id, r.fcnt + 1, true));
    // A node that is not in the room, or that was not sent the frame, is not it either.
    EXPECT_FALSE(coord.onAck(99, r.key_id, r.fcnt, true));
    EXPECT_EQ(coord.tick(fallbackDue(r)).size(), 2u) << "so both still get their fallback";
}

TEST_F(Rig, ANodeThatRefusedTheGroupFrameGetsTheFallbackToo) {
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_CLOSE});
    EXPECT_TRUE(coord.onAck(17, r.key_id, r.fcnt, false));   // heard, will not run it
    EXPECT_TRUE(coord.onAck(18, r.key_id, r.fcnt, true));
    const auto ev = coord.tick(fallbackDue(r));
    ASSERT_EQ(ev.size(), 1u);
    EXPECT_EQ(ev[0].addr, 17);
    EXPECT_TRUE(coord.pending(kRoom)->members[0].refused);
}

// HW 2026-12-17: a node that refuses the start because its wall clock is stale (verdict
// RefuseStale) kept refusing every later command, since nothing ever corrected the clock.
// An error ack is the hub's only sign of it, so that member gets a TimeSync at once.
TEST_F(Rig, AnErrorAckMakesTheHubResyncThatNodesClock) {
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_CLOSE});
    EXPECT_TRUE(coord.onAck(18, r.key_id, r.fcnt, true));
    EXPECT_TRUE(host.clock_refreshes.empty()) << "a good ack needs no resync";
    EXPECT_TRUE(coord.onAck(17, r.key_id, r.fcnt, false));
    ASSERT_EQ(host.clock_refreshes.size(), 1u);
    EXPECT_EQ(host.clock_refreshes[0], 17);
    EXPECT_FALSE(coord.onAck(99, r.key_id, r.fcnt, false));
    EXPECT_EQ(host.clock_refreshes.size(), 1u) << "an ack that is not ours resyncs nobody";
}

TEST_F(Rig, ANewerRoomCommandReplacesTheOldOnesFallback) {
    const auto a = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    const auto b = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_CLOSE});
    EXPECT_FALSE(coord.onAck(17, a.key_id, a.fcnt, true)) << "the old command is no longer tracked";
    EXPECT_TRUE(coord.onAck(17, b.key_id, b.fcnt, true));
    const auto ev = coord.tick(fallbackDue(b) + 10'000'000);
    ASSERT_EQ(ev.size(), 1u);
    ASSERT_EQ(host.fallbacks.size(), 1u);
    EXPECT_EQ(host.fallbacks[0].cmd_id, b.cmd_id) << "only the newer command is ever retried";
    EXPECT_EQ(host.fallbacks[0].cmd.operation, COV_OPERATION__CMD_CLOSE);
}

TEST_F(Rig, ARefusedCommandKeepsTheOlderOnesRecord) {
    const auto a = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    // No wall clock: refused before anything is drawn, and the older record stays.
    host.clock = false;
    EXPECT_EQ(coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_CLOSE}).status,
              GroupCoordinator::Status::NoClock);
    ASSERT_NE(coord.pending(kRoom), nullptr);
    EXPECT_EQ(coord.pending(kRoom)->cmd_id, a.cmd_id);
}

TEST_F(Rig, OnlyMembersTheGroupFrameWasQueuedForCanBeRetried) {
    host.members[18].awake = false;                      // asleep: not reached at all
    host.members[17].key_installed = 0;                  // no key: the ordinary op, not a group frame
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    // No group frame went to anybody, so there is nothing to confirm.
    EXPECT_EQ(coord.pending(kRoom), nullptr);
    EXPECT_TRUE(coord.tick(r.start_at_us + 100'000'000).empty());
}

// Review I-2: a frame the pool or queue refused is on nobody's air, so no ack and no
// timed fallback can ever follow. The member gets the ordinary op AT ONCE, under the
// same cmd_id; the room command is not lost.
TEST_F(Rig, AFrameTheHostRefusedToQueueGoesToTheMembersAsOrdinaryOpsAtOnce) {
    host.accept = false;
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    ASSERT_EQ(host.fallbacks.size(), 2u) << "both members, without waiting";
    for (const auto &f : host.fallbacks) {
        EXPECT_EQ(f.cmd_id, r.cmd_id);
        EXPECT_EQ(f.floor, r.fcnt);
        EXPECT_EQ(f.cmd.operation, COV_OPERATION__CMD_OPEN);
    }
    for (const auto &m : r.members) EXPECT_TRUE(m.fell_back);
    EXPECT_TRUE(coord.tick(fallbackDue(r) + 1).empty()) << "and not a second time on the timer";
    EXPECT_EQ(host.fallbacks.size(), 2u);
}

// WP3: an older cover op of the member's own is alive when the room command goes out. It
// must be purged BEFORE the immediate fallback is tried, or the fallback is skipped as "a
// newer op of its own" and a STOP is lost for that member.
TEST_F(Rig, TheOlderCoverOpIsPurgedBeforeTheImmediateFallbackAndForEveryFramedMember) {
    host.accept = false;
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    ASSERT_EQ(host.purges.size(), 2u) << "every framed member, queued or not";
    for (const auto &p : host.purges) EXPECT_EQ(p.cmd_id, r.cmd_id);
    ASSERT_EQ(host.order.size(), 4u);
    EXPECT_EQ(host.order[0].substr(0, 5), "purge");
    EXPECT_EQ(host.order[1], "fallback" + host.order[0].substr(5)) << "its own purge comes first";
    EXPECT_EQ(host.order[2].substr(0, 5), "purge");
    EXPECT_EQ(host.order[3], "fallback" + host.order[2].substr(5));
}

TEST_F(Rig, AQueuedGroupFrameStillPurgesTheMembersOlderCoverOp) {
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(host.purges.size(), 2u);
    EXPECT_TRUE(host.fallbacks.empty());
}

TEST_F(Rig, AMemberWhoseOrdinaryOpIsAlsoDeclinedIsReportedNotSent) {
    host.accept = false;
    host.fallback_ok = false;
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    for (const auto &m : r.members) EXPECT_FALSE(m.fell_back);
    EXPECT_TRUE(coord.pending(kRoom)->members[0].fallback_skipped);
}

TEST_F(Rig, AFallbackTheHostDeclinesIsReportedAsSkipped) {
    host.fallback_ok = false;   // the node has a newer cover op of its own
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    const auto ev = coord.tick(fallbackDue(r));
    ASSERT_EQ(ev.size(), 2u);
    EXPECT_FALSE(ev[0].queued);
    EXPECT_TRUE(coord.pending(kRoom)->members[0].fallback_skipped);
    EXPECT_FALSE(coord.pending(kRoom)->members[0].fallback);
}

TEST_F(Rig, ALateAckAfterTheFallbackStillCountsAndTheRecordExpires) {
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    coord.tick(fallbackDue(r));
    EXPECT_TRUE(coord.onAck(17, r.key_id, r.fcnt, true));
    EXPECT_TRUE(coord.pending(kRoom)->members[0].acked);
    coord.tick(fallbackDue(r) + kPendingKeepUs - 1);
    EXPECT_NE(coord.pending(kRoom), nullptr);
    coord.tick(fallbackDue(r) + kPendingKeepUs);
    EXPECT_EQ(coord.pending(kRoom), nullptr);
    EXPECT_FALSE(coord.onAck(17, r.key_id, r.fcnt, true));
}

TEST_F(Rig, TheFallbackOfAModeBRoomWaitsForTheLastPlacedCopysReplies) {
    host.members[17] = mode_b(3);
    host.members[18] = mode_b(5);
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    const int64_t last = r.members[1].t0_us + 70'000 + groupbook::listenWindowMs(2) * 1000;
    EXPECT_TRUE(coord.tick(last + kMoveFallbackGraceUs - 1).empty());
    EXPECT_EQ(coord.tick(last + kMoveFallbackGraceUs).size(), 2u);
}

TEST_F(Rig, AStopIsRetriedToo) {
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    ASSERT_EQ(r.status, GroupCoordinator::Status::Sent);
    ASSERT_NE(coord.pending(kRoom), nullptr);
    EXPECT_EQ(coord.tick(coord.pending(kRoom)->fallback_at_us).size(), 2u);
    EXPECT_EQ(host.fallbacks[0].cmd.operation, COV_OPERATION__CMD_STOP);
}

TEST_F(Rig, AnAckFromAMemberThatWasNeverSentTheFrameIsNotOurs) {
    host.members[18].awake = false;   // asleep: no frame queued for it
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_NE(coord.pending(kRoom), nullptr);
    EXPECT_FALSE(coord.onAck(18, r.key_id, r.fcnt, true));
    EXPECT_TRUE(coord.onAck(17, r.key_id, r.fcnt, true));
}

TEST_F(Rig, AMemberOnTheOrdinaryOpIsNotChasedByTheGroupFallback) {
    host.members[18].key_installed = 0;   // no key: gets the ordinary op instead
    const auto r = coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(host.count(Sent::Unicast), 1);
    const auto ev = coord.tick(fallbackDue(r));
    ASSERT_EQ(ev.size(), 1u);
    EXPECT_EQ(ev[0].addr, 17);
}

TEST_F(Rig, AMoveWaitsLongerForItsAckThanAStop) {
    // Hardware 2026-12-22: a move's ack came 1.1-1.7 s after the copy and missed the 1 s grace by
    // 15-20 ms; a STOP's ack is slotted, and its fallback is the safety net, so it stays short.
    host.members[17] = mode_b(3);
    host.members[18] = mode_b(5);
    auto due_after_last_copy = [&](GroupCommand c) {
        host.sent.clear();
        const auto r = coord.command(kRoom, c);
        EXPECT_EQ(r.status, GroupCoordinator::Status::Sent);
        int64_t last = 0;
        for (const auto &s : host.sent) last = std::max(last, s.t0);
        return coord.pending(kRoom)->fallback_at_us - last;
    };
    const int64_t stop_wait = due_after_last_copy(GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    const int64_t move_wait = due_after_last_copy(GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    EXPECT_GE(move_wait - stop_wait, kMoveFallbackGraceUs - kFallbackGraceUs - 1'000)
        << "a move waits the longer grace, a STOP the short one";
    EXPECT_GT(kMoveFallbackGraceUs, kFallbackGraceUs);
}

TEST_F(Rig, ARoomStopBurstIsUrgentAndARoomMoveIsNot) {
    host.members[17] = mode_a();
    host.members[18] = mode_a();
    coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_EQ(host.count(Sent::Burst), 1);
    for (const Sent &x : host.sent)
        if (x.kind == Sent::Burst || x.kind == Sent::Placed) EXPECT_FALSE(x.urgent);
    host.sent.clear();
    coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    ASSERT_EQ(host.count(Sent::Burst), 1);
    for (const Sent &x : host.sent)
        if (x.kind == Sent::Burst || x.kind == Sent::Placed) EXPECT_TRUE(x.urgent);
}

TEST_F(Rig, EveryPlacedCopyOfARoomStopIsUrgentAndARoomMovesAreNot) {
    host.members[17] = mode_b(5);
    host.members[18] = mode_b(3);
    coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_OPEN});
    ASSERT_GT(host.count(Sent::Placed), 0);
    for (const Sent &x : host.sent)
        if (x.kind == Sent::Placed) EXPECT_FALSE(x.urgent);
    host.sent.clear();
    coord.command(kRoom, GroupCommand{false, 0, COV_OPERATION__CMD_STOP});
    ASSERT_GT(host.count(Sent::Placed), 2) << "immediate copies, the train and its repeats";
    for (const Sent &x : host.sent)
        if (x.kind == Sent::Placed) EXPECT_TRUE(x.urgent) << "copy at " << x.t0;
}
