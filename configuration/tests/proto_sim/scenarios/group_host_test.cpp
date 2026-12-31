// GroupHubHost: the production GroupHost on REAL listeners (two nodes in one room) and
// the shim tracker. What the unit test with a fake host cannot show: that a member's
// state is read where the unicast path reads it, that a placed copy takes the member's
// own mark, that a room command reaches the tracker with the right policy, and that
// a member's own cover op gives way (review F9).

#include "esphome/components/lora_client/lora_client.h"
#include "esphome/components/lora_tracker/lora_tracker.h"
#include "esphome/components/lora_client/GroupHubHost.h"
#include "esphome/components/lora_client/TxQueue.h"
#include "esphome/components/lora_client/CmdIdSource.h"
#include "esphome/components/homeassistant/time/homeassistant_time.h"

#include "blinds.pb-c.h"
#include "MacWire.h"
#include "TimedGrid.h"
#include "sim/sim_clock.h"
#include "sim/sim_radio.h"
#include "sim/crypto.h"

#include <psa/crypto.h>
#include "esp_timer.h"
#include <gtest/gtest.h>

using esphome::lora_tracker::LORAClient;
using esphome::lora_tracker::LORATracker;
using esphome::lora_tracker::GroupCommand;
using esphome::lora_tracker::GroupCoordinator;
using esphome::lora_tracker::GroupHubHost;
using esphome::lora_tracker::groupbook::GroupKeyBook;
using esphome::lora_tracker::kGroupSupersedeBase;
using esphome::time::RealTimeClock;
namespace gp = esphome::lora_tracker::groupplan;

namespace {
constexpr uint64_t kMacA = 0xE08CFE5F9EC3ULL;
constexpr uint64_t kMacB = 0xE08CFE5F9EC4ULL;
constexpr uint8_t  kRoom = 3;

struct Probe : LORAClient {
    using esphome::lora_tracker::LORAListener::group_key_installed_;
    using esphome::lora_tracker::LORAListener::registered_;
    using esphome::lora_tracker::LORAListener::node_fw_version_;
    using esphome::lora_tracker::LORAListener::ctl_cmd_;
    using esphome::lora_tracker::LORAListener::mbs_ask_mode_;
    using esphome::lora_tracker::LORAListener::ctl;
    using esphome::lora_tracker::LORAListener::handle_command_ack_;
    using esphome::lora_tracker::LORAListener::ctl_queue_;
    using esphome::lora_tracker::LORAListener::last_sleep_epoch_;
    using esphome::lora_tracker::LORAListener::node_mode_;
    using esphome::lora_tracker::LORAListener::dispatch_mac_payload_;
};

struct Rig {
    proto_sim::SimClock clock;
    proto_sim::SimRadio radio;
    LORATracker tracker;
    Probe a, b;
    RealTimeClock time;

    Rig() {
        esphome::lora_tracker::LORAListener::reset_onboarding_gate_for_test();
        GroupHubHost::hub().clearForTest();
        esphome::shim_hooks::set_active_clock(&clock);
        esphome::shim_hooks::reset_nvs();
        esphome::lora_tracker::shim_hooks::set_active_radio(&radio);
        EXPECT_EQ(psa_crypto_init(), PSA_SUCCESS);
        time.set_now(1787000000, /*valid=*/true);
        a.set_name("rol_1"); a.set_short_address(17); a.set_address(kMacA);
        b.set_name("rol_2"); b.set_short_address(18); b.set_address(kMacB);
        for (Probe *p : {&a, &b}) {
            p->set_subnet_address(2);
            p->set_sleep_duration(21600);
            p->set_time(&time);
            tracker.register_client(p);
            p->mark_session_confirmed_for_test();
        }
        tracker.startGrid();
        tracker.set_expand_bursts(true);
        GroupKeyBook::hub().clearForTest();
        EXPECT_EQ(GroupKeyBook::hub().declare(kRoom, {17, 18}), esphome::lora_tracker::groupbook::Declare::Ok);
        a.group_key_installed_ = b.group_key_installed_ = GroupKeyBook::hub().keyIdOf(17);
    }
    ~Rig() {
        GroupKeyBook::hub().clearForTest();
        mac2::LinkSecurity::hub().removeGroupKey(kRoom);
        esphome::lora_tracker::LORAListener::reset_onboarding_gate_for_test();
        esphome::lora_tracker::shim_hooks::set_active_radio(nullptr);
        esphome::shim_hooks::set_active_clock(nullptr);
    }

    // Single-shot eligible: the same evidence the unicast path asks for.
    void makeModeB(Probe &p) {
        p.registered_ = true;
        p.node_fw_version_ = 10104;
        p.enable_timed_mode(true);
        p.set_grid_aligned(true);
        p.enable_optimistic_single_shot(true);
        p.notePhaseReportForTest(2, 500, 800, 8, 0, true);
    }
    GroupCoordinator::Result send(const GroupCommand &c) {
        return GroupHubHost::hub().command(kRoom, c);
    }
};

const GroupCommand kOpen{false, 0.0f, COV_OPERATION__CMD_OPEN};
}  // namespace

TEST(GroupHost, AModeARoomGoesOutAsOneBurstOfGroupFramesUnderTheRoomsSupersedeKey) {
    Rig r;
    const auto res = r.send(kOpen);
    ASSERT_EQ(res.status, GroupCoordinator::Status::Sent);
    ASSERT_EQ(r.tracker.sent_raw.size(), 1u);
    const auto &p = r.tracker.sent_policy[0];
    EXPECT_EQ(p.supersede_key, kGroupSupersedeBase + kRoom);
    EXPECT_EQ(p.supersede_gen, res.cmd_id);
    EXPECT_EQ(p.copies, 0) << "the normal burst";
    EXPECT_NE(p.sealer, nullptr);

    // What reaches the air: 17 copies, each a valid group frame for the room.
    const auto frames = r.radio.hub_to_node_frames();
    ASSERT_EQ(frames.size(), 17u);
    esphome::lora_tracker::groupbook::Install key;
    ASSERT_TRUE(GroupKeyBook::hub().room(kRoom, nullptr, &key));
    for (size_t i = 0; i < frames.size(); ++i) {
        macwire::WireHdr h;
        size_t off = 0, blen = 0;
        ASSERT_TRUE(macwire::decode(frames[i].bytes.data(), frames[i].bytes.size(), &h, &off, &blen));
        EXPECT_TRUE(h.group());
        EXPECT_EQ(h.subnet, kRoom);
        EXPECT_EQ(h.burst_idx, i);
        EXPECT_EQ(h.burst_cnt, 17);
        uint8_t want[8];
        proto_sim::v1_tag(key.key, true, key.key_id, frames[i].bytes.data(), frames[i].bytes.size() - 8, want);
        EXPECT_EQ(0, memcmp(want, frames[i].bytes.data() + frames[i].bytes.size() - 8, 8))
            << "copy " << i << " is tagged per copy under the room key";
    }
    for (const auto &m : res.members) EXPECT_EQ(m.disp, gp::Disp::Burst);
}

TEST(GroupHost, AMemberIsReadAsNoSessionOrUnkeyedFromTheListenerItself) {
    Rig r;
    r.b.login_state_for_test().confirmed = false;
    auto res = r.send(kOpen);
    ASSERT_EQ(res.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(res.members[0].disp, gp::Disp::Burst);
    EXPECT_EQ(res.members[1].disp, gp::Disp::NoSession);

    r.b.mark_session_confirmed_for_test();
    r.b.group_key_installed_ = 0;
    res = r.send(kOpen);
    ASSERT_EQ(res.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(res.members[1].disp, gp::Disp::Unicast);
    EXPECT_TRUE(res.members[1].queued);
    EXPECT_TRUE(r.b.awaitingAck()) << "the ordinary tracked cover op is on its way to node 18";
    EXPECT_FALSE(r.a.awaitingAck());
}

TEST(GroupHost, AModeBMemberGetsOnePlacedCopyAtItsOwnMarkAndTheMarkIsSpent) {
    Rig r;
    r.makeModeB(r.b);
    ASSERT_EQ(r.b.txPolicyNow(), timedmode::TxPolicy::SingleShot)
        << "precondition: the unicast path would single-shot this node";
    const size_t before = r.tracker.sent_raw.size();   // the GridSync is already out
    const auto res = r.send(kOpen);
    ASSERT_EQ(res.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(res.members[0].disp, gp::Disp::Burst);
    EXPECT_EQ(res.members[1].disp, gp::Disp::Placed);
    ASSERT_TRUE(res.members[1].queued);
    ASSERT_EQ(r.tracker.sent_raw.size(), before + 2);
    EXPECT_EQ(r.tracker.sent_policy[before].copies, 0) << "the burst for node 17";
    const auto &placed = r.tracker.sent_policy[before + 1];
    EXPECT_EQ(placed.copies, 1);
    EXPECT_FALSE(placed.on_mark) << "a group frame is not a phase sample";
    EXPECT_EQ(placed.supersede_key, kGroupSupersedeBase + kRoom);
    EXPECT_EQ(r.b.link_timing().last_placed_t0_us(), res.members[1].t0_us)
        << "the next frame for this node must clear the mark";
    EXPECT_EQ(res.members[1].t0_us % timedgrid::kRoundUs,
              (int64_t) r.b.grid_slot() * timedgrid::kSlotPitchUs)
        << "on node 18's own slot";
}

TEST(GroupHost, ARoomCommandMakesTheMembersOwnCoverOpGiveWay) {
    Rig r;
    ASSERT_TRUE(r.a.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_CLOSE, 0));
    ASSERT_TRUE(r.a.awaitingAck());
    // A sysop waits behind it; it must survive.
    r.a.sendDebugSysop(CLIENT_OPERATION__CMD_DEBUG_IDLE_CURRENT_ON);
    r.tracker.superseded.clear();
    const size_t before = r.tracker.sent_raw.size();

    const auto res = r.send(kOpen);
    ASSERT_EQ(res.status, GroupCoordinator::Status::Sent);
    ASSERT_EQ(r.tracker.superseded.size(), 1u);
    EXPECT_EQ(r.tracker.superseded[0].first, 17u) << "the queued frame under node 17's key is stale";
    EXPECT_EQ(r.tracker.superseded[0].second, res.cmd_id);
    EXPECT_FALSE(r.a.ctl_cmd().kind == esphome::lora_tracker::ControlCommand::Kind::COVER &&
                 r.a.awaitingAck()) << "the cover op's ladder is stopped";
    EXPECT_TRUE(r.a.ctl_cmd().kind == esphome::lora_tracker::ControlCommand::Kind::SYSOP)
        << "what waited behind it goes on";
    EXPECT_GT(r.tracker.sent_raw.size(), before);

    // Nothing of the cancelled op is retransmitted.
    r.clock.tick(20000);
    EXPECT_EQ(r.a.ctl_cmd().kind, esphome::lora_tracker::ControlCommand::Kind::SYSOP);
}

TEST(GroupHost, ASysopAloneIsNotTouchedByARoomCommand) {
    Rig r;
    r.a.sendDebugSysop(CLIENT_OPERATION__CMD_DEBUG_IDLE_CURRENT_ON);
    ASSERT_TRUE(r.a.awaitingAck());
    r.tracker.superseded.clear();
    ASSERT_EQ(r.send(kOpen).status, GroupCoordinator::Status::Sent);
    EXPECT_TRUE(r.tracker.superseded.empty()) << "a sysop is never superseded";
    EXPECT_TRUE(r.a.awaitingAck());
}

TEST(GroupHost, ANodeThatIsGoneIsNoLongerFoundByAddress) {
    {
        Rig r;
        EXPECT_EQ(esphome::lora_tracker::LORAListener::by_address(17), &r.a);
        EXPECT_EQ(esphome::lora_tracker::LORAListener::by_address(18), &r.b);
    }
    EXPECT_EQ(esphome::lora_tracker::LORAListener::by_address(17), nullptr);
}

TEST(GroupHost, WithoutTheHubClockNothingIsSent) {
    Rig r;
    r.time.set_now(0, /*valid=*/false);
    EXPECT_EQ(r.send(kOpen).status, GroupCoordinator::Status::NoClock);
    EXPECT_TRUE(r.tracker.sent_raw.empty());
}

TEST(GroupHost, ASleepingMemberIsNotReachedAndGetsNothingQueued) {
    Rig r;
    constexpr uint32_t kNow = 1'789'000'000u;
    r.time.set_now(kNow, /*valid=*/true);
    r.b.last_sleep_epoch_ = kNow - 100;   // told to sleep 100 s ago (6 h sleep)
    r.b.node_mode_        = 0;
    ASSERT_GT(r.b.ms_until_node_awake_for_test(), 0u) << "precondition: the model says asleep";
    const auto res = r.send(kOpen);
    ASSERT_EQ(res.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(res.members[0].disp, gp::Disp::Burst);
    EXPECT_EQ(res.members[1].disp, gp::Disp::Asleep);
    EXPECT_FALSE(res.members[1].queued);
    EXPECT_FALSE(r.b.awaitingAck()) << "no ordinary op either: the unicast path ignores a sleeper";
}

TEST(GroupHost, AModeBNodeThatIsNotGridAlignedIsBurstNotPlaced) {
    Rig r;
    r.makeModeB(r.b);
    ASSERT_EQ(r.b.txPolicyNow(), timedmode::TxPolicy::SingleShot);
    r.b.set_grid_aligned(false);
    const auto res = r.send(kOpen);
    ASSERT_EQ(res.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(res.members[1].disp, gp::Disp::Burst);
}

TEST(GroupHost, ACoverOpWaitingBehindASysopIsForgottenAndTheSysopGoesOn) {
    Rig r;
    // A newer cover op replaces an older one in flight, so a cover op can only WAIT
    // behind a sysop.
    r.a.sendDebugSysop(CLIENT_OPERATION__CMD_DEBUG_IDLE_CURRENT_ON);
    ASSERT_TRUE(r.a.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_CLOSE, 0));
    ASSERT_TRUE(r.a.ctl_queue_.hasCover()) << "precondition: the cover op waits";
    r.tracker.superseded.clear();
    ASSERT_EQ(r.send(kOpen).status, GroupCoordinator::Status::Sent);
    EXPECT_FALSE(r.a.ctl_queue_.hasCover());
    EXPECT_TRUE(r.a.awaitingAck()) << "the sysop in flight is untouched";
    EXPECT_TRUE(r.tracker.superseded.empty());
}

TEST(GroupHost, APlacedCopyIsFiredAtItsMarkNotBeforeAndTheNextFrameForTheNodeClearsIt) {
    Rig r;
    r.makeModeB(r.b);
    const auto res = r.send(kOpen);
    ASSERT_EQ(res.members[1].disp, gp::Disp::Placed);
    const auto &placed = r.tracker.sent_policy.back();
    EXPECT_EQ(placed.earliest_us, loratiming::fireInstantUs(res.members[1].t0_us, 0))
        << "a FIRE instant, not the mark itself";
    // The unicast placement for the same node now starts after that mark.
    EXPECT_GT(r.b.link_timing().next_placement_t0(0, 1, 60, true), res.members[1].t0_us);
}

TEST(GroupHost, AModeBNodeWithoutPhaseEvidenceIsBurstEvenWhenAligned) {
    Rig r;
    r.b.registered_ = true;
    r.b.enable_timed_mode(true);   // aligned, grid published, but nothing observed yet
    ASSERT_EQ(r.b.txPolicyNow(), timedmode::TxPolicy::Burst) << "precondition: no single shot yet";
    const auto res = r.send(kOpen);
    ASSERT_EQ(res.status, GroupCoordinator::Status::Sent);
    EXPECT_EQ(res.members[1].disp, gp::Disp::Burst);
}

TEST(GroupHost, APlacedCopyIsNotBeforeNowAndClearsTheNodesLastPlacedMark) {
    Rig r;
    proto_sim_timer_advance_us(5'000'000);   // the hub's esp_timer, which the coordinator reads
    constexpr uint32_t kNow = 1'789'000'000u;
    r.time.set_now(kNow, /*valid=*/true);
    r.a.last_sleep_epoch_ = kNow - 100;   // node 17 sleeps: no burst, the placed copy is alone
    r.a.node_mode_        = 0;
    r.makeModeB(r.b);
    const int64_t now = esp_timer_get_time();
    ASSERT_GE(now, 5'000'000);
    // Node 18 has a frame placed on its next mark already: the group copy must clear it.
    const int64_t taken = r.b.group_next_mark(now, 60);
    ASSERT_GE(taken, now);
    r.b.link_timing().set_last_placed_t0_for_test(taken);
    const auto res = r.send(kOpen);
    ASSERT_EQ(res.status, GroupCoordinator::Status::Sent);
    ASSERT_EQ(res.members.size(), 2u);
    ASSERT_EQ(res.members[1].disp, gp::Disp::Placed);
    EXPECT_GT(res.members[1].t0_us, taken);
    EXPECT_GE(res.members[1].t0_us, now) << "never a mark in the past";
}

TEST(GroupHost, ARoomCommandAloneStopsTheMembersCoverOpFromBeingRetried) {
    Rig r;
    ASSERT_TRUE(r.a.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_CLOSE, 0));
    ASSERT_TRUE(r.a.awaitingAck());
    ASSERT_EQ(r.send(kOpen).status, GroupCoordinator::Status::Sent);
    EXPECT_FALSE(r.a.awaitingAck());
    const size_t after = r.tracker.sent_raw.size();
    r.clock.tick(30000);
    EXPECT_EQ(r.tracker.sent_raw.size(), after) << "the overtaken op is not retransmitted";
}

// WP3 (2026-12-20): the member's own CLOSE was issued BEFORE the room command, so even when
// the group frame never left, the room command is what the blind must do. The older op is
// purged and the room command reaches the member as the ordinary op at once. (Before: the
// older op was kept, the fallback was skipped as "a newer op of its own", and a STOP lost.)
TEST(GroupHost, AMemberWhoseGroupFrameNeverLeftStillGetsTheRoomCommandOverItsOlderCoverOp) {
    Rig r;
    ASSERT_TRUE(r.a.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_CLOSE, 0));
    r.tracker.drop_next_sends = 1;   // the burst is refused by the transmit queue
    const auto res = r.send(kOpen);
    ASSERT_EQ(res.status, GroupCoordinator::Status::Sent);
    EXPECT_FALSE(res.members[0].queued);
    EXPECT_TRUE(res.members[0].fell_back) << "the room command went out as the ordinary op";
    EXPECT_FALSE(r.tracker.superseded.empty()) << "the older CLOSE was given way";
    EXPECT_EQ(r.a.ctl_cmd().generation, res.cmd_id) << "and what is in flight is the room command";
}

TEST(GroupHost, TheStartIsStatedInTheHubGridsCoordinatesWhateverItsAnchor) {
    Rig r;
    proto_sim_timer_advance_us(10'000'000);   // a grid that started in the past
    const int64_t anchor = esp_timer_get_time() - 5'000'000;
    r.tracker.set_grid_anchor_for_test(anchor);
    const auto res = r.send(kOpen);
    ASSERT_EQ(res.status, GroupCoordinator::Status::Sent);
    // The burst's start is a hub-clock instant after the burst and its replies.
    EXPECT_GE(res.start_at_us, esp_timer_get_time() + 16 * 88'000);
    const auto frames = r.radio.hub_to_node_frames();
    ASSERT_FALSE(frames.empty());
    macwire::WireHdr h;
    size_t off = 0, blen = 0;
    ASSERT_TRUE(macwire::decode(frames[0].bytes.data(), frames[0].bytes.size(), &h, &off, &blen));
    HubAppPdu *pdu = hub_app_pdu__unpack(nullptr, blen, frames[0].bytes.data() + off);
    ASSERT_NE(pdu, nullptr);
    const int64_t grid = (int64_t) pdu->operation->start_round * timedgrid::kRoundUs + pdu->operation->start_offset_us;
    hub_app_pdu__free_unpacked(pdu, nullptr);
    EXPECT_EQ(grid, res.start_at_us - anchor) << "relative to the anchor, as the per-copy STAMP is";
}

TEST(GroupHost, AFirstPlacedCopyIsNeverOnAMarkThatHasAlreadyPassed) {
    Rig r;
    proto_sim_timer_advance_us(7'000'000);
    constexpr uint32_t kNow = 1'789'000'000u;
    r.time.set_now(kNow, /*valid=*/true);
    r.a.last_sleep_epoch_ = kNow - 100;
    r.a.node_mode_        = 0;
    r.makeModeB(r.b);
    r.b.link_timing().set_last_placed_t0_for_test(0);   // the GridSync took a mark; start clean
    const int64_t now = esp_timer_get_time();
    const auto res = r.send(kOpen);
    ASSERT_EQ(res.status, GroupCoordinator::Status::Sent);
    ASSERT_EQ(res.members.size(), 2u);
    ASSERT_EQ(res.members[1].disp, gp::Disp::Placed);
    EXPECT_GE(res.members[1].t0_us, now);
}

// ---- completion and the unicast fallback (concept D12) ----------------------------------

namespace {
// The hub clock instant the fallback of `res` is due, for a Mode A room.
int64_t fallbackDue(const GroupCoordinator::Result &res) {
    return res.start_at_us - gp::kMotorLeadUs + esphome::lora_tracker::kMoveFallbackGraceUs;   // a move
}
// A node's ack for a group frame, as the listener's uplink handler receives it.
void groupAck(Probe &p, const GroupCoordinator::Result &res, bool ok = true) {
    hubframes::UpAck ack;
    ack.ack_fcnt = res.fcnt;
    ack.key_id   = res.key_id;
    ack.status   = ok ? ACK_STATUS__ACK_OK : ACK_STATUS__ACK_ERROR;
    hubframes::Up up;
    up.proto_case = hubframes::UL_ACK;
    up.ack        = &ack;
    p.dispatch_mac_payload_(&up);
}
}  // namespace

TEST(GroupHost, ANodeThatNeverAnsweredGetsTheOrdinaryCoverOpUnderTheRoomCommandsId) {
    Rig r;
    proto_sim_timer_advance_us(5'000'000);
    const auto res = r.send(kOpen);
    ASSERT_EQ(res.status, GroupCoordinator::Status::Sent);
    groupAck(r.a, res);   // node 17 answered, node 18 did not
    r.tracker.superseded.clear();

    proto_sim_timer_advance_us(fallbackDue(res) - esp_timer_get_time() - 1);
    GroupHubHost::hub().tick();
    EXPECT_FALSE(r.b.awaitingAck()) << "not before the grace is over";

    proto_sim_timer_advance_us(1);
    GroupHubHost::hub().tick();
    EXPECT_FALSE(r.a.awaitingAck()) << "the node that answered is left alone";
    ASSERT_TRUE(r.b.awaitingAck());
    EXPECT_EQ(r.b.ctl_cmd_.generation, res.cmd_id) << "the same identity as the group frame";
    EXPECT_EQ(r.b.ctl_cmd_.floor_fcnt, res.fcnt);
    EXPECT_TRUE(r.b.ctl_cmd_.keep_session) << "giving up must not tear the session down";
    EXPECT_EQ(r.b.ctl_cmd_.covop_case, LORA_COVER_OPERATION__COVOP_OPERATION);
    EXPECT_EQ(r.b.ctl_cmd_.operation, COV_OPERATION__CMD_OPEN);
}

TEST(GroupHost, AnAckOfAnotherKeyOrCounterDoesNotConfirmTheRoomCommand) {
    Rig r;
    proto_sim_timer_advance_us(5'000'000);
    auto res = r.send(kOpen);
    auto other = res; other.fcnt = res.fcnt + 1;
    groupAck(r.a, other);
    other = res; other.key_id = res.key_id + 1;
    groupAck(r.a, other);
    proto_sim_timer_advance_us(fallbackDue(res) - esp_timer_get_time());
    GroupHubHost::hub().tick();
    EXPECT_TRUE(r.a.awaitingAck());
    EXPECT_TRUE(r.b.awaitingAck());
}

TEST(GroupHost, AGroupAckNeverTouchesANodesOwnCommandInFlight) {
    Rig r;
    proto_sim_timer_advance_us(5'000'000);
    const auto res = r.send(kOpen);
    ASSERT_TRUE(r.a.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_CLOSE, 0));
    ASSERT_TRUE(r.a.awaitingAck());
    groupAck(r.a, res);
    EXPECT_TRUE(r.a.awaitingAck()) << "the ack was the group frame's, not the unicast op's";
}

TEST(GroupHost, ANodeWithACoverOpOfItsOwnIsNotOverwrittenByTheFallback) {
    Rig r;
    proto_sim_timer_advance_us(5'000'000);
    const auto res = r.send(kOpen);
    // After the room command, the user moves blind 18 alone: that is newer.
    ASSERT_TRUE(r.b.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_CLOSE, 0));
    const uint32_t own = r.b.ctl_cmd_.generation;
    EXPECT_GT(own, res.cmd_id);
    proto_sim_timer_advance_us(fallbackDue(res) - esp_timer_get_time());
    GroupHubHost::hub().tick();
    EXPECT_EQ(r.b.ctl_cmd_.generation, own);
    EXPECT_EQ(r.b.ctl_cmd_.operation, COV_OPERATION__CMD_CLOSE) << "the user's later command stands";
    EXPECT_FALSE(r.b.ctl_cmd_.keep_session);
}

TEST(GroupHost, AWholeRoomThatAnsweredNeedsNoFallback) {
    Rig r;
    proto_sim_timer_advance_us(5'000'000);
    const auto res = r.send(kOpen);
    groupAck(r.a, res);
    groupAck(r.b, res);
    proto_sim_timer_advance_us(fallbackDue(res) - esp_timer_get_time() + 1'000'000);
    const size_t before = r.tracker.sent_raw.size();
    GroupHubHost::hub().tick();
    EXPECT_EQ(r.tracker.sent_raw.size(), before);
    EXPECT_FALSE(r.a.awaitingAck());
    EXPECT_FALSE(r.b.awaitingAck());
}

TEST(GroupHost, AnErrorAckDoesNotConfirmTheRoomCommand) {
    Rig r;
    proto_sim_timer_advance_us(5'000'000);
    const auto res = r.send(kOpen);
    groupAck(r.a, res, /*ok=*/false);
    groupAck(r.b, res);
    proto_sim_timer_advance_us(fallbackDue(res) - esp_timer_get_time());
    GroupHubHost::hub().tick();
    EXPECT_TRUE(r.a.awaitingAck()) << "heard and refused: it still needs the ordinary op";
    EXPECT_FALSE(r.b.awaitingAck());
}

TEST(GroupHost, AFallbackIsSkippedWhileACoverOpWaitsBehindASysop) {
    Rig r;
    proto_sim_timer_advance_us(5'000'000);
    const auto res = r.send(kOpen);
    r.b.sendDebugSysop(CLIENT_OPERATION__CMD_DEBUG_IDLE_CURRENT_ON);
    ASSERT_TRUE(r.b.send_cover_operation(LORA_COVER_OPERATION__COVOP_OPERATION, COV_OPERATION__CMD_CLOSE, 0));
    ASSERT_TRUE(r.b.ctl_queue_.hasCover());
    groupAck(r.a, res);
    proto_sim_timer_advance_us(fallbackDue(res) - esp_timer_get_time());
    GroupHubHost::hub().tick();
    EXPECT_TRUE(r.b.ctl_queue_.hasCover());
    EXPECT_EQ(r.b.ctl_queue_.size(), 1u);
    EXPECT_EQ(r.b.ctl_queue_.q[0].operation, COV_OPERATION__CMD_CLOSE) << "the later op was not replaced";
    EXPECT_EQ(r.b.ctl_queue_.q[0].forced_cmd_id, 0u);
}

TEST(GroupHost, TheOperationOfAnOperationCommandIsWhatTheFallbackCarries) {
    Rig r;
    proto_sim_timer_advance_us(5'000'000);
    const auto res = r.send(GroupCommand{false, 0, COV_OPERATION__CMD_CLOSE});
    groupAck(r.a, res);
    proto_sim_timer_advance_us(fallbackDue(res) - esp_timer_get_time());
    GroupHubHost::hub().tick();
    ASSERT_TRUE(r.b.awaitingAck());
    EXPECT_EQ(r.b.ctl_cmd_.operation, COV_OPERATION__CMD_CLOSE);
}

TEST(GroupHost, ThePositionOfAPositionCommandIsWhatTheFallbackCarries) {
    Rig r;
    proto_sim_timer_advance_us(5'000'000);
    const auto res = r.send(GroupCommand{true, 0.35f, 0});
    groupAck(r.a, res);
    proto_sim_timer_advance_us(fallbackDue(res) - esp_timer_get_time());
    GroupHubHost::hub().tick();
    ASSERT_TRUE(r.b.awaitingAck());
    EXPECT_EQ(r.b.ctl_cmd_.covop_case, LORA_COVER_OPERATION__COVOP_POSITION);
    EXPECT_FLOAT_EQ(r.b.ctl_cmd_.position, 0.35f);
}

TEST(GroupHost, AFallbackThatGoesUnansweredKeepsTheSession) {
    Rig r;
    proto_sim_timer_advance_us(5'000'000);
    const auto res = r.send(kOpen);
    groupAck(r.a, res);
    proto_sim_timer_advance_us(fallbackDue(res) - esp_timer_get_time());
    GroupHubHost::hub().tick();
    ASSERT_TRUE(r.b.awaitingAck());
    for (int i = 0; i < 40; ++i) r.clock.tick(5000);   // the whole ladder, unanswered
    EXPECT_FALSE(r.b.awaitingAck()) << "precondition: the ladder gave up";
    EXPECT_TRUE(r.b.login_state_for_test().confirmed) << "FailKeep: the node may have run it and be deaf";
}

// ---- issue(): the room cover's entry, with the ordinary op as the fallback ---------------

TEST(GroupHost, IssueSendsTheRoomCommandAndDoesNotFallBackWhenItWent) {
    Rig r;
    const auto is = GroupHubHost::hub().issue(kRoom, kOpen);
    EXPECT_EQ(is.result.status, GroupCoordinator::Status::Sent);
    EXPECT_FALSE(is.fell_back);
    EXPECT_EQ(is.unicast_sent, 0u);
    EXPECT_FALSE(r.a.awaitingAck()) << "no ordinary op beside the group frame";
}

TEST(GroupHost, IssueFallsBackToTheOrdinaryOpForEveryMemberWhenTheRoomCommandCannotGo) {
    Rig r;
    r.time.set_now(0, /*valid=*/false);   // no hub clock: no group frame can state its epoch
    const auto is = GroupHubHost::hub().issue(kRoom, GroupCommand{true, 0.3f, 0});
    EXPECT_EQ(is.result.status, GroupCoordinator::Status::NoClock);
    EXPECT_TRUE(is.fell_back);
    EXPECT_EQ(is.unicast_sent, 2u);
    EXPECT_TRUE(r.a.awaitingAck());
    EXPECT_TRUE(r.b.awaitingAck());
    EXPECT_EQ(r.a.ctl_cmd_.covop_case, LORA_COVER_OPERATION__COVOP_POSITION);
    EXPECT_FLOAT_EQ(r.a.ctl_cmd_.position, 0.3f);
}

TEST(GroupHost, IssueForAnUnknownRoomDoesNothing) {
    Rig r;
    const auto is = GroupHubHost::hub().issue(99, kOpen);
    EXPECT_EQ(is.result.status, GroupCoordinator::Status::UnknownRoom);
    EXPECT_FALSE(is.fell_back);
    EXPECT_FALSE(r.a.awaitingAck());
    EXPECT_FALSE(r.b.awaitingAck());
}

TEST(GroupHost, IssueWithEveryMemberAsleepFallsBackToNobody) {
    Rig r;
    constexpr uint32_t kNow = 1'789'000'000u;
    r.time.set_now(kNow, /*valid=*/true);
    for (Probe *p : {&r.a, &r.b}) {
        p->last_sleep_epoch_ = kNow - 100;
        p->node_mode_        = 0;
        ASSERT_GT(p->ms_until_node_awake_for_test(), 0u);
    }
    const auto is = GroupHubHost::hub().issue(kRoom, kOpen);
    EXPECT_EQ(is.result.status, GroupCoordinator::Status::Refused);
    EXPECT_TRUE(is.fell_back);
    EXPECT_EQ(is.unicast_sent, 0u) << "the ordinary path ignores a sleeper too";
    EXPECT_FALSE(r.a.awaitingAck());
    EXPECT_FALSE(r.b.awaitingAck());
}

TEST(GroupHost, ARoomStopsPlacedCopiesAreMarkedUrgentOnTheRealListenerAndAMoveIsNot) {
    Rig r;
    r.makeModeB(r.b);
    size_t before = r.tracker.sent_raw.size();
    ASSERT_EQ(r.send(kOpen).status, GroupCoordinator::Status::Sent);
    for (size_t i = before; i < r.tracker.sent_policy.size(); ++i)
        EXPECT_FALSE(r.tracker.sent_policy[i].urgent) << "frame " << i;
    before = r.tracker.sent_raw.size();
    ASSERT_EQ(r.send(GroupCommand{false, 0.0f, COV_OPERATION__CMD_STOP}).status, GroupCoordinator::Status::Sent);
    size_t single = 0;
    for (size_t i = before; i < r.tracker.sent_policy.size(); ++i)
        if (r.tracker.sent_policy[i].copies == 1) {
            ++single;
            EXPECT_TRUE(r.tracker.sent_policy[i].urgent) << "frame " << i;
        }
    EXPECT_GE(single, 2u) << "the immediate copy and the train's";
}

// A command of the node's own between a room command and its fallback (review
// 2026-12-31 F2): the fallback keeps the room's cmd_id on the wire, but the
// transmit queue drops a generation older than one it has seen.
namespace {
bool wouldBeSent(const Rig &r, uint32_t key, uint32_t gen) {
    txqueue::SupersedeTable t;
    for (const auto &p : r.tracker.sent_policy)
        t.note(p.supersede_key, p.supersede_gen);
    return t.isCurrent(key, gen);
}
}  // namespace

TEST(RoomFallback, IsNotDroppedAsStaleAfterACommandOfTheNodesOwn) {
    Rig r;
    proto_sim_timer_advance_us(5'000'000);
    const auto res = r.send(kOpen);
    ASSERT_EQ(res.status, GroupCoordinator::Status::Sent);
    groupAck(r.a, res);              // node 18 missed the group frame
    r.b.sendDebugSysop(CLIENT_OPERATION__CMD_DEBUG_IDLE_CURRENT_ON);
    const uint32_t sys_fcnt = r.b.ctl().last_fcnt;
    proto_sim_timer_advance_us(fallbackDue(res) - esp_timer_get_time());
    GroupHubHost::hub().tick();
    ASSERT_EQ(r.b.ctl_queue_.size(), 1u) << "the fallback waits behind the sysop";
    r.b.handle_command_ack_(sys_fcnt, ACK_STATUS__ACK_OK);
    ASSERT_EQ(r.b.ctl_cmd_.generation, res.cmd_id) << "the room's cmd_id on the wire";
    EXPECT_TRUE(wouldBeSent(r, 18, r.tracker.sent_policy.back().supersede_gen))
        << "every copy of the fallback is dropped as stale by the real TxScheduler";
}

TEST(RoomFallback, TheModeProbeWaitsWhileARoomCommandIsPendingForTheNode) {
    Rig r;
    proto_sim_timer_advance_us(5'000'000);
    const auto res = r.send(kOpen);
    groupAck(r.a, res);
    r.b.mbs_ask_mode_();
    EXPECT_FALSE(r.b.awaitingAck()) << "its fallback would have to wait behind the probe";
    r.a.mbs_ask_mode_();
    EXPECT_TRUE(r.a.awaitingAck()) << "node 17 answered: nothing pends for it";
    proto_sim_timer_advance_us(fallbackDue(res) - esp_timer_get_time());
    GroupHubHost::hub().tick();
    EXPECT_EQ(r.b.ctl_cmd_.generation, res.cmd_id) << "the fallback went at once";
    r.b.handle_command_ack_(r.b.ctl().last_fcnt, ACK_STATUS__ACK_OK);
    r.b.mbs_ask_mode_();
    EXPECT_EQ(r.b.ctl_cmd_.sysop, CLIENT_OPERATION__CMD_STATUS) << "the fallback is out: nothing pends";
}
