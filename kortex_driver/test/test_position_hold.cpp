// Copyright (c) 2026 Kinova inc. All rights reserved.
//
// Use of this source code is governed by a BSD-style
// license that can be found in the LICENSE file or at
// https://developers.google.com/open-source/licenses/bsd

#include <cmath>
#include <limits>
#include <vector>

#include "gtest/gtest.h"

#include "kortex_driver/position_hold.hpp"

using kortex_driver::PositionHold;

namespace
{
const std::vector<double> ARM = {0.0, 0.26, -2.27, 0.0, 0.96, 1.57};

std::vector<double> movedBy(std::vector<double> positions, std::size_t joint, double by)
{
  positions[joint] += by;
  return positions;
}
}  // namespace

TEST(PositionHold, follows_the_command_when_nothing_was_held)
{
  PositionHold hold;
  const auto command = movedBy(ARM, 0, 0.5);
  EXPECT_FALSE(hold.holding());
  EXPECT_EQ(hold.select(command), command);
}

// The fault case: the controller still holds a target 0.5 rad from where the arm is now.
TEST(PositionHold, sends_the_arm_position_while_the_command_is_far)
{
  PositionHold hold;
  const auto far = movedBy(ARM, 0, 0.5);
  hold.hold(ARM, far);
  EXPECT_TRUE(hold.holding());
  EXPECT_EQ(hold.select(far), ARM);
  EXPECT_EQ(hold.select(movedBy(ARM, 0, -0.5)), ARM);
  EXPECT_EQ(hold.select(ARM), ARM);
  EXPECT_TRUE(hold.holding());
}

TEST(PositionHold, one_far_joint_is_enough_to_keep_holding)
{
  for (std::size_t joint = 0; joint < ARM.size(); joint++)
  {
    PositionHold hold;
    const auto command = movedBy(ARM, joint, 0.02);
    hold.hold(ARM, command);
    EXPECT_EQ(hold.select(command), ARM) << "joint " << joint;
  }
}

// A fault with the arm at rest at its target: nothing changes for the user.
TEST(PositionHold, follows_on_when_the_command_stood_still_at_the_arm)
{
  PositionHold hold;
  const auto near = movedBy(ARM, 0, 0.5 * PositionHold::TOLERANCE);
  for (int cycle = 0; cycle < 1000; cycle++)
  {
    hold.hold(ARM, near);
  }
  EXPECT_EQ(hold.select(near), near);
  EXPECT_FALSE(hold.holding());
  const auto far = movedBy(ARM, 0, 0.5);
  EXPECT_EQ(hold.select(far), far);
}

TEST(PositionHold, the_limit_is_the_tolerance)
{
  PositionHold inside;
  const auto just_inside = movedBy(ARM, 3, 0.99 * PositionHold::TOLERANCE);
  inside.hold(ARM, just_inside);
  EXPECT_EQ(inside.select(just_inside), just_inside);

  PositionHold outside;
  const auto just_outside = movedBy(ARM, 3, 1.01 * PositionHold::TOLERANCE);
  outside.hold(ARM, just_outside);
  EXPECT_EQ(outside.select(just_outside), ARM);
}

// Joints 1, 4 and 6 of a Gen3 turn without end: one full turn away is the same place.
TEST(PositionHold, a_full_turn_away_is_the_same_place)
{
  PositionHold hold;
  const auto turned = movedBy(ARM, 0, 2 * M_PI);
  hold.hold(ARM, turned);
  EXPECT_EQ(hold.select(turned), turned);
  EXPECT_FALSE(hold.holding());
}

// Before the first activation the command interfaces hold NaN.
TEST(PositionHold, a_command_that_is_not_a_number_is_never_sent)
{
  PositionHold hold;
  const auto command = movedBy(ARM, 2, std::numeric_limits<double>::quiet_NaN());
  hold.hold(ARM, command);
  EXPECT_EQ(hold.select(command), ARM);
  EXPECT_TRUE(hold.holding());
}

// The comparison with the arm must not pass when the arm's own position is not a number.
TEST(PositionHold, a_command_is_not_followed_while_the_arm_position_is_not_a_number)
{
  PositionHold hold;
  hold.hold(movedBy(ARM, 2, std::numeric_limits<double>::quiet_NaN()), ARM);
  hold.select(ARM);
  EXPECT_TRUE(hold.holding());
}

TEST(PositionHold, a_command_with_another_number_of_joints_is_never_sent)
{
  PositionHold longer;
  const std::vector<double> one_more(ARM.size() + 1, 0.0);
  longer.hold(ARM, one_more);
  EXPECT_EQ(longer.select(one_more), ARM);

  // every joint it has is at the arm, and the last joint is missing
  PositionHold shorter;
  const std::vector<double> one_short(ARM.begin(), ARM.end() - 1);
  shorter.hold(ARM, one_short);
  EXPECT_EQ(shorter.select(one_short), ARM);
  EXPECT_TRUE(shorter.holding());
}

// A trajectory from before that is still running comes past the place where the arm stopped,
// and the fault is cleared at that moment. Nobody sent a new goal, so it is not taken up again.
TEST(PositionHold, a_trajectory_from_before_is_not_followed_however_near_it_is)
{
  PositionHold hold;
  const auto stopped_at = movedBy(ARM, 0, 0.2);
  // in fault: the old trajectory goes out to 0.5 rad and comes back to where the arm stopped
  for (double q = 0.2; q < 0.5; q += 0.001)
  {
    hold.hold(stopped_at, movedBy(ARM, 0, q));
  }
  for (double q = 0.5; q > 0.2005; q -= 0.001)
  {
    hold.hold(stopped_at, movedBy(ARM, 0, q));
  }
  // the fault is cleared with the command 0.0005 rad from the arm
  for (double q = 0.2005; q > -0.001; q -= 0.001)
  {
    EXPECT_EQ(hold.select(movedBy(ARM, 0, q)), stopped_at) << "at " << q;
  }
  EXPECT_TRUE(hold.holding());
}

// A slow trajectory and a fault that is cleared quickly: the command never left the tolerance.
TEST(PositionHold, a_command_that_moved_within_the_tolerance_is_not_followed)
{
  PositionHold hold;
  hold.hold(ARM, ARM);
  hold.hold(ARM, movedBy(ARM, 0, 0.001));
  // it moved in the fault and stands still since
  hold.hold(ARM, movedBy(ARM, 0, 0.002));
  hold.hold(ARM, movedBy(ARM, 0, 0.002));
  EXPECT_EQ(hold.select(movedBy(ARM, 0, 0.002)), ARM);
  EXPECT_TRUE(hold.holding());
}

// The command stood still as long as it was watched and moves in the cycle that sends again.
TEST(PositionHold, a_command_that_moves_in_the_first_cycle_after_is_not_followed)
{
  PositionHold hold;
  hold.hold(ARM, ARM);
  hold.hold(ARM, ARM);
  EXPECT_EQ(hold.select(movedBy(ARM, 0, 0.001)), ARM);
  EXPECT_TRUE(hold.holding());
}

// A second fault while the arm is held does not open the question again.
TEST(PositionHold, holding_again_takes_the_new_arm_position_and_does_not_look_again)
{
  PositionHold hold;
  const auto far = movedBy(ARM, 0, 0.5);
  hold.hold(ARM, far);
  EXPECT_EQ(hold.select(far), ARM);
  // a second fault: the arm is pushed to where the command is, and the command stands still
  hold.hold(far, far);
  hold.hold(far, far);
  EXPECT_EQ(hold.select(far), far);
  EXPECT_TRUE(hold.holding());
  EXPECT_EQ(hold.select(ARM), far);
}

// Starting the joint controller is what lets go: it begins at the arm's position.
TEST(PositionHold, release_follows_the_command_again)
{
  PositionHold hold;
  const auto far = movedBy(ARM, 0, 0.5);
  hold.hold(ARM, far);
  EXPECT_EQ(hold.select(far), ARM);
  hold.release();
  EXPECT_FALSE(hold.holding());
  const auto command = movedBy(ARM, 0, 0.3);
  EXPECT_EQ(hold.select(command), command);
}

// What an earlier stop saw does not count against the next one.
TEST(PositionHold, a_stop_at_rest_after_a_release_follows_on)
{
  PositionHold hold;
  hold.hold(ARM, ARM);
  hold.hold(ARM, movedBy(ARM, 0, 0.5));
  EXPECT_EQ(hold.select(movedBy(ARM, 0, 0.5)), ARM);
  hold.release();
  hold.hold(ARM, ARM);
  hold.hold(ARM, ARM);
  EXPECT_EQ(hold.select(ARM), ARM);
  EXPECT_FALSE(hold.holding());
}

// One lost answer in a move: the command went on for a few cycles and is still at the arm.
TEST(PositionHold, after_a_lost_answer_a_command_at_the_arm_is_followed_on)
{
  PositionHold hold;
  const auto moved_on = movedBy(ARM, 0, 0.7 * PositionHold::TOLERANCE);
  hold.holdAfterLostAnswer(ARM);
  EXPECT_TRUE(hold.holding());
  EXPECT_EQ(hold.select(moved_on), moved_on);
  EXPECT_FALSE(hold.holding());
}

// A longer outage: the command went on too far, and the arm is held where it says it is now.
TEST(PositionHold, after_a_lost_answer_a_command_far_from_the_arm_is_held)
{
  PositionHold hold;
  hold.select(ARM);
  const auto arm_now = movedBy(ARM, 1, 0.05);
  hold.holdAfterLostAnswer(arm_now);
  EXPECT_EQ(hold.select(movedBy(ARM, 0, 0.12)), arm_now);
  EXPECT_EQ(hold.select(arm_now), arm_now);
  EXPECT_TRUE(hold.holding());
}

TEST(PositionHold, after_a_lost_answer_a_command_that_is_not_a_number_is_never_sent)
{
  PositionHold hold;
  hold.holdAfterLostAnswer(ARM);
  EXPECT_EQ(hold.select(movedBy(ARM, 4, std::numeric_limits<double>::quiet_NaN())), ARM);
  EXPECT_TRUE(hold.holding());
}

// The arm is held after a fault in a move. A lost answer later does not open that question
// again: the trajectory from before is not followed when it passes the arm.
TEST(PositionHold, a_lost_answer_does_not_let_go_of_a_hold)
{
  PositionHold hold;
  const auto far = movedBy(ARM, 0, 0.5);
  hold.hold(ARM, far);
  EXPECT_EQ(hold.select(far), ARM);
  const auto pushed = movedBy(ARM, 5, 0.03);
  hold.holdAfterLostAnswer(pushed);
  EXPECT_EQ(hold.select(pushed), pushed);
  EXPECT_EQ(hold.select(ARM), pushed);
  EXPECT_TRUE(hold.holding());
}

// A fault that is seen right after a lost answer is a fault: the command is watched.
TEST(PositionHold, a_fault_after_a_lost_answer_watches_the_command)
{
  PositionHold hold;
  hold.holdAfterLostAnswer(ARM);
  hold.hold(ARM, ARM);
  hold.hold(ARM, movedBy(ARM, 0, 0.001));
  EXPECT_EQ(hold.select(movedBy(ARM, 0, 0.001)), ARM);
  EXPECT_TRUE(hold.holding());
}
