// Copyright (c) 2026 Kinova inc. All rights reserved.
//
// Use of this source code is governed by a BSD-style
// license that can be found in the LICENSE file or at
// https://developers.google.com/open-source/licenses/bsd

#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "kortex_driver/position_hold.hpp"

using kortex_driver::PositionHold;
using kortex_driver::takesJointPositionCommand;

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
TEST(PositionHold, sends_the_arm_position_whatever_the_command_is)
{
  PositionHold hold;
  hold.hold(ARM);
  EXPECT_TRUE(hold.holding());
  EXPECT_EQ(hold.select(movedBy(ARM, 0, 0.5)), ARM);
  EXPECT_EQ(hold.select(movedBy(ARM, 0, -0.5)), ARM);
  EXPECT_EQ(hold.select(movedBy(ARM, 3, 0.001)), ARM);
  EXPECT_EQ(hold.select(ARM), ARM);
  EXPECT_TRUE(hold.holding());
}

// A trajectory from before waits at one of its points when the fault comes, and still waits
// when the fault is cleared: its command stands still at the arm, as a controller at rest does.
// Seconds later the wait is over and the old trajectory moves on. Nobody sent a new goal.
TEST(PositionHold, a_trajectory_that_waited_at_the_arm_is_not_followed_when_it_moves_on)
{
  PositionHold hold;
  // in fault for 1.5 s, the command stands still at the arm
  for (int cycle = 0; cycle < 1500; cycle++)
  {
    hold.hold(ARM);
  }
  // the fault is cleared, and the trajectory waits 8.5 s more
  for (int cycle = 0; cycle < 8500; cycle++)
  {
    ASSERT_EQ(hold.select(ARM), ARM) << "cycle " << cycle;
  }
  // the wait is over: the old trajectory goes back 0.3 rad
  for (double q = 0.001; q < 0.3; q += 0.001)
  {
    ASSERT_EQ(hold.select(movedBy(ARM, 0, -q)), ARM) << "at " << q;
  }
  EXPECT_TRUE(hold.holding());
}

// A trajectory from before that is still running comes past the place where the arm stopped,
// and the fault is cleared at that moment.
TEST(PositionHold, a_trajectory_from_before_is_not_followed_however_near_it_is)
{
  PositionHold hold;
  const auto stopped_at = movedBy(ARM, 0, 0.2);
  hold.hold(stopped_at);
  for (double q = 0.2005; q > -0.001; q -= 0.001)
  {
    EXPECT_EQ(hold.select(movedBy(ARM, 0, q)), stopped_at) << "at " << q;
  }
  EXPECT_TRUE(hold.holding());
}

// Before the first activation the command interfaces hold NaN.
TEST(PositionHold, a_command_that_is_not_a_number_is_not_sent_while_holding)
{
  PositionHold hold;
  hold.hold(ARM);
  EXPECT_EQ(hold.select(movedBy(ARM, 2, std::numeric_limits<double>::quiet_NaN())), ARM);
}

// A second fault while the arm is held: the arm's position is the one from the last cycle
// in which nothing was sent.
TEST(PositionHold, holding_again_takes_the_new_arm_position)
{
  PositionHold hold;
  const auto pushed = movedBy(ARM, 0, 0.5);
  hold.hold(ARM);
  EXPECT_EQ(hold.select(pushed), ARM);
  hold.hold(pushed);
  EXPECT_EQ(hold.select(ARM), pushed);
  EXPECT_TRUE(hold.holding());
}

// Starting the joint controller is what lets go: it begins at the arm's position.
TEST(PositionHold, release_follows_the_command_again)
{
  PositionHold hold;
  hold.hold(ARM);
  EXPECT_EQ(hold.select(movedBy(ARM, 0, 0.5)), ARM);
  hold.release();
  EXPECT_FALSE(hold.holding());
  const auto command = movedBy(ARM, 0, 0.3);
  EXPECT_EQ(hold.select(command), command);
}

// The driver lets go only when a controller that takes a joint's position command is started.
TEST(PositionHold, a_controller_that_takes_a_joint_position_command_lets_go)
{
  const std::string gripper = "robotiq_85_left_knuckle_joint";
  EXPECT_TRUE(takesJointPositionCommand({"joint_1/position"}, gripper));
  EXPECT_TRUE(takesJointPositionCommand(
    {"joint_1/position", "joint_2/position", "joint_3/position", "joint_4/position",
     "joint_5/position", "joint_6/position"},
    gripper));
  EXPECT_TRUE(takesJointPositionCommand({"joint_3/velocity", "joint_3/position"}, gripper));
  EXPECT_TRUE(takesJointPositionCommand({"joint_1/position"}, ""));
}

// The trajectory controller stays on with its command from before while another controller is
// started on a joint's velocity command, the gripper, the twist or the fault reset.
TEST(PositionHold, a_controller_that_takes_any_other_command_does_not_let_go)
{
  const std::string gripper = "robotiq_85_left_knuckle_joint";
  EXPECT_FALSE(takesJointPositionCommand({}, gripper));
  EXPECT_FALSE(takesJointPositionCommand({"joint_1/velocity"}, gripper));
  EXPECT_FALSE(takesJointPositionCommand({"joint_1/effort"}, gripper));
  EXPECT_FALSE(takesJointPositionCommand({gripper + "/position"}, gripper));
  EXPECT_FALSE(takesJointPositionCommand(
    {gripper + "/position", gripper + "/set_gripper_max_velocity"}, gripper));
  EXPECT_FALSE(takesJointPositionCommand({"tcp/twist.linear.x", "tcp/twist.angular.z"}, gripper));
  EXPECT_FALSE(takesJointPositionCommand({"reset_fault/command"}, gripper));
  EXPECT_FALSE(takesJointPositionCommand({"/position"}, gripper));
}

// Every stop holds, also one after a release with the command at the arm.
TEST(PositionHold, a_stop_after_a_release_holds_again)
{
  PositionHold hold;
  hold.hold(ARM);
  hold.release();
  hold.hold(ARM);
  EXPECT_EQ(hold.select(movedBy(ARM, 0, 0.3)), ARM);
  EXPECT_TRUE(hold.holding());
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
  const auto further = movedBy(ARM, 0, 0.3);
  EXPECT_EQ(hold.select(further), further);
}

// A longer outage: the command went on too far, and the arm is held where it says it is now.
// It looked once: the command is not followed when it comes near later.
TEST(PositionHold, after_a_lost_answer_a_command_far_from_the_arm_is_held)
{
  PositionHold hold;
  hold.select(ARM);
  const auto arm_now = movedBy(ARM, 1, 0.05);
  hold.holdAfterLostAnswer(arm_now);
  EXPECT_EQ(hold.select(movedBy(ARM, 0, 0.12)), arm_now);
  EXPECT_EQ(hold.select(movedBy(arm_now, 0, 0.001)), arm_now);
  EXPECT_TRUE(hold.holding());
}

TEST(PositionHold, after_a_lost_answer_the_limit_is_the_tolerance)
{
  PositionHold inside;
  const auto just_inside = movedBy(ARM, 3, 0.99 * PositionHold::TOLERANCE);
  inside.holdAfterLostAnswer(ARM);
  EXPECT_EQ(inside.select(just_inside), just_inside);

  PositionHold outside;
  const auto just_outside = movedBy(ARM, 3, 1.01 * PositionHold::TOLERANCE);
  outside.holdAfterLostAnswer(ARM);
  EXPECT_EQ(outside.select(just_outside), ARM);
}

TEST(PositionHold, after_a_lost_answer_one_far_joint_is_enough_to_hold)
{
  for (std::size_t joint = 0; joint < ARM.size(); joint++)
  {
    PositionHold hold;
    hold.holdAfterLostAnswer(ARM);
    EXPECT_EQ(hold.select(movedBy(ARM, joint, 0.02)), ARM) << "joint " << joint;
  }
}

// Joints 1, 4 and 6 of a Gen3 turn without end: one full turn away is the same place.
TEST(PositionHold, after_a_lost_answer_a_full_turn_away_is_the_same_place)
{
  PositionHold hold;
  const auto turned = movedBy(ARM, 0, 2 * M_PI);
  hold.holdAfterLostAnswer(ARM);
  EXPECT_EQ(hold.select(turned), turned);
  EXPECT_FALSE(hold.holding());
}

TEST(PositionHold, after_a_lost_answer_a_command_that_is_not_a_number_is_never_sent)
{
  PositionHold hold;
  hold.holdAfterLostAnswer(ARM);
  EXPECT_EQ(hold.select(movedBy(ARM, 4, std::numeric_limits<double>::quiet_NaN())), ARM);
  EXPECT_TRUE(hold.holding());
}

// The comparison with the arm must not pass when the arm's own position is not a number.
TEST(PositionHold, after_a_lost_answer_an_arm_position_that_is_not_a_number_holds)
{
  PositionHold hold;
  hold.holdAfterLostAnswer(movedBy(ARM, 2, std::numeric_limits<double>::quiet_NaN()));
  hold.select(ARM);
  EXPECT_TRUE(hold.holding());
}

TEST(PositionHold, after_a_lost_answer_a_command_with_another_number_of_joints_is_never_sent)
{
  PositionHold longer;
  const std::vector<double> one_more(ARM.size() + 1, 0.0);
  longer.holdAfterLostAnswer(ARM);
  EXPECT_EQ(longer.select(one_more), ARM);

  // every joint it has is at the arm, and the last joint is missing
  PositionHold shorter;
  const std::vector<double> one_short(ARM.begin(), ARM.end() - 1);
  shorter.holdAfterLostAnswer(ARM);
  EXPECT_EQ(shorter.select(one_short), ARM);
  EXPECT_TRUE(shorter.holding());
}

// The arm is held after a fault. A lost answer later does not open that question again: the
// trajectory from before is not followed when it passes the arm.
TEST(PositionHold, a_lost_answer_does_not_let_go_of_a_hold)
{
  PositionHold hold;
  hold.hold(ARM);
  EXPECT_EQ(hold.select(movedBy(ARM, 0, 0.5)), ARM);
  const auto pushed = movedBy(ARM, 5, 0.03);
  hold.holdAfterLostAnswer(pushed);
  EXPECT_EQ(hold.select(pushed), pushed);
  EXPECT_EQ(hold.select(ARM), pushed);
  EXPECT_TRUE(hold.holding());
}

// A fault that is seen right after a lost answer is a fault: the arm is held, however near
// the command is.
TEST(PositionHold, a_fault_after_a_lost_answer_holds)
{
  PositionHold hold;
  hold.holdAfterLostAnswer(ARM);
  hold.hold(ARM);
  EXPECT_EQ(hold.select(movedBy(ARM, 0, 0.001)), ARM);
  EXPECT_TRUE(hold.holding());
}

// Starting the joint controller lets go of a hold that a lost answer began, too.
TEST(PositionHold, release_lets_go_after_a_lost_answer)
{
  PositionHold hold;
  const auto far = movedBy(ARM, 0, 0.5);
  hold.holdAfterLostAnswer(ARM);
  EXPECT_EQ(hold.select(far), ARM);
  hold.release();
  EXPECT_EQ(hold.select(far), far);
  EXPECT_FALSE(hold.holding());
}
