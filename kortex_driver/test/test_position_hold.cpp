// Copyright (c) 2026 Kinova inc. All rights reserved.
//
// Use of this source code is governed by a BSD-style
// license that can be found in the LICENSE file or at
// https://developers.google.com/open-source/licenses/bsd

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
