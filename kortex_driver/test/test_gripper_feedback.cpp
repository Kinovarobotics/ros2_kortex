// Copyright (c) 2026 Kinova inc. All rights reserved.
//
// Use of this source code is governed by a BSD-style
// license that can be found in the LICENSE file or at
// https://developers.google.com/open-source/licenses/bsd

#include <gtest/gtest.h>

#include "kortex_driver/gripper_feedback.hpp"

using Kinova::Api::BaseCyclic::Feedback;
using kortex_driver::readGripperMotor;

TEST(GripperFeedback, reads_the_first_motor)
{
  Feedback feedback;
  feedback.mutable_interconnect()->mutable_gripper_feedback()->add_motor()->set_position(50.0f);
  double position = 0.1;
  EXPECT_TRUE(readGripperMotor(feedback, position));
  EXPECT_NEAR(position, 0.405, 1e-9);
}

TEST(GripperFeedback, an_answer_without_a_motor_keeps_the_last_position)
{
  Feedback feedback;
  feedback.mutable_interconnect()->mutable_gripper_feedback();
  double position = 0.1;
  EXPECT_FALSE(readGripperMotor(feedback, position));
  EXPECT_EQ(position, 0.1);
}

TEST(GripperFeedback, an_answer_without_a_gripper_part_keeps_the_last_position)
{
  double position = 0.1;
  EXPECT_FALSE(readGripperMotor(Feedback(), position));
  EXPECT_EQ(position, 0.1);
}
