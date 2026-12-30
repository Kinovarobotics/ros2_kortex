// Copyright (c) 2026 Kinova inc. All rights reserved.
//
// Use of this source code is governed by a BSD-style
// license that can be found in the LICENSE file or at
// https://developers.google.com/open-source/licenses/bsd

#ifndef KORTEX_DRIVER__GRIPPER_FEEDBACK_HPP_
#define KORTEX_DRIVER__GRIPPER_FEEDBACK_HPP_

#include "BaseCyclicClientRpc.h"

namespace kortex_driver
{
// Writes the first gripper motor's position in rad. An answer can come without a gripper motor:
// then position keeps its value and the result is false.
inline bool readGripperMotor(const Kinova::Api::BaseCyclic::Feedback & feedback, double & position)
{
  const auto & motors = feedback.interconnect().gripper_feedback().motor();
  if (motors.empty())
  {
    return false;
  }
  // max joint angle = 0.81 for robotiq_2f_85
  // TODO(anyone) read in as parameter from kortex_controllers.yaml
  position = motors[0].position() / 100.0 * 0.81;  // rad
  return true;
}
}  // namespace kortex_driver

#endif  // KORTEX_DRIVER__GRIPPER_FEEDBACK_HPP_
