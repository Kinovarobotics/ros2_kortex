// Copyright (c) 2026 Kinova inc. All rights reserved.
//
// Use of this source code is governed by a BSD-style
// license that can be found in the LICENSE file or at
// https://developers.google.com/open-source/licenses/bsd

#ifndef KORTEX_DRIVER__POSITION_HOLD_HPP_
#define KORTEX_DRIVER__POSITION_HOLD_HPP_

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace kortex_driver
{
/// Keeps a joint command from before a stop from being sent to the arm after it.
/**
 * While no joint commands are sent (the arm is in fault, low-level servoing is not active, no
 * joint controller is running, the hardware was just activated), a controller may still hold a
 * target from before, and a trajectory from before may still be running, or waiting at one of
 * its points. The driver calls hold() in every such cycle, with where the arm is. From then on
 * select() returns the arm's own position, whatever the command does, until release() is
 * called: the driver calls it when a controller that takes a joint's position command is
 * started, because that is the one event that tells it the command is new.
 *
 * A command that stood still at the arm all that time is not followed either. A trajectory that
 * waits at one of its points writes the same numbers every cycle, as a controller at rest does,
 * and moves on when the wait is over.
 *
 * One lost answer of the arm is the other case, with its own door: holdAfterLostAnswer(). The
 * trajectory is the one that was running a few cycles ago, and nobody stopped or cleared
 * anything. It is followed again when its command is still within TOLERANCE of the arm on every
 * joint. When it is not, the arm's own position goes out until release(), as after a fault.
 */
class PositionHold
{
public:
  // [rad] far above the noise of a joint position, small enough to be sent as a single step
  static constexpr double TOLERANCE = 0.01;

  void hold(const std::vector<double> & arm_positions)
  {
    held_positions_ = arm_positions;
    state_ = State::HOLDING;
  }

  /// The arm did not answer for a few cycles and says where it is again.
  void holdAfterLostAnswer(const std::vector<double> & arm_positions)
  {
    held_positions_ = arm_positions;
    if (state_ == State::FOLLOWING)
    {
      state_ = State::LOOKING;
    }
  }

  void release() { state_ = State::FOLLOWING; }

  bool holding() const { return state_ != State::FOLLOWING; }

  const std::vector<double> & select(const std::vector<double> & commands)
  {
    if (state_ == State::LOOKING)
    {
      state_ = isAtHeldPositions(commands) ? State::FOLLOWING : State::HOLDING;
    }
    return state_ == State::HOLDING ? held_positions_ : commands;
  }

private:
  bool isAtHeldPositions(const std::vector<double> & commands) const
  {
    if (commands.size() != held_positions_.size())
    {
      return false;
    }
    for (std::size_t i = 0; i < commands.size(); i++)
    {
      // the joints can be continuous: compare the angles, not the numbers (false for NaN)
      if (!(std::abs(std::remainder(commands[i] - held_positions_[i], 2 * M_PI)) <= TOLERANCE))
      {
        return false;
      }
    }
    return true;
  }

  // FOLLOWING: the command goes out. LOOKING: an answer was lost, the next command is looked at
  // once. HOLDING: the arm's position goes out until release()
  enum class State
  {
    FOLLOWING,
    LOOKING,
    HOLDING
  };

  State state_ = State::FOLLOWING;
  std::vector<double> held_positions_;
};

/// Whether a controller that starts with these command interfaces takes the position command of
/// one of the arm's joints.
/**
 * Only such a start tells the driver that the joint commands are new: that controller begins at
 * the arm's position. A controller that takes anything else (a joint's velocity command, the
 * gripper, the twist, the fault reset) can be started while the trajectory controller stays on
 * and keeps writing the command from before.
 */
inline bool takesJointPositionCommand(
  const std::vector<std::string> & start_interfaces, const std::string & gripper_joint_name)
{
  const std::string position = "/position";
  for (const auto & name : start_interfaces)
  {
    const bool is_position =
      name.size() > position.size() &&
      name.compare(name.size() - position.size(), position.size(), position) == 0;
    if (is_position && name != gripper_joint_name + position)
    {
      return true;
    }
  }
  return false;
}

}  // namespace kortex_driver

#endif  // KORTEX_DRIVER__POSITION_HOLD_HPP_
