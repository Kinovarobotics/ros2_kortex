// Copyright (c) 2026 Kinova inc. All rights reserved.
//
// Use of this source code is governed by a BSD-style
// license that can be found in the LICENSE file or at
// https://developers.google.com/open-source/licenses/bsd

#ifndef KORTEX_DRIVER__POSITION_HOLD_HPP_
#define KORTEX_DRIVER__POSITION_HOLD_HPP_

#include <cmath>
#include <cstddef>
#include <vector>

namespace kortex_driver
{
/// Keeps a joint command from before a stop from being sent to the arm after it.
/**
 * While no joint commands are sent (the arm is in fault, low-level servoing is not active, no
 * joint controller is running, the hardware was just activated), a controller may still hold a
 * target from before, or a trajectory from before may still be running. The driver calls hold()
 * in every such cycle, with where the arm is and what the command is. The first select() after
 * that decides once. The command is followed as if nothing had happened only when it stood
 * still all that time and is within TOLERANCE of the arm on every joint: a controller at rest
 * and an arm that nobody moved. Otherwise select() returns the arm's own position from then on,
 * whatever the command does, until release() is called: the driver calls it when a joint
 * controller is started, because that is the one event that tells it the command is new.
 *
 * A command that changed while nothing was sent belongs to a trajectory from before. It is not
 * followed, however near the arm it is when commands could go out again.
 *
 * One lost answer of the arm is the other case, with its own door: holdAfterLostAnswer(). The
 * trajectory is the one that was running a few cycles ago, so its command has moved, and it is
 * followed again when it is still within TOLERANCE of the arm.
 */
class PositionHold
{
public:
  // [rad] far above the noise of a joint position, small enough to be sent as a single step
  static constexpr double TOLERANCE = 0.01;

  void hold(const std::vector<double> & arm_positions, const std::vector<double> & commands)
  {
    held_positions_ = arm_positions;
    if (state_ == State::HOLDING)
    {
      // decided already: only release() lets go
      return;
    }
    // a controller at rest writes the same numbers every cycle, so no slack is needed
    command_changed_ =
      state_ == State::WATCHING && (command_changed_ || commands != watched_commands_);
    watched_commands_ = commands;
    state_ = State::WATCHING;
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
    if (state_ == State::WATCHING)
    {
      const bool stood_still = !command_changed_ && commands == watched_commands_;
      state_ = stood_still && isAtHeldPositions(commands) ? State::FOLLOWING : State::HOLDING;
    }
    else if (state_ == State::LOOKING)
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

  // FOLLOWING: the command goes out. WATCHING: nothing is sent, the command is watched.
  // LOOKING: an answer was lost, the next command is looked at once. HOLDING: the arm's
  // position goes out until release()
  enum class State { FOLLOWING, WATCHING, LOOKING, HOLDING };

  State state_ = State::FOLLOWING;
  bool command_changed_ = false;
  std::vector<double> watched_commands_;
  std::vector<double> held_positions_;
};

}  // namespace kortex_driver

#endif  // KORTEX_DRIVER__POSITION_HOLD_HPP_
