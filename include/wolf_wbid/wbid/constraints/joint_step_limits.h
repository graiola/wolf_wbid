/*
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <algorithm>
#include <cmath>

namespace wolf_wbid {

struct JointStepLimits {
  double position_min;
  double position_max;
  double velocity_max;

  bool valid() const {
    // Infinite endpoints represent an unbounded continuous joint.
    return position_min < position_max && std::isfinite(velocity_max) && velocity_max > 0.0;
  }

  bool accelerationBounds(double position, double velocity, double period,
                          double& lower, double& upper) const {
    if (!std::isfinite(position) || !std::isfinite(velocity) ||
        !std::isfinite(period) || period <= 0.0)
      return false;

    // Project the URDF bounds through the constant-acceleration discrete step.
    const double position_step = 0.5 * period * period;
    const double free_position = position + period * velocity;
    lower = std::max((-velocity_max - velocity) / period,
                     (position_min - free_position) / position_step);
    upper = std::min((velocity_max - velocity) / period,
                     (position_max - free_position) / position_step);
    return std::isfinite(lower) && std::isfinite(upper) && lower <= upper;
  }
};

}  // namespace wolf_wbid
