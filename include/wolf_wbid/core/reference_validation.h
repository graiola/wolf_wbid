/* SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */
#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <string>

namespace wolf_wbid {

inline bool validCartesianReference(const Eigen::Vector3d& position,
                                    const Eigen::Quaterniond& orientation,
                                    const Eigen::Matrix<double, 6, 1>& twist) {
  const double squared_norm = orientation.squaredNorm();
  return position.allFinite() && orientation.coeffs().allFinite() && twist.allFinite() &&
         std::isfinite(squared_norm) && squared_norm > 1e-12;
}

// Compare command stamps against the controller's clock, including simulation time.
inline bool validArmReferenceStamp(std::int64_t stamp, std::int64_t now,
                                  std::int64_t max_age, std::int64_t future_slack = 0) {
  return stamp > 0 && now > 0 && max_age > 0 && future_slack >= 0 &&
         (stamp <= now ? now - stamp <= max_age : stamp - now <= future_slack);
}

inline bool validPointForceReference(const Eigen::Vector3d& force,
                                     const Eigen::Vector3d& torque,
                                     const std::string& frame) {
  return force.allFinite() && torque.allFinite() && (frame.empty() || frame == "world");
}

}  // namespace wolf_wbid
