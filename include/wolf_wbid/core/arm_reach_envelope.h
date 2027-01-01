/* SPDX-License-Identifier: MIT */
#pragma once

#include <wolf_wbid/core/urdf_visual.h>

#include <algorithm>
#include <cmath>

namespace wolf_wbid {

struct ArmReachEnvelope {
  Eigen::Vector3d center;
  double radius;

  bool contains(const Eigen::Vector3d& position) const {
    // Allow numerical rounding at full extension.
    return (position - center).stableNorm() <= radius + 1e-9;
  }
};

// Bound the tool origin by the sum of the downstream link offsets and
// prismatic excursions, measured from the first moving joint's URDF origin.
// This is an outer bound. Interior points still need joint-limit, collision
// and path checks.
inline std::optional<ArmReachEnvelope> armReachEnvelope(
    const urdf::ModelInterface& model, const std::string& base, const std::string& tool) {
  auto link = model.getLink(tool);
  Eigen::Affine3d pivot = Eigen::Affine3d::Identity();
  double accumulated_length = 0.0;
  double radius = 0.0;
  bool found_pivot = false;

  while (link && link->name != base) {
    const auto& joint = link->parent_joint;
    if (!joint) return std::nullopt;

    const Eigen::Affine3d parent_to_joint = urdfPose(joint->parent_to_joint_origin_transform);
    double excursion = 0.0;
    switch (joint->type) {
      case urdf::Joint::PRISMATIC:
        if (!joint->limits || !std::isfinite(joint->limits->lower) || !std::isfinite(joint->limits->upper))
          return std::nullopt;
        excursion = std::max(std::abs(joint->limits->lower), std::abs(joint->limits->upper));
        [[fallthrough]];
      case urdf::Joint::CONTINUOUS:
      case urdf::Joint::REVOLUTE:
        pivot = parent_to_joint;
        radius = accumulated_length + excursion;
        found_pivot = true;
        break;
      case urdf::Joint::FIXED:
        pivot = parent_to_joint * pivot;
        break;
      default:
        return std::nullopt;
    }
    accumulated_length += parent_to_joint.translation().norm() + excursion;
    link = model.getLink(joint->parent_link_name);
  }

  if (!link || !found_pivot || !pivot.translation().allFinite() ||
      !std::isfinite(radius) || radius <= 0.0) return std::nullopt;
  return ArmReachEnvelope{pivot.translation(), radius};
}

// A tool origin inside the base collision box is infeasible independently
// of the IK solution. Other links and the swept path need separate checks.
inline bool insideBaseCollisionBox(const urdf::Link& base, const Eigen::Vector3d& position) {
  for (const auto& collision : base.collision_array) {
    if (!collision || !collision->geometry || collision->geometry->type != urdf::Geometry::BOX) continue;
    const auto& box = static_cast<const urdf::Box&>(*collision->geometry);
    const Eigen::Vector3d half_extents = 0.5 * Eigen::Vector3d(box.dim.x, box.dim.y, box.dim.z);
    const Eigen::Vector3d local = urdfPose(collision->origin).inverse() * position;
    if ((local.cwiseAbs().array() <= half_extents.array()).all()) return true;
  }
  return false;
}

}  // namespace wolf_wbid
