/* SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */
#pragma once

#include <Eigen/Geometry>
#include <urdf/model.h>
#include <optional>
#include <string>

namespace wolf_wbid {

struct LocalUrdfVisual {
  urdf::VisualConstSharedPtr visual;
  Eigen::Affine3d pose;
};

inline Eigen::Affine3d urdfPose(const urdf::Pose& pose) {
  Eigen::Affine3d result = Eigen::Affine3d::Identity();
  result.translation() << pose.position.x, pose.position.y, pose.position.z;
  result.linear() = Eigen::Quaterniond(pose.rotation.w, pose.rotation.x,
                                     pose.rotation.y, pose.rotation.z).toRotationMatrix();
  return result;
}

/** Find visual geometry rigidly attached to a link without querying runtime TF.
 *
 * A parent visual is usable only across fixed joints. Crossing a movable joint
 * would require a synchronized robot-state snapshot, so callers use a generic
 * marker instead. The returned pose includes the URDF visual's own origin.
 */
inline std::optional<LocalUrdfVisual> localUrdfVisual(
    const urdf::ModelInterface& model, const std::string& link_name) {
  auto link = model.getLink(link_name);
  Eigen::Affine3d link_to_visual_link = Eigen::Affine3d::Identity();
  while (link && (!link->visual || !link->visual->geometry)) {
    const auto& joint = link->parent_joint;
    if (!joint || joint->type != urdf::Joint::FIXED) return std::nullopt;
    link_to_visual_link = link_to_visual_link * urdfPose(joint->parent_to_joint_origin_transform).inverse();
    link = model.getLink(joint->parent_link_name);
  }
  if (!link) return std::nullopt;
  return LocalUrdfVisual{link->visual, link_to_visual_link * urdfPose(link->visual->origin)};
}

}  // namespace wolf_wbid
