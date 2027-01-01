/*
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <Eigen/Geometry>
#include <urdf/model.h>
#include <string>
#include <vector>

namespace wolf_wbid {

// Conservative mesh enclosures on the same URDF tree as inverse dynamics.
class ArmSelfCollision {
public:
  ArmSelfCollision(const urdf::ModelInterface& urdf, const std::string& base_link,
                   const std::vector<std::string>& dof_names,
                   const std::vector<unsigned int>& arm_indices);

  bool clearsStep(const Eigen::Ref<const Eigen::VectorXd>& positions,
                  const Eigen::Ref<const Eigen::VectorXd>& velocities,
                  const Eigen::Ref<const Eigen::VectorXd>& accelerations, double period);

private:
  struct Link {
    Eigen::Isometry3d origin;
    Eigen::Vector3d axis;
    int parent;
    int joint_index;
    int rigid_group;
    bool arm;
  };

  struct Box {
    Eigen::Isometry3d placement;
    Eigen::Vector3d half_extent;
    std::size_t link;
  };

  struct Pair {
    std::size_t first;
    std::size_t second;
    Eigen::VectorXd travel_radius;
  };

  std::vector<Link> links_;
  std::vector<Box> boxes_;
  std::vector<Pair> pairs_;
  std::vector<Eigen::Isometry3d> link_poses_;
  std::vector<Eigen::Isometry3d> box_poses_;
  Eigen::VectorXd angular_travel_;
};

}  // namespace wolf_wbid
