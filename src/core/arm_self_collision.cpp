/*
 * SPDX-License-Identifier: MIT
 */
#include "arm_self_collision.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <assimp/Importer.hpp>
#include <assimp/config.h>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <algorithm>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <unordered_set>

namespace wolf_wbid {
namespace {

Eigen::Isometry3d pose(const urdf::Pose& origin)
{
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() = Eigen::Quaterniond(
      origin.rotation.w, origin.rotation.x, origin.rotation.y, origin.rotation.z).toRotationMatrix();
  transform.translation() << origin.position.x, origin.position.y, origin.position.z;
  return transform;
}

std::string assetPath(const std::string& uri)
{
  constexpr std::string_view package_prefix = "package://";
  constexpr std::string_view file_prefix = "file://";
  if (uri.compare(0, package_prefix.size(), package_prefix) == 0) {
    const auto slash = uri.find('/', package_prefix.size());
    if (slash != std::string::npos) {
      return ament_index_cpp::get_package_share_directory(
          uri.substr(package_prefix.size(), slash - package_prefix.size())) + uri.substr(slash);
    }
  } else if (uri.compare(0, file_prefix.size(), file_prefix) == 0) {
    return uri.substr(file_prefix.size());
  } else if (!uri.empty() && uri.front() == '/') {
    return uri;
  }
  throw std::invalid_argument("Unsupported URDF collision asset URI: " + uri);
}

Eigen::AlignedBox3d bounds(const urdf::Geometry& geometry)
{
  Eigen::Vector3d half_extent;
  switch (geometry.type) {
  case urdf::Geometry::BOX: {
    const auto& box = static_cast<const urdf::Box&>(geometry);
    half_extent = 0.5 * Eigen::Vector3d(box.dim.x, box.dim.y, box.dim.z);
    break;
  }
  case urdf::Geometry::SPHERE:
    half_extent.setConstant(static_cast<const urdf::Sphere&>(geometry).radius);
    break;
  case urdf::Geometry::CYLINDER: {
    const auto& cylinder = static_cast<const urdf::Cylinder&>(geometry);
    half_extent << cylinder.radius, cylinder.radius, 0.5 * cylinder.length;
    break;
  }
  case urdf::Geometry::MESH: {
    const auto& mesh = static_cast<const urdf::Mesh&>(geometry);
    const Eigen::Vector3d scale(mesh.scale.x, mesh.scale.y, mesh.scale.z);
    Assimp::Importer importer;
    // URDF supplies the frame of the authored mesh coordinates.
    importer.SetPropertyBool(AI_CONFIG_IMPORT_COLLADA_IGNORE_UP_DIRECTION, true);
    const auto path = assetPath(mesh.filename);
    const auto* scene = importer.ReadFile(path, aiProcess_PreTransformVertices);
    if (!scene || !scene->HasMeshes()) {
      throw std::invalid_argument("Unable to load URDF collision mesh: " + mesh.filename);
    }
    Eigen::AlignedBox3d extent;
    extent.setEmpty();
    for (unsigned int part = 0; part < scene->mNumMeshes; ++part) {
      const auto* mesh_part = scene->mMeshes[part];
      for (unsigned int vertex = 0; vertex < mesh_part->mNumVertices; ++vertex) {
        const auto& point = mesh_part->mVertices[vertex];
        extent.extend(Eigen::Vector3d(point.x, point.y, point.z).cwiseProduct(scale));
      }
    }
    return extent;
  }
  default:
    throw std::invalid_argument("Unsupported URDF collision geometry");
  }
  return {-half_extent, half_extent};
}

bool separated(const Eigen::Isometry3d& a, const Eigen::Vector3d& a_extent,
               const Eigen::Isometry3d& b, const Eigen::Vector3d& b_extent, double margin)
{
  const auto delta = b.translation() - a.translation();
  const auto on_axis = [&](const Eigen::Vector3d& axis) {
    const double gap = std::abs(axis.dot(delta)) -
        (a.linear().transpose() * axis).cwiseAbs().dot(a_extent) -
        (b.linear().transpose() * axis).cwiseAbs().dot(b_extent);
    return gap > margin * axis.norm();
  };
  for (int i = 0; i < 3; ++i) {
    if (on_axis(a.linear().col(i)) || on_axis(b.linear().col(i))) return true;
  }
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      const Eigen::Vector3d axis = a.linear().col(i).cross(b.linear().col(j));
      if (axis.squaredNorm() > 1e-12 && on_axis(axis)) return true;
    }
  }
  return false;
}

}  // namespace

ArmSelfCollision::ArmSelfCollision(const urdf::ModelInterface& urdf, const std::string& base_link,
                                   const std::vector<std::string>& dof_names,
                                   const std::vector<unsigned int>& arm_indices)
{
  std::unordered_set<std::string> arm_links;
  for (const auto index : arm_indices) {
    const auto joint = urdf.getJoint(dof_names.at(index));
    if (!joint) throw std::invalid_argument("A collision guard arm joint is absent from the URDF");
    arm_links.insert(joint->child_link_name);
    if (joint->parent_link_name != base_link) arm_links.insert(joint->parent_link_name);
  }

  const auto base = urdf.getLink(base_link);
  if (!base) throw std::invalid_argument("Collision guard base link is absent from the URDF");
  const auto append_link = [&](const auto& append, const urdf::LinkConstSharedPtr& source, int parent) -> void {
    const int index = static_cast<int>(links_.size());
    Link link{Eigen::Isometry3d::Identity(), Eigen::Vector3d::UnitX(), parent, -1, index,
              arm_links.count(source->name) != 0};
    if (parent >= 0) {
      const auto& joint = *source->parent_joint;
      link.origin = pose(joint.parent_to_joint_origin_transform);
      link.arm = link.arm || links_[parent].arm;
      if (joint.type == urdf::Joint::FIXED) {
        link.rigid_group = links_[parent].rigid_group;
      } else {
        const auto dof = std::find(dof_names.begin(), dof_names.end(), joint.name);
        if (dof == dof_names.end() || joint.mimic ||
            (joint.type != urdf::Joint::REVOLUTE && joint.type != urdf::Joint::CONTINUOUS)) {
          throw std::invalid_argument("Unsupported collision guard joint: " + joint.name);
        }
        link.joint_index = static_cast<int>(dof - dof_names.begin());
        link.axis = Eigen::Vector3d(joint.axis.x, joint.axis.y, joint.axis.z);
        if (!link.axis.allFinite() || link.axis.norm() < 1e-12) {
          throw std::invalid_argument("Invalid collision guard joint axis: " + joint.name);
        }
        link.axis.normalize();
      }
    }
    links_.push_back(link);
    for (const auto& collision : source->collision_array) {
      const auto extent = bounds(*collision->geometry);
      if (extent.isEmpty() || !extent.min().allFinite() || !extent.max().allFinite()) {
        throw std::invalid_argument("Invalid collision bounds for " + source->name);
      }
      auto placement = pose(collision->origin);
      placement.translation() += placement.linear() * extent.center();
      boxes_.push_back({placement, 0.5 * extent.sizes(), static_cast<std::size_t>(index)});
    }
    for (const auto& child : source->child_links) append(append, child, index);
  };
  append_link(append_link, base, -1);

  std::vector<Eigen::VectorXd> radii;
  for (const auto& box : boxes_) {
    Eigen::VectorXd reach = Eigen::VectorXd::Zero(dof_names.size());
    double radius = box.placement.translation().norm() + box.half_extent.norm();
    for (int index = static_cast<int>(box.link); index >= 0; index = links_[index].parent) {
      const auto& link = links_[index];
      if (link.joint_index >= 0) reach(link.joint_index) = radius;
      radius += link.origin.translation().norm();
    }
    radii.push_back(std::move(reach));
  }

  for (std::size_t first = 0; first < boxes_.size(); ++first) {
    for (std::size_t second = first + 1; second < boxes_.size(); ++second) {
      const auto a = static_cast<int>(boxes_[first].link);
      const auto b = static_cast<int>(boxes_[second].link);
      const auto& link_a = links_[a];
      const auto& link_b = links_[b];
      if ((!link_a.arm && !link_b.arm) || link_a.rigid_group == link_b.rigid_group ||
          link_a.parent == b || link_b.parent == a) continue;
      const auto& radius_a = radii[first];
      const auto& radius_b = radii[second];
      // Common revolute ancestors only apply a rigid motion to the pair.
      auto coefficients = ((radius_a.array() > 0) && (radius_b.array() > 0))
                              .select(0.0, radius_a + radius_b).eval();
      pairs_.push_back({first, second, std::move(coefficients)});
    }
  }
  if (pairs_.empty()) throw std::invalid_argument("No arm self-collision pairs in the URDF");
  link_poses_.resize(links_.size());
  box_poses_.resize(boxes_.size());
  angular_travel_.resize(dof_names.size());
}

bool ArmSelfCollision::clearsStep(const Eigen::Ref<const Eigen::VectorXd>& positions,
                                 const Eigen::Ref<const Eigen::VectorXd>& velocities,
                                 const Eigen::Ref<const Eigen::VectorXd>& accelerations, double period)
{
  if (positions.size() != angular_travel_.size() || positions.size() != velocities.size() ||
      positions.size() != accelerations.size() || !std::isfinite(period) || period <= 0 ||
      !positions.allFinite() || !velocities.allFinite() || !accelerations.allFinite()) return false;
  angular_travel_ = period * velocities.cwiseAbs() + (0.5 * period * period) * accelerations.cwiseAbs();
  for (std::size_t index = 0; index < links_.size(); ++index) {
    const auto& link = links_[index];
    auto& transform = link_poses_[index];
    transform = link.origin;
    if (link.joint_index >= 0) transform.rotate(Eigen::AngleAxisd(positions(link.joint_index), link.axis));
    if (link.parent >= 0) transform = link_poses_[link.parent] * transform;
  }
  for (std::size_t index = 0; index < boxes_.size(); ++index) {
    const auto& box = boxes_[index];
    box_poses_[index] = link_poses_[box.link] * box.placement;
  }
  constexpr double clearance = 0.002;
  for (const auto& pair : pairs_) {
    const double margin = clearance + pair.travel_radius.dot(angular_travel_);
    if (!separated(box_poses_[pair.first], boxes_[pair.first].half_extent,
                   box_poses_[pair.second], boxes_[pair.second].half_extent, margin)) return false;
  }
  return true;
}

}  // namespace wolf_wbid
