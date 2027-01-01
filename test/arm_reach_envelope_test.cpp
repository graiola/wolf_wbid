/* SPDX-License-Identifier: MIT */
#include <wolf_wbid/core/arm_reach_envelope.h>

#include <cmath>
#include <stdexcept>

int main() {
  urdf::Model model;
  if (!model.initString(R"(
<robot name="arm_reach_fixture">
  <link name="base">
    <collision>
      <origin xyz="0.35 0 0.1" rpy="0 0 1.5707963267948966"/>
      <geometry><box size="0.4 0.1 0.1"/></geometry>
    </collision>
  </link>
  <link name="mount"/><link name="shoulder"/>
  <link name="slider"/><link name="tool"/>
  <joint name="mount_joint" type="fixed">
    <parent link="base"/><child link="mount"/>
    <origin xyz="0.35 0.02 0.1" rpy="0 0 1.5707963267948966"/>
  </joint>
  <joint name="shoulder_joint" type="continuous">
    <parent link="mount"/><child link="shoulder"/>
    <origin xyz="0.05 0 0"/><axis xyz="0 0 1"/>
  </joint>
  <joint name="extension_joint" type="prismatic">
    <parent link="shoulder"/><child link="slider"/>
    <origin xyz="0.25 0 0"/><axis xyz="1 0 0"/>
    <limit lower="-0.05" upper="0.1" effort="10" velocity="1"/>
  </joint>
  <joint name="tool_joint" type="fixed">
    <parent link="slider"/><child link="tool"/><origin xyz="0.11 0 0"/>
  </joint>
</robot>)"))
    throw std::runtime_error("Cannot parse the arm reach fixture");

  const auto reach = wolf_wbid::armReachEnvelope(model, "base", "tool");
  const Eigen::Vector3d shoulder(0.35, 0.07, 0.1);
  if (!reach || !reach->center.isApprox(shoulder, 1e-12) ||
      std::abs(reach->radius - 0.46) > 1e-12)
    throw std::runtime_error("Reach must include fixed tool offsets and prismatic travel");

  if (!reach->contains(shoulder + Eigen::Vector3d(0, 0.46, 0)) ||
      reach->contains(shoulder + Eigen::Vector3d(0, 0.47, 0)) ||
      wolf_wbid::armReachEnvelope(model, "absent", "tool"))
    throw std::runtime_error("Reach rejected a full extension or allowed an impossible target");

  const auto base = model.getLink("base");
  const Eigen::Vector3d inside(0.35, 0.15, 0.1);
  const Eigen::Vector3d outside(0.50, 0.0, 0.1);
  if (!reach->contains(inside) || !wolf_wbid::insideBaseCollisionBox(*base, inside) ||
      wolf_wbid::insideBaseCollisionBox(*base, outside))
    throw std::runtime_error("The base box guard must respect its rotated collision frame");
}
