// SPDX-License-Identifier: MIT
#include <wolf_wbid/core/urdf_visual.h>
#include <urdf_parser/urdf_parser.h>
#include <iostream>
#include <stdexcept>

int main() {
  try {
    const auto model = urdf::parseURDF(R"(
      <robot name="visual_geometry">
        <link name="base"><visual><origin xyz="1 2 3" rpy="0 0 1.5707963267948966"/>
          <geometry><box size="1 1 1"/></geometry></visual></link>
        <link name="fixed"/><joint name="fixed_joint" type="fixed">
          <parent link="base"/><child link="fixed"/>
          <origin xyz="0 0.5 0" rpy="0 0 1.5707963267948966"/></joint>
        <link name="foot"/><joint name="foot_joint" type="fixed">
          <parent link="fixed"/><child link="foot"/><origin xyz="0 0 0.25"/></joint>
        <link name="moving"/><joint name="moving_joint" type="continuous">
          <parent link="base"/><child link="moving"/><axis xyz="0 0 1"/></joint>
      </robot>)");
    if (!model) throw std::runtime_error("Failed to parse valid geometry fixture");
    const auto direct = wolf_wbid::localUrdfVisual(*model, "base");
    if (!direct || !direct->pose.translation().isApprox(Eigen::Vector3d(1, 2, 3)))
      throw std::runtime_error("Direct visual origin was lost");
    const auto fixed = wolf_wbid::localUrdfVisual(*model, "foot");
    if (!fixed || !fixed->pose.translation().isApprox(Eigen::Vector3d(1.5, -1, 2.75)) ||
        !fixed->pose.linear().isApprox(Eigen::Matrix3d::Identity()))
      throw std::runtime_error("Fixed-joint visual transform is incorrect");
    if (wolf_wbid::localUrdfVisual(*model, "moving") || wolf_wbid::localUrdfVisual(*model, "missing"))
      throw std::runtime_error("A movable or unknown link borrowed an unrelated visual");
    std::cout << "PASS: local visual origins, fixed-joint composition, movable/missing fallback\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
