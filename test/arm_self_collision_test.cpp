/*
 * SPDX-License-Identifier: MIT
 */
#include "arm_self_collision.h"

#include <cmath>
#include <stdexcept>

namespace {

void require(bool condition, const char* message)
{
  if (!condition) throw std::runtime_error(message);
}

void checkSpotKinova(const char* path)
{
  urdf::Model robot;
  require(robot.initFile(path), "Could not load the expanded Spot+Kinova model");
  std::vector<std::string> coordinates;
  for (const std::string limb : {"lf", "rf", "lh", "rh"}) {
    for (const std::string joint : {"haa", "hfe", "kfe"}) {
      coordinates.push_back(limb + "_" + joint + "_joint");
    }
  }
  for (int index = 1; index <= 4; ++index) coordinates.push_back("kinova_joint_" + std::to_string(index));
  wolf_wbid::ArmSelfCollision guard(robot, "base_link", coordinates, {12, 13, 14, 15});
  Eigen::VectorXd configuration(16);
  configuration << 0.2, 0.7, -1.35, -0.2, 0.7, -1.35, 0.2, 0.7, -1.35, -0.2, 0.7, -1.35,
                   0.0, 3.4, 5.0, 3.14;
  const auto stationary = Eigen::VectorXd::Zero(configuration.size()).eval();
  require(guard.clearsStep(configuration, stationary, stationary, 0.001), "Spot+Kinova home rejected");
  configuration(13) = 1.0;  // Matches the full-mesh folded collision fixture.
  require(!guard.clearsStep(configuration, stationary, stationary, 0.001), "Folded Spot+Kinova was accepted");
}

}  // namespace

int main(int argc, char** argv)
{
  if (argc == 2) checkSpotKinova(argv[1]);
  urdf::Model robot;
  const char* description = R"(
<robot name="collision_guard">
  <link name="base">
    <collision><origin xyz="1 0 0"/><geometry><box size="0.2 0.2 0.2"/></geometry></collision>
  </link>
  <link name="mount"/>
  <joint name="bracket" type="fixed"><parent link="base"/><child link="mount"/></joint>
  <link name="arm">
    <collision><origin xyz="1 0 0"/><geometry><box size="0.2 0.2 0.2"/></geometry></collision>
  </link>
  <joint name="arm_yaw" type="continuous">
    <parent link="mount"/><child link="arm"/><axis xyz="0 0 1"/>
  </joint>
</robot>)";
  require(robot.initString(description), "Could not load arm collision fixture");
  wolf_wbid::ArmSelfCollision guard(robot, "base", {"arm_yaw"}, {0});
  Eigen::VectorXd position(1), speed(1), acceleration(1);
  position << std::acos(-1.0) / 2.0;
  speed.setZero();
  acceleration.setZero();
  require(guard.clearsStep(position, speed, acceleration, 0.01), "Clear arm pose was rejected");
  speed << -150;
  require(!guard.clearsStep(position, speed, acceleration, 0.01), "Unsafe swept speed was accepted");
  speed.setZero();
  acceleration << -30000;
  require(!guard.clearsStep(position, speed, acceleration, 0.01), "Unsafe swept acceleration was accepted");
  position.setZero();
  acceleration.setZero();
  require(!guard.clearsStep(position, speed, acceleration, 0.01), "Intersecting arm pose was accepted");
}
