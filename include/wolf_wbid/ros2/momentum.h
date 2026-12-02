/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */

#ifndef TASK_ROS2_WRAPPERS_MOMENTUM_H
#define TASK_ROS2_WRAPPERS_MOMENTUM_H

// ROS
#include <wolf_msgs/msg/cartesian_task.hpp>

// WoLF
#include <wolf_wbid/ros2/handler.h>

namespace wolf_wbid {

class QuadrupedRobot;
class IDVariables;

// AngularMomentum
class AngularMomentumImpl : public AngularMomentum, public TaskRosHandler<wolf_msgs::msg::CartesianTask>
{

public:

  typedef std::shared_ptr<AngularMomentumImpl> Ptr;

  AngularMomentumImpl(const std::string& robot_name,
                      const std::string& task_id,
                      QuadrupedRobot& robot,
                      const IDVariables& vars,
                      const double& period = 0.001);

  ~AngularMomentumImpl() override { stopSpinner(); }

  virtual void registerReconfigurableVariables() override;

  void activateRuntimeInterfaces() override { TaskRosHandler<wolf_msgs::msg::CartesianTask>::startSpinner(); }

  virtual void loadParams() override;

  virtual void updateCost(const Eigen::VectorXd& x) override;

  virtual void publish();

  virtual bool reset() override;

protected:
  void applyExternalKnobs() override;
  void applyExternalReference() override;

private:
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

};

} // namespace

#endif // TASK_ROS2_WRAPPERS_MOMENTUM_H
