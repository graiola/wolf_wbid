/**
 * @file cartesian.cpp
 * @author Gennaro Raiola
 * @date 24 April, 2023
 * @brief This file contains the cartesian task wrapper for ROS2
 */

// WoLF
#include <wolf_wbid/ros2/cartesian.h>
#include <wolf_wbid/core/reference_validation.h>
#include <wolf_wbid/core/urdf_visual.h>
#include <wolf_wbid/core/quadruped_robot.h>
#include <wolf_wbid/wbid/id_variables.h>
#include <wolf_controller_utils/converters.h>
#include <wolf_controller_utils/ros2_param_getter.h>

#include <cmath>
#include <limits>
#include <stdexcept>

using namespace wolf_controller_utils;
using namespace wolf_wbid;

namespace {
constexpr std::int64_t kArmReferenceMaxAgeNs = 250'000'000;
}

CartesianImpl::CartesianImpl(const std::string& robot_name,
                     const std::string& task_id,
                     QuadrupedRobot& robot,
                     const std::string& distal_link,
                     const std::string& base_link,
                     const IDVariables& vars,
                     const double& period,
                     const bool& use_mesh,
                     const std::atomic<std::int64_t>* arm_reference_time)
  :Cartesian(robot_name,
             task_id,
             robot,
             distal_link,
             base_link,
             vars,
             period,
             use_mesh)
  ,TaskRosHandler<wolf_msgs::msg::CartesianTask>(task_id,robot_name,period)
  ,is_continuous_(true)
  ,arm_reference_time_(arm_reference_time)
  ,arm_base_frame_(base_link)
  ,marker_name_("marker/"+task_id)
  ,interactive_marker_server_(marker_name_,task_nh_)
  ,use_mesh_(use_mesh)
{
  // Get the URDF
  urdf_ = robot.getUrdf();
  if (arm_reference_time_) {
    arm_reach_envelope_ = armReachEnvelope(urdf_, base_link, distal_link);
    if (!arm_reach_envelope_) {
      throw std::invalid_argument("Cannot determine arm reach from " + base_link + " to " + distal_link);
    }
  }

  // Get the urdf links (used for the base frame selection)
  urdf_.getLinks(links_);

  // Initialize buffers
  tmp_affine3d_.setIdentity();
  tmp_vector6d_.setZero();
  reference_buffer_.initRT(CartesianReference{tmp_affine3d_, tmp_vector6d_, getBaseLink()});

  // Arm motion is commanded through its stamped topic.
  control_type_ = visualization_msgs::msg::InteractiveMarkerControl::MOVE_ROTATE_3D;
  if (!arm_reference_time_) {
    makeMarker(getDistalLink(), getBaseLink(), static_cast<unsigned int>(control_type_), true);
    makeMenu();
    interactive_marker_server_.applyChanges();
  }

  // Setup the interpolator
  trj_ = std::make_shared<CartesianTrajectory>(this);

  // Create the waypoints publisher
  waypoints_pub_ = task_nh_->create_publisher<geometry_msgs::msg::PoseArray>(task_id + "/wp", 1);

  // Create the reference subscriber
  reference_sub_ = task_nh_->create_subscription<wolf_msgs::msg::Cartesian>(
      "reference/" + task_id, 1, std::bind(&CartesianImpl::referenceCallback, this, std::placeholders::_1));
}

void CartesianImpl::registerReconfigurableVariables()
{
  const Eigen::Matrix6d Kp = getKp();
  const Eigen::Matrix6d Kd = getKd();

  const auto declare_or_get = [this](const std::string& name, double default_value) {
    if(!task_nh_->has_parameter(name))
      task_nh_->declare_parameter<double>(name, default_value);
    double value = default_value;
    task_nh_->get_parameter(name, value);
    return value;
  };

  TaskWrapperInterface::setLambda1(declare_or_get("set_lambda_1", getLambda()));
  TaskWrapperInterface::setLambda2(declare_or_get("set_lambda_2", getLambda2()));
  TaskWrapperInterface::setWeightDiag(declare_or_get("set_weight_diag", getWeight()(0,0)));

  TaskWrapperInterface::setKpX(declare_or_get("kp_x", Kp(0,0)));
  TaskWrapperInterface::setKpY(declare_or_get("kp_y", Kp(1,1)));
  TaskWrapperInterface::setKpZ(declare_or_get("kp_z", Kp(2,2)));
  TaskWrapperInterface::setKpRoll(declare_or_get("kp_roll", Kp(3,3)));
  TaskWrapperInterface::setKpPitch(declare_or_get("kp_pitch", Kp(4,4)));
  TaskWrapperInterface::setKpYaw(declare_or_get("kp_yaw", Kp(5,5)));

  TaskWrapperInterface::setKdX(declare_or_get("kd_x", Kd(0,0)));
  TaskWrapperInterface::setKdY(declare_or_get("kd_y", Kd(1,1)));
  TaskWrapperInterface::setKdZ(declare_or_get("kd_z", Kd(2,2)));
  TaskWrapperInterface::setKdRoll(declare_or_get("kd_roll", Kd(3,3)));
  TaskWrapperInterface::setKdPitch(declare_or_get("kd_pitch", Kd(4,4)));
  TaskWrapperInterface::setKdYaw(declare_or_get("kd_yaw", Kd(5,5)));

  param_cb_handle_ = task_nh_->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter>& params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        result.reason = "ok";

        auto reject = [&](const std::string& reason) {
          result.successful = false;
          result.reason = reason;
        };

        for(const auto& param : params)
        {
          if(param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE)
            continue;

          const std::string& name = param.get_name();
          const double value = param.as_double();
          if(!std::isfinite(value) || value < 0.0)
          {
            reject("Task parameters must be finite and >= 0");
            break;
          }

          if(name == "set_lambda_1") TaskWrapperInterface::setLambda1(value);
          else if(name == "set_lambda_2") TaskWrapperInterface::setLambda2(value);
          else if(name == "set_weight_diag") TaskWrapperInterface::setWeightDiag(value);
          else if(name == "kp_x") TaskWrapperInterface::setKpX(value);
          else if(name == "kp_y") TaskWrapperInterface::setKpY(value);
          else if(name == "kp_z") TaskWrapperInterface::setKpZ(value);
          else if(name == "kp_roll") TaskWrapperInterface::setKpRoll(value);
          else if(name == "kp_pitch") TaskWrapperInterface::setKpPitch(value);
          else if(name == "kp_yaw") TaskWrapperInterface::setKpYaw(value);
          else if(name == "kd_x") TaskWrapperInterface::setKdX(value);
          else if(name == "kd_y") TaskWrapperInterface::setKdY(value);
          else if(name == "kd_z") TaskWrapperInterface::setKdZ(value);
          else if(name == "kd_roll") TaskWrapperInterface::setKdRoll(value);
          else if(name == "kd_pitch") TaskWrapperInterface::setKdPitch(value);
          else if(name == "kd_yaw") TaskWrapperInterface::setKdYaw(value);
        }
        return result;
      });
}

void CartesianImpl::loadParams()
{
  double lambda1 = getLambda();
  double lambda2 = getLambda2();
  double weight  = getWeight()(0, 0);

  const auto get_task_param = [this](const std::string& key, double default_value) {
    return wolf_controller_utils::get_double_parameter_from_remote_controller_node(
        robot_name_, "gains." + task_name_ + "." + key, default_value);
  };

  lambda1 = get_task_param("lambda1", lambda1);
  lambda2 = get_task_param("lambda2", lambda2);
  weight  = get_task_param("weight",  weight);

  if(!std::isfinite(lambda1) || lambda1 < 0.0) lambda1 = getLambda();
  if(!std::isfinite(lambda2) || lambda2 < 0.0) lambda2 = getLambda2();
  if(!std::isfinite(weight)  || weight  < 0.0) weight  = getWeight()(0,0);

  buffer_lambda1_ = lambda1;
  buffer_lambda2_ = lambda2;
  buffer_weight_diag_ = weight;

  setLambda(lambda1, lambda2);
  Eigen::Matrix6d W = Eigen::Matrix6d::Identity();
  W.diagonal().setConstant(weight);
  setWeight(Eigen::MatrixXd(W));

  Eigen::Matrix6d Kp = Eigen::Matrix6d::Zero();
  Eigen::Matrix6d Kd = Eigen::Matrix6d::Zero();

  bool use_identity = false;
  for (unsigned int i = 0; i < wolf_controller_utils::_cartesian_names.size(); i++)
  {
    Kp(i, i) = get_task_param("Kp." + wolf_controller_utils::_cartesian_names[i], std::numeric_limits<double>::quiet_NaN());
    Kd(i, i) = get_task_param("Kd." + wolf_controller_utils::_cartesian_names[i], std::numeric_limits<double>::quiet_NaN());

    if (!std::isfinite(Kp(i, i)) || !std::isfinite(Kd(i, i)) || Kp(i, i) < 0.0 || Kd(i, i) < 0.0)
      use_identity = true;
  }

  if(use_identity)
  {
    Kp = Eigen::Matrix6d::Identity();
    Kd = Eigen::Matrix6d::Identity();
  }

  buffer_kp_x_ = Kp(0,0);
  buffer_kp_y_ = Kp(1,1);
  buffer_kp_z_ = Kp(2,2);
  buffer_kp_roll_ = Kp(3,3);
  buffer_kp_pitch_ = Kp(4,4);
  buffer_kp_yaw_ = Kp(5,5);

  buffer_kd_x_ = Kd(0,0);
  buffer_kd_y_ = Kd(1,1);
  buffer_kd_z_ = Kd(2,2);
  buffer_kd_roll_ = Kd(3,3);
  buffer_kd_pitch_ = Kd(4,4);
  buffer_kd_yaw_ = Kd(5,5);

  setKp(Kp);
  setKd(Kd);

  const std::string type = wolf_controller_utils::get_string_parameter_from_remote_controller_node(
      robot_name_, "gains." + task_name_ + ".type", "");
  if(!type.empty())
  {
    if(type == "acceleration")
      setGainType(CartesianTask::GainType::Acceleration);
    else if(type == "force")
      setGainType(CartesianTask::GainType::Force);
    else
      throw std::runtime_error("Wrong gain type, possible values are 'acceleration' or 'force'");
  }
}

void CartesianImpl::applyExternalKnobs()
{
  if(OPTIONS.set_ext_lambda)
    setLambda(buffer_lambda1_.load(), buffer_lambda2_.load());
  if(OPTIONS.set_ext_weight)
  {
    Eigen::Matrix6d W = Eigen::Matrix6d::Identity();
    W.diagonal().setConstant(buffer_weight_diag_.load());
    setWeight(Eigen::MatrixXd(W));
  }
  if(OPTIONS.set_ext_gains)
  {
    tmp_matrix6d_.setZero();
    tmp_matrix6d_(0,0) = buffer_kp_x_.load();
    tmp_matrix6d_(1,1) = buffer_kp_y_.load();
    tmp_matrix6d_(2,2) = buffer_kp_z_.load();
    tmp_matrix6d_(3,3) = buffer_kp_roll_.load();
    tmp_matrix6d_(4,4) = buffer_kp_pitch_.load();
    tmp_matrix6d_(5,5) = buffer_kp_yaw_.load();
    setKp(tmp_matrix6d_);
    tmp_matrix6d_.setZero();
    tmp_matrix6d_(0,0) = buffer_kd_x_.load();
    tmp_matrix6d_(1,1) = buffer_kd_y_.load();
    tmp_matrix6d_(2,2) = buffer_kd_z_.load();
    tmp_matrix6d_(3,3) = buffer_kd_roll_.load();
    tmp_matrix6d_(4,4) = buffer_kd_pitch_.load();
    tmp_matrix6d_(5,5) = buffer_kd_yaw_.load();
    setKd(tmp_matrix6d_);
  }
}

void CartesianImpl::latchArmHold()
{
  CartesianTask::reset();
  OPTIONS.set_ext_reference.store(false, std::memory_order_release);
  invalidateExternalReference();
  arm_tracking_ = false;
}

void CartesianImpl::applyArmReference()
{
  const auto* reference = reference_buffer_.readFromRT();
  const auto time = arm_reference_time_->load(std::memory_order_acquire);
  if (OPTIONS.set_ext_reference &&
      reference->generation == externalReferenceGeneration() &&
      validArmReferenceStamp(reference->stamp, time, kArmReferenceMaxAgeNs,
                             static_cast<std::int64_t>(period_ * 1e9)) &&
      hasFreshExternalReference(kArmReferenceMaxAgeNs)) {
    setReference(reference->pose, reference->twist);
    arm_tracking_ = true;
  } else if (arm_tracking_) {
    latchArmHold();
  }
}

void CartesianImpl::applyExternalReference()
{
  if (arm_reference_time_) {
    applyArmReference();
    return;
  }
  if(OPTIONS.set_ext_reference)
  {
    if(OPTIONS.mpc_reference_mode || is_continuous_)
    {
      const auto* reference = reference_buffer_.readFromRT();
      if (reference->generation != externalReferenceGeneration())
        return;
      if (OPTIONS.mpc_reference_mode && reference->frame != WORLD_FRAME_NAME)
        return;
      if (!reference->frame.empty() && reference->frame != getBaseLink() &&
          !setBaseLink(reference->frame))
        return;
      setReference(reference->pose, reference->twist);
    }
    else
    {
      trj_->update(period_);
      trj_->getReference(tmp_affine3d_,&tmp_vector6d_);
      setReference(tmp_affine3d_,tmp_vector6d_);
    }
  }
}

void CartesianImpl::updateCost(const Eigen::VectorXd& x)
{
  const Eigen::VectorXd r = A() * x - b();
  const Eigen::VectorXd wd = wDiag();
  cost_ = 0.5 * (r.array().square() * wd.array()).sum();
}

void CartesianImpl::publish()
{
  if(!pub_) return;

  wolf_msgs::msg::CartesianTask msg;
  msg.header.frame_id = getBaseLink();
  msg.header.stamp = task_nh_->now();

  // ACTUAL VALUES
  getActualPose(tmp_affine3d_);
  getActualTwist(tmp_vector6d_);
  wolf_controller_utils::rotToRpy(tmp_affine3d_.linear(), tmp_vector3d_);
  wolf_controller_utils::affine3dToPose(tmp_affine3d_, msg.pose_actual);
  wolf_controller_utils::vector6dToTwist(tmp_vector6d_, msg.twist_actual);
  wolf_controller_utils::vector3dToVector3(tmp_vector3d_, msg.rpy_actual);

  // REFERENCE VALUES
  getReference(tmp_affine3d_);
  tmp_vector6d_ = getCachedVelocityReference();
  wolf_controller_utils::rotToRpy(tmp_affine3d_.linear(), tmp_vector3d_);
  wolf_controller_utils::affine3dToPose(tmp_affine3d_, msg.pose_reference);
  wolf_controller_utils::vector6dToTwist(tmp_vector6d_, msg.twist_reference);
  wolf_controller_utils::vector3dToVector3(tmp_vector3d_, msg.rpy_reference);

  // COST
  msg.cost = cost_;

  pub_->publish(std::move(msg));
}

bool CartesianImpl::reset()
{
  const bool res = CartesianTask::reset();
  if (arm_reference_time_) {
    invalidateExternalReference();
    arm_tracking_ = false;
    return res;
  }
  makeMarker(getDistalLink(), getBaseLink(), static_cast<unsigned int>(control_type_), true);
  menu_handler_.apply(interactive_marker_server_, interactive_marker_.name);
  interactive_marker_server_.applyChanges();
  waypoints_.clear();
  publishWP(waypoints_);
  trj_->reset();
  getActualPose(tmp_affine3d_);
  tmp_vector6d_.setZero();
  if (!OPTIONS.mpc_reference_mode) {
    invalidateExternalReference();
  }

  // Keep marker aligned with current reference
  getReference(tmp_affine3d_);
  geometry_msgs::msg::Pose pose_msg;
  wolf_controller_utils::affine3dToPose(tmp_affine3d_, pose_msg);
  interactive_marker_server_.setPose(interactive_marker_.name, pose_msg);
  interactive_marker_server_.applyChanges();

  return res;
}

void CartesianImpl::makeMarker(const std::string &distal_link, const std::string &base_link, unsigned int interaction_mode, bool show)
{
  RCLCPP_DEBUG(rclcpp::get_logger("cartesian_impl"), "Creating marker %s -> %s", base_link.c_str(), distal_link.c_str());

  interactive_marker_.header.frame_id = base_link;
  interactive_marker_.scale = 0.5;

  interactive_marker_.name = distal_link;
  interactive_marker_.description = "";

  // Insert STL
  makeSTLControl(interactive_marker_);
  interactive_marker_.controls[0].interaction_mode = interaction_mode;

  if (show)
  {
    createInteractiveMarkerControl(1, 1, 0, 0, interaction_mode);
    createInteractiveMarkerControl(1, 0, 1, 0, interaction_mode);
    createInteractiveMarkerControl(1, 0, 0, 1, interaction_mode);
  }

  Eigen::Affine3d start_pose;
  getActualPose(start_pose);
  affine3dToVisualizationPose(start_pose, interactive_marker_);

  // Use std::bind instead of boost::bind
  interactive_marker_server_.insert(interactive_marker_, std::bind(&CartesianImpl::processFeedback, this, std::placeholders::_1));
}

void CartesianImpl::createInteractiveMarkerControl(const double qw, const double qx, const double qy, const double qz,
                                                   const unsigned int interaction_mode)
{
  visualization_msgs::msg::InteractiveMarkerControl tmp_control;
  tmp_control.orientation.w = qw;
  tmp_control.orientation.x = qx;
  tmp_control.orientation.y = qy;
  tmp_control.orientation.z = qz;

  if (interaction_mode == visualization_msgs::msg::InteractiveMarkerControl::MOVE_ROTATE_3D)
  {
    tmp_control.name = "rotate_x";
    tmp_control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS;
    interactive_marker_.controls.push_back(tmp_control);
    tmp_control.name = "move_x";
    tmp_control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS;
    interactive_marker_.controls.push_back(tmp_control);
  }
  else if (interaction_mode == visualization_msgs::msg::InteractiveMarkerControl::MOVE_3D)
  {
    tmp_control.name = "move_x";
    tmp_control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS;
    interactive_marker_.controls.push_back(tmp_control);
  }
  else if (interaction_mode == visualization_msgs::msg::InteractiveMarkerControl::ROTATE_3D)
  {
    tmp_control.name = "rotate_x";
    tmp_control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS;
    interactive_marker_.controls.push_back(tmp_control);
  }
  else
  {
    throw std::invalid_argument("Invalid interaction mode!");
  }
}

visualization_msgs::msg::InteractiveMarkerControl& CartesianImpl::makeSTLControl(visualization_msgs::msg::InteractiveMarker& msg)
{
  visualization_msgs::msg::InteractiveMarkerControl tmp_control;
  tmp_control.always_visible = true;

  if (use_mesh_ && urdf_.getLink(getDistalLink()) != nullptr)
  {
    tmp_control.markers.push_back(makeSTL(msg));
  }
  else
  {
    tmp_control.markers.push_back(makeSphere(msg));
  }

  msg.controls.push_back(tmp_control);

  return msg.controls.back();
}

visualization_msgs::msg::Marker CartesianImpl::makeSphere(visualization_msgs::msg::InteractiveMarker& msg)
{
  marker_.type = visualization_msgs::msg::Marker::SPHERE;
  marker_.scale.x = msg.scale * 0.45;
  marker_.scale.y = msg.scale * 0.45;
  marker_.scale.z = msg.scale * 0.45;
  marker_.color.r = 0.5;
  marker_.color.g = 0.5;
  marker_.color.b = 1.5;
  marker_.color.a = 1.0;
  return marker_;
}

visualization_msgs::msg::Marker CartesianImpl::makeSTL(visualization_msgs::msg::InteractiveMarker& msg)
{
  const auto local_visual = localUrdfVisual(urdf_, getDistalLink());
  if (!local_visual) return makeSphere(msg);
  const auto& visual = local_visual->visual;
  affine3dToVisualizationPose(local_visual->pose, marker_);

  marker_.color.r = 0.5;
  marker_.color.g = 0.5;
  marker_.color.b = 0.5;

  if (visual->geometry->type == urdf::Geometry::MESH)
  {
    marker_.type = visualization_msgs::msg::Marker::MESH_RESOURCE;

    auto mesh = std::static_pointer_cast<urdf::Mesh>(visual->geometry);
    marker_.mesh_resource = mesh->filename;
    marker_.scale.x = mesh->scale.x;
    marker_.scale.y = mesh->scale.y;
    marker_.scale.z = mesh->scale.z;
  }
  else if (visual->geometry->type == urdf::Geometry::BOX)
  {
    marker_.type = visualization_msgs::msg::Marker::CUBE;

    auto box = std::static_pointer_cast<urdf::Box>(visual->geometry);
    marker_.scale.x = box->dim.x;
    marker_.scale.y = box->dim.y;
    marker_.scale.z = box->dim.z;
  }
  else if (visual->geometry->type == urdf::Geometry::CYLINDER)
  {
    marker_.type = visualization_msgs::msg::Marker::CYLINDER;

    auto cylinder = std::static_pointer_cast<urdf::Cylinder>(visual->geometry);
    marker_.scale.x = marker_.scale.y = 2.0 * cylinder->radius;
    marker_.scale.z = cylinder->length;
  }
  else if (visual->geometry->type == urdf::Geometry::SPHERE)
  {
    marker_.type = visualization_msgs::msg::Marker::SPHERE;

    auto sphere = std::static_pointer_cast<urdf::Sphere>(visual->geometry);
    marker_.scale.x = marker_.scale.y = marker_.scale.z = 2. * sphere->radius;
  }

  marker_.color.a = 0.9;
  return marker_;
}

void CartesianImpl::makeMenu()
{
  continuous_control_entry_ = menu_handler_.insert("Marker Ctrl", std::bind(&CartesianImpl::setContinuousCtrl, this, std::placeholders::_1));
  menu_handler_.setCheckState(continuous_control_entry_, interactive_markers::MenuHandler::CHECKED);

  way_point_entry_ = menu_handler_.insert("Add WayPoint");
  menu_handler_.setVisible(way_point_entry_, false);

  T_entry_ = menu_handler_.insert(way_point_entry_, "T [sec]");
  for (unsigned int i = 0; i < 10; i++)
  {
    std::ostringstream sec_opt;
    double sec = (i + 1) * 0.5;
    sec_opt << sec;
    T_last_ = menu_handler_.insert(T_entry_, sec_opt.str(), std::bind(&CartesianImpl::wayPointCallBack, this, std::placeholders::_1, sec));
    menu_handler_.setCheckState(T_last_, interactive_markers::MenuHandler::UNCHECKED);
  }

  reset_all_way_points_entry_ = menu_handler_.insert(way_point_entry_, "Reset All", std::bind(&CartesianImpl::resetAllWayPoints, this, std::placeholders::_1));
  reset_lastway_point_entry_ = menu_handler_.insert(way_point_entry_, "Reset Last", std::bind(&CartesianImpl::resetLastWayPoints, this, std::placeholders::_1));
  send_way_points_entry_ = menu_handler_.insert(way_point_entry_, "Send", std::bind(&CartesianImpl::sendWayPoints, this, std::placeholders::_1));

  base_link_entry_ = menu_handler_.insert("Base Link");
  menu_handler_.setVisible(base_link_entry_, true);

  std::string distal_link = getDistalLink();
  std::string base_link = getBaseLink();
  for (unsigned int i = 0; i < links_.size(); ++i)
  {
    if (distal_link != links_.at(i)->name)
    {
      interactive_markers::MenuHandler::EntryHandle link_entry =
          menu_handler_.insert(base_link_entry_, links_.at(i)->name, std::bind(&CartesianImpl::changeBaseLink, this, std::placeholders::_1, links_.at(i)->name));

      if (base_link.compare("world") == 0 && (links_.at(i)->name).compare("world") == 0)
      {
        menu_handler_.setCheckState(link_entry, interactive_markers::MenuHandler::CHECKED);
      }
      else if (base_link.compare(links_.at(i)->name) == 0)
      {
        menu_handler_.setCheckState(link_entry, interactive_markers::MenuHandler::CHECKED);
      }
      else
        menu_handler_.setCheckState(link_entry, interactive_markers::MenuHandler::UNCHECKED);

      map_link_entries_[links_.at(i)->name] = link_entry;
    }
  }

  menu_control_.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::BUTTON;
  menu_control_.always_visible = true;

  interactive_marker_.controls.push_back(menu_control_);
  menu_handler_.apply(interactive_marker_server_, interactive_marker_.name);
}


void CartesianImpl::processFeedback(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& feedback)
{
  if (OPTIONS.mpc_reference_mode) return;
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("cartesian_impl"), feedback->marker_name << " is now at "
                        << feedback->pose.position.x << ", " << feedback->pose.position.y
                        << ", " << feedback->pose.position.z << " frame " << feedback->header.frame_id);

  Eigen::Affine3d pose_reference = Eigen::Affine3d::Identity();
  Eigen::Vector6d twist_reference = Eigen::Vector6d::Zero();
  pose_reference = wolf_controller_utils::poseToAffine3d(feedback->pose); // Replace tf::poseMsgToEigen with custom util

  if (is_continuous_)
  {
    invalidateExternalReference();
    reference_buffer_.writeFromNonRT(CartesianReference{
        pose_reference, twist_reference, feedback->header.frame_id, externalReferenceGeneration()});
  }
}


void CartesianImpl::referenceCallback(const wolf_msgs::msg::Cartesian::SharedPtr msg)
{
  const auto generation = externalReferenceGeneration();
  const Eigen::Vector3d position(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
  Eigen::Quaterniond orientation(msg->pose.orientation.w, msg->pose.orientation.x,
                                msg->pose.orientation.y, msg->pose.orientation.z);
  const Eigen::Vector6d twist = wolf_controller_utils::twistToVector6d(msg->twist);
  const auto& frame = msg->header.frame_id;
  if (arm_reference_time_) {
    const auto& stamp = msg->header.stamp;
    const auto time = arm_reference_time_->load(std::memory_order_acquire);
    const auto stamp_ns = static_cast<std::int64_t>(stamp.sec) * 1'000'000'000 + stamp.nanosec;
    if (!OPTIONS.set_ext_reference || frame != arm_base_frame_ || stamp.nanosec >= 1'000'000'000 ||
        (generation == last_arm_generation_ && stamp_ns <= last_arm_stamp_) ||
        !validArmReferenceStamp(stamp_ns, time, kArmReferenceMaxAgeNs,
                                static_cast<std::int64_t>(period_ * 1e9)) ||
        !validCartesianReference(position, orientation, twist) ||
        !arm_reach_envelope_->contains(position) ||
        insideBaseCollisionBox(*urdf_.getLink(arm_base_frame_), position)) {
      return;
    }
    CartesianReference reference;
    reference.pose.translation() = position;
    reference.pose.linear() = orientation.normalized().toRotationMatrix();
    reference.twist = twist;
    reference.frame = frame;
    reference.generation = generation;
    reference.stamp = stamp_ns;
    reference_buffer_.writeFromNonRT(reference);
    last_arm_generation_ = generation;
    last_arm_stamp_ = stamp_ns;
    markExternalReferenceReceived(generation);
    return;
  }
  const bool known_frame = frame.empty() || frame == WORLD_FRAME_NAME || urdf_.getLink(frame);
  if (!validCartesianReference(position, orientation, twist) || !known_frame ||
      (OPTIONS.mpc_reference_mode && frame != WORLD_FRAME_NAME)) {
    RCLCPP_WARN_THROTTLE(task_nh_->get_logger(), *task_nh_->get_clock(), 2000,
                        "Rejected invalid Cartesian reference or unsupported MPC frame");
    return;
  }
  orientation.normalize();
  CartesianReference reference;
  reference.pose.translation() = position;
  reference.pose.linear() = orientation.toRotationMatrix();
  reference.twist = twist;
  reference.frame = frame;
  reference.generation = generation;
  if (frame != WORLD_FRAME_NAME) {
    invalidateExternalReference();
    reference.generation = externalReferenceGeneration();
  }
  reference_buffer_.writeFromNonRT(reference);
  if (frame == WORLD_FRAME_NAME)
    markExternalReferenceReceived(reference.generation);
  last_time_ = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
}

void CartesianImpl::sendWayPoints(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& /*feedback*/)
{
  if(waypoints_.empty()) return;

  // Accumulate durations for waypoints
  std::partial_sum(T_.begin(), T_.end(), T_.begin());

  CartesianTrajectory::WayPointVector wpv;

  for(size_t i = 0; i < waypoints_.size(); i++)
  {
    CartesianTrajectory::WayPoint wp;
    wp.T_ref = wolf_controller_utils::poseToAffine3d(waypoints_[i]); // Convert pose to Eigen::Affine3d
    wp.duration = T_.at(i); // Set duration

    wpv.push_back(wp); // Add waypoint to vector
  }

  trj_->setWayPoints(wpv); // Send waypoints to trajectory handler
  publishWP(waypoints_); // Publish waypoints

  // Clear waypoints and durations
  waypoints_.clear();
  T_.clear();
}

void CartesianImpl::resetMarker(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& /*feedback*/)
{
  clearMarker(); // Clear current marker
  spawnMarker(); // Respawn marker
}

void CartesianImpl::resetLastWayPoints(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& /*feedback*/)
{
  RCLCPP_INFO(rclcpp::get_logger("CartesianImpl"), "Reset last waypoint!");

  if (!T_.empty()) T_.pop_back();
  if (!waypoints_.empty()) waypoints_.pop_back();

  clearMarker();

  if (waypoints_.empty()) {
    spawnMarker(); // Spawn if no waypoints left
  } else {
    // Handle remaining waypoints
    if (interactive_marker_server_.empty()) {
      poseToVisualizationPose(waypoints_.back(), interactive_marker_); // Convert to visualization pose
      interactive_marker_server_.insert(interactive_marker_, std::bind(&CartesianImpl::processFeedback, this, std::placeholders::_1)); // Use std::bind
      menu_handler_.reApply(interactive_marker_server_);
      interactive_marker_server_.applyChanges(); // Apply changes
    }
  }

  publishWP(waypoints_); // Republish waypoints
}

void CartesianImpl::resetAllWayPoints(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& feedback)
{
  T_.clear(); // Clear all durations
  waypoints_.clear(); // Clear all waypoints
  resetMarker(feedback); // Reset marker
  publishWP(waypoints_); // Publish empty waypoint list
  RCLCPP_INFO(rclcpp::get_logger("CartesianImpl"), "Reset all waypoints!");
}

void CartesianImpl::wayPointCallBack(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& feedback, double T)
{
  double x, y, z, qx, qy, qz, qw;
  x  = feedback->pose.position.x;
  y  = feedback->pose.position.y;
  z  = feedback->pose.position.z;
  qx = feedback->pose.orientation.x;
  qy = feedback->pose.orientation.y;
  qz = feedback->pose.orientation.z;
  qw = feedback->pose.orientation.w;

  if (!is_continuous_) {
    RCLCPP_INFO(rclcpp::get_logger("CartesianImpl"),
                "\n %s set waypoint wrt %s @: \n pos = [%f, %f, %f],\n orient = [%f, %f, %f, %f],\n of %.1f secs",
                interactive_marker_.name.c_str(),
                getBaseLink().c_str(),
                x, y, z, qx, qy, qz, qw, T);

    waypoints_.push_back(feedback->pose); // Add waypoint
    T_.push_back(T); // Add duration
    publishWP(waypoints_); // Publish waypoints
  }
}

void CartesianImpl::publishWP(const std::vector<geometry_msgs::msg::Pose>& wps)
{
  geometry_msgs::msg::PoseArray msg; // Create PoseArray message

  for (const auto& wp : wps) {
    msg.poses.push_back(wp); // Add waypoints to the message
  }

  msg.header.frame_id = getBaseLink(); // Set frame ID
  msg.header.stamp = rclcpp::Clock().now(); // Use rclcpp::Clock for time stamp

  waypoints_pub_->publish(msg); // Publish the waypoints
}

bool CartesianImpl::clearMarker()
{
  if (!interactive_marker_server_.empty()) {
    interactive_marker_server_.erase(interactive_marker_.name); // Erase marker from server
    interactive_marker_server_.applyChanges(); // Apply changes to server
  }
  return true;
}

bool CartesianImpl::spawnMarker()
{
  if (interactive_marker_server_.empty()) {
    Eigen::Affine3d start_pose;
    getActualPose(start_pose); // Get current pose
    affine3dToVisualizationPose(start_pose, interactive_marker_); // Convert pose for visualization
    interactive_marker_server_.insert(interactive_marker_, std::bind(&CartesianImpl::processFeedback, this, std::placeholders::_1)); // Insert marker with std::bind
    menu_handler_.reApply(interactive_marker_server_); // Reapply menu handler
    interactive_marker_server_.applyChanges(); // Apply changes to the server
  }
  return true;
}

void CartesianImpl::setContinuousCtrl(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& /*feedback*/)
{
  if (OPTIONS.mpc_reference_mode) return;
  is_continuous_ = !is_continuous_; // Toggle continuous control

  if (!is_continuous_) {
    menu_handler_.setCheckState(continuous_control_entry_, interactive_markers::MenuHandler::UNCHECKED);
    menu_handler_.setVisible(way_point_entry_, true); // Make waypoints visible
    waypoints_.clear(); // Clear waypoints
    T_.clear(); // Clear durations
    trj_->reset(); // Reset trajectory
  } else {
    menu_handler_.setCheckState(continuous_control_entry_, interactive_markers::MenuHandler::CHECKED);
    menu_handler_.setVisible(way_point_entry_, false); // Hide waypoints
    waypoints_.clear();
    T_.clear();

    // Initialize pose and twist for continuous control
    Eigen::Affine3d pose;
    Eigen::Vector6d twist = Eigen::Vector6d::Zero();
    getActualPose(pose);
    invalidateExternalReference();
    reference_buffer_.writeFromNonRT(CartesianReference{pose, twist, getBaseLink(), externalReferenceGeneration()});
  }

  clearMarker(); // Clear marker
  spawnMarker(); // Spawn new marker
  publishWP(waypoints_); // Publish waypoints

  menu_handler_.reApply(interactive_marker_server_); // Reapply menu handler
  interactive_marker_server_.applyChanges(); // Apply changes to the server
}

void CartesianImpl::changeBaseLink(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& feedback, std::string new_base_link)
{
  if (OPTIONS.mpc_reference_mode) return;
  int entry_id = feedback->menu_entry_id;

  // Get the title for the entry from the menu handler
  menu_handler_.getTitle(entry_id, new_base_link);

  // If the new base link is the same as the current one, do nothing
  if (new_base_link.compare(getBaseLink()) == 0)
    return;

  // If successfully set the new base link
  if (setBaseLink(new_base_link))
  {
    Eigen::Affine3d pose_ref;
    getReference(pose_ref);
    Eigen::Vector6d twist = Eigen::Vector6d::Zero();
    invalidateExternalReference();
    reference_buffer_.writeFromNonRT(CartesianReference{pose_ref, twist, getBaseLink(), externalReferenceGeneration()});

    // Refresh marker UI without altering reference
    clearMarker();
    makeMarker(getDistalLink(), getBaseLink(),
               static_cast<unsigned int>(control_type_), true);

    // Keep marker aligned with current reference (avoid jump to origin)
    geometry_msgs::msg::Pose pose_msg;
    wolf_controller_utils::affine3dToPose(pose_ref, pose_msg);
    interactive_marker_server_.setPose(interactive_marker_.name, pose_msg);

    // Update the menu entries' check state based on the new base link
    for (auto& tmp_map : map_link_entries_)
    {
      if (tmp_map.first == new_base_link)
        menu_handler_.setCheckState(tmp_map.second, interactive_markers::MenuHandler::CHECKED);
      else
        menu_handler_.setCheckState(tmp_map.second, interactive_markers::MenuHandler::UNCHECKED);
    }

    // Apply the changes to the menu handler and the interactive marker server
    menu_handler_.reApply(interactive_marker_server_);
    interactive_marker_server_.applyChanges();
  }
}
