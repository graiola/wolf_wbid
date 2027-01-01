#include <wolf_wbid/core/id_problem.h>
#include "arm_self_collision.h"
#include <wolf_wbid/wbid/qp/qp_solver_factory.h>

#include <wolf_controller_utils/common.h>

#include <stdexcept>
#include <limits>
#include <algorithm>
#include <cstdlib>
#include <cstdio>
#include <string_view>
#include <cmath>
#include <array>

// ROS 2 task wrappers
  #include <wolf_wbid/ros2/cartesian.h>
  #include <wolf_wbid/ros2/com.h>
  #include <wolf_wbid/ros2/momentum.h>
  #include <wolf_wbid/ros2/postural.h>
  #include <wolf_wbid/ros2/wrench.h>

namespace wolf_wbid {

static inline double kBig() { return 1.0e20; }

static constexpr std::array<int,3> kRowsXYZ{{0,1,2}};
static constexpr std::array<int,2> kRowsXY{{0,1}};
static constexpr std::array<int,3> kRowsRPY{{3,4,5}};

/**
 * Block regularization:
 *  - qddot block: +eps
 *  - contact blocks: +eps^2
 */
static inline void applyBlockRegularization(Eigen::MatrixXd& H,
                                            const IDVariables& vars,
                                            const std::vector<std::string>& contacts,
                                            double eps)
{
  if(!(std::isfinite(eps) && eps > 0.0)) return;

  const double eps2 = eps * eps;

  const auto& qb = vars.qddotBlock();
  if(qb.dim > 0) {
    H.block(qb.offset, qb.offset, qb.dim, qb.dim).diagonal().array() += eps;
  }

  for(const auto& cname : contacts) {
    if(!vars.hasContact(cname)) continue;
    const auto& cb = vars.contactBlock(cname);
    if(cb.dim > 0) {
      H.block(cb.offset, cb.offset, cb.dim, cb.dim).diagonal().array() += eps2;
    }
  }
}

IDProblem::IDProblem(QuadrupedRobot::Ptr model)
: model_(std::move(model))
{
  if(!model_) throw std::runtime_error("IDProblem: null model");
  const auto* timing = std::getenv("WOLF_WBID_PROFILE_TIMING");
  profile_timing_ = timing && std::string_view(timing) == "1";

  foot_names_    = model_->getFootNames();
  ee_names_      = model_->getEndEffectorNames();
  contact_names_ = model_->getContactNames();
  coupled_position_.setZero(model_->getJointNum());
  coupled_velocity_.setZero(model_->getJointNum());

  // Defaults
  x_force_lower_lim_ = -2000.0;
  y_force_lower_lim_ = -2000.0;
  z_force_lower_lim_ = 0.1 * GRAVITY * (model_->getMass() / N_LEGS);

  wrench_upper_lims_ << 2000, 2000, 2000, 0, 0, 0;
  wrench_lower_lims_ << x_force_lower_lim_, y_force_lower_lim_, z_force_lower_lim_, 0, 0, 0;

  for(const auto& c : foot_names_) contact_enabled_[c] = true;
}

IDProblem::~IDProblem()
{
  reportSolveTiming();
}

void IDProblem::reportSolveTiming() const
{
  if (!profile_timing_) return;
  const auto report = [](const char* scope, const SolverTiming& timing) {
    if (!timing.samples()) return;
    std::fprintf(stderr,
                 "WOLF_WBID_TIMING scope=%s samples=%llu misses=%llu p50_upper_us=%.3f "
                 "p95_upper_us=%.3f p99_upper_us=%.3f max_us=%.3f\n",
                 scope, static_cast<unsigned long long>(timing.samples()),
                 static_cast<unsigned long long>(timing.deadlineMisses()),
                 timing.percentileUpperMicroseconds(50), timing.percentileUpperMicroseconds(95),
                 timing.percentileUpperMicroseconds(99), timing.maximumMicroseconds());
  };
  report("inverse_dynamics", solve_timing_);
  report("qp_backend", qp_timing_);
  if (qp_timing_.samples()) {
    std::fprintf(stderr, "WOLF_WBID_FEASIBILITY max_box_violation=%.9g max_row_violation=%.9g\n",
                 max_profile_box_violation_, max_profile_row_violation_);
  }
}

void IDProblem::init(const std::string& robot_name, const double& dt)
{
  if(initialized_) return;
  nominal_period_ = dt;

  // Variables: qddot + point-contact forces
  vars_ = std::make_unique<IDVariables>(
    model_->getJointNum(),
    foot_names_,
    IDVariables::ContactModel::POINT_CONTACT
  );

  const std::string base_link = model_->getBaseLinkName();

  // -------------------- Tasks --------------------

  // Feet cartesian tasks
  for(const auto& fn : foot_names_) {
    feet_[fn] = std::make_shared<CartesianImpl>(
      robot_name, fn,
      *model_,
      fn,               // distal link
      WORLD_FRAME_NAME, // base link
      *vars_,
      dt,
      false
    );
    feet_[fn]->setGainType(CartesianTask::GainType::Force);
    feet_[fn]->setLambda(0., 0.);
    feet_[fn]->OPTIONS.set_ext_lambda = false;
    feet_[fn]->loadParams();
    feet_[fn]->registerReconfigurableVariables();
    feet_[fn]->activateRuntimeInterfaces();
  }

  // The SRDF parser lists each arm and its tip in the same order.
  const auto& arm_names = model_->getArmNames();
  if (arm_names.size() != ee_names_.size()) {
    throw std::invalid_argument("Each arm must declare one end-effector chain");
  }
  Eigen::VectorXd position_min, position_max, velocity_max;
  if (!arm_names.empty() &&
      (!model_->getJointLimits(position_min, position_max) ||
       !model_->getVelocityLimits(velocity_max) ||
       position_min.size() != model_->getJointNum() ||
       position_max.size() != model_->getJointNum() ||
       velocity_max.size() != model_->getJointNum())) {
    throw std::invalid_argument("Unable to read complete model limits for the arm");
  }
  arm_position_only_.resize(arm_names.size());
  for (std::size_t arm = 0; arm < arm_names.size(); ++arm) {
    const auto& ee = ee_names_[arm];
    // An underactuated arm uses a translation objective. Full-rank translation
    // and feasible workspace still depend on the arm's current configuration.
    const auto& indices = model_->getLimbJointsIds(arm_names[arm]);
    if (indices.empty()) {
      throw std::invalid_argument("Arm has no actuated joints: " + arm_names[arm]);
    }
    arm_position_only_[arm] = indices.size() < 6;
    for (const auto index : indices) {
      if (index < FLOATING_BASE_DOFS || index >= static_cast<unsigned int>(model_->getJointNum())) {
        throw std::invalid_argument("Invalid actuator coordinate for arm " + arm_names[arm]);
      }
      const JointStepLimits limits{position_min(index), position_max(index), velocity_max(index)};
      if (!limits.valid()) {
        throw std::invalid_argument("Invalid actuator limits for arm " + arm_names[arm]);
      }
      arm_joint_limits_.insert_or_assign(index, limits);
    }
    arms_[ee] = std::make_shared<CartesianImpl>(
      robot_name, ee,
      *model_,
      ee,
      base_link,
      *vars_,
      dt,
      false,
      &arm_reference_time_
    );
    arms_[ee]->setGainType(CartesianTask::GainType::Acceleration);
    arms_[ee]->setLambda(1., 1.);
    arms_[ee]->loadParams();
    if (arm_position_only_[arm]) {
      // With acceleration gains the omitted angular error cannot enter the
      // translation objective through operational-space inertia.
      arms_[ee]->setGainType(CartesianTask::GainType::Acceleration);
    }
    arms_[ee]->registerReconfigurableVariables();
    arms_[ee]->activateRuntimeInterfaces();
  }

  if (!arm_joint_limits_.empty()) {
    std::vector<std::string> coordinates(model_->getJointNum());
    for (const auto& name : model_->getJointNames()) coordinates.at(model_->getJointIndex(name)) = name;
    std::vector<unsigned int> indices;
    for (const auto& entry : arm_joint_limits_) indices.push_back(entry.first);
    arm_collision_ = std::make_unique<ArmSelfCollision>(model_->getUrdf(), base_link, coordinates, indices);
    arm_coasting_acceleration_.setZero(model_->getJointNum());
  }

  // Wrench (force tracking) tasks
  for(const auto& fn : foot_names_) {
    wrenches_[fn] = std::make_shared<WrenchImpl>(
      robot_name,
      fn + std::string("_wrench"),
      fn,       // contact name
      *vars_,
      dt
    );
    wrenches_[fn]->loadParams();
    wrenches_[fn]->registerReconfigurableVariables(); // NOTE: it should be disabled because wrenches are used only by EXT
    wrenches_[fn]->activateRuntimeInterfaces();
  }

  // Angular momentum
  angular_momentum_ = std::make_shared<AngularMomentumImpl>(
    robot_name,
    "angular_momentum",
    *model_,
    *vars_,
    dt
  );
  angular_momentum_->setLambda(0.);
  angular_momentum_->setReference(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  angular_momentum_->setMomentumGain(Eigen::Matrix3d::Identity());
  angular_momentum_->loadParams();
  angular_momentum_->registerReconfigurableVariables();
  angular_momentum_->activateRuntimeInterfaces();

  // Waist cartesian task
  waist_ = std::make_shared<CartesianImpl>(
    robot_name,
    "waist",
    *model_,
    base_link,
    WORLD_FRAME_NAME,
    *vars_,
    dt,
    false
  );
  waist_->setGainType(CartesianTask::GainType::Force);
  waist_->setLambda(1., 1.);
  waist_->loadParams();
  waist_->registerReconfigurableVariables();
  waist_->activateRuntimeInterfaces();

  // Postural
  postural_ = std::make_shared<PosturalImpl>(
    robot_name,
    "postural",
    *model_,
    *vars_,
    dt
  );
  postural_->setLambda(1., 1.);
  postural_->loadParams();
  postural_->registerReconfigurableVariables();
  postural_->activateRuntimeInterfaces();
  postural_->setReference(model_->getStandUpJointPostion());

  // CoM
  com_ = std::make_shared<ComImpl>(
    robot_name,
    "com",
    *model_,
    *vars_,
    dt
  );
  com_->setLambda(1., 1.);
  com_->loadParams();
  com_->registerReconfigurableVariables();
  com_->activateRuntimeInterfaces();

  // -------------------- Constraints --------------------
  constraints_.clear();
  constraints_ext_.clear();

  // Friction cones (shared by WPG + EXT)
  friction_cones_.clear();
  for(const auto& fn : foot_names_) {
    auto fc = std::make_shared<FrictionConeConstraint>(fn, *vars_, mu_, fc_R_);
    friction_cones_[fn] = fc;
    constraints_.push_back(fc);
    constraints_ext_.push_back(fc);
  }

  // WPG uses configured force bounds. EXT uses these objects only to zero
  // released contacts; stance forces retain the existing EXT constraints.
  force_bounds_.clear();
  for(const auto& fn : foot_names_) {
    Eigen::Vector3d fmin(x_force_lower_lim_, y_force_lower_lim_, z_force_lower_lim_);
    Eigen::Vector3d fmax = wrench_upper_lims_.head<3>();
    auto cb = std::make_shared<ContactForceBoundsConstraint>(fn, *vars_, fmin, fmax);
    force_bounds_[fn] = cb;
    constraints_.push_back(cb);
    constraints_ext_.push_back(cb);
  }

  // Physical actuator torque limits for WPG and coupled EXT.
  {
    Eigen::VectorXd tau_max;
    model_->getEffortLimits(tau_max);
    tau_max = 1.0 * tau_max;
    if(tau_max.size() >= FLOATING_BASE_DOFS) tau_max.head(FLOATING_BASE_DOFS).setConstant(kBig());

    torque_limits_ = std::make_shared<TorqueLimitsConstraint>(
      "torque_limits",
      *model_,
      *vars_,
      foot_names_,
      tau_max
    );
    constraints_.push_back(torque_limits_);
    if (model_->getNumberArms() > 0) constraints_ext_.push_back(torque_limits_);
  }

  // Dynamics equality (WPG + EXT)
  dynamics_eq_ = std::make_shared<DynamicsEqualityConstraint>(
    "dynamics",
    *model_,
    *vars_,
    foot_names_
  );
  constraints_.push_back(dynamics_eq_);
  constraints_ext_.push_back(dynamics_eq_);

  // Optional constraints left disabled by default:
  // base_accel_z_  / base_accel_fb_

  // Solver
  solver_ = CreateDefaultSolver();
  if(!solver_) throw std::runtime_error("IDProblem::init(): solver factory returned null");

  // Buffers
  x_.setZero(vars_->size());
  qddot_.setZero(model_->getJointNum());
  contact_wrenches_.resize(foot_names_.size(), Eigen::Vector6d::Zero());

  // Preallocate QP workspace once to avoid runtime reallocations.
  const auto sumConstraintRows = [](const std::vector<std::shared_ptr<IConstraint>>& cs) {
    int total = 0;
    for(const auto& c : cs) {
      if(!c) continue;
      total += c->rows();
    }
    return total;
  };

  qp_m_wpg_ = sumConstraintRows(constraints_);
  qp_m_ext_ = sumConstraintRows(constraints_ext_);
  qp_m_max_ = std::max(qp_m_wpg_, qp_m_ext_);

  qp_.H.setZero(vars_->size(), vars_->size());
  qp_.g.setZero(vars_->size());
  qp_.A.setZero(qp_m_max_, vars_->size());
  if (profile_timing_) profile_constraint_values_.setZero(qp_m_max_);
  qp_.lA.setConstant(qp_m_max_, -kBig());
  qp_.uA.setConstant(qp_m_max_,  kBig());
  qp_.l.setConstant(vars_->size(), -kBig());
  qp_.u.setConstant(vars_->size(),  kBig());

  // Mode
  control_mode_ = WPG;
  change_control_mode_ = true;
  update();
  change_control_mode_ = false;

  initialized_ = true;
}

void IDProblem::setControlMode(mode_t mode)
{
  setControlMode(mode, false);
}

void IDProblem::setControlMode(mode_t mode, bool preserve_waist_reference)
{
  if(mode != WPG && mode != EXT) return;

  if(control_mode_ != mode) {
    control_mode_ = mode;
    if (mode == EXT) setArmReferencesEnabled(false);
    preserve_waist_reference_on_mode_change_ = mode == WPG && preserve_waist_reference;
    change_control_mode_ = true;
  } else {
    change_control_mode_ = false;
  }
}

void IDProblem::setPlannedContactStates(const std::array<bool, N_LEGS>& states)
{
  planned_contact_states_ = states;
  if (has_planned_contact_states_)
    return;
  has_planned_contact_states_ = true;
  for (const auto& name : foot_names_) {
    feet_.at(name)->OPTIONS.mpc_reference_mode = true;
    wrenches_.at(name)->OPTIONS.mpc_reference_mode = true;
  }
  waist_->OPTIONS.mpc_reference_mode = true;
  postural_->OPTIONS.mpc_reference_mode = true;
}

bool IDProblem::setCoupledReference(const CoupledReference& reference)
{
  if (model_->getJointNum() != FLOATING_BASE_DOFS + CoupledReference::actuatorCount ||
      model_->getNumberArms() != 1) return false;
  coupled_reference_ = reference;
  has_coupled_reference_ = true;
  setPlannedContactStates(reference.contact);
  return true;
}

bool IDProblem::coupledReferenceIsStance() const
{
  return has_coupled_reference_ &&
         std::all_of(coupled_reference_.contact.begin(), coupled_reference_.contact.end(), [](bool contact) { return contact; });
}

void IDProblem::holdCoupledBaseHeight(bool hold)
{
  if (hold && has_coupled_reference_) {
    if (!coupled_base_height_hold_) coupled_base_height_hold_ = coupled_reference_.base_pose.translation().z();
  } else {
    coupled_base_height_hold_.reset();
  }
}

void IDProblem::clearCoupledReference()
{
  coupled_base_height_hold_.reset();
  has_coupled_reference_ = false;
  clearPlannedContactStates();
}

void IDProblem::clearPlannedContactStates()
{
  if (!has_planned_contact_states_)
    return;
  has_planned_contact_states_ = false;
  for (const auto& name : foot_names_) {
    feet_.at(name)->OPTIONS.mpc_reference_mode = false;
    wrenches_.at(name)->OPTIONS.mpc_reference_mode = false;
  }
  waist_->OPTIONS.mpc_reference_mode = false;
  postural_->OPTIONS.mpc_reference_mode = false;
}

bool IDProblem::isContactEnabled(const std::string& foot_name) const
{
  return contact_enabled_.at(foot_name);
}

bool IDProblem::externalMpcReferencesReady(double max_age_seconds) const
{
  if (!initialized_.load() || !std::isfinite(max_age_seconds) || max_age_seconds <= 0.0 ||
      max_age_seconds >= static_cast<double>(std::numeric_limits<std::int64_t>::max()) / 1e9)
    return false;
  const auto max_age = static_cast<std::int64_t>(max_age_seconds * 1e9);
  for (const auto& name : foot_names_) {
    if (!feet_.at(name)->hasFreshExternalReference(max_age) ||
        !wrenches_.at(name)->hasFreshExternalReference(max_age))
      return false;
  }
  return waist_->hasFreshExternalReference(max_age) &&
         postural_->hasFreshExternalReference(max_age);
}

void IDProblem::invalidateExternalReferences()
{
  clearPlannedContactStates();
  if (!initialized_.load()) return;
  for (const auto& name : foot_names_) {
    feet_.at(name)->invalidateExternalReference();
    wrenches_.at(name)->invalidateExternalReference();
  }
  waist_->invalidateExternalReference();
  postural_->invalidateExternalReference();
  setArmReferencesEnabled(false);
  setArmReferenceTime(0);
}

void IDProblem::setArmReferenceTime(std::int64_t time_ns)
{
  if (!arms_.empty()) arm_reference_time_.store(time_ns, std::memory_order_release);
}

void IDProblem::setArmReferencesEnabled(bool enabled)
{
  arm_cartesian_active_ = enabled;
  for (const auto& arm : arms_) {
    const auto& task = arm.second;
    task->OPTIONS.set_ext_reference.store(enabled, std::memory_order_release);
    if (!enabled) task->invalidateExternalReference();
  }
}

void IDProblem::setSolver(std::unique_ptr<IQPSolver> solver)
{
  if(!solver) {
    throw std::runtime_error("IDProblem::setSolver(): null solver");
  }
  solver_ = std::move(solver);
}

bool IDProblem::setSolverByName(const std::string& name)
{
  auto solver = CreateSolverByName(name);
  if(!solver) {
    return false;
  }
  setSolver(std::move(solver));
  return true;
}

void IDProblem::setFrictionConesMu(const double& mu)
{
  if(mu < 0.0 || mu > 1.0) throw std::runtime_error("mu out of [0,1]");
  mu_ = mu;
}
double IDProblem::getFrictionConesMu() const { return mu_; }
void IDProblem::setFrictionConesR(const Eigen::Matrix3d& R) { fc_R_ = R; }

void IDProblem::setLowerForceBound(const double& x_force, const double& y_force, const double& z_force)
{
  x_force_lower_lim_ = x_force;
  y_force_lower_lim_ = y_force;
  z_force_lower_lim_ = z_force;
}
void IDProblem::setLowerForceBoundX(const double& f) { x_force_lower_lim_ = f; }
void IDProblem::setLowerForceBoundY(const double& f) { y_force_lower_lim_ = f; }
void IDProblem::setLowerForceBoundZ(const double& f) { z_force_lower_lim_ = f; }

void IDProblem::activateComZ(bool active) { activate_com_z_ = active; }
void IDProblem::activateAngularMomentum(bool active) { activate_angular_momentum_ = active; }
void IDProblem::activatePostural(bool active) { activate_postural_ = active; }
void IDProblem::activateJointPositionLimits(bool active) { activate_joint_position_limits_ = active; }

void IDProblem::setRegularization(double r)
{
  if(!(r > 0.0) || !(r < 1.0)) return;
  regularization_value_ = r;
}
void IDProblem::setForcesMinimizationWeight(double w)
{
  if(w >= 0.0) min_forces_weight_ = w;
}
void IDProblem::setJointAccelerationMinimizationWeight(double w)
{
  if(w >= 0.0) min_qddot_weight_ = w;
}

const std::map<std::string,Cartesian::Ptr>& IDProblem::getFootTasks() const { return feet_; }
const std::map<std::string,Cartesian::Ptr>& IDProblem::getArmTasks() const { return arms_; }
const std::map<std::string,Wrench::Ptr>& IDProblem::getWrenchTasks() const { return wrenches_; }
const Cartesian::Ptr& IDProblem::getWaistTask() const { return waist_; }
const Com::Ptr& IDProblem::getComTask() const { return com_; }

void IDProblem::activateExternalReferences(bool activate)
{
  for(const auto& fn : foot_names_)   feet_[fn]->OPTIONS.set_ext_reference = activate;
  for(const auto& fn : foot_names_)   wrenches_[fn]->OPTIONS.set_ext_reference = activate;
  waist_->OPTIONS.set_ext_reference   = activate;
  postural_->OPTIONS.set_ext_reference= activate;
  com_->OPTIONS.set_ext_reference     = activate;
}

void IDProblem::reset()
{
  // Refresh task state before resetting each reference.
  for(auto& kv : arms_)     { kv.second->update(); kv.second->reset(); }
  for(auto& kv : feet_)     { kv.second->update(); kv.second->reset(); }
  for(auto& kv : wrenches_) { kv.second->update(); kv.second->reset(); }
  waist_->update();      waist_->reset();
  com_->update();        com_->reset();
  postural_->update();   postural_->reset();
  angular_momentum_->update(); angular_momentum_->reset();

  change_control_mode_ = false;
}

void IDProblem::resetCartesianReferences()
{
  if(!initialized_) return;

  for(auto& kv : arms_) {
    kv.second->update();
    kv.second->reset();
  }
  for(auto& kv : feet_) {
    kv.second->update();
    kv.second->reset();
  }
  if(waist_) {
    waist_->update();
    waist_->reset();
  }
}

void IDProblem::setFootReference(const std::string& foot_name,
                                 const Eigen::Affine3d& pose_ref,
                                 const Eigen::Vector6d& vel_ref,
                                 const std::string& reference_frame)
{
  if(reference_frame == model_->getBaseLinkName()) {
    feet_.at(foot_name)->setReference(pose_ref, vel_ref);
    return;
  }

  if(reference_frame == WORLD_FRAME_NAME) {
    auto& task = *feet_.at(foot_name);
    if (!arm_joint_limits_.empty() && task.getBaseLink() == WORLD_FRAME_NAME) {
      task.setReference(pose_ref, vel_ref);
      return;
    }
    const auto& base_pose = model_->getBasePoseInWorld();
    tmp_affine3d_ = base_pose.inverse();
    tmp_vector6d_.setZero();
    if (arm_joint_limits_.empty()) {
      tmp_vector6d_.head<3>() = tmp_affine3d_.linear() * vel_ref.head<3>();
    } else {
      Eigen::Vector6d base_twist = Eigen::Vector6d::Zero();
      model_->getVelocityTwist(model_->getBaseLinkName(), base_twist);
      tmp_vector6d_.head<3>() = tmp_affine3d_.linear() *
          (vel_ref.head<3>() - base_twist.head<3>() -
           base_twist.tail<3>().cross(pose_ref.translation() - base_pose.translation()));
      tmp_vector6d_.tail<3>() = tmp_affine3d_.linear() * (vel_ref.tail<3>() - base_twist.tail<3>());
    }
    tmp_affine3d_ = tmp_affine3d_ * pose_ref;
    task.setReference(tmp_affine3d_, tmp_vector6d_);
    return;
  }

  throw std::runtime_error("Wrong reference frame in setFootReference()");
}

void IDProblem::setWaistReference(const Eigen::Matrix3d& Rot,
                                  const double& z,
                                  const double& z_vel)
{
  tmp_vector6d_.setZero();
  model_->getFloatingBasePose(tmp_affine3d_);
  tmp_affine3d_.linear() = Rot;
  tmp_affine3d_.translation().z() = z;
  tmp_vector6d_(2) = z_vel;
  waist_->setReference(tmp_affine3d_, tmp_vector6d_);
}

void IDProblem::setComReference(const Eigen::Vector3d& position,
                                const Eigen::Vector3d& velocity)
{
  com_->setReference(position, velocity);
}

void IDProblem::setPosture(const Eigen::MatrixXd& Kp,
                           const Eigen::MatrixXd& Kd,
                           const Eigen::VectorXd& q)
{
  postural_->setGains(Kp, Kd);
  if (control_mode_ == EXT && has_coupled_reference_) {
    // Following an MPC trajectory needs more feedback authority than the slow
    // semantic posture ramps. The acceleration and effort bounds still apply.
    for (const auto& entry : arm_joint_limits_) {
      postural_->scaleJointFeedback(entry.first, 4.0, 2.5);
    }
  }
  postural_->setReference(q);
}

void IDProblem::swingWithFoot(const std::string& foot_name, const std::string& ref_frame)
{
  feet_.at(foot_name)->setBaseLink(ref_frame);
  feet_.at(foot_name)->setLambda(1., 1.);

  contact_enabled_[foot_name] = false;

  if(force_bounds_.count(foot_name)) force_bounds_.at(foot_name)->releaseContact(true);
  if(torque_limits_) torque_limits_->disableContact(foot_name);
  if(dynamics_eq_)   dynamics_eq_->disableContact(foot_name);
}

void IDProblem::stanceWithFoot(const std::string& foot_name, const std::string& ref_frame)
{
  feet_.at(foot_name)->setBaseLink(ref_frame);
  feet_.at(foot_name)->setLambda(0., 0.);

  contact_enabled_[foot_name] = true;

  if(force_bounds_.count(foot_name)) force_bounds_.at(foot_name)->releaseContact(false);
  if(torque_limits_) torque_limits_->enableContact(foot_name);
  if(dynamics_eq_)   dynamics_eq_->enableContact(foot_name);
}

void IDProblem::publish()
{
  for(auto& kv : feet_) kv.second->publish();
  for(auto& kv : arms_) kv.second->publish();
  for(auto& kv : wrenches_) kv.second->publish();
  waist_->publish();
  com_->publish();
  postural_->publish();
  angular_momentum_->publish();
}

void IDProblem::update()
{
  // Update limits
  wrench_lower_lims_(0) = x_force_lower_lim_;
  wrench_lower_lims_(1) = y_force_lower_lim_;
  wrench_lower_lims_(2) = z_force_lower_lim_;

  // Mode switch logic
  if(change_control_mode_) {
    if(control_mode_ == EXT) {
      for(size_t i = 0; i < foot_names_.size(); ++i) {
        const auto& fn = foot_names_[i];
        if(i < contact_wrenches_.size())
        {
          wrenches_[fn]->setReference(contact_wrenches_[i].head<3>());
          wrenches_[fn]->setLambda1(20.0);
          wrenches_[fn]->setWeight(2.0);
        }
        feet_[fn]->setLambda(1., 1.);
        // A planned contact schedule, when present, is applied below.
        contact_enabled_[fn] = true;
        if(dynamics_eq_) dynamics_eq_->enableContact(fn);
      }
      waist_->setReference(model_->getBasePoseInWorld());
      model_->getCOM(tmp_vector3d_);
      tmp_vector3d_1_.setZero();
      com_->setReference(tmp_vector3d_, tmp_vector3d_1_);

      reset();
      activateExternalReferences(!has_coupled_reference_);
    } else { // WPG
      Eigen::Affine3d waist_reference;
      Eigen::Matrix<double, 6, 1> waist_twist;
      if (preserve_waist_reference_on_mode_change_) {
        waist_->getReference(waist_reference);
        waist_twist = waist_->getCachedVelocityReference();
      }
      for(size_t i = 0; i < foot_names_.size(); ++i) {
        const auto& fn = foot_names_[i];
        if(i < contact_wrenches_.size())
        {
          wrenches_[fn]->setReference(contact_wrenches_[i].head<3>());
          wrenches_[fn]->setLambda1(0.0);
          wrenches_[fn]->setWeight(0.0);
        }
        feet_[fn]->setBaseLink(WORLD_FRAME_NAME);
        feet_[fn]->setLambda(0., 0.);
      }
      waist_->setReference(model_->getBasePoseInWorld());
      model_->getCOM(tmp_vector3d_);
      tmp_vector3d_1_.setZero();
      com_->setReference(tmp_vector3d_, tmp_vector3d_1_);

      reset();
      if (preserve_waist_reference_on_mode_change_) {
        waist_->setReference(waist_reference, waist_twist);
        preserve_waist_reference_on_mode_change_ = false;
      }
      activateExternalReferences(false);
    }
  }

  if (torque_limits_) torque_limits_->setEnabled(control_mode_ == WPG || has_coupled_reference_);

  // Apply the evaluated MPC contact schedule before assembling constraints.
  // Legacy EXT users without this stream retain their existing contact setup.
  if (control_mode_ == EXT && has_planned_contact_states_) {
    for (std::size_t i = 0; i < foot_names_.size(); ++i) {
      const auto& name = foot_names_[i];
      const bool enabled = planned_contact_states_[i];
      contact_enabled_[name] = enabled;
      if (torque_limits_) {
        if (enabled) torque_limits_->enableContact(name);
        else torque_limits_->disableContact(name);
      }
      if (dynamics_eq_) {
        if (enabled) dynamics_eq_->enableContact(name);
        else dynamics_eq_->disableContact(name);
      }
    }
  }

  if (control_mode_ == EXT && has_coupled_reference_) {
    for (std::size_t index = 0; index < foot_names_.size(); ++index) {
      const auto& foot = foot_names_[index];
      auto& task = *feet_.at(foot);
      task.setBaseLink(WORLD_FRAME_NAME);
      Eigen::Affine3d pose = Eigen::Affine3d::Identity();
      pose.translation() = coupled_reference_.foot_position[index];
      Eigen::Vector6d velocity = Eigen::Vector6d::Zero();
      velocity.head<3>() = coupled_reference_.foot_velocity[index];
      task.setReference(pose, velocity);
      wrenches_.at(foot)->setReference(coupled_reference_.contact_force[index]);
    }
    Eigen::Affine3d base_pose = coupled_reference_.base_pose;
    Eigen::Vector6d base_velocity = coupled_reference_.base_velocity;
    if (coupled_base_height_hold_) {
      base_pose.translation().z() = *coupled_base_height_hold_;
      base_velocity.z() = 0.0;
    }
    waist_->setReference(base_pose, base_velocity);
    coupled_position_.head<FLOATING_BASE_DOFS>() = model_->getJointPositions().head<FLOATING_BASE_DOFS>();
    coupled_position_.tail<CoupledReference::actuatorCount>() = coupled_reference_.joint_position;
    coupled_velocity_.tail<CoupledReference::actuatorCount>() = coupled_reference_.joint_velocity;
    postural_->setReference(coupled_position_, coupled_velocity_);
  }

  // Update constraints params
  for(const auto& fn : foot_names_) {
    if(friction_cones_.count(fn)) {
      friction_cones_.at(fn)->setContactRotation(fc_R_);
      friction_cones_.at(fn)->setMu(mu_);
      friction_cones_.at(fn)->setEnabled(contact_enabled_[fn]);
    }
    if(force_bounds_.count(fn)) {
      Eigen::Vector3d fmin(x_force_lower_lim_, y_force_lower_lim_, z_force_lower_lim_);
      Eigen::Vector3d fmax = wrench_upper_lims_.head<3>();
      force_bounds_.at(fn)->setMin(fmin);
      force_bounds_.at(fn)->setMax(fmax);
      force_bounds_.at(fn)->releaseContact(!contact_enabled_[fn]);
      force_bounds_.at(fn)->setEnabled(control_mode_ == WPG || !contact_enabled_[fn]);
    }
  }

  // Tasks update (deterministic and allocation-free in the hot path).
  for(auto& kv : feet_)     kv.second->update();
  for(auto& kv : arms_)     kv.second->update();
  for(auto& kv : wrenches_) kv.second->update();
  waist_->update();
  com_->update();
  postural_->update();
  angular_momentum_->update();
}

void IDProblem::setDefaultBounds(QPProblem& qp)
{
  qp.l.setConstant(qp.n(), -kBig());
  qp.u.setConstant(qp.n(),  kBig());
}

/**
 * Add full LS term with diagonal weights:
 *    min || diag(sqrt(w)) (A x - b) ||^2
 *
 * Normal equations:
 *    H += Aᵀ diag(w) A
 *    g += -Aᵀ diag(w) b
 *
 * NOTE: w are *row weights* (not sqrt).
 */
void IDProblem::addLeastSquaresTerm(QPProblem& qp,
                                    const Eigen::MatrixXd& A,
                                    const Eigen::VectorXd& b,
                                    const Eigen::VectorXd& w_diag)
{
  const int m = static_cast<int>(b.size());
  if(m == 0) return;
  if(A.rows() != m) throw std::runtime_error("addLeastSquaresTerm: A/b row mismatch");
  if(A.cols() != qp.n()) throw std::runtime_error("addLeastSquaresTerm: A cols mismatch");
  if(w_diag.size() != m) throw std::runtime_error("addLeastSquaresTerm: w size mismatch");

  // Compute H and g without forming diag(w)
  // H += Σ w_i * a_iᵀ a_i
  // g += -Σ w_i * a_iᵀ b_i
  for(int i = 0; i < m; ++i) {
    const double wi = w_diag(i) * w_diag(i);
    if(wi <= 0.0) continue;
    // rank-1 update: H += wi * aᵀ a
    qp.H.noalias() += wi * (A.row(i).transpose() * A.row(i));
    qp.g.noalias() += (-wi * b(i)) * A.row(i).transpose();
  }
}

void IDProblem::addLeastSquaresRows(QPProblem& qp,
                                    const Eigen::MatrixXd& A,
                                    const Eigen::VectorXd& b,
                                    const Eigen::VectorXd& w_diag,
                                    const int* rows,
                                    int rows_count)
{
  const int m = static_cast<int>(b.size());
  if(m == 0) return;
  if(A.rows() != m) throw std::runtime_error("addLeastSquaresRows: A/b row mismatch");
  if(A.cols() != qp.n()) throw std::runtime_error("addLeastSquaresRows: A cols mismatch");
  if(w_diag.size() != m) throw std::runtime_error("addLeastSquaresRows: w size mismatch");

  for(int i = 0; i < rows_count; ++i) {
    const int ri = rows[i];
    if(ri < 0 || ri >= m) continue;
    const double wi = w_diag(ri) * w_diag(ri);
    if(wi <= 0.0) continue;
    qp.H.noalias() += wi * (A.row(ri).transpose() * A.row(ri));
    qp.g.noalias() += (-wi * b(ri)) * A.row(ri).transpose();
  }
}

void IDProblem::applyConstraintContributions(QPProblem& qp,
                                             const std::vector<std::shared_ptr<IConstraint>>& constraints)
{
  qp.A.setZero();
  qp.lA.setConstant(-kBig());
  qp.uA.setConstant( kBig());

  // 1) Merge bounds contributions (ConstraintBase only)
  for(const auto& c : constraints) {
    if(!c) continue;
    if(!c->enabled()) continue;

    const auto* cb = dynamic_cast<const ConstraintBase*>(c.get());
    if(cb && cb->hasBounds()) {
      if(cb->l().size() != qp.n() || cb->u().size() != qp.n())
        throw std::runtime_error("Constraint bounds size mismatch in " + c->name());

      qp.l = qp.l.cwiseMax(cb->l());
      qp.u = qp.u.cwiseMin(cb->u());
    }
  }

  // 2) Stack linear constraints
  int row = 0;
  for(const auto& c : constraints) {
    if(!c) continue;

    const int mi = c->rows();
    if(mi <= 0) continue;
    if(row + mi > qp.m())
      throw std::runtime_error("Constraint rows exceed preallocated QP rows in " + c->name());

    if(c->cols() != qp.n())
      throw std::runtime_error("Constraint cols mismatch in " + c->name());

    if(c->enabled()) {
      if(c->A().rows() != mi || c->A().cols() != qp.n())
        throw std::runtime_error("Constraint A size mismatch in " + c->name());
      qp.A.block(row, 0, mi, qp.n()) = c->A();
      qp.lA.segment(row, mi) = c->lA();
      qp.uA.segment(row, mi) = c->uA();
    } else {
      qp.A.block(row, 0, mi, qp.n()).setZero();
      qp.lA.segment(row, mi).setConstant(-kBig());
      qp.uA.segment(row, mi).setConstant( kBig());
    }
    row += mi;
  }
}

bool IDProblem::buildQP(QPProblem& qp, double period, const Eigen::VectorXd& measured_velocities)
{
  if(qp.n() != vars_->size() || qp.m() != qp_m_max_)
    throw std::runtime_error("IDProblem::buildQP(): QP workspace not initialized");

  setDefaultBounds(qp);
  const auto& positions = model_->getJointPositions();
  if (!arm_joint_limits_.empty() && measured_velocities.size() != positions.size()) {
    return false;
  }
  const auto& acceleration = vars_->qddotBlock();
  for (const auto& [index, limits] : arm_joint_limits_) {
    const auto column = acceleration.offset + index;
    if (!limits.accelerationBounds(positions(index), measured_velocities(index), period,
                                   qp.l(column), qp.u(column)) ||
        !limits.reserveBrakingMargin(positions(index), measured_velocities(index), period,
                                     qp.l(column), qp.u(column))) {
      return false;
    }
  }

  qp.H.setZero();
  qp.g.setZero();

  // Regularization
  applyBlockRegularization(qp.H, *vars_, foot_names_, regularization_value_);

  if(min_qddot_weight_ > 0.0) {
    const auto& b = vars_->qddotBlock();
    qp.H.block(b.offset, b.offset, b.dim, b.dim).diagonal().array() += min_qddot_weight_;
  }
  if(min_forces_weight_ > 0.0) {
    for(const auto& fn : foot_names_) {
      const auto& b = vars_->contactBlock(fn);
      qp.H.block(b.offset, b.offset, b.dim, b.dim).diagonal().array() += min_forces_weight_;
    }
  }

  const mode_t mode = (control_mode_.load() == EXT) ? EXT : WPG;

  // -------- Tasks -> objective --------

  // Feet: position only (xyz)
  for(const auto& fn : foot_names_) {
    const auto& t = *feet_.at(fn);
    addLeastSquaresRows(qp, t.A(), t.b(), t.wDiag(), kRowsXYZ.data(), static_cast<int>(kRowsXYZ.size()));
  }

  const bool coupled_arm = mode == EXT && has_coupled_reference_;
  const bool use_cartesian_arm = arm_cartesian_active_ && !coupled_arm;
  if (use_cartesian_arm) {
    for (std::size_t arm = 0; arm < ee_names_.size(); ++arm) {
      const auto& t = *arms_.at(ee_names_[arm]);
      if (arm_position_only_[arm]) {
        addLeastSquaresRows(qp, t.A(), t.b(), t.wDiag(), kRowsXYZ.data(), static_cast<int>(kRowsXYZ.size()));
      } else {
        addLeastSquaresTerm(qp, t.A(), t.b(), t.wDiag());
      }
    }
  }

  if (use_cartesian_arm) {
    // Give the Cartesian null space a velocity objective as well as a hard cap.
    constexpr double damping = 7.0;
    for (const auto& entry : arm_joint_limits_) {
      const auto index = entry.first;
      const auto column = acceleration.offset + index;
      qp.H(column, column) += 1.0;
      qp.g(column) += damping * measured_velocities(index);
    }
  }

  if(mode == EXT) {
    // EXT stack: waist full 6D, no CoM
    const auto& w = *waist_;
    addLeastSquaresTerm(qp, w.A(), w.b(), w.wDiag());
  } else {
    // WPG stack: waist/com split
    const auto& w = *waist_;
    const auto& c = *com_;
    if(activate_com_z_) {
      addLeastSquaresRows(qp, w.A(), w.b(), w.wDiag(), kRowsRPY.data(), static_cast<int>(kRowsRPY.size()));
      addLeastSquaresRows(qp, c.A(), c.b(), c.wDiag(), kRowsXYZ.data(), static_cast<int>(kRowsXYZ.size()));
    } else {
      static constexpr std::array<int,4> kRowsWaistZRPY{{2,3,4,5}};
      addLeastSquaresRows(qp, w.A(), w.b(), w.wDiag(),
                          kRowsWaistZRPY.data(), static_cast<int>(kRowsWaistZRPY.size()));
      addLeastSquaresRows(qp, c.A(), c.b(), c.wDiag(), kRowsXY.data(), static_cast<int>(kRowsXY.size()));
    }
  }

  // Wrench tracking (force only)
  for(const auto& fn : foot_names_) {
    const auto& t = *wrenches_.at(fn);
    addLeastSquaresTerm(qp, t.A(), t.b(), t.wDiag());
  }

  // Momentum
  if(activate_angular_momentum_) {
    const auto& t = *angular_momentum_;
    addLeastSquaresTerm(qp, t.A(), t.b(), t.wDiag());
  }

  // Postural (slice: limbs only, exclude floating base)
  if(activate_postural_) {
    const auto& t = *postural_;
    const int n = static_cast<int>(t.b().size());
    if(n > FLOATING_BASE_DOFS) {
      for(int ri = FLOATING_BASE_DOFS; ri < n; ++ri) {
        const double wi = t.wDiag()(ri) * t.wDiag()(ri);
        if(wi <= 0.0) continue;
        qp.H.noalias() += wi * (t.A().row(ri).transpose() * t.A().row(ri));
        qp.g.noalias() += (-wi * t.b()(ri)) * t.A().row(ri).transpose();
      }
    }
  }

  // Track the semantic arm posture through stand-up/down, even if the global
  // postural objective is disabled. Start Cartesian hold only upon ACTIVE.
  if (!activate_postural_ && !use_cartesian_arm) {
    const auto& posture = *postural_;
    for (const auto& entry : arm_joint_limits_) {
      const int row = static_cast<int>(entry.first);
      const auto column = acceleration.offset + entry.first;
      // Preserve arm posture while the base lowers and the feet take the load.
      constexpr double arm_posture_weight = 12.0;
      const double weight = arm_posture_weight * posture.wDiag()(row);
      qp.H(column, column) += weight * weight;
      qp.g(column) -= weight * weight * posture.b()(row);
    }
  }

  // -------- Constraints update + merge --------
  const auto& active_constraints = (mode == EXT) ? constraints_ext_ : constraints_;
  for(const auto& c : active_constraints) {
    if(!c) continue;
    if(!c->enabled()) continue;
    c->update(x_);
  }
  applyConstraintContributions(qp, active_constraints);

  return true;
}

bool IDProblem::solveQP(IQPSolver& solver, const QPProblem& qp, Eigen::VectorXd& x)
{
  const QPSolution sol = solver.solve(qp);
  if(!sol.success) {
    fprintf(stderr, "[WolfController] IDProblem::solveQP ERROR status: %s\n", sol.status.c_str());
    std::cerr << "[IDProblem::solveQP] ERROR status: " << sol.status << std::endl;
    return false;
  }

  if(sol.x.size() != qp.n())
    throw std::runtime_error("IDProblem::solveQP(): solver returned wrong x size");

  x = sol.x;
  return true;
}

bool IDProblem::computeTauFromSolution(const Eigen::VectorXd& x, Eigen::VectorXd& tau)
{
  return vars_->computeTorque(*model_, x, tau, qddot_, contact_wrenches_);
}

bool IDProblem::armJointsClearOfStops(const Eigen::VectorXd& measured_positions) const
{
  constexpr double rearm_clearance = 0.01;
  return std::all_of(arm_joint_limits_.begin(), arm_joint_limits_.end(), [&](const auto& entry) {
    if (static_cast<Eigen::Index>(entry.first) >= measured_positions.size()) return false;
    const auto position = measured_positions(entry.first);
    return position > entry.second.position_min + rearm_clearance &&
           position < entry.second.position_max - rearm_clearance;
  });
}

bool IDProblem::armJointSpeedsSettled(const Eigen::VectorXd& measured_velocities) const
{
  return std::all_of(arm_joint_limits_.begin(), arm_joint_limits_.end(), [&](const auto& entry) {
    return static_cast<Eigen::Index>(entry.first) < measured_velocities.size() &&
           std::abs(measured_velocities(entry.first)) <= entry.second.velocity_max / 4.0;
  });
}

bool IDProblem::checkArmCoastingClearance(const Eigen::VectorXd& measured_velocities, double period)
{
  return !arm_collision_ || arm_collision_->clearsStep(model_->getJointPositions(), measured_velocities,
                                                      arm_coasting_acceleration_, period);
}

bool IDProblem::solve(Eigen::VectorXd& tau)
{
  return solve(tau, nominal_period_);
}

bool IDProblem::solve(Eigen::VectorXd& tau, double period)
{
  return solve(tau, period, model_->getJointVelocities());
}

bool IDProblem::solve(Eigen::VectorXd& tau, double period, const Eigen::VectorXd& measured_velocities)
{
  const ScopedSolverTiming solve_timing(profile_timing_ ? &solve_timing_ : nullptr, period);
  if(!initialized_) {
    fprintf(stderr, "[WolfController] IDProblem::solve ERROR: problem not initialized!\n");
    std::cerr << "[IDProblem::solve] ERROR: problem not initialized!" << std::endl;
    return false;
  }

  update();

  const bool qp_built = buildQP(qp_, period, measured_velocities);
  if(!qp_built) {
    fprintf(stderr, "[WolfController] IDProblem::solve ERROR: buildQP failed!\n");
    std::cerr << "[IDProblem::solve] ERROR: buildQP failed!" << std::endl;
    debugDumpSolveStep(&qp_, nullptr, nullptr, false, false, false);
    return false;
  }

  if(!solver_) {
    fprintf(stderr, "[WolfController] IDProblem::solve ERROR: solver_ is null!\n");
    std::cerr << "[IDProblem::solve] ERROR: solver_ is null!" << std::endl;
    debugDumpSolveStep(&qp_, nullptr, nullptr, true, false, false);
    return false;
  }

  const auto solve_candidate = [&] {
    const ScopedSolverTiming qp_timing(profile_timing_ ? &qp_timing_ : nullptr, period);
    return solveQP(*solver_, qp_, x_);
  };
  if (!solve_candidate()) {
    fprintf(stderr, "[WolfController] IDProblem::solve ERROR: solveQP failed! n=%d m=%d\n", qp_.n(), qp_.m());
    debugDumpSolveStep(&qp_, &x_, nullptr, true, false, false);
    return false;
  }

  if (arm_collision_) {
    const auto& acceleration = vars_->qddotBlock();
    const auto clears_step = [&] {
      return arm_collision_->clearsStep(model_->getJointPositions(), measured_velocities,
                                        x_.segment(acceleration.offset, acceleration.dim), period);
    };
    if (!clears_step()) {
      if (!arm_cartesian_active_ || (control_mode_ == EXT && has_coupled_reference_)) return false;
      for (auto& arm : arms_) static_cast<CartesianImpl&>(*arm.second).latchArmHold();
      update();
      if (!buildQP(qp_, period, measured_velocities) || !solve_candidate() || !clears_step()) {
        fprintf(stderr, "[WolfController] No collision-free arm step from the measured state\n");
        return false;
      }
    }
  }

  if (profile_timing_) {
    profile_constraint_values_.noalias() = qp_.A * x_;
    max_profile_box_violation_ = std::max({max_profile_box_violation_, (qp_.l - x_).maxCoeff(),
                                          (x_ - qp_.u).maxCoeff()});
    max_profile_row_violation_ = std::max({max_profile_row_violation_,
                                          (qp_.lA - profile_constraint_values_).maxCoeff(),
                                          (profile_constraint_values_ - qp_.uA).maxCoeff()});
  }

  const bool torque_ok = computeTauFromSolution(x_, tau);
  if(!torque_ok) {
    fprintf(stderr, "[WolfController] IDProblem::solve ERROR: computeTauFromSolution failed!\n");
    std::cerr << "[IDProblem::solve] ERROR: computeTauFromSolution failed!" << std::endl;
    const_cast<IDProblem*>(this)->debug_enabled_ = true;
    debugDumpSolveStep(&qp_, &x_, &tau, true, true, torque_ok);
  }

  return torque_ok;
}

const std::vector<Eigen::Vector6d>& IDProblem::getContactWrenches() const
{
  return contact_wrenches_;
}

const Eigen::VectorXd& IDProblem::getJointAccelerations() const
{
  return qddot_;
}

// -----------------------------------------------------------------------------
// Debug helpers
// -----------------------------------------------------------------------------
void IDProblem::debugPrintVecStats(const std::string& name, const Eigen::VectorXd& v)
{
  if(v.size() == 0) { std::cout << "[DBG] " << name << ": <empty>\n"; return; }
  const double n = v.norm();
  const double minv = v.minCoeff();
  const double maxv = v.maxCoeff();
  std::cout << "[DBG] " << name << " size=" << v.size() << " norm=" << n
            << " min=" << minv << " max=" << maxv << "\n";
}

void IDProblem::debugPrintMatStats(const std::string& name, const Eigen::MatrixXd& M)
{
  if(M.size() == 0) { std::cout << "[DBG] " << name << ": <empty>\n"; return; }
  const double fro = M.norm();
  std::cout << "[DBG] " << name << " rows=" << M.rows() << " cols=" << M.cols()
            << " fro_norm=" << fro << "\n";
}

void IDProblem::debugPrintBoundsStats(const std::string& name, const Eigen::VectorXd& l, const Eigen::VectorXd& u)
{
  if(l.size() == 0 || u.size() == 0) { std::cout << "[DBG] " << name << ": <empty bounds>\n"; return; }
  int bad = 0;
  for(int i = 0; i < l.size(); ++i) if(l(i) > u(i)) bad++;
  std::cout << "[DBG] " << name << " bounds size=" << l.size()
            << " l[min,max]=[" << l.minCoeff() << ", " << l.maxCoeff() << "]"
            << " u[min,max]=[" << u.minCoeff() << ", " << u.maxCoeff() << "]"
            << " inversions(l>u)=" << bad << "\n";
}

void IDProblem::debugDumpSolveStep(const QPProblem* qp,
                                  const Eigen::VectorXd* x,
                                  const Eigen::VectorXd* tau,
                                  bool qp_built,
                                  bool qp_solved,
                                  bool torque_ok) const
{
  if(!debug_enabled_) return;

  std::cout << "\n==================== IDProblem DEBUG DUMP ====================\n";
  std::cout << std::boolalpha
            << "[DBG] qp_built=" << qp_built
            << " qp_solved=" << qp_solved
            << " torque_ok=" << torque_ok << "\n";

  // State
  if(debug_mask_ & DBG_STATE) {
    Eigen::VectorXd q(model_->getJointNum()), qd(model_->getJointNum());
    q.setZero(); qd.setZero();
    const bool okq = model_->getJointPosition(q);
    const bool okd = model_->getJointVelocity(qd);
    std::cout << "[DBG] state: getJointPosition=" << okq << " getJointVelocity=" << okd << "\n";
    if(okq) debugPrintVecStats("q", q);
    if(okd) debugPrintVecStats("qd", qd);
    std::cout << "[DBG] regularization_value="<<regularization_value_<<"\n";
    std::cout << "[DBG] min_forces_weight="<<min_forces_weight_<<"\n";
    std::cout << "[DBG] min_qddot_weight="<<min_qddot_weight_<<"\n";
  }

  // QP
  if((debug_mask_ & DBG_QP_BOUNDS) && qp) {
    std::cout << "[DBG] QP: n=" << qp->n() << " m=" << qp->m() << "\n";
    debugPrintMatStats("H", qp->H);
    debugPrintVecStats("g", qp->g);
    debugPrintBoundsStats("var_bounds(l/u)", qp->l, qp->u);
    if(qp->A.rows() > 0) {
      debugPrintMatStats("A", qp->A);
      debugPrintBoundsStats("lin_bounds(lA/uA)", qp->lA, qp->uA);
    } else {
      std::cout << "[DBG] linear constraints: none\n";
    }
  }

  // Solution x blocks
  if((debug_mask_ & DBG_SOLUTION) && x && vars_) {
    debugPrintVecStats("x", *x);
    try {
      const auto& qb = vars_->qddotBlock();
      if(qb.dim > 0 && qb.offset + qb.dim <= x->size()) {
        const Eigen::VectorXd x_qdd = x->segment(qb.offset, qb.dim);
        debugPrintVecStats("x[qddot_block]", x_qdd);
        if(x_qdd.size() >= 6) std::cout << "[DBG] qddot_base = " << x_qdd.head<6>().transpose() << "\n";
      }
      for(const auto& fn : foot_names_) {
        const auto& cb = vars_->contactBlock(fn);
        if(cb.dim > 0 && cb.offset + cb.dim <= x->size()) {
          const Eigen::VectorXd x_f = x->segment(cb.offset, cb.dim);
          debugPrintVecStats("x[contact:" + fn + "]", x_f);
        }
      }
    } catch(...) {
      std::cout << "[DBG] (note) could not print x blocks (vars_ API mismatch)\n";
    }
  }

  // Tau
  if((debug_mask_ & DBG_TAU) && tau) {
    debugPrintVecStats("tau", *tau);
    const int N = std::min<int>(tau->size(), 16);
    std::cout << "[DBG] tau head(" << N << ") = " << tau->head(N).transpose() << "\n";
  }

  // Contacts
  if(debug_mask_ & DBG_CONTACTS) {
    if(!contact_wrenches_.empty()) {
      double fz_sum = 0.0;
      for(size_t i = 0; i < contact_wrenches_.size(); ++i) {
        const auto& w = contact_wrenches_[i];
        const double fx = w(0), fy = w(1), fz = w(2);
        fz_sum += fz;
        std::cout << "[DBG] wrench[" << i << "] fx=" << fx << " fy=" << fy << " fz=" << fz
                  << " |f|=" << w.head<3>().norm() << "\n";
      }
      const double weight = model_->getMass() * GRAVITY;
      std::cout << "[DBG] fz_sum=" << fz_sum << " vs weight=" << weight
                << " ratio=" << (weight > 1e-9 ? (fz_sum / weight) : 0.0) << "\n";
    } else {
      std::cout << "[DBG] contact_wrenches_: empty\n";
    }
  }

  // Tasks snapshot
  if(debug_mask_ & DBG_TASKS) {
    auto print_task = [&](const std::string& name, const auto& task) {
      std::cout << "[DBG] task: " << name << "\n";
      debugPrintMatStats(" A", task.A());
      debugPrintVecStats(" b", task.b());
      debugPrintVecStats(" wDiag", task.wDiag());

      // gains if present
      try {
        const auto Kp = task.getKp();
        const auto Kd = task.getKd();
        if(Kp.size() > 0) std::cout << "[DBG] Kp diag=" << Kp.diagonal().transpose() << "\n";
        if(Kd.size() > 0) std::cout << "[DBG] Kd diag=" << Kd.diagonal().transpose() << "\n";
      } catch(...) {}
    };

    try {
      for(const auto& kv : feet_)     print_task("foot:" + kv.first, *kv.second);
      for(const auto& kv : arms_)     print_task("arm:"  + kv.first, *kv.second);
      for(const auto& kv : wrenches_) print_task("wrench:" + kv.first, *kv.second);
      print_task("waist", *waist_);
      print_task("com", *com_);
      print_task("postural", *postural_);
      print_task("angular_momentum", *angular_momentum_);
    } catch(...) {
      std::cout << "[DBG] (note) task snapshot failed\n";
    }
  }

  if((debug_mask_ & DBG_CONSTRAINTS) && qp) {
    std::cout << "[DBG] constraints list (" << constraints_.size() << ")\n";
    for(const auto& c : constraints_) {
      if(!c) continue;
      std::cout << "[DBG] c=" << c->name()
                << " enabled=" << c->enabled()
                << " rows=" << c->rows()
                << " cols=" << c->cols() << "\n";
    }
  }

  std::cout << "=============================================================\n\n";
}

} // namespace wolf_wbid
