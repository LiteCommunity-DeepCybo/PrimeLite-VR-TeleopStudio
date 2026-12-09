// MoveIt owns the model, FK, Jacobian and official KDL inverse-kinematics solver.
// This binding maps joint ordering and bounds/validates continuous tracking steps.
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <moveit/kinematics_base/kinematics_base.hpp>
#include <moveit/kdl_kinematics_plugin/chainiksolver_vel_mimic_svd.hpp>
#include <kdl/chainiksolvervel_wdls.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>
#include <unistd.h>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include "lite_ik_node/differential_ik.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_set>
#include <vector>

namespace py = pybind11;

namespace
{
// Keep Python's NumPy ABI entirely outside this extension. ROS distributes
// pybind11 independently of a user's NumPy version; Eigen's NumPy caster from
// older pybind11 versions can crash with NumPy 2. All binding arguments/results
// therefore cross the Python boundary as ordinary lists of Python floats.
Eigen::VectorXd vector_from_list(const std::vector<double>& values)
{
  Eigen::VectorXd result(values.size());
  for (std::size_t index = 0; index < values.size(); ++index)
    result[index] = values[index];
  return result;
}

Eigen::Matrix4d transform_from_list(const std::vector<std::vector<double>>& values)
{
  if (values.size() != 4)
    throw std::invalid_argument("target must be a 4 x 4 matrix");
  Eigen::Matrix4d result;
  for (std::size_t row = 0; row < 4; ++row)
  {
    if (values[row].size() != 4)
      throw std::invalid_argument("target must be a 4 x 4 matrix");
    for (std::size_t column = 0; column < 4; ++column)
      result(row, column) = values[row][column];
  }
  return result;
}

std::vector<double> vector_to_list(const Eigen::VectorXd& values)
{
  std::vector<double> result(values.size());
  for (Eigen::Index index = 0; index < values.size(); ++index)
    result[index] = values[index];
  return result;
}

template <typename Derived>
std::vector<std::vector<double>> matrix_to_list(const Eigen::MatrixBase<Derived>& values)
{
  std::vector<std::vector<double>> result(
      values.rows(), std::vector<double>(values.cols()));
  for (Eigen::Index row = 0; row < values.rows(); ++row)
    for (Eigen::Index column = 0; column < values.cols(); ++column)
      result[row][column] = values(row, column);
  return result;
}

std::string xml_escape(const std::string& value)
{
  std::string result;
  for (char character : value)
  {
    switch (character)
    {
      case '&': result += "&amp;"; break;
      case '<': result += "&lt;"; break;
      case '>': result += "&gt;"; break;
      case '"': result += "&quot;"; break;
      case '\'': result += "&apos;"; break;
      default: result += character;
    }
  }
  return result;
}

std::pair<double, double> pose_error(const Eigen::Matrix4d& desired,
                                    const Eigen::Matrix4d& actual)
{
  return {(desired.block<3, 1>(0, 3) - actual.block<3, 1>(0, 3)).norm(),
          Eigen::AngleAxisd(desired.block<3, 3>(0, 0) *
                            actual.block<3, 3>(0, 0).transpose()).angle()};
}

class NativeChain
{
public:
  NativeChain(const std::string& xml, const std::string& base, const std::string& tip,
              const std::vector<std::string>& names)
    : names_(names), base_(base), tip_(tip)
  {
    if (names.empty() || std::unordered_set<std::string>(names.begin(), names.end()).size()
                           != names.size())
      throw std::invalid_argument("joint names must be nonempty and unique");
    urdf_ = urdf::parseURDF(xml);
    if (!urdf_ || !urdf_->getRoot() || urdf_->getRoot()->name != base)
      throw std::invalid_argument("URDF must be a valid chain rooted at base_link");
    srdf_ = std::make_shared<srdf::Model>();
    const std::string semantic = "<robot name=\"" + xml_escape(urdf_->getName()) +
        "\"><group name=\"lite_chain\"><chain base_link=\"" + xml_escape(base) +
        "\" tip_link=\"" + xml_escape(tip) + "\"/></group></robot>";
    if (!srdf_->initString(*urdf_, semantic))
      throw std::invalid_argument("cannot create the MoveIt SRDF chain group");
    model_ = std::make_shared<moveit::core::RobotModel>(urdf_, srdf_);
    group_ = model_->getJointModelGroup("lite_chain");
    if (!group_ || !group_->isChain() || group_->getVariableCount() != names.size())
      throw std::invalid_argument("MoveIt group must contain exactly the supplied chain joints");
    if (!model_->getLinkModel(tip))
      throw std::invalid_argument("tip_link is not present in the MoveIt model");

    lower_.resize(names.size());
    upper_.resize(names.size());
    const auto& variables = group_->getVariableNames();
    for (std::size_t index = 0; index < names.size(); ++index)
    {
      const auto* joint = model_->getJointModel(names[index]);
      if (!joint || joint->getVariableCount() != 1 || joint->getMimic())
        throw std::invalid_argument("each supplied joint must be an independent scalar joint");
      const auto& variable = joint->getVariableNames().front();
      auto found = std::find(variables.begin(), variables.end(), variable);
      if (found == variables.end())
        throw std::invalid_argument("supplied joint is outside the MoveIt chain group");
      caller_to_group_.push_back(std::distance(variables.begin(), found));
      const auto& bounds = model_->getVariableBounds(variable);
      if (!bounds.position_bounded_ || !std::isfinite(bounds.min_position_) ||
          !std::isfinite(bounds.max_position_) || bounds.min_position_ > bounds.max_position_)
        throw std::invalid_argument("every joint requires finite URDF position limits");
      lower_[index] = bounds.min_position_;
      upper_[index] = bounds.max_position_;
    }

    // This private context never initializes or shuts down Python's ROS context,
    // installs signal handlers, or spins an executor. The KDL plugin only needs
    // the node for standard MoveIt solver parameters and its system clock.
    context_ = std::make_shared<rclcpp::Context>();
    rclcpp::InitOptions init_options;
    init_options.auto_initialize_logging(false);
    context_->init(0, nullptr, init_options);
    rclcpp::NodeOptions options;
    options.context(context_).use_global_arguments(false).enable_rosout(false)
        .start_parameter_services(false).start_parameter_event_publisher(false);
    static std::atomic<unsigned long> next_node{0};
    node_ = std::make_shared<rclcpp::Node>(
        "_lite_moveit_backend_" + std::to_string(::getpid()) + "_" +
        std::to_string(next_node.fetch_add(1)), options);
    loader_ = std::make_unique<pluginlib::ClassLoader<kinematics::KinematicsBase>>(
        "moveit_core", "kinematics::KinematicsBase");
    solver_ = loader_->createSharedInstance("kdl_kinematics_plugin/KDLKinematicsPlugin");
    ik_supported_ = solver_->initialize(node_, *model_, group_->getName(), base, {tip}, 0.005);
    if (ik_supported_)
    {
      const auto& solver_names = solver_->getJointNames();
      if (solver_names.size() != names.size())
        throw std::runtime_error("KDL solver joint count does not match the MoveIt group");
      for (const auto& name : solver_names)
      {
        auto found = std::find(names.begin(), names.end(), name);
        if (found == names.end())
          throw std::runtime_error("KDL solver returned an unknown joint name");
        solver_to_caller_.push_back(std::distance(names.begin(), found));
      }
      // The public MoveIt KDL velocity kernel has no pose-solver wiggle or
      // random restart. Its chain and mimic map references live in this object.
      KDL::Tree tree;
      if (!kdl_parser::treeFromUrdfModel(*urdf_, tree) ||
          !tree.getChain(base, tip, tracking_chain_))
        throw std::runtime_error("Cannot build the official MoveIt KDL tracking chain");
      std::vector<std::string> moving;
      for (const auto& segment : tracking_chain_.segments)
        if (segment.getJoint().getType() != KDL::Joint::None)
          moving.push_back(segment.getJoint().getName());
      if (moving != solver_names)
        throw std::runtime_error("MoveIt velocity chain has an unexpected joint order");
      for (std::size_t index = 0; index < moving.size(); ++index)
      {
        kdl_kinematics_plugin::JointMimic joint;
        joint.reset(index);
        joint.joint_name = moving[index];
        joint.active = true;
        tracking_mimic_.push_back(joint);
      }
      tracking_velocity_ = std::make_unique<KDL::ChainIkSolverVelMimicSVD>(
          tracking_chain_, tracking_mimic_, false);
      // KDL's official weighted damped kernel removes the hard singular-value
      // on/off transition that made redundant elbows reverse near singularity.
      // Its implementation needs at least six columns. Small generic chains
      // retain MoveIt's official SVD kernel, with the same bounded allocation.
      if (names_.size() >= 6)
      {
        tracking_damped_ = std::make_unique<KDL::ChainIkSolverVel_wdls>(tracking_chain_);
        tracking_damped_->setLambda(0.03);
        Eigen::Matrix<double, 6, 6> weights = Eigen::Matrix<double, 6, 6>::Identity();
        weights.bottomRightCorner<3, 3>() *= 0.1;
        tracking_damped_->setWeightTS(weights);
      }
    }
    // An unsupported low-DOF IK group still has valid MoveIt FK/Jacobians.
    // solve() reports failure instead of silently installing an alternate solver.
  }

  ~NativeChain()
  {
    // A plugin instance must disappear before its class loader, and every ROS
    // entity before the context. No process-global shutdown is performed.
    tracking_velocity_.reset();
    tracking_damped_.reset();
    solver_.reset();
    loader_.reset();
    node_.reset();
    if (context_ && context_->is_valid())
      context_->shutdown("MoveIt chain destroyed");
  }

  Eigen::VectorXd lower() const { return lower_; }
  Eigen::VectorXd upper() const { return upper_; }
  bool ik_supported() const { return ik_supported_; }
  std::string tracking_kernel() const
  {
    return tracking_damped_ ? "orocos_kdl_wdls" : "moveit_kdl_svd";
  }

  Eigen::Matrix4d forward(const Eigen::VectorXd& q) const
  {
    validate_q(q);
    moveit::core::RobotState state(model_);
    set_state(state, q);
    return state.getGlobalLinkTransform(base_).inverse().matrix() *
           state.getGlobalLinkTransform(tip_).matrix();
  }

  Eigen::MatrixXd jacobian(const Eigen::VectorXd& q) const
  {
    validate_q(q);
    moveit::core::RobotState state(model_);
    set_state(state, q);
    Eigen::MatrixXd group_jacobian;
    if (!state.getJacobian(group_, model_->getLinkModel(tip_), Eigen::Vector3d::Zero(),
                           group_jacobian))
      throw std::runtime_error("MoveIt could not compute this chain Jacobian");
    // RobotState reports the Jacobian in the parent frame of the group's first
    // joint. Rotate both velocity blocks to the requested base frame, including
    // a fixed mount rotation before the first moving joint.
    Eigen::Matrix3d rotation = state.getGlobalLinkTransform(base_).rotation().transpose();
    const auto* parent = group_->getJointModels().front()->getParentLinkModel();
    if (parent)
      rotation *= state.getGlobalLinkTransform(parent).rotation();
    Eigen::MatrixXd result(6, names_.size());
    for (std::size_t index = 0; index < names_.size(); ++index)
    {
      result.block<3, 1>(0, index) =
          rotation * group_jacobian.block<3, 1>(0, caller_to_group_[index]);
      result.block<3, 1>(3, index) =
          rotation * group_jacobian.block<3, 1>(3, caller_to_group_[index]);
    }
    return result;
  }

  std::tuple<Eigen::VectorXd, bool, double, double> solve(
      const Eigen::Matrix4d& target, const Eigen::VectorXd& seed, double timeout,
      double consistency_limit, double position_tolerance, double orientation_tolerance)
  {
    validate_q(seed);
    if (!target.allFinite() ||
        !target.row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1), 1e-8) ||
        !(target.block<3, 3>(0, 0).transpose() * target.block<3, 3>(0, 0))
             .isApprox(Eigen::Matrix3d::Identity(), 1e-6) ||
        std::abs(target.block<3, 3>(0, 0).determinant() - 1.0) > 1e-6)
      throw std::invalid_argument("target must be a finite proper rigid transform");
    if (!std::isfinite(timeout) || timeout <= 0 || timeout > 0.1 ||
        !std::isfinite(consistency_limit) || consistency_limit < 0 ||
        !std::isfinite(position_tolerance) || position_tolerance <= 0 ||
        !std::isfinite(orientation_tolerance) || orientation_tolerance <= 0)
      throw std::invalid_argument("invalid IK timeout, consistency limit, or tolerances");
    const auto seed_error = pose_error(target, forward(seed));
    // Acceptance tolerances validate a computed candidate; they are not a
    // tracking dead zone. Only numerically identical poses may skip the solver.
    if (seed_error.first <= std::min(position_tolerance, 1e-9) &&
        seed_error.second <= std::min(orientation_tolerance, 1e-9))
      return {seed, true, seed_error.first, seed_error.second};
    if (!ik_supported_)
      return {seed, false, seed_error.first, seed_error.second};

    std::vector<double> solver_seed(names_.size());
    for (std::size_t index = 0; index < names_.size(); ++index)
      solver_seed[index] = seed[solver_to_caller_[index]];
    std::vector<double> consistency;
    if (consistency_limit > 0)
      consistency.assign(names_.size(), consistency_limit);
    Eigen::Quaterniond orientation(target.block<3, 3>(0, 0));
    geometry_msgs::msg::Pose pose;
    pose.position.x = target(0, 3);
    pose.position.y = target(1, 3);
    pose.position.z = target(2, 3);
    pose.orientation.x = orientation.x();
    pose.orientation.y = orientation.y();
    pose.orientation.z = orientation.z();
    pose.orientation.w = orientation.w();
    std::vector<double> solution;
    moveit_msgs::msg::MoveItErrorCodes error;
    kinematics::KinematicsQueryOptions query_options;
    query_options.return_approximate_solution = true;
    // KDL's internal epsilon is stricter than this caller's declared pose
    // tolerances. Permit its official approximate-result path, accepting each
    // candidate only after independent MoveIt FK, bounds and seed-window checks.
    // Rejected candidates remain NO_IK_SOLUTION so the plugin can keep searching.
    const kinematics::KinematicsBase::IKCallbackFn accept_candidate =
        [&](const geometry_msgs::msg::Pose&, const std::vector<double>& candidate,
            moveit_msgs::msg::MoveItErrorCodes& candidate_error)
        {
          Eigen::VectorXd candidate_q;
          std::pair<double, double> residual;
          candidate_error.val = checked_solution(
              candidate, seed, target, consistency_limit, position_tolerance,
              orientation_tolerance, candidate_q, residual)
              ? moveit_msgs::msg::MoveItErrorCodes::SUCCESS
              : moveit_msgs::msg::MoveItErrorCodes::NO_IK_SOLUTION;
        };
    // The official plugin contains the IK implementation and its bounded
    // search. The mutex protects its mutable RNG/internal RobotState if native
    // calls originate from different Python executor threads.
    bool solved;
    {
      std::lock_guard<std::mutex> guard(solver_mutex_);
      solved = solver_->searchPositionIK(
          pose, solver_seed, timeout, consistency, solution, accept_candidate, error,
          query_options);
    }
    if (!solved || error.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS ||
        solution.size() != names_.size())
      return {seed, false, seed_error.first, seed_error.second};
    Eigen::VectorXd q;
    std::pair<double, double> final_error;
    if (!checked_solution(solution, seed, target, consistency_limit, position_tolerance,
                          orientation_tolerance, q, final_error))
      return {seed, false, seed_error.first, seed_error.second};
    return {q, true, final_error.first, final_error.second};
  }

  using TrackingResult = std::tuple<Eigen::VectorXd, bool, double, double, double, double, std::string>;

  TrackingResult track_lite(const Eigen::Matrix4d& target, const Eigen::VectorXd& seed,
                            double max_joint_step, double consistency_limit,
                            const Eigen::VectorXd& posture_reference, double posture_weight,
                            const Eigen::VectorXd& posture_joint_weights)
  {
    std::lock_guard<std::mutex> call_guard(track_call_mutex_);
    validate_q(seed);
    if (!target.allFinite() ||
        !target.row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1), 1e-8) ||
        !(target.block<3, 3>(0, 0).transpose() * target.block<3, 3>(0, 0))
             .isApprox(Eigen::Matrix3d::Identity(), 1e-6) ||
        std::abs(target.block<3, 3>(0, 0).determinant() - 1.0) > 1e-6 ||
        !std::isfinite(max_joint_step) || max_joint_step <= 0 ||
        !std::isfinite(consistency_limit) || consistency_limit <= 0 ||
        max_joint_step > consistency_limit || !std::isfinite(posture_weight) ||
        posture_weight < 0 || posture_weight > 1)
      throw std::invalid_argument("track_lite requires a rigid target and valid step bounds");
    if (posture_reference.size() == 0 && posture_joint_weights.size() != 0)
      throw std::invalid_argument("posture weights require a posture_reference");
    Eigen::VectorXd posture_weights = Eigen::VectorXd::Ones(names_.size());
    if (posture_reference.size() != 0)
    {
      validate_q(posture_reference);
      if (posture_joint_weights.size() != 0)
      {
        if (posture_joint_weights.size() != static_cast<Eigen::Index>(names_.size()) ||
            !posture_joint_weights.allFinite() || (posture_joint_weights.array() < 0).any() ||
            (posture_joint_weights.array() > 1).any())
          throw std::invalid_argument(
              "posture_joint_weights must have one value in [0, 1] per joint");
        posture_weights = posture_joint_weights;
      }
    }

    const auto initial = pose_error(target, forward(seed));
    const auto cost = [](const std::pair<double, double>& error)
        { return error.first * error.first + 0.01 * error.second * error.second; };
    const double before = cost(initial);
    const auto apply_posture = [&](const TrackingResult& primary) -> TrackingResult {
      if (posture_reference.size() == 0 || posture_weight == 0 ||
          posture_weights.isZero(0) || std::get<6>(primary) == "invalid_candidate")
        return primary;
      const auto posture_cost = [&](const Eigen::VectorXd& q) {
        return posture_weights.cwiseProduct(q - posture_reference).squaredNorm();
      };
      const double initial_posture_cost = posture_cost(seed);
      if (initial_posture_cost <= 1e-8)
        return primary;

      // Preserve Lite differential IK as the Cartesian primary. The PICO/Quest
      // shoulder preference is projected with the current Jacobian only into
      // its damped null space; FK below bounds any numerical TCP leakage.
      const Eigen::VectorXd base = std::get<0>(primary);
      const Eigen::MatrixXd jac = jacobian(base);
      if (jac.rows() != 6 || jac.cols() != base.size() || !jac.allFinite())
        return primary;
      Eigen::VectorXd minimum_step = (lower_ - base).cwiseMax(
          (seed.array() - max_joint_step - base.array()).matrix());
      Eigen::VectorXd maximum_step = (upper_ - base).cwiseMin(
          (seed.array() + max_joint_step - base.array()).matrix());
      for (Eigen::Index index = 0; index < base.size(); ++index)
      {
        if (std::abs(minimum_step[index]) <= 1e-10) minimum_step[index] = 0;
        if (std::abs(maximum_step[index]) <= 1e-10) maximum_step[index] = 0;
      }
      const Eigen::VectorXd preference =
          (posture_weight * posture_weights.cwiseProduct(posture_weights)
              .cwiseProduct(posture_reference - base))
              .cwiseMax(-max_joint_step).cwiseMin(max_joint_step);
      Eigen::VectorXd free = Eigen::VectorXd::Ones(base.size());
      Eigen::VectorXd delta = Eigen::VectorXd::Zero(base.size());
      for (Eigen::Index pass = 0; pass <= base.size(); ++pass)
      {
        if (free.isZero(0)) break;
        const Eigen::VectorXd desired = preference.cwiseProduct(free);
        const Eigen::MatrixXd free_jac = jac * free.asDiagonal();
        const Eigen::VectorXd motion = jac * desired;
        const double damping = 1e-6 * std::max(1.0, free_jac.norm());
        Eigen::Matrix<double, 6, 6> normal = free_jac * free_jac.transpose();
        normal.diagonal().array() += damping * damping;
        const Eigen::VectorXd task = normal.ldlt().solve(motion);
        if (!task.allFinite()) return primary;
        delta = desired - free.asDiagonal() * jac.transpose() * task;
        bool changed = false;
        for (Eigen::Index index = 0; index < base.size(); ++index)
        {
          if (free[index] > 0 && ((minimum_step[index] == 0 && delta[index] < 0) ||
                                  (maximum_step[index] == 0 && delta[index] > 0)))
          {
            free[index] = 0;
            changed = true;
          }
        }
        if (!changed) break;
      }
      double ratio = 1;
      for (Eigen::Index index = 0; index < base.size(); ++index)
      {
        if (delta[index] > 0)
          ratio = std::min(ratio, maximum_step[index] / delta[index]);
        else if (delta[index] < 0)
          ratio = std::min(ratio, minimum_step[index] / delta[index]);
      }
      delta *= std::max(0.0, ratio);

      const double primary_posture_cost = posture_cost(base);
      const double primary_pe = std::get<2>(primary), primary_oe = std::get<3>(primary);
      const double allowed_pe = primary_pe > 2e-4 ? primary_pe + 2e-4 : 2e-4;
      const double allowed_oe = primary_oe > 2e-3 ? primary_oe + 2e-3 : 2e-3;
      TrackingResult best = primary;
      double best_posture_cost = primary_posture_cost;
      for (int attempt = 0; attempt < 8; ++attempt)
      {
        const Eigen::VectorXd q = (base + delta).cwiseMax(lower_).cwiseMin(upper_);
        const auto residual = pose_error(target, forward(q));
        const double after = cost(residual);
        const double posture_after = posture_cost(q);
        const bool pose_progress = after < before * (1.0 - 1e-12);
        const bool settled_posture_progress = initial.first <= 2e-4 && initial.second <= 2e-3 &&
            residual.first <= 2e-4 && residual.second <= 2e-3 &&
            posture_after < initial_posture_cost * (1.0 - 1e-10);
        if ((q - seed).cwiseAbs().maxCoeff() <= max_joint_step + 1e-12 &&
            residual.first <= allowed_pe && residual.second <= allowed_oe &&
            posture_after < best_posture_cost * (1.0 - 1e-10) &&
            (pose_progress || settled_posture_progress))
        {
          best = {q, true, residual.first, residual.second, before, after,
                  pose_progress ? "lite_differential" : "posture"};
          best_posture_cost = posture_after;
        }
        delta *= 0.5;
      }
      if (std::get<6>(best) == "at_target")
        return {seed, true, initial.first, initial.second, before, before, "posture_limited"};
      return best;
    };
    if (initial.first <= 1e-8 && initial.second <= 1e-7)
      return apply_posture(
          {seed, true, initial.first, initial.second, before, before, "at_target"});

    namespace lite = lite_move_controller;
    lite::JointLimits limits;
    limits.position_min = vector_to_list(lower_);
    limits.position_max = vector_to_list(upper_);
    const auto count = names_.size();
    limits.velocity_max.assign(count, 3.0);
    limits.torque_max.assign(count, 1.0);
    limits.stiffness_max.assign(count, 1.0);
    limits.damping_max.assign(count, 1.0);
    lite::DiffIkConfig config;
    config.lambda = 0.04;
    config.k_null = 0.4;
    config.control_dt = 0.01;
    config.max_step_rad = std::min(0.03, max_joint_step);
    config.max_joint_vel = config.max_step_rad / config.control_dt;
    config.max_iterations = 12;
    // VR accepts a useful partial step. A millimetre convergence threshold
    // would turn sub-millimetre hand motion into a dead zone.
    config.residual_pos_m = 1e-9;
    config.residual_rot_rad = 1e-9;
    config.limit_margin_rad = 0.015;
    for (Eigen::Index index = 0; index < lower_.size(); ++index)
      config.limit_margin_rad = std::min(
          config.limit_margin_rad, 0.25 * (upper_[index] - lower_[index]));

    lite::DifferentialIkSolver solver;
    if (!solver.configure(config, limits, count))
      throw std::runtime_error("Lite differential IK limits are invalid");
    const auto fk_callback = [this](const std::vector<double>& q,
                                    lite::Vec3& p, lite::Vec3& r) {
      const Eigen::Matrix4d pose = forward(vector_from_list(q));
      const Eigen::AngleAxisd angle(pose.block<3, 3>(0, 0));
      const Eigen::Vector3d rotvec = angle.angle() * angle.axis();
      for (int i = 0; i < 3; ++i) {
        p[i] = pose(i, 3);
        r[i] = rotvec[i];
      }
      return true;
    };
    const auto jacobian_callback = [this](const std::vector<bool>& locked) {
      return [this, locked](const std::vector<double>& q, lite::Jacobian& out) {
        const Eigen::MatrixXd jac = jacobian(vector_from_list(q));
        if (jac.rows() != 6 || jac.cols() != static_cast<Eigen::Index>(names_.size()) ||
            !jac.allFinite()) return false;
        out.resize(6, names_.size());
        for (Eigen::Index row = 0; row < jac.rows(); ++row)
          for (Eigen::Index col = 0; col < jac.cols(); ++col)
            out.at(row, col) = (locked.empty() || !locked[col]) ? jac(row, col) : 0.0;
        return true;
      };
    };
    solver.setKinematics(fk_callback, jacobian_callback({}));
    const Eigen::AngleAxisd angle(target.block<3, 3>(0, 0));
    const Eigen::Vector3d rotvec = angle.angle() * angle.axis();
    const lite::Vec3 position{target(0, 3), target(1, 3), target(2, 3)};
    const lite::Vec3 rotation{rotvec[0], rotvec[1], rotvec[2]};
    const auto accept_step = [&](const lite::DiffIkResult& result)
        -> std::optional<TrackingResult> {
      if (result.joints.size() != count) return std::nullopt;
      Eigen::VectorXd delta = vector_from_list(result.joints) - seed;
      if (delta.allFinite() && delta.cwiseAbs().maxCoeff() > 1e-12) {
        delta *= std::min(1.0, max_joint_step / delta.cwiseAbs().maxCoeff());
        for (int attempt = 0; attempt < 12; ++attempt) {
          const Eigen::VectorXd candidate =
              (seed + delta).cwiseMax(lower_).cwiseMin(upper_);
          if ((candidate - seed).cwiseAbs().maxCoeff() <= max_joint_step + 1e-12) {
            const auto error = pose_error(target, forward(candidate));
            const double after = cost(error);
            if (std::isfinite(after) && after < before * (1.0 - 1e-12))
              return TrackingResult{candidate, true, error.first, error.second, before,
                                    after, "lite_differential"};
          }
          delta *= 0.5;
        }
      }
      return std::nullopt;
    };
    if (auto step = accept_step(solver.solve(position, rotation, vector_to_list(seed))))
      return apply_posture(*step);
    // The multi-iteration Lite result can point away from a useful local step
    // near a joint limit. Retry one local differential step with the secondary
    // centering task disabled and rotation scaled to the acceptance metric.
    // This is still the Lite solver, with the same FK/Jacobian and joint bounds.
    std::vector<bool> locked(count, false);
    for (std::size_t index = 0; index < count; ++index)
      locked[index] = seed[index] <= lower_[index] + 1e-10 ||
                      seed[index] >= upper_[index] - 1e-10;
    const bool at_boundary =
        std::any_of(locked.begin(), locked.end(), [](bool value) { return value; });
    lite::DiffIkConfig recovery_config = config;
    recovery_config.max_iterations = 1;
    recovery_config.k_null = 0.0;
    recovery_config.kp_rot = at_boundary ? 0.1 : 0.01;
    // A seed inside the primary 15 mrad margin must not be pushed outward
    // merely by recovery's clamp. That forced motion can increase TCP error
    // and reject an otherwise useful local step. The URDF bounds still apply.
    recovery_config.limit_margin_rad = 0.0;
    lite::DifferentialIkSolver recovery_solver = solver;
    if (!recovery_solver.configure(recovery_config, limits, count))
      throw std::runtime_error("Lite differential IK recovery limits are invalid");
    // The primary solver clamps a saturated joint after computing the full
    // Jacobian step. At a hard stop that can discard the useful motion of the
    // other six joints. Re-solve this one local step with boundary columns
    // locked, leaving the remaining joints free to reduce the same FK cost.
    if (at_boundary)
      recovery_solver.setKinematics(fk_callback, jacobian_callback(locked));
    if (auto step = accept_step(
            recovery_solver.solve(position, rotation, vector_to_list(seed))))
      return apply_posture(*step);
    // In Lite-only VR mode, a failed differential step holds this arm's
    // current command. Never route this frame to the legacy KDL tracker.
    return apply_posture({seed, false, initial.first, initial.second, before, before,
                          "lite_no_progress"});
  }

  TrackingResult track_primary(const Eigen::Matrix4d& target, const Eigen::VectorXd& seed,
                               double max_joint_step, double consistency_limit,
                               const Eigen::VectorXd* local_lower = nullptr,
                               const Eigen::VectorXd* local_upper = nullptr)
  {
    validate_q(seed);
    if (!target.allFinite() ||
        !target.row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1), 1e-8) ||
        !(target.block<3, 3>(0, 0).transpose() * target.block<3, 3>(0, 0))
             .isApprox(Eigen::Matrix3d::Identity(), 1e-6) ||
        std::abs(target.block<3, 3>(0, 0).determinant() - 1.0) > 1e-6 ||
        !std::isfinite(max_joint_step) || max_joint_step <= 0 ||
        !std::isfinite(consistency_limit) || consistency_limit <= 0 ||
        max_joint_step > consistency_limit)
      throw std::invalid_argument("track requires a rigid target and 0 < max_joint_step <= consistency_limit");
    constexpr double orientation_weight = 0.1;
    const Eigen::Matrix4d current = forward(seed);
    const auto initial = pose_error(target, current);
    const auto cost = [](const std::pair<double, double>& residual)
        { return residual.first * residual.first + 0.01 * residual.second * residual.second; };
    const double before = cost(initial);
    const auto hold = [&](const std::string& status) -> TrackingResult
        { return {seed, false, initial.first, initial.second, before, before, status}; };
    // Numerical stationarity (10 nm / 0.1 microradian), not pose tolerance.
    if (initial.first <= 1e-8 && initial.second <= 1e-7)
      return {seed, true, initial.first, initial.second, before, before, "at_target"};
    if (!tracking_velocity_)
      return hold("unsupported");
    const Eigen::Vector3d translation = target.block<3, 1>(0, 3) - current.block<3, 1>(0, 3);
    const Eigen::AngleAxisd rotation(target.block<3, 3>(0, 0) * current.block<3, 3>(0, 0).transpose());
    const Eigen::Vector3d angular = rotation.angle() * rotation.axis();
    Eigen::Matrix<double, 6, 1> twist;
    twist << translation, angular;
    const Eigen::MatrixXd geometric_jacobian = jacobian(seed);
    KDL::JntArray solver_seed(names_.size()), solver_delta(names_.size());
    for (std::size_t index = 0; index < names_.size(); ++index)
      solver_seed(index) = seed[solver_to_caller_[index]];
    Eigen::Matrix<double, 6, 1> task_weights;
    task_weights << 1, 1, 1, orientation_weight, orientation_weight, orientation_weight;
    const Eigen::VectorXd& bounded_lower = local_lower ? *local_lower : lower_;
    const Eigen::VectorXd& bounded_upper = local_upper ? *local_upper : upper_;
    Eigen::VectorXd minimum_step = (bounded_lower - seed).cwiseMax(-max_joint_step);
    Eigen::VectorXd maximum_step = (bounded_upper - seed).cwiseMin(max_joint_step);
    Eigen::VectorXd preferred = Eigen::VectorXd::Zero(names_.size());
    for (Eigen::Index index = 0; index < seed.size(); ++index)
    {
      if (seed[index] <= bounded_lower[index] + 1e-10)
        minimum_step[index] = 0;
      if (seed[index] >= bounded_upper[index] - 1e-10)
        maximum_step[index] = 0;
      if (tracking_damped_)
      {
        const double margin = std::min(0.4, 0.25 * (upper_[index] - lower_[index]));
        if (margin > 0)
        {
          const double low = std::max(0.0, 1.0 - (seed[index] - lower_[index]) / margin);
          const double high = std::max(0.0, 1.0 - (upper_[index] - seed[index]) / margin);
          // A low-priority preference steers redundant motion away from limits
          // before a hard-boundary singularity. Decay with task error to avoid
          // stationary null-space drift. This is not an extra Cartesian task.
          preferred[index] = max_joint_step * std::min(1.0, std::sqrt(before) / 0.01) *
                             (low * low - high * high);
        }
      }
    }
    std::vector<Eigen::VectorXd> candidates;
    {
      std::lock_guard<std::mutex> guard(tracking_mutex_);
      if (tracking_damped_)
      {
        // WDLS normally switches damping on below eps. Keep every represented
        // singular value in its continuous damped branch, rather than chopping
        // weak directions at MoveIt's old 0.001 threshold. The inverse itself
        // remains entirely inside the official Orocos KDL implementation.
        tracking_damped_->setEps(std::max(1.0, geometric_jacobian.norm()) * 1e6);
      }
      const auto velocity = [&](const Eigen::VectorXd& fixed, const Eigen::VectorXd& free,
                                Eigen::VectorXd& output) -> bool
      {
        const Eigen::VectorXd bias = preferred.cwiseProduct(free);
        const Eigen::Matrix<double, 6, 1> remaining =
            twist - geometric_jacobian * (fixed + bias);
        const KDL::Twist residual(KDL::Vector(remaining[0], remaining[1], remaining[2]),
                                  KDL::Vector(remaining[3], remaining[4], remaining[5]));
        Eigen::VectorXd solver_weights(names_.size());
        for (std::size_t index = 0; index < names_.size(); ++index)
          solver_weights[index] = free[solver_to_caller_[index]];
        int code;
        if (tracking_damped_)
        {
          tracking_damped_->setWeightJS(solver_weights.asDiagonal());
          code = tracking_damped_->CartToJnt(solver_seed, residual, solver_delta);
        }
        else
          code = tracking_velocity_->CartToJnt(
              solver_seed, residual, solver_delta, solver_weights, task_weights);
        if (code < 0 || !solver_delta.data.allFinite())
          return false;
        output = fixed + bias;
        for (std::size_t index = 0; index < names_.size(); ++index)
          output[solver_to_caller_[index]] += solver_delta(index);
        return output.allFinite();
      };
      const Eigen::VectorXd zero = Eigen::VectorXd::Zero(names_.size());
      Eigen::VectorXd free = Eigen::VectorXd::Ones(names_.size());
      Eigen::VectorXd delta = zero;
      // Retain a globally scaled candidate as a direction-preserving option.
      // The final choice is based on actual output FK, not the lookahead.
      for (std::size_t pass = 0; pass <= names_.size(); ++pass)
      {
        if (free.isZero(0))
        {
          delta.setZero();
          break;
        }
        if (!velocity(zero, free, delta))
          return hold("invalid_candidate");
        bool changed = false;
        for (std::size_t index = 0; index < names_.size(); ++index)
        {
          if (free[index] > 0 && ((maximum_step[index] == 0 && delta[index] > 0) ||
                                  (minimum_step[index] == 0 && delta[index] < 0)))
          {
            free[index] = 0;
            changed = true;
          }
        }
        if (!changed)
          break;
      }
      double ratio = 1.0;
      for (Eigen::Index index = 0; index < delta.size(); ++index)
      {
        if (delta[index] > 0)
          ratio = std::min(ratio, maximum_step[index] / delta[index]);
        else if (delta[index] < 0)
          ratio = std::min(ratio, minimum_step[index] / delta[index]);
      }
      candidates.push_back(delta * std::max(0.0, ratio));

      // Saturate one limiting joint at its allowable step, then ask the same
      // official kernel to distribute the remaining twist among free joints.
      // Unlike scaling the whole arm, an unrelated free joint can keep moving.
      free.setOnes();
      Eigen::VectorXd fixed = zero;
      for (std::size_t pass = 0; pass <= names_.size(); ++pass)
      {
        if (free.isZero(0))
        {
          delta = fixed;
          break;
        }
        if (!velocity(fixed, free, delta))
          return hold("invalid_candidate");
        double largest_violation = 1e-12;
        Eigen::Index selected = -1;
        // Use chain order for deterministic tie breaking even if callers
        // permute the public joint order.
        for (const auto index : solver_to_caller_)
        {
          const double violation = std::max(delta[index] - maximum_step[index],
                                             minimum_step[index] - delta[index]);
          if (free[index] > 0 && violation > largest_violation)
          {
            largest_violation = violation;
            selected = index;
          }
        }
        if (selected < 0)
          break;
        fixed[selected] = std::clamp(delta[selected], minimum_step[selected], maximum_step[selected]);
        free[selected] = 0;
      }
      candidates.push_back(delta.cwiseMax(minimum_step).cwiseMin(maximum_step));
    }
    // Select only an actual bounded output with lower weighted pose cost.
    // Both candidates get at most eight FK-only backtracking halvings.
    Eigen::VectorXd best = seed;
    auto best_error = initial;
    double best_cost = before;
    for (auto delta : candidates)
    {
      for (int attempt = 0; attempt < 8; ++attempt)
      {
        const Eigen::VectorXd q = (seed + delta).cwiseMax(bounded_lower).cwiseMin(bounded_upper);
        const auto residual = pose_error(target, forward(q));
        const double after = cost(residual);
        if ((q - seed).cwiseAbs().maxCoeff() <= std::min(max_joint_step, consistency_limit) + 1e-12 &&
            after < best_cost * (1.0 - 1e-12))
        {
          best = q;
          best_error = residual;
          best_cost = after;
        }
        delta *= 0.5;
      }
    }
    if (best_cost < before * (1.0 - 1e-12))
      return {best, true, best_error.first, best_error.second, before, best_cost, "progress"};
    return hold("stalled");
  }

  // A straight-arm boundary can be a local minimum of the differential IK
  // objective. Search only a small, deterministic inward branch, then validate
  // the whole segment against one fixed goal/anchor before issuing any step.
  std::optional<TrackingResult> boundary_escape(
      const Eigen::Matrix4d& target, const Eigen::Matrix4d& goal,
      const Eigen::VectorXd& seed, double max_joint_step, double consistency_limit,
      const TrackingResult& primary)
  {
    constexpr double position_growth = 0.002, orientation_growth = 0.02;
    const auto cost = [](const std::pair<double, double>& e)
        { return e.first * e.first + 0.01 * e.second * e.second; };
    const Eigen::Matrix4d current = forward(seed);
    const auto initial = pose_error(goal, current);
    const auto attempted_error = pose_error(target, current);
    const auto budget = pose_error(target, current);
    if (escape_.active)
    {
      const auto changed = pose_error(goal, escape_.goal);
      // Millimetre-scale headset jitter must not reset the error anchor every
      // frame. Keep the ORIGINAL goal/allowance for the complete short branch.
      // A genuinely different/reversed goal or a new clutch cancels it.
      const auto endpoint = forward(escape_.destination);
      Eigen::Matrix<double, 6, 1> desired, remaining;
      const Eigen::AngleAxisd wanted_rotation(goal.block<3, 3>(0, 0) *
                                             current.block<3, 3>(0, 0).transpose());
      const Eigen::AngleAxisd planned_rotation(endpoint.block<3, 3>(0, 0) *
                                              current.block<3, 3>(0, 0).transpose());
      desired << goal.block<3, 1>(0, 3) - current.block<3, 1>(0, 3),
                 0.1 * wanted_rotation.angle() * wanted_rotation.axis();
      remaining << endpoint.block<3, 1>(0, 3) - current.block<3, 1>(0, 3),
                   0.1 * planned_rotation.angle() * planned_rotation.axis();
      if (changed.first > position_growth || changed.second > orientation_growth ||
          desired.dot(remaining) < 0 ||
          (attempted_error.first <= 1e-8 && attempted_error.second <= 1e-7) ||
          (seed - escape_.last).cwiseAbs().maxCoeff() > 1e-8)
        escape_.active = false;
    }
    if (!escape_.active && tracking_damped_ &&
        (initial.first > 0.003 || initial.second > 0.03))
    {
      const double before = cost(initial);
      const double ordinary = cost(pose_error(goal, forward(std::get<0>(primary))));
      if (ordinary > before * 0.92)
      {
        const double extent = std::min(0.35, consistency_limit);
        const Eigen::VectorXd local_lower = (seed.array() - extent).matrix().cwiseMax(lower_);
        const Eigen::VectorXd local_upper = (seed.array() + extent).matrix().cwiseMin(upper_);
        double best_cost = before * 0.95;
        Eigen::VectorXd best;
        std::size_t probes = 0;
        for (const auto index : solver_to_caller_)
        {
          const auto* joint = model_->getJointModel(names_[index]);
          if (joint->getType() != moveit::core::JointModel::REVOLUTE)
            continue;
          const double low = seed[index] - lower_[index];
          const double high = upper_[index] - seed[index];
          if (std::min(low, high) > std::min(0.2, 0.1 * (upper_[index] - lower_[index])))
            continue;
          if (++probes > 2)
            break;
          Eigen::VectorXd candidate = seed;
          candidate[index] = std::clamp(seed[index] + (low < high ? extent : -extent),
                                        local_lower[index], local_upper[index]);
          for (int iteration = 0; iteration < 12; ++iteration)
            candidate = std::get<0>(track_primary(goal, candidate, std::min(0.06, consistency_limit),
                                                  consistency_limit,
                                                  &local_lower, &local_upper));
          const double candidate_cost = cost(pose_error(goal, forward(candidate)));
          if (candidate_cost >= best_cost)
            continue;
          bool valid = true;
          // Include every 5 mrad along the complete proposed branch. The
          // allowance is anchored once, never added again on each control tick.
          const int samples = std::max(1, static_cast<int>(std::ceil(
              (candidate - seed).cwiseAbs().maxCoeff() / 0.005)));
          for (int sample = 1; sample <= samples; ++sample)
          {
            const auto error = pose_error(goal, forward(
                seed + (candidate - seed) * (static_cast<double>(sample) / samples)));
            if (error.first > initial.first + position_growth ||
                error.second > initial.second + orientation_growth)
            {
              valid = false;
              break;
            }
          }
          if (valid)
          {
            best = candidate;
            best_cost = candidate_cost;
          }
        }
        if (best.size())
          escape_ = {true, goal, seed, best, seed, initial.first, initial.second};
      }
    }
    if (!escape_.active)
      return std::nullopt;
    Eigen::VectorXd delta = escape_.destination - seed;
    const double largest = delta.cwiseAbs().maxCoeff();
    if (largest <= 1e-10)
    {
      escape_.active = false;
      return std::nullopt;
    }
    delta *= std::min(1.0, std::min(max_joint_step, consistency_limit) / largest);
    for (int iteration = 0; iteration < 8; ++iteration)
    {
      const Eigen::VectorXd q = (seed + delta).cwiseMax(lower_).cwiseMin(upper_);
      const auto actual = forward(q);
      const auto residual = pose_error(target, actual);
      const auto goal_error = pose_error(escape_.goal, actual);
      const auto motion = pose_error(actual, current);
      if (motion.first <= budget.first + 1e-8 && motion.second <= budget.second + 1e-7 &&
          goal_error.first <= escape_.position_error + position_growth &&
          goal_error.second <= escape_.orientation_error + orientation_growth &&
          residual.first <= attempted_error.first + position_growth &&
          residual.second <= attempted_error.second + orientation_growth)
      {
        escape_.last = q;
        if ((q - escape_.destination).cwiseAbs().maxCoeff() <= 1e-8)
          escape_.active = false;
        return TrackingResult{q, true, residual.first, residual.second,
                              cost(attempted_error), cost(residual), "branch_escape"};
      }
      delta *= 0.5;
    }
    escape_.active = false;
    return std::nullopt;
  }

  TrackingResult track(const Eigen::Matrix4d& target, const Eigen::VectorXd& seed,
                       double max_joint_step, double consistency_limit,
                       const Eigen::VectorXd& posture_reference, double posture_weight,
                       const Eigen::VectorXd& posture_joint_weights,
                       const Eigen::Matrix4d& goal, bool allow_escape)
  {
    std::lock_guard<std::mutex> call_guard(track_call_mutex_);
    if (!goal.allFinite() ||
        !goal.row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1), 1e-8) ||
        !(goal.block<3, 3>(0, 0).transpose() * goal.block<3, 3>(0, 0))
             .isApprox(Eigen::Matrix3d::Identity(), 1e-6) ||
        std::abs(goal.block<3, 3>(0, 0).determinant() - 1.0) > 1e-6)
      throw std::invalid_argument("tracking goal must be a rigid transform");
    if (!std::isfinite(posture_weight) || posture_weight < 0 || posture_weight > 1)
      throw std::invalid_argument("posture_weight must be finite and in [0, 1]");
    if (posture_reference.size() == 0 && posture_joint_weights.size() != 0)
      throw std::invalid_argument("posture weights require a posture_reference");
    Eigen::VectorXd weights = Eigen::VectorXd::Ones(names_.size());
    if (posture_reference.size() != 0)
    {
      validate_q(posture_reference);
      if (posture_joint_weights.size() != 0)
      {
        if (posture_joint_weights.size() != static_cast<Eigen::Index>(names_.size()) ||
            !posture_joint_weights.allFinite() || (posture_joint_weights.array() < 0).any() ||
            (posture_joint_weights.array() > 1).any())
          throw std::invalid_argument("posture_joint_weights must have one value in [0, 1] per joint");
        weights = posture_joint_weights;
      }
    }
    const TrackingResult primary = track_primary(target, seed, max_joint_step, consistency_limit);
    if (allow_escape)
    {
      if (auto escape = boundary_escape(target, goal, seed, max_joint_step, consistency_limit, primary))
        return *escape;
    }
    else
      escape_.active = false;
    if (posture_reference.size() == 0 || posture_weight == 0 || weights.isZero(0) ||
        !tracking_velocity_ || std::get<6>(primary) == "invalid_candidate")
      return primary;
    const auto posture_cost = [&](const Eigen::VectorXd& q)
        { return weights.cwiseProduct(q - posture_reference).squaredNorm(); };
    const double initial_posture_cost = posture_cost(seed);
    if (initial_posture_cost <= 1e-8)
      return primary;

    // Start from the verified primary command; the secondary task may only
    // spend the step budget left relative to the ORIGINAL seed. It is a rest
    // preference, not an observed human elbow or a replacement Cartesian goal.
    const Eigen::VectorXd base = std::get<0>(primary);
    const Eigen::MatrixXd jac = jacobian(base);
    const double primary_posture_cost = posture_cost(base);
    Eigen::VectorXd minimum_step = (lower_ - base).cwiseMax(
        (seed.array() - max_joint_step - base.array()).matrix());
    Eigen::VectorXd maximum_step = (upper_ - base).cwiseMin(
        (seed.array() + max_joint_step - base.array()).matrix());
    for (Eigen::Index index = 0; index < base.size(); ++index)
    {
      if (std::abs(minimum_step[index]) <= 1e-10)
        minimum_step[index] = 0;
      if (std::abs(maximum_step[index]) <= 1e-10)
        maximum_step[index] = 0;
    }
    const Eigen::VectorXd preference = (posture_weight * weights.cwiseProduct(weights)
        .cwiseProduct(posture_reference - base)).cwiseMax(-max_joint_step).cwiseMin(max_joint_step);
    Eigen::VectorXd free = Eigen::VectorXd::Ones(names_.size());
    Eigen::VectorXd delta = Eigen::VectorXd::Zero(names_.size());
    KDL::JntArray solver_seed(names_.size()), correction(names_.size());
    for (std::size_t index = 0; index < names_.size(); ++index)
      solver_seed(index) = base[solver_to_caller_[index]];
    Eigen::Matrix<double, 6, 1> task_weights;
    task_weights << 1, 1, 1, 0.1, 0.1, 0.1;
    {
      std::lock_guard<std::mutex> guard(tracking_mutex_);
      if (tracking_damped_)
        tracking_damped_->setEps(std::max(1.0, jac.norm()) * 1e6);
      for (std::size_t pass = 0; pass <= names_.size(); ++pass)
      {
        if (free.isZero(0))
        {
          delta.setZero();
          break;
        }
        const Eigen::VectorXd desired = preference.cwiseProduct(free);
        const Eigen::Matrix<double, 6, 1> motion = jac * desired;
        const KDL::Twist twist(KDL::Vector(motion[0], motion[1], motion[2]),
                                KDL::Vector(motion[3], motion[4], motion[5]));
        Eigen::VectorXd solver_weights(names_.size());
        for (std::size_t index = 0; index < names_.size(); ++index)
          solver_weights[index] = free[solver_to_caller_[index]];
        int code;
        if (tracking_damped_)
        {
          tracking_damped_->setWeightJS(solver_weights.asDiagonal());
          code = tracking_damped_->CartToJnt(solver_seed, twist, correction);
        }
        else
          code = tracking_velocity_->CartToJnt(
              solver_seed, twist, correction, solver_weights, task_weights);
        if (code < 0 || !correction.data.allFinite())
          return primary;
        // Official KDL computes the range-space correction; the remainder is
        // a damped null-space preference. Actual FK below checks its leakage.
        delta = desired;
        for (std::size_t index = 0; index < names_.size(); ++index)
          delta[solver_to_caller_[index]] -= correction(index);
        bool changed = false;
        for (Eigen::Index index = 0; index < base.size(); ++index)
        {
          if (free[index] > 0 && ((minimum_step[index] == 0 && delta[index] < 0) ||
                                  (maximum_step[index] == 0 && delta[index] > 0)))
          {
            free[index] = 0;
            changed = true;
          }
        }
        if (!changed)
          break;
      }
    }
    double ratio = 1;
    for (Eigen::Index index = 0; index < base.size(); ++index)
    {
      if (delta[index] > 0)
        ratio = std::min(ratio, maximum_step[index] / delta[index]);
      else if (delta[index] < 0)
        ratio = std::min(ratio, minimum_step[index] / delta[index]);
    }
    delta *= std::max(0.0, ratio);
    const auto initial = pose_error(target, forward(seed));
    const double before = std::get<4>(primary);
    const double primary_pe = std::get<2>(primary), primary_oe = std::get<3>(primary);
    const double allowed_pe = primary_pe > 2e-4 ? primary_pe + 2e-4 : 2e-4;
    const double allowed_oe = primary_oe > 2e-3 ? primary_oe + 2e-3 : 2e-3;
    TrackingResult best = primary;
    double best_posture_cost = primary_posture_cost;
    for (int attempt = 0; attempt < 8; ++attempt)
    {
      const Eigen::VectorXd q = (base + delta).cwiseMax(lower_).cwiseMin(upper_);
      const auto residual = pose_error(target, forward(q));
      const double after = residual.first * residual.first + 0.01 * residual.second * residual.second;
      const double posture_after = posture_cost(q);
      const bool pose_progress = after < before * (1.0 - 1e-12);
      const bool settled_posture_progress = initial.first <= 2e-4 && initial.second <= 2e-3 &&
          residual.first <= 2e-4 && residual.second <= 2e-3 &&
          posture_after < initial_posture_cost * (1.0 - 1e-10);
      if ((q - seed).cwiseAbs().maxCoeff() <= max_joint_step + 1e-12 &&
          residual.first <= allowed_pe && residual.second <= allowed_oe &&
          posture_after < best_posture_cost * (1.0 - 1e-10) &&
          (pose_progress || settled_posture_progress))
      {
        best = {q, true, residual.first, residual.second, before, after,
                pose_progress ? "progress" : "posture"};
        best_posture_cost = posture_after;
      }
      delta *= 0.5;
    }
    if (std::get<6>(best) == "at_target")
      return {seed, true, initial.first, initial.second, before, before, "posture_limited"};
    return best;
  }

private:
  bool checked_solution(const std::vector<double>& solution, const Eigen::VectorXd& seed,
                        const Eigen::Matrix4d& target, double consistency_limit,
                        double position_tolerance, double orientation_tolerance,
                        Eigen::VectorXd& q, std::pair<double, double>& residual) const
  {
    if (solution.size() != names_.size())
      return false;
    q.resize(names_.size());
    for (std::size_t index = 0; index < names_.size(); ++index)
      q[solver_to_caller_[index]] = solution[index];
    if (!q.allFinite() || (q.array() < lower_.array()).any() ||
        (q.array() > upper_.array()).any() ||
        (consistency_limit > 0 && (q - seed).cwiseAbs().maxCoeff() > consistency_limit))
      return false;
    residual = pose_error(target, forward(q));
    return residual.first <= position_tolerance && residual.second <= orientation_tolerance;
  }

  void validate_q(const Eigen::VectorXd& q) const
  {
    if (q.size() != static_cast<Eigen::Index>(names_.size()) || !q.allFinite())
      throw std::invalid_argument("joint configuration must have the expected finite length");
    if ((q.array() < lower_.array()).any() || (q.array() > upper_.array()).any())
      throw std::invalid_argument("joint configuration exceeds URDF limits");
  }

  void set_state(moveit::core::RobotState& state, const Eigen::VectorXd& q) const
  {
    state.setToDefaultValues();
    Eigen::VectorXd group_q(q.size());
    for (std::size_t index = 0; index < names_.size(); ++index)
      group_q[caller_to_group_[index]] = q[index];
    state.setJointGroupPositions(group_, group_q);
    state.update();
  }

  std::vector<std::string> names_;
  std::string base_, tip_;
  Eigen::VectorXd lower_, upper_;
  std::vector<std::size_t> caller_to_group_, solver_to_caller_;
  rclcpp::Context::SharedPtr context_;
  rclcpp::Node::SharedPtr node_;
  urdf::ModelInterfaceSharedPtr urdf_;
  srdf::ModelSharedPtr srdf_;
  moveit::core::RobotModelPtr model_;
  const moveit::core::JointModelGroup* group_{nullptr};
  std::unique_ptr<pluginlib::ClassLoader<kinematics::KinematicsBase>> loader_;
  kinematics::KinematicsBasePtr solver_;
  KDL::Chain tracking_chain_;
  std::vector<kdl_kinematics_plugin::JointMimic> tracking_mimic_;
  std::unique_ptr<KDL::ChainIkSolverVelMimicSVD> tracking_velocity_;
  std::unique_ptr<KDL::ChainIkSolverVel_wdls> tracking_damped_;
  bool ik_supported_{false};
  std::mutex solver_mutex_;
  std::mutex tracking_mutex_;
  std::mutex track_call_mutex_;
  struct EscapePlan
  {
    bool active{false};
    Eigen::Matrix4d goal;
    Eigen::VectorXd anchor, destination, last;
    double position_error{0}, orientation_error{0};
  } escape_;
};
}  // namespace

PYBIND11_MODULE(_moveit_backend, module)
{
  module.attr("TRACKING_GOAL_API_VERSION") = 1;
  module.doc() = "Official MoveIt RobotModel/RobotState and KDL plugin bindings";
  module.attr("TRACKING_POSTURE_API_VERSION") = 2;
  py::class_<NativeChain>(module, "NativeChain")
      .def(py::init<const std::string&, const std::string&, const std::string&,
                    const std::vector<std::string>&>())
      .def_property_readonly("lower", [](const NativeChain& chain)
                            { return vector_to_list(chain.lower()); })
      .def_property_readonly("upper", [](const NativeChain& chain)
                            { return vector_to_list(chain.upper()); })
      .def_property_readonly("ik_supported", &NativeChain::ik_supported)
      .def_property_readonly("tracking_kernel", &NativeChain::tracking_kernel)
      .def("forward", [](const NativeChain& chain, const std::vector<double>& q)
           {
             Eigen::Matrix4d result;
             {
               py::gil_scoped_release release;
               result = chain.forward(vector_from_list(q));
             }
             return matrix_to_list(result);
           })
      .def("jacobian", [](const NativeChain& chain, const std::vector<double>& q)
           {
             Eigen::MatrixXd result;
             {
               py::gil_scoped_release release;
               result = chain.jacobian(vector_from_list(q));
             }
             return matrix_to_list(result);
           })
      .def("solve", [](NativeChain& chain, const std::vector<std::vector<double>>& target,
                       const std::vector<double>& seed, double timeout,
                       double consistency_limit, double position_tolerance,
                       double orientation_tolerance)
           {
             std::tuple<Eigen::VectorXd, bool, double, double> result;
             {
               py::gil_scoped_release release;
               result = chain.solve(
                   transform_from_list(target), vector_from_list(seed), timeout,
                   consistency_limit, position_tolerance, orientation_tolerance);
             }
             return std::make_tuple(vector_to_list(std::get<0>(result)), std::get<1>(result),
                                    std::get<2>(result), std::get<3>(result));
           })
      .def("track", [](NativeChain& chain, const std::vector<std::vector<double>>& target,
                       const std::vector<double>& seed, double max_joint_step, double consistency_limit,
                       const std::vector<double>& posture_reference, double posture_weight,
                       const std::vector<double>& posture_joint_weights,
                       const std::vector<std::vector<double>>& goal)
           {
             NativeChain::TrackingResult result;
             {
               py::gil_scoped_release release;
               result = chain.track(transform_from_list(target), vector_from_list(seed),
                                    max_joint_step, consistency_limit,
                                    vector_from_list(posture_reference), posture_weight,
                                    vector_from_list(posture_joint_weights),
                                    transform_from_list(goal.empty() ? target : goal), !goal.empty());
             }
             return std::make_tuple(vector_to_list(std::get<0>(result)), std::get<1>(result),
                                    std::get<2>(result), std::get<3>(result), std::get<4>(result),
                                    std::get<5>(result), std::get<6>(result));
           }, py::arg("target"), py::arg("seed"), py::arg("max_joint_step"),
           py::arg("consistency_limit"), py::arg("posture_reference") = std::vector<double>{},
           py::arg("posture_weight") = 0.1,
           py::arg("posture_joint_weights") = std::vector<double>{},
           py::arg("goal") = std::vector<std::vector<double>>{})
      .def("track_lite", [](NativeChain& chain,
                             const std::vector<std::vector<double>>& target,
                             const std::vector<double>& seed, double max_joint_step,
                             double consistency_limit,
                             const std::vector<double>& posture_reference,
                             double posture_weight,
                             const std::vector<double>& posture_joint_weights)
           {
             NativeChain::TrackingResult result;
             {
               py::gil_scoped_release release;
               result = chain.track_lite(transform_from_list(target),
                   vector_from_list(seed), max_joint_step, consistency_limit,
                   vector_from_list(posture_reference), posture_weight,
                   vector_from_list(posture_joint_weights));
             }
             return std::make_tuple(vector_to_list(std::get<0>(result)), std::get<1>(result),
                                    std::get<2>(result), std::get<3>(result), std::get<4>(result),
                                    std::get<5>(result), std::get<6>(result));
           }, py::arg("target"), py::arg("seed"), py::arg("max_joint_step"),
           py::arg("consistency_limit"),
           py::arg("posture_reference") = std::vector<double>{},
           py::arg("posture_weight") = 0.1,
           py::arg("posture_joint_weights") = std::vector<double>{});
}
