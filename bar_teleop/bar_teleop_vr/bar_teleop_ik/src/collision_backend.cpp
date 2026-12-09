// Full robot MoveIt/FCL distance queries, independent of the geometry-free IK chains.
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <moveit/collision_detection_fcl/collision_env_fcl.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace py = pybind11;

class NativeCollision
{
public:
  NativeCollision(const std::string& xml, const std::vector<std::string>& names,
                  const std::vector<std::pair<std::string, std::string>>& allowed,
                  double measurement_tolerance = 0.0)
    : names_(names), measurement_tolerance_(measurement_tolerance)
  {
    if (!std::isfinite(measurement_tolerance_) || measurement_tolerance_ < 0.0 ||
        measurement_tolerance_ > 10.0 * std::acos(-1.0) / 180.0)
      throw std::invalid_argument("Measurement tolerance must be between zero and 10 degrees");
    const auto urdf = urdf::parseURDF(xml);
    if (!urdf)
      throw std::invalid_argument("Invalid collision URDF");
    auto srdf = std::make_shared<srdf::Model>();
    if (!srdf->initString(*urdf, "<robot name=\"" + urdf->getName() + "\"/>"))
      throw std::invalid_argument("Invalid collision SRDF");
    model_ = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
    for (const auto& name : model_->getLinkModelNames())
    {
      const auto* link = model_->getLinkModel(name);
      if (name.rfind("left_", 0) == 0)
      {
        left_links_.insert(link);
        moving_links_.insert(link);
      }
      else if (name.rfind("right_", 0) == 0)
      {
        right_links_.insert(link);
        moving_links_.insert(link);
      }
    }
    const auto& variables = model_->getVariableNames();
    for (const auto& name : names_)
      if (std::find(variables.begin(), variables.end(), name) == variables.end())
        throw std::invalid_argument("Unknown collision joint " + name);
    for (const auto& pair : allowed)
    {
      if (!model_->getLinkModel(pair.first) || !model_->getLinkModel(pair.second))
        throw std::invalid_argument("Unknown allowed-collision link");
      acm_.setEntry(pair.first, pair.second, true);
    }
    cross_acm_ = acm_;
    for (const auto& first : model_->getLinkModelNames())
      for (const auto& second : model_->getLinkModelNames())
        if (!((first.rfind("left_", 0) == 0 && second.rfind("right_", 0) == 0) ||
              (first.rfind("right_", 0) == 0 && second.rfind("left_", 0) == 0)))
          cross_acm_.setEntry(first, second, true);
    // MoveIt can log a missing mesh and continue. Treat absent collision shapes
    // as a construction failure instead of silently running a partial model.
    for (const auto& entry : urdf->links_)
      if (model_->getLinkModel(entry.first)->getShapes().size() !=
          (entry.second->collision_array.empty() ? (entry.second->collision ? 1u : 0u) :
                                                  entry.second->collision_array.size()))
        throw std::invalid_argument("Cannot load collision geometry for " + entry.first);
    env_ = std::make_unique<collision_detection::CollisionEnvFCL>(model_);
  }

  std::tuple<double, std::string, std::string> distance(const std::vector<double>& q,
                                                       double threshold, bool cross_only)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    moveit::core::RobotState state(model_);
    set_state(state, q);
    collision_detection::DistanceRequest request;
    if (!std::isfinite(threshold) || threshold <= 0.0)
      throw std::invalid_argument("Invalid collision distance threshold");
    request.acm = cross_only ? &cross_acm_ : &acm_;
    request.distance_threshold = threshold;
    collision_detection::DistanceResult result;
    env_->distanceSelf(request, result, state);
    const auto& minimum = result.minimum_distance;
    return {result.collision ? std::min(0.0, minimum.distance) : minimum.distance,
            minimum.link_names[0], minimum.link_names[1]};
  }

  std::tuple<bool, double, std::string, std::string> distance_policy(
      const std::vector<double>& q, double clearance, bool left_active, bool right_active)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!std::isfinite(clearance) || clearance <= 0.002 ||
        (!left_active && !right_active))
      throw std::invalid_argument("Invalid path distance request");
    moveit::core::RobotState state(model_);
    set_state(state, q);
    collision_detection::DistanceRequest request;
    request.acm = &acm_;
    request.active_components_only = left_active && right_active ? &moving_links_ :
        left_active ? &left_links_ : &right_links_;
    request.distance_threshold = clearance;
    request.type = collision_detection::DistanceRequestType::ALL;
    collision_detection::DistanceResult result;
    env_->distanceSelf(request, result, state);
    double nearest = std::numeric_limits<double>::infinity();
    std::string first, second;
    for (const auto& pair : result.distances)
      for (const auto& data : pair.second)
      {
        const double distance = data.distance;
        const bool cross =
            (data.link_names[0].rfind("left_", 0) == 0 &&
             data.link_names[1].rfind("right_", 0) == 0) ||
            (data.link_names[0].rfind("right_", 0) == 0 &&
             data.link_names[1].rfind("left_", 0) == 0);
        if (!std::isfinite(distance) || distance < (cross ? clearance : 0.002))
          return {false, distance, data.link_names[0], data.link_names[1]};
        if (distance < nearest)
        {
          nearest = distance;
          first = data.link_names[0];
          second = data.link_names[1];
        }
      }
    if (result.collision)
      return {false, 0.0, "unknown", "unknown"};
    return {true, nearest, first, second};
  }

private:
  void set_state(moveit::core::RobotState& state, const std::vector<double>& q) const
  {
    if (q.size() != names_.size())
      throw std::invalid_argument("Collision joint count mismatch");
    state.setToDefaultValues();
    for (std::size_t index = 0; index < q.size(); ++index)
    {
      const auto& bounds = model_->getVariableBounds(names_[index]);
      // START may evaluate a measured arm just outside its nominal range. This
      // is a geometry query at the actual q, not an expanded model or a command
      // allowance. Prismatic grippers never receive the angular tolerance.
      const auto* joint = model_->getJointOfVariable(names_[index]);
      const double tolerance = joint->getType() == moveit::core::JointModel::REVOLUTE ?
          measurement_tolerance_ : 0.0;
      if (!std::isfinite(q[index]) ||
          (bounds.position_bounded_ && (q[index] < bounds.min_position_ - tolerance - 1e-9 ||
                                        q[index] > bounds.max_position_ + tolerance + 1e-9)))
        throw std::invalid_argument("Collision state outside joint limits");
    }
    state.setVariablePositions(names_, q);
    state.update();
  }

  std::vector<std::string> names_;
  double measurement_tolerance_;
  moveit::core::RobotModelPtr model_;
  collision_detection::AllowedCollisionMatrix acm_;
  collision_detection::AllowedCollisionMatrix cross_acm_;
  std::set<const moveit::core::LinkModel*> left_links_;
  std::set<const moveit::core::LinkModel*> right_links_;
  std::set<const moveit::core::LinkModel*> moving_links_;
  std::unique_ptr<collision_detection::CollisionEnvFCL> env_;
  std::mutex mutex_;
};

PYBIND11_MODULE(_collision_backend, module)
{
  py::class_<NativeCollision>(module, "NativeCollision")
    .def(py::init<const std::string&, const std::vector<std::string>&,
                  const std::vector<std::pair<std::string, std::string>>&, double>(),
         py::arg("xml"), py::arg("names"), py::arg("allowed"),
         py::arg("measurement_tolerance") = 0.0)
    .def("distance", &NativeCollision::distance, py::call_guard<py::gil_scoped_release>())
    .def("distance_policy", &NativeCollision::distance_policy,
         py::call_guard<py::gil_scoped_release>());
}
