#include <cstring>

#include "native_controller.hpp"
#include "nav2_mppi_controller/tools/path_handler.hpp"
#include "native_footprint.hpp"
#include "nav2_mppi_controller/optimizer.hpp"
#include "nav2_mppi_controller/critics/constraint_critic.hpp"
#include "nav2_mppi_controller/critics/cost_critic.hpp"
#include "nav2_mppi_controller/critics/goal_critic.hpp"
#include "nav2_mppi_controller/critics/goal_angle_critic.hpp"
#include "nav2_mppi_controller/critics/path_align_critic.hpp"
#include "nav2_mppi_controller/critics/path_follow_critic.hpp"
#include "nav2_mppi_controller/critics/path_angle_critic.hpp"
#include "nav2_mppi_controller/critics/prefer_forward_critic.hpp"

namespace raio_mppi
{
mppi::critics::CriticFunction * createCritic(const std::string & name)
{
  namespace critics = mppi::critics;
  using Factory = critics::CriticFunction * (*)();
  static const std::unordered_map<std::string, Factory> factories{
    {"ConstraintCritic", []() -> critics::CriticFunction * {return new critics::ConstraintCritic;}},
    {"CostCritic", []() -> critics::CriticFunction * {return new critics::CostCritic;}},
    {"GoalCritic", []() -> critics::CriticFunction * {return new critics::GoalCritic;}},
    {"GoalAngleCritic", []() -> critics::CriticFunction * {return new critics::GoalAngleCritic;}},
    {"PathAlignCritic", []() -> critics::CriticFunction * {return new critics::PathAlignCritic;}},
    {"PathFollowCritic", []() -> critics::CriticFunction * {return new critics::PathFollowCritic;}},
    {"PathAngleCritic", []() -> critics::CriticFunction * {return new critics::PathAngleCritic;}},
    {"PreferForwardCritic", []() -> critics::CriticFunction * {return new critics::PreferForwardCritic;}},
  };
  const auto factory = factories.find(name);
  if (factory == factories.end()) {
    throw std::invalid_argument("Unsupported MPPI critic " + name);
  }
  return factory->second();
}

struct Controller
{
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> context =
    std::make_shared<rclcpp_lifecycle::LifecycleNode>();
  mppi::ParametersHandler params;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map;
  mppi::Optimizer optimizer;
  nav2_controller::SimpleGoalChecker goal_checker{0.25, 0.25, true, false};
  nav2_controller::SimpleProgressChecker progress_checker{0.5, 10'000'000'000};
  mppi::PathHandler path_handler;
  std::shared_ptr<PlanTransform> frames = std::make_shared<PlanTransform>();
  double failure_tolerance = 0.3;
  double thresholds[3]{0.001, 0.5, 0.001};
  std::int64_t last_valid_command{};
  bool initialized = false, following = false;
};

Pose poseAt(const double * xyz)
{
  return {{xyz[0], xyz[1], 0.0}, {0.0, 0.0, std::sin(xyz[2] / 2), std::cos(xyz[2] / 2)}};
}

thread_local std::string last_error;

template<class Method>
int call(Method method)
{
  last_error.clear();
  try {
    method();
    return 0;
  } catch (const nav2_core::NoValidControl & error) {
    last_error = error.what();
    return 1;
  } catch (const nav2_core::FailedToMakeProgress & error) {
    last_error = error.what();
    return 3;
  } catch (const nav2_core::InvalidPath & error) {
    last_error = error.what();
    return 4;
  } catch (const nav2_core::ControllerTFError & error) {
    last_error = error.what();
    return 5;
  } catch (const std::exception & error) {
    last_error = error.what();
    return -1;
  }
}

template<class Value>
int setParameter(Controller * controller, const char * key, Value value)
{
  return call([&] {
    if (controller->initialized) {
      throw std::logic_error("MPPI parameters are already configured");
    }
    controller->params.values.insert_or_assign(key, std::move(value));
  });
}
}

using raio_mppi::Controller;

extern "C"
{
const char * raio_mppi_error() {return raio_mppi::last_error.c_str();}

Controller * raio_mppi_create()
{
  Controller * controller = nullptr;
  raio_mppi::call([&] {controller = new Controller;});
  return controller;
}

void raio_mppi_destroy(Controller * controller) {delete controller;}

int raio_mppi_set_number(Controller * controller, const char * key, double value)
{
  return raio_mppi::setParameter(controller, key, value);
}

int raio_mppi_set_bool(Controller * controller, const char * key, bool value)
{
  return raio_mppi::setParameter(controller, key, value);
}

int raio_mppi_set_string(Controller * controller, const char * key, const char * value)
{
  return raio_mppi::setParameter(controller, key, std::string(value));
}

int raio_mppi_set_list(Controller * controller, const char * key,
  const char * const * items, std::size_t count)
{
  return raio_mppi::call([&] {
    if (controller->initialized) {
      throw std::logic_error("MPPI parameters are already configured");
    }
    std::vector<std::string> values(items, items + count);
    controller->params.values.insert_or_assign(key, std::move(values));
  });
}

int raio_mppi_initialize(Controller * controller, double resolution, double robot_radius,
  double footprint_padding, double inflation_radius, double cost_scaling,
  bool track_unknown, double xy_goal_tolerance, const char * base_frame)
{
  return raio_mppi::call([&] {
    if (controller->initialized) {
      throw std::logic_error("MPPI controller is already initialized");
    }
    controller->map = std::make_shared<nav2_costmap_2d::Costmap2DROS>(base_frame, track_unknown);
    auto & layered = *controller->map->getLayeredCostmap();
    auto footprint = nav2_costmap_2d::makeFootprintFromRadius(robot_radius);
    nav2_costmap_2d::padFootprint(footprint, footprint_padding);
    layered.setFootprint(footprint);
    layered.addPlugin(nav2_costmap_2d::makeInflation(
      layered, inflation_radius, cost_scaling, layered.getInscribedRadius(), false, false));
    layered.resizeMap(1, 1, resolution, 0, 0);
    auto get = controller->params.getParamGetter("");
    double yaw, radius, allowance;
    bool stateful, symmetric;
    get(yaw, "general_goal_checker.yaw_goal_tolerance", 0.25);
    get(stateful, "general_goal_checker.stateful", true);
    get(symmetric, "general_goal_checker.symmetric_yaw_tolerance", false);
    get(radius, "progress_checker.required_movement_radius", 0.5);
    get(allowance, "progress_checker.movement_time_allowance", 10.0);
    get(controller->failure_tolerance, "failure_tolerance", 0.3);
    get(controller->thresholds[0], "min_x_velocity_threshold", 0.001);
    get(controller->thresholds[1], "min_y_velocity_threshold", 0.5);
    get(controller->thresholds[2], "min_theta_velocity_threshold", 0.001);
    controller->goal_checker = {xy_goal_tolerance, yaw, stateful, symmetric};
    controller->progress_checker = {radius, static_cast<std::int64_t>(allowance * 1e9)};
    controller->optimizer.initialize(controller->context, "FollowPath", controller->map,
      &controller->params);
    controller->initialized = true;
  });
}

int raio_mppi_step(Controller * controller, const double * robot, const double * speed,
  const double * points, std::size_t count, const double * goal,
  const unsigned char * costs, unsigned int width, unsigned int height,
  double origin_x, double origin_y, double * command)
{
  return raio_mppi::call([&] {
    if (!controller->initialized || count < 2 || width == 0 || height == 0) {
      throw std::invalid_argument("MPPI needs an initialized controller, a path and a costmap");
    }
    auto * map = controller->map->getCostmap();
    if (map->getSizeInCellsX() != width || map->getSizeInCellsY() != height ||
      map->getOriginX() != origin_x || map->getOriginY() != origin_y)
    {
      map->resizeMap(width, height, map->getResolution(), origin_x, origin_y);
    }
    std::memcpy(map->getCharMap(), costs, static_cast<std::size_t>(width) * height);
    raio_mppi::Path plan;
    plan.poses.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
      plan.poses.push_back({{}, raio_mppi::poseAt(points + i * 3)});
    }
    const raio_mppi::Twist twist{{speed[0], speed[1], 0}, {0, 0, speed[2]}};
    const auto result = controller->optimizer.evalControl({{}, raio_mppi::poseAt(robot)},
      twist, plan, raio_mppi::poseAt(goal), &controller->goal_checker);
    command[0] = result.twist.linear.x;
    command[1] = result.twist.linear.y;
    command[2] = result.twist.angular.z;
  });
}
}

namespace raio_mppi
{
void loadCostmap(Controller & controller, const unsigned char * costs,
  unsigned int width, unsigned int height, double origin_x, double origin_y)
{
  if (!controller.initialized || width == 0 || height == 0) {
    throw std::invalid_argument("An initialized MPPI controller and local costmap are required");
  }
  auto * map = controller.map->getCostmap();
  if (map->getSizeInCellsX() != width || map->getSizeInCellsY() != height ||
    map->getOriginX() != origin_x || map->getOriginY() != origin_y)
  {
    map->resizeMap(width, height, map->getResolution(), origin_x, origin_y);
  }
  std::memcpy(map->getCharMap(), costs, static_cast<std::size_t>(width) * height);
}

builtin_interfaces::msg::Time timeAt(std::int64_t ns)
{
  return {static_cast<std::int32_t>(ns / 1'000'000'000),
    static_cast<std::uint32_t>(ns % 1'000'000'000)};
}
}

extern "C" int raio_mppi_set_plan(Controller * controller, const double * points,
  std::size_t count, bool start, std::int64_t now, unsigned int width, unsigned int height)
{
  return raio_mppi::call([&] {
    if (!controller->initialized || count == 0 || width == 0 || height == 0) {
      throw nav2_core::InvalidPath("FollowPath needs a non-empty plan and valid costmap");
    }
    auto * map = controller->map->getCostmap();
    if (!controller->following) {
      map->resizeMap(width, height, map->getResolution(), 0, 0);
      controller->path_handler.initialize(
        controller->context, "FollowPath", controller->map, controller->frames,
        &controller->params);
      controller->following = true;
    }
    raio_mppi::Path path;
    path.header = {raio_mppi::timeAt(now), "map"};
    path.poses.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
      path.poses.push_back({path.header, raio_mppi::poseAt(points + i * 3)});
    }
    controller->path_handler.setPath(path);
    controller->goal_checker.reset();
    if (start) {
      controller->progress_checker.reset();
      controller->last_valid_command = now;
    }
  });
}

extern "C" int raio_mppi_follow(Controller * controller, std::int64_t now,
  const double * odom_pose, const double * map_from_odom, const double * speed,
  const unsigned char * cells, unsigned int width, unsigned int height,
  double origin_x, double origin_y, double * command)
{
  bool reached = false;
  const int status = raio_mppi::call([&] {
    raio_mppi::loadCostmap(*controller, cells, width, height, origin_x, origin_y);
    if (!controller->following) {
      throw nav2_core::InvalidPath("FollowPath has no current global plan");
    }
    controller->frames->update({map_from_odom[0], map_from_odom[1], map_from_odom[2]});
    auto stamp = raio_mppi::timeAt(now);
    raio_mppi::PoseStamped pose{{stamp, "odom"}, raio_mppi::poseAt(odom_pose)};
    double velocity[3];
    for (int i = 0; i < 3; ++i) {
      velocity[i] = std::abs(speed[i]) > controller->thresholds[i] ? speed[i] : 0.0;
    }
    const raio_mppi::Twist twist{{velocity[0], velocity[1], 0}, {0, 0, velocity[2]}};
    const auto goal = controller->path_handler.getTransformedGoal(stamp);
    if (controller->goal_checker.isGoalReached(pose.pose, goal.pose, twist)) {
      reached = true;
      std::fill_n(command, 3, 0.0);
      return;
    }
    if (!controller->progress_checker.update(pose, now)) {
      throw nav2_core::FailedToMakeProgress("FollowPath failed to make progress");
    }
    const auto local_plan = controller->path_handler.transformPath(pose);
    try {
      const auto result = controller->optimizer.evalControl(
        pose, twist, local_plan, goal.pose, &controller->goal_checker);
      command[0] = result.twist.linear.x;
      command[1] = result.twist.linear.y;
      command[2] = result.twist.angular.z;
      controller->last_valid_command = now;
    } catch (const nav2_core::NoValidControl &) {
      const auto tolerance = controller->failure_tolerance;
      if (tolerance != -1.0 && (tolerance <= 0.0 ||
        now - controller->last_valid_command > tolerance * 1e9))
      {
        throw;
      }
      std::fill_n(command, 3, 0.0);
    }
  });
  return status == 0 && reached ? 2 : status;
}

extern "C" void raio_mppi_reset(Controller * controller)
{
  if (controller->initialized) {
    controller->optimizer.reset();
  }
}
