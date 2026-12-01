#include <cmath>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mppi_runtime.hpp"
#include "native_footprint.hpp"
#include "nav2_collision_monitor/kinematics.hpp"

namespace nav2_collision_monitor
{
class Polygon
{
public:
  Polygon(double radius, double padding, int min_points, double horizon, double interval)
  : min_points_(min_points), time_before_collision_(horizon), simulation_time_step_(interval)
  {
    auto footprint = nav2_costmap_2d::makeFootprintFromRadius(radius);
    nav2_costmap_2d::padFootprint(footprint, padding);
    for (const auto & p : footprint) {
      poly_.push_back({p.x, p.y});
    }
  }

  std::string getName() const;
  double getTimeBeforeCollision() const;
  std::vector<std::string> getSourcesNames() const;
  bool isShapeSet();
  int getPointsInside(const std::vector<Point> &) const;
  int getPointsInside(const std::unordered_map<std::string, std::vector<Point>> &) const;
  double getCollisionTime(const std::unordered_map<std::string, std::vector<Point>> &,
    const Velocity &) const;

private:
  bool isPointInside(const Point &) const;

  std::string polygon_name_ = "FootprintApproach";
  std::vector<std::string> sources_names_{"scan"};
  std::vector<Point> poly_;
  int min_points_;
  double time_before_collision_, simulation_time_step_;
};

class CollisionMonitor
{
public:
  bool processApproach(const std::shared_ptr<Polygon>,
    const std::unordered_map<std::string, std::vector<Point>> &, const Velocity &, Action &) const;
};

#include "collision_polygon.inc"
#include "collision_approach.inc"

struct Monitor
{
  CollisionMonitor monitor;
  std::shared_ptr<Polygon> polygon;
};
}

using nav2_collision_monitor::Monitor;

extern "C" Monitor * raio_collision_monitor_create(double radius, double padding,
  int min_points, double horizon, double interval)
{
  if (radius <= 0 || min_points <= 0 || horizon <= 0 || interval <= 0) {
    return nullptr;
  }
  try {
    return new Monitor{{}, std::make_shared<nav2_collision_monitor::Polygon>(
      radius, padding, min_points, horizon, interval)};
  } catch (...) {
    return nullptr;
  }
}

extern "C" void raio_collision_monitor_destroy(Monitor * monitor) {delete monitor;}

extern "C" int raio_collision_monitor_update(Monitor * handle, const double * command,
  const double * xy, std::size_t count, bool valid, double * output)
{
  using namespace nav2_collision_monitor;
  try {
    const Velocity input{command[0], command[1], command[2]};
    Action action{DO_NOTHING, input, {}};
    if (valid) {
      std::unordered_map<std::string, std::vector<Point>> sources;
      auto & points = sources["scan"];
      points.reserve(count);
      for (std::size_t i = 0; i < count; ++i) {
        points.push_back({xy[2 * i], xy[2 * i + 1]});
      }
      handle->monitor.processApproach(handle->polygon, sources, input, action);
    } else {
      action = {STOP, {0, 0, 0}, "invalid source"};
    }
    output[0] = action.req_vel.x;
    output[1] = action.req_vel.y;
    output[2] = action.req_vel.tw;
    return action.action_type;
  } catch (...) {
    return -1;
  }
}
