#include <cstring>
#include <limits>
#include <functional>
#include <memory>

#include "mppi_runtime.hpp"
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_navfn_planner/navfn.hpp"
#include "nav2_util/geometry_utils.hpp"

#define RCLCPP_DEBUG(...) ((void)0)

namespace nav2_navfn_planner
{
class NavfnPlanner
{
public:
  NavfnPlanner(nav2_costmap_2d::Costmap2D & map, double tolerance, bool astar,
    bool allow_unknown, bool final_orientation, builtin_interfaces::msg::Time stamp)
  : costmap_(&map), planner_(std::make_unique<NavFn>(map.getSizeInCellsX(), map.getSizeInCellsY())),
    stamp_(stamp), tolerance_(tolerance), use_astar_(astar), allow_unknown_(allow_unknown),
    use_final_approach_orientation_(final_orientation) {}

  raio_mppi::Path createPlan(const raio_mppi::PoseStamped &, const raio_mppi::PoseStamped &,
    std::function<bool()>);

private:
#include "navfn_distance.inc"

  bool isPlannerOutOfDate();
  bool makePlan(const raio_mppi::Pose &, const raio_mppi::Pose &, double,
    std::function<bool()>, raio_mppi::Path &);
  void smoothApproachToGoal(const raio_mppi::Pose &, raio_mppi::Path &);
  bool getPlanFromPotential(const raio_mppi::Pose &, raio_mppi::Path &);
  double getPointPotential(const geometry_msgs::msg::Point &);
  bool worldToMap(double, double, unsigned int &, unsigned int &);
  void mapToWorld(double, double, double &, double &);
  void clearRobotCell(unsigned int, unsigned int);

  nav2_costmap_2d::Costmap2D * costmap_;
  std::unique_ptr<NavFn> planner_;
  builtin_interfaces::msg::Time stamp_;
  double tolerance_;
  bool use_astar_, allow_unknown_, use_final_approach_orientation_;
  std::string global_frame_ = "map";
};

#include "navfn_planner.inc"
}

extern "C" int raio_navfn_world_plan(const unsigned char * bytes, unsigned int width,
  unsigned int height, double resolution, double x, double y, const double * start,
  const double * goal, double tolerance, bool astar, bool allow_unknown,
  bool approach_orientation, double * positions, std::size_t capacity)
{
  try {
    nav2_costmap_2d::Costmap2D map(width, height, resolution, x, y, 0);
    std::memcpy(map.getCharMap(), bytes, static_cast<std::size_t>(width) * height);
    nav2_navfn_planner::NavfnPlanner planner(
      map, tolerance, astar, allow_unknown, approach_orientation, {});
    const auto pose = [](const double * xy_yaw) {
        return raio_mppi::PoseStamped{{{}, "map"},
          {{xy_yaw[0], xy_yaw[1], 0.0}, raio_mppi::quaternionAt(xy_yaw[2])}};
      };
    const auto path = planner.createPlan(pose(start), pose(goal), [] {return false;});
    if (path.poses.size() > capacity) {
      return -1;
    }
    for (size_t index = 0; index < path.poses.size(); ++index) {
      const auto point = raio_mppi::planar(path.poses[index].pose);
      positions[3 * index] = point.x;
      positions[3 * index + 1] = point.y;
      positions[3 * index + 2] = point.theta;
    }
    return static_cast<int>(path.poses.size());
  } catch (const nav2_core::StartOutsideMapBounds &) {
    return -2;
  } catch (const nav2_core::GoalOutsideMapBounds &) {
    return -3;
  } catch (const nav2_core::GoalOccupied &) {
    return -4;
  } catch (const nav2_core::NoValidPathCouldBeFound &) {
    return -5;
  } catch (...) {
    return -1;
  }
}
