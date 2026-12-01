#pragma once

#include "mppi_runtime.hpp"
#include "nav2_util/geometry_utils.hpp"

namespace nav2_controller
{
class SimpleGoalChecker : public nav2_core::GoalChecker
{
public:
  SimpleGoalChecker(double xy, double yaw, bool stateful, bool symmetric)
  : xy_goal_tolerance_(xy), yaw_goal_tolerance_(yaw), stateful_(stateful),
    symmetric_yaw_tolerance_(symmetric), xy_goal_tolerance_sq_(xy * xy) {}

  void reset();
  bool isGoalReached(const raio_mppi::Pose &, const raio_mppi::Pose &, const raio_mppi::Twist &);
  bool getTolerances(raio_mppi::Pose &, raio_mppi::Twist &) override;

private:
  double xy_goal_tolerance_, yaw_goal_tolerance_;
  bool stateful_, check_xy_ = true, symmetric_yaw_tolerance_;
  double xy_goal_tolerance_sq_;
};

class SimpleProgressChecker
{
public:
  SimpleProgressChecker(double radius, std::int64_t time_allowance)
  : radius_(radius), time_allowance_(time_allowance) {}

  void reset();
  bool update(raio_mppi::PoseStamped & pose, std::int64_t stamp)
  {
    stamp_ = stamp;
    return check(pose);
  }

private:
  bool check(raio_mppi::PoseStamped &);
  void resetBaselinePose(const raio_mppi::PlanarPose &);
  bool isRobotMovedEnough(const raio_mppi::PlanarPose &);
  static double pose_distance(const raio_mppi::PlanarPose &, const raio_mppi::PlanarPose &);

  double radius_;
  std::int64_t time_allowance_, stamp_{}, baseline_time_{};
  raio_mppi::PlanarPose baseline_pose_{};
  bool baseline_pose_set_ = false;
};
}
