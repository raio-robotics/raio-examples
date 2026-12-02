#include <cstring>
#include "mppi_runtime.hpp"
#include "native_footprint.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

namespace nav2_behaviors
{
enum class Status {FAILED = -1, RUNNING = 0, SUCCEEDED = 1};
struct ResultStatus {Status status; int code = 0;};
struct SpinActionGoal {double target_yaw, time_allowance;};
struct SpinActionResult
{
  enum {NONE = 0, TIMEOUT = 701, TF_ERROR = 702, COLLISION_AHEAD = 703};
};
struct BackUpGoal {raio_mppi::Vector3 target; double speed, time_allowance;};
struct BackUpActionResult
{
  enum {NONE = 0, TIMEOUT = 711, TF_ERROR = 712, INVALID_INPUT = 713, COLLISION_AHEAD = 714};
};
struct WaitAction {struct Goal {double time;};};

struct RecoveryParameters
{
  double radius, padding, look_ahead, frequency, min_rotation, max_rotation, acceleration;
};

class LocalCollisionChecker
{
public:
  LocalCollisionChecker(const RecoveryParameters & config)
  : footprint_(nav2_costmap_2d::makeFootprintFromRadius(config.radius))
  {nav2_costmap_2d::padFootprint(footprint_, config.padding);}

  void update(const unsigned char * costs, unsigned int width, unsigned int height,
    double resolution, double x, double y)
  {
    map_.resizeMap(width, height, resolution, x, y);
    std::memcpy(map_.getCharMap(), costs, static_cast<std::size_t>(width) * height);
  }

  bool isCollisionFree(const raio_mppi::PlanarPose & pose, bool)
  {
    using namespace nav2_costmap_2d;
    FootprintCollisionChecker<Costmap2D *> checker(&map_);
    unsigned int x, y;
    return checker.worldToMap(pose.x, pose.y, x, y) &&
      checker.footprintCostAtPose(pose.x, pose.y, pose.theta, footprint_) < LETHAL_OBSTACLE;
  }

private:
  nav2_costmap_2d::Costmap2D map_;
  nav2_costmap_2d::Footprint footprint_;
};

class Behavior
{
public:
  explicit Behavior(const RecoveryParameters & config)
  : local_collision_checker_(std::make_unique<LocalCollisionChecker>(config)),
    cycle_frequency_(config.frequency), simulate_ahead_time_(config.look_ahead) {}

  void update(double now, const double * pose, const unsigned char * costs, unsigned int width,
    unsigned int height, double resolution, double x, double y)
  {
    now_ = now;
    pose_.pose = {{pose[0], pose[1], 0}, raio_mppi::quaternionAt(pose[2])};
    if (costs) {
      local_collision_checker_->update(costs, width, height, resolution, x, y);
    }
    stopRobot();
  }

  raio_mppi::Twist velocity() const {return output_;}

protected:
  void stopRobot() {output_ = {};}
  std::unique_ptr<LocalCollisionChecker> local_collision_checker_;
  raio_mppi::PoseStamped pose_;
  raio_mppi::Twist output_;
  double cycle_frequency_, simulate_ahead_time_;
  double now_{}, end_time_{}, command_time_allowance_{};
};

class Spin : public Behavior
{
public:
  explicit Spin(const RecoveryParameters & config)
  : Behavior(config), min_rotational_vel_(config.min_rotation),
    max_rotational_vel_(config.max_rotation), rotational_acc_lim_(config.acceleration) {}

  ResultStatus onRun(std::shared_ptr<const SpinActionGoal>);
  ResultStatus onCycleUpdate();

private:
  bool isCollisionFree(const double &, const raio_mppi::Twist &, raio_mppi::PlanarPose &);
  double min_rotational_vel_, max_rotational_vel_, rotational_acc_lim_;
  double cmd_yaw_{}, prev_yaw_{}, relative_yaw_{};
};

class BackUp : public Behavior
{
public:
  using Behavior::Behavior;
  ResultStatus onRun(std::shared_ptr<const BackUpGoal>);
  ResultStatus onCycleUpdate();

private:
  bool isCollisionFree(const double &, const raio_mppi::Twist &, raio_mppi::PlanarPose &);
  raio_mppi::PoseStamped initial_pose_;
  double command_x_{}, command_speed_{};
};

class Wait : public Behavior
{
public:
  using Behavior::Behavior;
  ResultStatus onRun(std::shared_ptr<const WaitAction::Goal>);
  ResultStatus onCycleUpdate();
private:
  double wait_end_{};
};

#include "spin.inc"
#include "backup.inc"
#include "wait.inc"

struct Recovery
{
  explicit Recovery(const RecoveryParameters & config) : spin(config), backup(config), wait(config) {}
  Spin spin;
  BackUp backup;
  Wait wait;
};
}

using nav2_behaviors::Recovery;

extern "C" Recovery * raio_recovery_create(const double * config)
{
  try {
    return new Recovery({config[0], config[1], config[2], config[3], config[4], config[5], config[6]});
  } catch (...) {
    return nullptr;
  }
}

extern "C" void raio_recovery_destroy(Recovery * recovery) {delete recovery;}

extern "C" int raio_recovery_step(Recovery * recovery, int op, bool start, double length,
  double speed, double allowance, double now, const double * pose, const unsigned char * costs,
  unsigned int width, unsigned int height, double resolution, double x, double y,
  double * command, std::uint16_t * error)
{
  using namespace nav2_behaviors;
  try {
    ResultStatus status{Status::FAILED};
    raio_mppi::Twist velocity;
    if (op == 4) {
      auto & action = recovery->spin;
      action.update(now, pose, costs, width, height, resolution, x, y);
      status = start ? action.onRun(std::make_shared<const SpinActionGoal>(
          SpinActionGoal{length, allowance})) : action.onCycleUpdate();
      velocity = action.velocity();
    } else if (op == 5) {
      auto & action = recovery->wait;
      action.update(now, pose, nullptr, width, height, resolution, x, y);
      status = start ? action.onRun(std::make_shared<const WaitAction::Goal>(
          WaitAction::Goal{length})) : action.onCycleUpdate();
    } else if (op == 6) {
      auto & action = recovery->backup;
      action.update(now, pose, costs, width, height, resolution, x, y);
      status = start ? action.onRun(std::make_shared<const BackUpGoal>(
          BackUpGoal{{length, 0, 0}, speed, allowance})) : action.onCycleUpdate();
      velocity = action.velocity();
    } else {
      return -2;
    }
    command[0] = velocity.linear.x;
    command[1] = velocity.linear.y;
    command[2] = velocity.angular.z;
    *error = status.code;
    return start && status.status == Status::SUCCEEDED ? 0 : static_cast<int>(status.status);
  } catch (...) {
    return -2;
  }
}
