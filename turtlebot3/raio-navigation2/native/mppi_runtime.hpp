#pragma once

#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include "native_costmap_types.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"

#define RCLCPP_WARN(...) ((void)0)
#define RCLCPP_INFO(...) ((void)0)
#define RCLCPP_ERROR(...) ((void)0)

namespace builtin_interfaces::msg
{
struct Time {std::int32_t sec{}; std::uint32_t nanosec{};};
}

namespace raio_mppi
{
struct Header {builtin_interfaces::msg::Time stamp; std::string frame_id;};
struct Vector3 {double x{}, y{}, z{};};
struct Quaternion
{
  double x{}, y{}, z{}, w{1.0};
  bool operator!=(const Quaternion & other) const
  {
    return x != other.x || y != other.y || z != other.z || w != other.w;
  }
};
inline Quaternion quaternionAt(double yaw)
{
  return {0.0, 0.0, std::sin(yaw / 2), std::cos(yaw / 2)};
}
struct Pose {geometry_msgs::msg::Point position; Quaternion orientation;};
struct Twist {Vector3 linear, angular;};
struct PoseStamped {Header header; Pose pose;};
struct TwistStamped {Header header; Twist twist;};
struct Path {Header header; std::vector<PoseStamped> poses;};
}

namespace rclcpp
{
struct Logger {};
inline Logger get_logger(const char *) {return {};}
struct Parameter
{
  double value;
  double as_double() const {return value;}
};
}

namespace rclcpp_lifecycle
{
struct LifecycleNode
{
  using WeakPtr = std::weak_ptr<LifecycleNode>;
  rclcpp::Logger get_logger() const {return {};}
};
}

namespace nav2_core
{
struct ControllerException : std::runtime_error {using std::runtime_error::runtime_error;};
struct NoValidControl : ControllerException {using ControllerException::ControllerException;};
struct InvalidPath : ControllerException {using ControllerException::ControllerException;};
struct ControllerTFError : ControllerException {using ControllerException::ControllerException;};
struct FailedToMakeProgress : ControllerException {using ControllerException::ControllerException;};
struct GoalChecker
{
  virtual ~GoalChecker() = default;
  virtual bool getTolerances(raio_mppi::Pose &, raio_mppi::Twist &) = 0;
};
}

namespace tf2
{
inline double getYaw(const raio_mppi::Quaternion & q)
{
  // The binding accepts planar poses. Keep the general quaternion expression
  // used by tf2 for the non-singular branch.
  return std::atan2(2.0 * (q.x * q.y + q.w * q.z),
    q.w * q.w + q.x * q.x - q.y * q.y - q.z * q.z);
}
}

namespace raio_mppi
{
struct PlanarPose {double x{}, y{}, theta{};};

inline PlanarPose planar(const Pose & pose)
{
  return {pose.position.x, pose.position.y, tf2::getYaw(pose.orientation)};
}

inline PlanarPose compose(const PlanarPose & parent, const PlanarPose & child)
{
  const double c = std::cos(parent.theta), s = std::sin(parent.theta);
  return {parent.x + c * child.x - s * child.y, parent.y + s * child.x + c * child.y,
    parent.theta + child.theta};
}

inline PlanarPose inverse(const PlanarPose & pose)
{
  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  return {-c * pose.x - s * pose.y, s * pose.x - c * pose.y, -pose.theta};
}

class PlanTransform
{
public:
  void update(PlanarPose map_from_odom) {map_from_odom_ = map_from_odom;}

  bool transform(const PoseStamped & source, PoseStamped & target, const std::string & frame) const
  {
    if (source.header.frame_id == frame) {
      target = source;
      return true;
    }
    const auto & from = source.header.frame_id;
    if ((from != "map" || frame != "odom") && (from != "odom" || frame != "map")) {
      return false;
    }
    const auto offset = frame == "map" ? map_from_odom_ : inverse(map_from_odom_);
    const auto p = compose(offset, planar(source.pose));
    target = source;
    target.header.frame_id = frame;
    target.pose.position.x = p.x;
    target.pose.position.y = p.y;
    target.pose.orientation = quaternionAt(p.theta);
    return true;
  }

private:
  PlanarPose map_from_odom_{};
};
}

namespace angles
{
inline double normalize_angle(double angle)
{
  const double result = std::fmod(angle + M_PI, 2.0 * M_PI);
  return result <= 0.0 ? result + M_PI : result - M_PI;
}

inline double shortest_angular_distance(double from, double to)
{
  return normalize_angle(to - from);
}
}

namespace nav2_costmap_2d
{
class Costmap2DROS
{
public:
  Costmap2DROS(std::string base_frame, bool track_unknown)
  : costmap_("odom", true, track_unknown), base_frame_(std::move(base_frame)) {}

  Costmap2D * getCostmap() {return costmap_.getCostmap();}
  LayeredCostmap * getLayeredCostmap() {return &costmap_;}
  const std::string & getGlobalFrameID() const {return global_frame_;}
  const std::string & getBaseFrameID() const {return base_frame_;}
  const auto & getRobotFootprint() {return costmap_.getFootprint();}
  bool getUseRadius() const {return true;}

private:
  LayeredCostmap costmap_;
  std::string base_frame_, global_frame_ = "odom";
};
}

namespace mppi
{
enum class ParameterType {Dynamic, Static};

struct ParametersHandler
{
  using Value = std::variant<double, bool, std::string, std::vector<std::string>>;
  std::unordered_map<std::string, Value> values;

  auto getParamGetter(const std::string & scope) const
  {
    return [this, scope](auto & output, const std::string & name, auto fallback,
                         ParameterType = ParameterType::Dynamic) {
      const auto it = values.find(scope.empty() ? name : scope + "." + name);
      if (it == values.end()) {
        output = fallback;
        return;
      }
      using Type = std::decay_t<decltype(fallback)>;
      if constexpr (std::is_arithmetic_v<Type> && !std::is_same_v<Type, bool>) {
        output = static_cast<std::decay_t<decltype(output)>>(std::get<double>(it->second));
      } else {
        output = std::get<Type>(it->second);
      }
    };
  }

  // Configuration is immutable for one native optimizer instance.
  void addPostCallback(std::function<void()>) {}
  void addDynamicParamCallback(const std::string &, std::function<void(const rclcpp::Parameter &)>) {}
};
}
