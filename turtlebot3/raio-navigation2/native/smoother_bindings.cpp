#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

namespace geometry_msgs::msg
{
struct Vector
{
  double x{}, y{}, z{};
  bool operator==(const Vector & rhs) const {return x == rhs.x && y == rhs.y && z == rhs.z;}
};

struct Twist
{
  using SharedPtr = std::shared_ptr<Twist>;
  Vector linear, angular;
  bool operator==(const Twist & rhs) const {return linear == rhs.linear && angular == rhs.angular;}
};

struct Stamp
{
  int64_t sec{}, nanosec{};
  Stamp() = default;
  explicit Stamp(int64_t time) : sec(time / 1000000000), nanosec(time % 1000000000) {}
  int64_t nanos() const {return sec * 1000000000 + nanosec;}
  int64_t operator-(Stamp rhs) const {return nanos() - rhs.nanos();}
  Stamp operator+(int64_t duration) const {return Stamp(nanos() + duration);}
};

struct TwistStamped
{
  using SharedPtr = std::shared_ptr<TwistStamped>;
  struct Header
  {
    Stamp stamp;
    std::string frame_id;
  } header;
  Twist twist;
};
}

namespace nav2_util
{
bool validateTwist(const geometry_msgs::msg::Twist & twist)
{
  using std::isfinite;
  return isfinite(twist.linear.x) && isfinite(twist.linear.y) && isfinite(twist.linear.z) &&
    isfinite(twist.angular.x) && isfinite(twist.angular.y) && isfinite(twist.angular.z);
}
}

#define RCLCPP_ERROR(...) ((void)0)

namespace nav2_velocity_smoother
{
using geometry_msgs::msg::Stamp;
using geometry_msgs::msg::TwistStamped;
using std::abs;
using std::fabs;

struct VelocityOutput
{
  std::unique_ptr<TwistStamped> message;
  void publish(std::unique_ptr<TwistStamped> value) {message = std::move(value);}
};

struct Odometry
{
  TwistStamped getTwistStamped()
  {
    throw std::logic_error("Closed-loop Nav2 odometry averaging needs a separate binding");
  }
};

class VelocitySmoother
{
public:
  VelocitySmoother(double frequency, int64_t timeout, const double * axes, bool scale)
  : smoothing_frequency_(frequency), velocity_timeout_(timeout), scale_velocities_(scale)
  {
    std::copy_n(axes, 3, min_velocities_);
    std::copy_n(axes + 3, 3, max_velocities_);
    std::copy_n(axes + 6, 3, max_accels_);
    std::copy_n(axes + 9, 3, max_decels_);
    std::copy_n(axes + 12, 3, deadband_velocities_);
  }

  void inputCommandStampedCallback(const TwistStamped::SharedPtr message);
  void inputCommandCallback(geometry_msgs::msg::Twist::SharedPtr message);
  void smootherTimer();

  Stamp clock;
  VelocityOutput output;

private:
  Stamp now() const {return clock;}
  double findEtaConstraint(double current, double command, double accel, double decel);
  double applyConstraints(double current, double command, double accel, double decel, double eta);

  double smoothing_frequency_;
  int64_t velocity_timeout_;
  bool scale_velocities_;
  const bool open_loop_ = true;
  const bool stamp_smoothed_velocity_with_smoothing_time_ = false;
  bool stopped_ = false;
  double min_velocities_[3], max_velocities_[3], max_accels_[3], max_decels_[3];
  double deadband_velocities_[3];
  TwistStamped::SharedPtr command_;
  TwistStamped last_cmd_;
  Stamp last_command_time_;
  Odometry * odom_smoother_ = nullptr;
  VelocityOutput * smoothed_cmd_pub_ = &output;
};

#include "smoother_upstream.inc"
}

using nav2_velocity_smoother::VelocitySmoother;

extern "C" void * raio_smoother_create(double frequency, int64_t timeout,
  const double * axes, bool scale)
{
  try {
    return new VelocitySmoother(frequency, timeout, axes, scale);
  } catch (...) {
    return nullptr;
  }
}

extern "C" void raio_smoother_destroy(void * instance)
{
  delete static_cast<VelocitySmoother *>(instance);
}

extern "C" int raio_smoother_command(void * instance, int64_t time, int64_t stamp,
  const double * axes)
{
  try {
    auto & smoother = *static_cast<VelocitySmoother *>(instance);
    auto message = std::make_shared<geometry_msgs::msg::TwistStamped>();
    message->twist.linear.x = axes[0];
    message->twist.linear.y = axes[1];
    message->twist.angular.z = axes[2];
    message->header.stamp = geometry_msgs::msg::Stamp(stamp);
    smoother.clock = geometry_msgs::msg::Stamp(time);
    smoother.inputCommandStampedCallback(message);
    return 0;
  } catch (...) {
    return -1;
  }
}

extern "C" int raio_smoother_tick(void * instance, int64_t time, double * output)
{
  try {
    auto & smoother = *static_cast<VelocitySmoother *>(instance);
    smoother.clock = geometry_msgs::msg::Stamp(time);
    smoother.output.message.reset();
    smoother.smootherTimer();
    if (!smoother.output.message) {
      return 0;
    }
    const auto & twist = smoother.output.message->twist;
    output[0] = twist.linear.x;
    output[1] = twist.linear.y;
    output[2] = twist.angular.z;
    return 1;
  } catch (...) {
    return -1;
  }
}
