#include <chrono>
#include <cstddef>
#include <deque>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>

#include <gz/msgs/twist.pb.h>
#include <gz/transport/Node.hh>

namespace
{
using Clock = std::chrono::steady_clock;
constexpr std::size_t max_pending_odometry = 512;

struct Received
{
  std::string data;
  Clock::time_point time;
};

struct Messages
{
  Received clock;
  std::deque<Received> odometry;
  Received scan;
};

struct Inbox
{
  Messages pending;
  std::mutex mutex;
};

class Transport
{
public:
  Transport() : inbox_(std::make_shared<Inbox>()),
    motor_(node_.Advertise<gz::msgs::Twist>("/cmd_vel"))
  {
    if (!motor_ ||
      !subscribe_latest("/world/default/clock", "gz.msgs.Clock", &Messages::clock) ||
      !subscribe_latest("/scan", "gz.msgs.LaserScan", &Messages::scan) ||
      !node_.SubscribeRaw("/odom",
        [inbox = inbox_](const char * data, std::size_t size, const gz::transport::MessageInfo &) {
          std::lock_guard<std::mutex> lock(inbox->mutex);
          auto & queue = inbox->pending.odometry;
          queue.push_back({std::string(data, size), Clock::now()});
          if (queue.size() > max_pending_odometry) {
            queue.pop_front();
          }
        }, "gz.msgs.Odometry"))
    {
      throw std::runtime_error("Could not initialize Gazebo Transport");
    }
  }

  std::size_t poll()
  {
    latest_.clock.data.clear();
    latest_.odometry.clear();
    latest_.scan.data.clear();
    std::lock_guard<std::mutex> lock(inbox_->mutex);
    std::swap(latest_.clock, inbox_->pending.clock);
    latest_.odometry.swap(inbox_->pending.odometry);
    std::swap(latest_.scan, inbox_->pending.scan);
    return latest_.odometry.size();
  }

  const Received * message(int topic, std::size_t index) const
  {
    switch (topic) {
      case 0: return &latest_.clock;
      case 1: return index < latest_.odometry.size() ? &latest_.odometry[index] : nullptr;
      case 2: return &latest_.scan;
      default: return nullptr;
    }
  }

  bool publish(double x, double y, double yaw)
  {
    gz::msgs::Twist command;
    command.mutable_linear()->set_x(x);
    command.mutable_linear()->set_y(y);
    command.mutable_angular()->set_z(yaw);
    return motor_.Publish(command);
  }

private:
  bool subscribe_latest(const std::string & topic, const std::string & type,
    Received Messages::* slot)
  {
    return node_.SubscribeRaw(topic,
      [inbox = inbox_, slot](
        const char * data, std::size_t size, const gz::transport::MessageInfo &)
      {
        std::lock_guard<std::mutex> lock(inbox->mutex);
        inbox->pending.*slot = {std::string(data, size), Clock::now()};
      }, type);
  }

  // Gazebo may retain a callback after unsubscription. Its capture owns
  // the inbox until the reception thread releases the last handler.
  std::shared_ptr<Inbox> inbox_;
  gz::transport::Node node_;
  gz::transport::Node::Publisher motor_;
  Messages latest_;
};
}

extern "C"
{
Transport * turtlebot3_gazebo_open()
{
  try {
    return new Transport();
  } catch (const std::exception &) {
    return nullptr;
  }
}

void turtlebot3_gazebo_close(Transport * transport)
{
  delete transport;
}

std::size_t turtlebot3_gazebo_poll(Transport * transport)
{
  return transport->poll();
}

const char * turtlebot3_gazebo_message(
  const Transport * transport, int topic, std::size_t index, std::size_t * size, double * age)
{
  const auto * message = transport->message(topic, index);
  if (!message || message->data.empty()) {
    return nullptr;
  }
  *size = message->data.size();
  *age = std::chrono::duration<double>(Clock::now() - message->time).count();
  return message->data.data();
}

bool turtlebot3_gazebo_publish(Transport * transport, double x, double y, double yaw)
{
  try {
    return transport->publish(x, y, yaw);
  } catch (const std::exception &) {
    return false;
  }
}
}
