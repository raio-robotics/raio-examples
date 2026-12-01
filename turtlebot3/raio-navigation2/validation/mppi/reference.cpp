#include <chrono>
#include <thread>
#include "lifecycle_msgs/msg/state.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include "nav2_controller/plugins/simple_goal_checker.hpp"
#include "nav2_mppi_controller/optimizer.hpp"

geometry_msgs::msg::PoseStamped readPose(std::istream & input)
{
  geometry_msgs::msg::PoseStamped pose;
  double yaw;
  input >> pose.pose.position.x >> pose.pose.position.y >> yaw;
  pose.header.frame_id = "odom";
  pose.pose.orientation.z = std::sin(yaw / 2);
  pose.pose.orientation.w = std::cos(yaw / 2);
  return pose;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto args = rclcpp::remove_ros_arguments(argc, argv);
  if (args.size() != 2) {
    throw std::invalid_argument("Expected the fixture path before --ros-args");
  }
  std::ifstream fixture(args[1]);
  fixture.exceptions(std::ios::badbit | std::ios::failbit);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("controller_server");
  auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("local_costmap");
  if (map->configure().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
    throw std::runtime_error("Unable to configure the stock local costmap");
  }
  auto * grid = map->getCostmap();
  nav2_controller::SimpleGoalChecker goal_checker;
  goal_checker.initialize(node, "general_goal_checker", map);
  mppi::ParametersHandler parameters(node);
  mppi::Optimizer optimizer;
  optimizer.initialize(node, "FollowPath", map, &parameters);

  int frames;
  fixture >> frames;
  for (int index = 0; index < frames; ++index) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    unsigned width, height;
    double origin_x, origin_y;
    fixture >> width >> height >> origin_x >> origin_y;
    const auto pose = readPose(fixture);
    geometry_msgs::msg::Twist speed;
    fixture >> speed.linear.x >> speed.linear.y >> speed.angular.z;
    const auto goal = readPose(fixture);
    std::size_t count;
    fixture >> count;
    nav_msgs::msg::Path path;
    path.header.frame_id = "odom";
    for (std::size_t i = 0; i < count; ++i) {
      path.poses.push_back(readPose(fixture));
    }
    if (grid->getSizeInCellsX() != width || grid->getSizeInCellsY() != height ||
      grid->getOriginX() != origin_x || grid->getOriginY() != origin_y)
    {
      grid->resizeMap(width, height, grid->getResolution(), origin_x, origin_y);
    }
    for (std::size_t i = 0; i < static_cast<std::size_t>(width) * height; ++i) {
      unsigned value;
      fixture >> value;
      grid->getCharMap()[i] = static_cast<unsigned char>(value);
    }
    try {
      const auto result = optimizer.evalControl(pose, speed, path, goal.pose, &goal_checker);
      std::cout << std::setprecision(17) << "RESULT " << index << ' ' <<
        result.twist.linear.x << ' ' << result.twist.linear.y << ' ' <<
        result.twist.angular.z << std::endl;
    } catch (const nav2_core::NoValidControl &) {
      std::cout << "RESULT " << index << " blocked" << std::endl;
    }
  }
  optimizer.shutdown();
  map->cleanup();
  rclcpp::shutdown();
}
