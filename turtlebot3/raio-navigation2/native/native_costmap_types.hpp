#pragma once

#include <cstdint>
#include <string>
#include <vector>

// Data shapes used by the ROS-independent Costmap2D methods.
namespace geometry_msgs::msg
{
struct Point
{
  double x{}, y{}, z{};
};
}
namespace nav_msgs::msg
{
struct OccupancyGrid
{
  struct Info
  {
    std::uint32_t width{}, height{};
    float resolution{};
    struct Origin
    {
      geometry_msgs::msg::Point position;
    } origin;
  } info;
  struct Header {std::string frame_id;} header;
  std::vector<std::int8_t> data;
};
}
