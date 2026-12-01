#pragma once

#include <utility>
#include "native_costmap_types.hpp"

namespace nav2_costmap_2d
{
std::pair<double, double> calculateMinAndMaxDistances(
  const std::vector<geometry_msgs::msg::Point> & footprint);
void transformFootprint(double x, double y, double theta,
  const std::vector<geometry_msgs::msg::Point> & footprint,
  std::vector<geometry_msgs::msg::Point> & oriented);
void padFootprint(std::vector<geometry_msgs::msg::Point> & footprint, double padding);
std::vector<geometry_msgs::msg::Point> makeFootprintFromRadius(double radius);
}
