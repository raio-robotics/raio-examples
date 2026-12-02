"""Prepare Nav2's MPPI optimizer sources for the native Raio transport bindings."""
from pathlib import Path
import re
import sys

source, output = map(Path, sys.argv[1:])
mppi = source / "nav2_mppi_controller"
critics = (
    "constraint", "cost", "goal", "goal_angle", "path_align", "path_follow",
    "path_angle", "prefer_forward",
)


def replace_once(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f"Expected one occurrence of {old!r}")
    return text.replace(old, new)


def write(name, text):
    path = output / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)


def adapt(text):
    text = re.sub(
        r'^#include ["<](?:rclcpp(?:_lifecycle)?/|geometry_msgs/|nav_msgs/|'
        r'builtin_interfaces/|tf2/|tf2_geometry_msgs/|angles/|pluginlib/|'
        r'visualization_msgs/|nav2_util/(?:node_utils|robot_utils)|'
        r'nav2_core/|nav2_costmap_2d/inflation_layer\.hpp)[^">\n]*[">]$',
        '#include "mppi_runtime.hpp"', text, flags=re.MULTILINE,
    )
    text = text.replace("nav_msgs::msg::Path", "raio_mppi::Path")
    for name in ("Pose", "Twist", "Vector3"):
        text = text.replace(f"geometry_msgs::msg::{name}", f"raio_mppi::{name}")
    return text


headers = mppi / "include" / "nav2_mppi_controller"
for path in headers.rglob("*.hpp"):
    if path.stem in ("controller", "path_handler", "trajectory_visualizer", "parameters_handler"):
        continue
    text = path.read_text()
    if path.stem == "utils":
        # The numerical code starts with toTwistStamped. The preceding helpers
        # construct messages for the ROS marker publisher.
        start = text.index("using xt::evaluation_strategy::immediate;")
        end = text.index(" * @brief Convert data into TwistStamped", start)
        text = text[:start] + "using xt::evaluation_strategy::immediate;\n\n/**\n" + text[end:]
    if path.stem == "path_angle_critic":
        text = replace_once(text, "std::string modeToStr(", "inline std::string modeToStr(")
    if path.stem == "critic_manager":
        text, count = re.subn(r'^.*std::unique_ptr<pluginlib::ClassLoader<.*\n', '', text,
                             flags=re.MULTILINE)
        if count != 1:
            raise ValueError("Expected one pluginlib loader declaration")
    write("nav2_mppi_controller/" + str(path.relative_to(headers)), adapt(text))

write("nav2_mppi_controller/tools/parameters_handler.hpp",
      '#pragma once\n#include "mppi_runtime.hpp"\n')

for name in ("optimizer.cpp", "noise_generator.cpp", "critic_manager.cpp",
             *(f"critics/{name}_critic.cpp" for name in critics)):
    text = (mppi / "src" / name).read_text()
    if name == "critic_manager.cpp":
        start = text.index("  if (!loader_)")
        end = text.index("  critics_.clear();", start)
        text = text[:start] + text[end:]
        text = replace_once(text, "loader_->createUnmanagedInstance(fullname)",
                            "raio_mppi::createCritic(name)")
        text = text.replace('namespace mppi\n', '''namespace raio_mppi
{
mppi::critics::CriticFunction * createCritic(const std::string & name);
}

namespace mppi
''', 1)
    if name == "critics/cost_critic.cpp":
        text = replace_once(text, """  const auto inflation_layer = nav2_costmap_2d::InflationLayer::getInflationLayer(
    costmap,
    inflation_layer_name_);
  if (inflation_layer != nullptr) {
    const double resolution = costmap->getCostmap()->getResolution();
    double inflation_radius = inflation_layer->getInflationRadius();""", """  const auto inflation_layer = nav2_costmap_2d::getInflationInfo(
    *costmap->getLayeredCostmap(), inflation_layer_name_);
  if (inflation_layer) {
    double inflation_radius = inflation_layer->radius;""")
        text = replace_once(text, "inflation_layer->computeCost(circum_radius / resolution)",
                            "inflation_layer->circumscribed_cost")
    if name.startswith("critics/"):
        text = text.split("#include <pluginlib/class_list_macros.hpp>")[0]
    write(name, adapt(text))

costmap = source / "nav2_costmap_2d"
header = costmap / "include/nav2_costmap_2d/footprint_collision_checker.hpp"
write("nav2_costmap_2d/" + header.name, adapt(header.read_text()))
text = (costmap / "src/footprint_collision_checker.cpp").read_text()
write("footprint_collision_checker.cpp",
      adapt(text.replace('#include "nav2_costmap_2d/footprint.hpp"', "")))
write("nav2_costmap_2d/costmap_2d_ros.hpp",
      '#pragma once\n#include "mppi_runtime.hpp"\n')

# PathHandler owns path pruning, inversion handling, and costmap bounds.
# Only the pose transform call crosses into the native frame provider.
geometry = source / "nav2_util/include/nav2_util/geometry_utils.hpp"
text = geometry.read_text()
start = text.index("inline double euclidean_distance(\n  const geometry_msgs::msg::Pose &")
end = text.index(" * @brief Calculate", text.index("inline Iter first_after_integrated_distance", start))
end = text.rindex("/**", start, end)
write("nav2_util/geometry_utils.hpp", adapt(text[:text.index("#ifndef")] + '''
#pragma once
#include "mppi_runtime.hpp"
namespace nav2_util::geometry_utils
{
''' + text[start:end] + '''
inline raio_mppi::Quaternion orientationAroundZAxis(double yaw)
{
  return raio_mppi::quaternionAt(yaw);
}
}
''').replace("raio_mppi::Pose2D", "raio_mppi::PlanarPose"))

text = (headers / "tools/path_handler.hpp").read_text()
text = replace_once(text, '#include "tf2_ros/buffer.h"', '#include "mppi_runtime.hpp"')
write("nav2_mppi_controller/tools/path_handler.hpp",
      adapt(text.replace("tf2_ros::Buffer", "raio_mppi::PlanTransform")))

text = (mppi / "src/path_handler.cpp").read_text()
start = text.index("  try {", text.index("bool PathHandler::transformPose("))
end = text.index("\n}\n", start)
text = text[:start] + "  return tf_buffer_->transform(in_pose, out_pose, frame);\n" + text[end:]
write("path_handler.cpp", adapt(text.replace("tf2_ros::Buffer", "raio_mppi::PlanTransform")))

controller = source / "nav2_controller/plugins"
text = (controller / "simple_goal_checker.cpp").read_text()
methods = text[text.index("void SimpleGoalChecker::reset()"):
               text.index("rcl_interfaces::msg::SetParametersResult\nSimpleGoalChecker::")]
write("goal_checker.inc", adapt(text[:text.index("#include")] + methods))

text = (controller / "simple_progress_checker.cpp").read_text()
methods = text[text.index("bool SimpleProgressChecker::check("):
               text.index("rcl_interfaces::msg::SetParametersResult\nSimpleProgressChecker::")]
methods = replace_once(methods, "nav_2d_utils::poseToPose2D(current_pose.pose)",
                       "raio_mppi::planar(current_pose.pose)")
methods = methods.replace("clock_->now()", "stamp_")
write("progress_checker.inc", adapt(text[:text.index("#include")] + methods)
      .replace("raio_mppi::Pose2D", "raio_mppi::PlanarPose"))

# Reuse the stock planner's coordinate conversions, tolerance search, and
# path extraction. The native entry point supplies costmap data and time.
planner = source / "nav2_navfn_planner"
text = (planner / "src/navfn_planner.cpp").read_text()
start = text.index("nav_msgs::msg::Path NavfnPlanner::createPlan(")
end = text.index("rcl_interfaces::msg::SetParametersResult\nNavfnPlanner::", start)
methods = text[start:end].replace("clock_->now()", "stamp_")
write("navfn_planner.inc", adapt(text[:text.index("#include")] + methods))
header = (planner / "include/nav2_navfn_planner/navfn_planner.hpp").read_text()
start = header.index("  inline double squared_distance(")
end = header.index("\n  }", start) + len("\n  }")
write("navfn_distance.inc", adapt(header[:header.index("#ifndef")] + header[start:end] + "\n"))

collision = source / "nav2_collision_monitor/src"
text = (collision / "polygon.cpp").read_text()
functions = [
    ("std::string Polygon::getName()", "ActionType Polygon::getActionType()"),
    ("double Polygon::getTimeBeforeCollision()", "void Polygon::getPolygon("),
    ("bool Polygon::isShapeSet()", "void Polygon::updatePolygon("),
    ("int Polygon::getPointsInside(", "void Polygon::publish()"),
    ("inline bool Polygon::isPointInside(", "bool Polygon::getPolygonFromString("),
]
write("collision_polygon.inc", text[:text.index("#include")] +
      "\n".join(text[text.index(a):text.index(b, text.index(a))] for a, b in functions))
text = (collision / "collision_monitor_node.cpp").read_text()
write("collision_approach.inc", text[:text.index("#include")] +
      text[text.index("bool CollisionMonitor::processApproach("):
           text.index("void CollisionMonitor::notifyActionState(")])
