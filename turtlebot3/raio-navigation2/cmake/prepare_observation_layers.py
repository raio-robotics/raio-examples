"""Retain the upstream layer update kernels with native observation bindings."""

from pathlib import Path
import sys

source, target = map(Path, sys.argv[1:])
costmap = source / "nav2_costmap_2d"
voxel = source / "nav2_voxel_grid"


def replace(text, old, new=""):
    if text.count(old) != 1:
        raise ValueError(f"Unexpected upstream occurrence of {old[:70]!r}")
    return text.replace(old, new)


def section(text, start, stop, *, from_start=0):
    begin = text.index(start, from_start)
    end = text.index(stop, begin + len(start))
    return text[begin:end]


def write(filename, contents):
    path = target / filename
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(contents)


def notice(text):
    return text[:text.index("#include")]


voxel_header = (voxel / "include/nav2_voxel_grid/voxel_grid.hpp").read_text()
voxel_header = replace(voxel_header, '#include "rclcpp/rclcpp.hpp"', (
    "#include <cassert>\n"
    "#define RCLCPP_INFO(...) ((void)0)\n"
    "#define RCLCPP_DEBUG(...) ((void)0)\n"
))
write("nav2_voxel_grid/voxel_grid.hpp", replace(voxel_header, "  rclcpp::Logger logger;\n"))
voxel_source = (voxel / "src/voxel_grid.cpp").read_text()
write("voxel_grid.cpp", replace(voxel_source, ': logger(rclcpp::get_logger("voxel_grid"))\n'))

header = (costmap / "include/nav2_costmap_2d/layered_costmap.hpp").read_text()
write("nav2_costmap_2d/layered_costmap.hpp", replace(
    header, '#include "nav2_costmap_2d/layer.hpp"', '#include "native_layer.hpp"'))
layered = (costmap / "src/layered_costmap.cpp").read_text()
layered = replace(layered, "#include <rclcpp/clock.hpp>\n")
layered = replace(layered, '#include "nav2_costmap_2d/footprint.hpp"',
                  '#include "native_footprint.hpp"')
layered = replace(layered, section(layered, "  if (isOutofBounds(", "  if (plugins_.size() == 0"))
diagnostics = """#include <stdexcept>
#define RCLCPP_DEBUG(...) ((void)0)
#define RCLCPP_WARN(...) ((void)0)
#define RCLCPP_ERROR(...) ((void)0)
"""
write("layered_costmap.cpp", notice(layered) + diagnostics + layered[len(notice(layered)):])

footprint = (costmap / "src/footprint.cpp").read_text()
pieces = [
    section(footprint, "std::pair<double, double> calculateMinAndMaxDistances(",
            "geometry_msgs::msg::Point32"),
    section(footprint, "void transformFootprint(", "void transformFootprint(",
            from_start=footprint.index("void transformFootprint(")),
    section(footprint, "void padFootprint(", "bool makeFootprintFromString("),
]
# The first range ends before the ROS-specific Point32 message conversions.
pieces[0] = pieces[0][:pieces[0].rindex("\n}\n") + 3]
write("footprint_methods.inc", notice(footprint) + "\n".join(pieces))

base = (costmap / "src/costmap_layer.cpp").read_text()
pieces = [
    section(base, "void CostmapLayer::touch(", "void CostmapLayer::clearArea("),
    section(base, "void CostmapLayer::addExtraBounds(", "void CostmapLayer::updateWithAddition("),
]
write("costmap_layer_methods.inc", notice(base) + "\n".join(pieces))

obstacle = (costmap / "plugins/obstacle_layer.cpp").read_text()
pieces = [
    section(obstacle, "void\nObstacleLayer::updateBounds(", "void\nObstacleLayer::addStaticObservation("),
    section(obstacle, "void\nObstacleLayer::raytraceFreespace(", "void\nObstacleLayer::activate()"),
    section(obstacle, "void\nObstacleLayer::updateRaytraceBounds(", "void\nObstacleLayer::reset()"),
]
write("obstacle_methods.inc", notice(obstacle) + "\n".join(pieces))

plugin = (costmap / "plugins/voxel_layer.cpp").read_text()
bounds = section(plugin, "void VoxelLayer::updateBounds(", "void VoxelLayer::raytraceFreespace(")
bounds = replace(bounds, section(bounds, "  if (publish_voxel_)", "  updateFootprint("),
                 "  publishVoxels();\n\n")
raytrace = section(plugin, "void VoxelLayer::raytraceFreespace(", "void VoxelLayer::updateOrigin(")
raytrace = replace(raytrace, "  auto clearing_endpoints_ = std::make_unique<sensor_msgs::msg::PointCloud2>();\n\n")
raytrace = replace(raytrace, section(raytrace, "  bool publish_clearing_points;", "  // we can pre-compute"))
raytrace = replace(raytrace, section(raytrace, "      if (publish_clearing_points)", "\n    }\n  }"))
raytrace = replace(raytrace, section(raytrace, "  if (publish_clearing_points)", "\n}"))
rolling = section(plugin, "void VoxelLayer::updateOrigin(", "/**\n  * @brief Callback")
reset = section(plugin, "void VoxelLayer::resetMaps()", "void VoxelLayer::updateBounds(")
write("voxel_methods.inc", notice(plugin) + "\n".join((reset, bounds, raytrace, rolling)))

header = (costmap / "include/nav2_costmap_2d/voxel_layer.hpp").read_text()
write("voxel_coordinates.inc", section(header, "  inline bool worldToMap3DFloat(", "  /**\n   * @brief Callback"))

math = (costmap / "include/nav2_costmap_2d/costmap_math.hpp").read_text()
write("nav2_costmap_2d/costmap_math.hpp", replace(
    math, '#include "geometry_msgs/msg/point.hpp"', '#include "native_costmap_types.hpp"'))

static_layer = (costmap / "plugins/static_layer.cpp").read_text()
processing = section(static_layer, "void\nStaticLayer::processMap(", "void\nStaticLayer::incomingMap(")
bounds = section(static_layer, "void\nStaticLayer::updateBounds(", "bool StaticLayer::isEqual(")
rolling_mix = section(bounds, "  } else {\n    // If rolling window", "\n  current_ = true;")
bounds = replace(bounds, rolling_mix,
                 '  } else {\n    throw std::logic_error("The TurtleBot3 static layer uses a fixed map");\n  }\n')
compare = section(static_layer, "bool StaticLayer::isEqual(", "rcl_interfaces::msg::SetParametersResult")
epsilon = next(line for line in static_layer.splitlines() if line.startswith("#define EPSILON"))
write("static_layer_methods.inc", notice(static_layer) + "\n" + epsilon + "\n\n" +
      processing + bounds + compare)
