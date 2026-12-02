"""Extract navigation kernels from the hash-verified Navigation2 release."""

from pathlib import Path
import sys


source, target = map(Path, sys.argv[1:])
header = (source / "include/nav2_costmap_2d/inflation_layer.hpp").read_text()
plugin = (source / "plugins/inflation_layer.cpp").read_text()
grid = (source / "include/nav2_costmap_2d/costmap_2d.hpp").read_text()


def between(text, before, after):
    if text.count(before) != 1 or text.count(after) != 1:
        raise ValueError(f"Unexpected upstream source boundaries around {before!r}")
    start = text.index(before)
    return text[start:text.index(after, start)].rstrip() + "\n"


def preserve_notice(text, start):
    return text[:text.index(start)]


includes = '#include "geometry_msgs/msg/point.hpp"\n#include "nav_msgs/msg/occupancy_grid.hpp"'
if grid.count(includes) != 1:
    raise ValueError("Unexpected upstream Costmap2D message includes")
directory = target / "nav2_costmap_2d"
directory.mkdir(parents=True, exist_ok=True)
(directory / "costmap_2d.hpp").write_text(
    grid.replace(includes, '#include "native_costmap_types.hpp"')
)

data = between(header, "\nclass CellData\n", "/**\n * @class InflationLayer")
cost = between(header, "  inline unsigned char computeCost(", "  static std::shared_ptr<")
lookups = between(header, "  inline double distanceLookup(", "  /**\n   * @brief Compute cached dsitances\n   */\n  void computeCaches();")
update = between(plugin, "void\nInflationLayer::updateCosts(", "/**\n  * @brief Callback executed")
fatal = """RCLCPP_FATAL_EXPRESSION(
      logger_,
      !dist.empty(), "The inflation list must be empty at the beginning of inflation");"""
if update.count(fatal) != 1:
    raise ValueError("Unexpected upstream inflation queue check")
update = update.replace(
    fatal,
    'if (!dist.empty()) {\n'
    '      throw std::logic_error("Inflation queue contains entries before an update");\n'
    '    }',
)
(target / "inflation_data.hpp").write_text(preserve_notice(header, "#ifndef") + data)
(target / "inflation_methods.hpp").write_text(preserve_notice(header, "#ifndef") + cost + lookups)
(target / "inflation_update.inc").write_text(preserve_notice(plugin, "#include") + update)

bounds = between(plugin, "void\nInflationLayer::matchSize(", "void\nInflationLayer::updateCosts(")
(target / "inflation_bounds.inc").write_text(preserve_notice(plugin, "#include") + bounds)
