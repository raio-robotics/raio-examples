#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"

// The filtered source uses logging only to report a cache resize.
#define RCLCPP_WARN(...) ((void)0)
#define RCLCPP_DEBUG(...) ((void)0)
#define RCLCPP_ERROR(...) ((void)0)

namespace nav2_costmap_2d
{
#include "inflation_data.hpp"

class InflationLayer : public Layer
{
public:
  InflationLayer(LayeredCostmap & parent, double radius, double scaling, double inscribed,
    bool inflate_unknown, bool inflate_around_unknown)
  : Layer(parent, "inflation_layer"), inflation_radius_(radius), inscribed_radius_(inscribed),
    cost_scaling_factor_(scaling), inflate_unknown_(inflate_unknown),
    inflate_around_unknown_(inflate_around_unknown) {}

  double getInflationRadius() const {return inflation_radius_;}
  unsigned char costAtDistance(double cells) const {return computeCost(cells);}

  void updateCosts(Costmap2D &, int, int, int, int) override;
  void matchSize() override;
  void reset() override
  {
    matchSize();
    current_ = false;
    need_reinflation_ = true;
  }
  void onFootprintChanged() override;
  void updateBounds(double, double, double, double *, double *, double *, double *) override;

private:
  Costmap2D::mutex_t * getMutex() {return &access_;}
  void enqueue(unsigned int index, unsigned int mx, unsigned int my,
    unsigned int src_x, unsigned int src_y);
  void computeCaches();
  int generateIntegerDistances();

#include "inflation_methods.hpp"

  unsigned int cellDistance(double meters)
  {
    return layered_costmap_->getCostmap()->cellDistance(meters);
  }

  double inflation_radius_, inscribed_radius_, cost_scaling_factor_;
  bool inflate_unknown_, inflate_around_unknown_;
  unsigned int cell_inflation_radius_ = 0;
  double resolution_ = 0.0;
  unsigned int cached_cell_inflation_radius_ = 0, cache_length_ = 0;
  bool need_reinflation_ = false;
  double last_min_x_ = std::numeric_limits<double>::lowest();
  double last_min_y_ = std::numeric_limits<double>::lowest();
  double last_max_x_ = std::numeric_limits<double>::max();
  double last_max_y_ = std::numeric_limits<double>::max();
  std::vector<std::vector<CellData>> inflation_cells_;
  std::vector<bool> seen_;
  std::vector<unsigned char> cached_costs_;
  std::vector<double> cached_distances_;
  std::vector<std::vector<int>> distance_matrix_;
  Costmap2D::mutex_t access_;
};

#include "inflation_bounds.inc"
#include "inflation_update.inc"

std::shared_ptr<Layer> makeInflation(
  LayeredCostmap & map, double radius, double scaling, double inscribed,
  bool inflate_unknown, bool inflate_around_unknown)
{
  return std::make_shared<InflationLayer>(
    map, radius, scaling, inscribed, inflate_unknown, inflate_around_unknown);
}
std::optional<InflationInfo> getInflationInfo(LayeredCostmap & map, const std::string & name)
{
  for (const auto & plugin : *map.getPlugins()) {
    const auto layer = std::dynamic_pointer_cast<InflationLayer>(plugin);
    if (layer && (name.empty() || plugin->getName() == name)) {
      const double cells = map.getCircumscribedRadius() / map.getCostmap()->getResolution();
      return InflationInfo{layer->getInflationRadius(), layer->costAtDistance(cells)};
    }
  }
  return std::nullopt;
}
}  // namespace nav2_costmap_2d

namespace
{
struct CostmapInflation
{
  nav2_costmap_2d::LayeredCostmap map{"map", false, false};
  std::shared_ptr<nav2_costmap_2d::Layer> layer;

  CostmapInflation(unsigned int width, unsigned int height, double resolution,
    double radius, double scaling, double inscribed, bool unknown, bool around_unknown)
  : layer(nav2_costmap_2d::makeInflation(map, radius, scaling, inscribed, unknown, around_unknown))
  {
    map.addPlugin(layer);
    map.resizeMap(width, height, resolution, 0, 0);
  }
};
}

extern "C" void * raio_inflation_create(unsigned int width, unsigned int height,
  double resolution, double radius, double scaling, double inscribed,
  bool inflate_unknown, bool inflate_around_unknown)
{
  try {
    return new CostmapInflation(width, height, resolution, radius, scaling, inscribed,
      inflate_unknown, inflate_around_unknown);
  } catch (...) {
    return nullptr;
  }
}

extern "C" void raio_inflation_destroy(void * instance)
{
  delete static_cast<CostmapInflation *>(instance);
}

extern "C" int raio_inflation_apply(void * instance, const unsigned char * input,
  unsigned char * output)
{
  try {
    auto & state = *static_cast<CostmapInflation *>(instance);
    auto & grid = *state.map.getCostmap();
    int width = grid.getSizeInCellsX();
    int height = grid.getSizeInCellsY();
    auto size = static_cast<size_t>(width) * height;
    std::copy_n(input, size, grid.getCharMap());
    state.layer->updateCosts(grid, 0, 0, width, height);
    std::copy_n(grid.getCharMap(), size, output);
    return 0;
  } catch (...) {
    return -1;
  }
}
