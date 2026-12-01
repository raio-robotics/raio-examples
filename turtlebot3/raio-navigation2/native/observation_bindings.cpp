#include <array>
#include <cassert>
#include <memory>
#include <stdexcept>
#include <string_view>

#include "native_footprint.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_math.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_voxel_grid/voxel_grid.hpp"

#define RCLCPP_WARN(...) ((void)0)
#define RCLCPP_ERROR(...) ((void)0)

namespace sensor_msgs
{
namespace msg
{
struct PointCloud2
{
  unsigned int width = 0, height = 1;
  std::vector<std::array<float, 3>> points;
};
}

template<typename T>
class PointCloud2ConstIterator
{
public:
  PointCloud2ConstIterator(const msg::PointCloud2 & cloud, std::string_view field)
  : cloud_(&cloud), index_(0), axis_(field == "x" ? 0 : field == "y" ? 1 : 2) {}
  PointCloud2ConstIterator end() const
  {
    auto result = *this;
    result.index_ = cloud_->points.size();
    return result;
  }
  void operator++() {++index_;}
  bool operator!=(const PointCloud2ConstIterator & other) const
  {
    return index_ != other.index_;
  }
  T operator*() const {return cloud_->points[index_][axis_];}

private:
  const msg::PointCloud2 * cloud_;
  size_t index_;
  size_t axis_;
};
}

namespace nav2_costmap_2d
{
#include "footprint_methods.inc"


class CostmapLayer : public Layer, public Costmap2D
{
public:
  using Layer::Layer;
  void matchSize() override;

protected:
  void touch(double x, double y, double *, double *, double *, double *);
  void addExtraBounds(double mx0, double my0, double mx1, double my1);
  void useExtraBounds(double *, double *, double *, double *);
  void updateWithMax(Costmap2D &, int, int, int, int);
  void updateWithMaxWithoutUnknownOverwrite(Costmap2D &, int, int, int, int);
  void updateWithTrueOverwrite(Costmap2D &, int, int, int, int);
  void updateWithOverwrite(Costmap2D &, int, int, int, int);

  double extra_min_x_ = 1e6, extra_min_y_ = 1e6;
  double extra_max_x_ = -1e6, extra_max_y_ = -1e6;
  bool has_extra_bounds_ = false;
};

#include "costmap_layer_methods.inc"

class StaticLayer : public CostmapLayer
{
public:
  explicit StaticLayer(LayeredCostmap & map) : CostmapLayer(map, "static_layer") {}
  void reset() override
  {
    has_updated_data_ = true;
    current_ = false;
  }
  void matchSize() override;
  void updateBounds(double, double, double, double *, double *, double *, double *) override;
  void updateCosts(Costmap2D &, int, int, int, int) override;
  void load(const nav_msgs::msg::OccupancyGrid & grid)
  {
    processMap(grid);
    map_received_ = true;
  }

private:
  void processMap(const nav_msgs::msg::OccupancyGrid &);
  unsigned char interpretValue(unsigned char);
  void updateFootprint(double, double, double, double *, double *, double *, double *);
  bool isEqual(double, double, double);

  std::string map_frame_;
  std::shared_ptr<nav_msgs::msg::OccupancyGrid> map_buffer_;
  unsigned int x_ = 0, y_ = 0, width_ = 0, height_ = 0;
  bool has_updated_data_ = false, map_received_ = false, map_received_in_update_bounds_ = false;
  const bool track_unknown_space_ = true, trinary_costmap_ = true, use_maximum_ = false;
  const bool footprint_clearing_enabled_ = false;
  const unsigned char unknown_cost_value_ = 255, lethal_threshold_ = 100;
  std::vector<geometry_msgs::msg::Point> transformed_footprint_;
  const auto & getFootprint() const {return layered_costmap_->getFootprint();}
};

#include "static_layer_methods.inc"

struct Observation
{
  geometry_msgs::msg::Point origin_;
  std::shared_ptr<sensor_msgs::msg::PointCloud2> cloud_;
  double obstacle_max_range_ = 2.5, obstacle_min_range_ = 0;
  double raytrace_max_range_ = 3.0, raytrace_min_range_ = 0;
};

class ObstacleLayer : public CostmapLayer
{
public:
  ObstacleLayer(LayeredCostmap & parent, const std::string & name, bool rolling, bool unknown)
  : CostmapLayer(parent, name), rolling_window_(rolling)
  {
    setDefaultValue(unknown ? NO_INFORMATION : FREE_SPACE);
  }
  void updateBounds(double, double, double, double *, double *, double *, double *) override;
  void updateCosts(Costmap2D &, int, int, int, int) override;
  void reset() override
  {
    resetMaps();
    current_ = false;
    was_reset_ = true;
  }
  void observe(Observation observation) {latest_ = std::move(observation);}

protected:
  virtual void raytraceFreespace(const Observation &, double *, double *, double *, double *);
  void updateFootprint(double, double, double, double *, double *, double *, double *);
  void updateRaytraceBounds(double, double, double, double, double, double,
    double *, double *, double *, double *);
  bool getMarkingObservations(std::vector<Observation> & result) const
  {
    if (latest_.cloud_) {
      result.push_back(latest_);
    }
    return true;
  }
  bool getClearingObservations(std::vector<Observation> & result) const
  {
    return getMarkingObservations(result);
  }
  const auto & getFootprint() const {return layered_costmap_->getFootprint();}
  bool rolling_window_;
  double min_obstacle_height_ = 0.0, max_obstacle_height_ = 2.0;

private:
  Observation latest_;
  bool was_reset_ = false, footprint_clearing_enabled_ = true;
  CombinationMethod combination_method_ = CombinationMethod::Max;
  std::vector<geometry_msgs::msg::Point> transformed_footprint_;
};

#include "obstacle_methods.inc"

class VoxelLayer : public ObstacleLayer
{
public:
  VoxelLayer(LayeredCostmap & parent, bool unknown)
  : ObstacleLayer(parent, "voxel_layer", true, unknown), voxel_grid_(0, 0, 16) {}

  void updateBounds(double, double, double, double *, double *, double *, double *) override;
  void updateOrigin(double, double) override;
  void matchSize() override
  {
    std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
    ObstacleLayer::matchSize();
    voxel_grid_.resize(size_x_, size_y_, size_z_);
  }
  const unsigned int * voxels() {return voxel_grid_.getData();}

private:
  void resetMaps() override;
  void raytraceFreespace(const Observation &, double *, double *, double *, double *) override;
  // The voxel grid is exported directly at the native boundary after updateMap.
  void publishVoxels() {}
  nav2_voxel_grid::VoxelGrid voxel_grid_;
  double z_resolution_ = 0.05, origin_z_ = 0.0;
  int unknown_threshold_ = 15, mark_threshold_ = 0, size_z_ = 16;

#include "voxel_coordinates.inc"
};

#include "voxel_methods.inc"
}  // namespace nav2_costmap_2d

namespace
{
struct ObservationCostmap
{
  nav2_costmap_2d::LayeredCostmap map;
  std::shared_ptr<nav2_costmap_2d::ObstacleLayer> layer;
  std::shared_ptr<nav2_costmap_2d::StaticLayer> static_layer;
  bool voxel;

  ObservationCostmap(bool voxel_layer, bool unknown, unsigned int width,
    unsigned int height, double resolution, double x, double y, bool composed)
  : map(voxel_layer ? "odom" : "map", voxel_layer, unknown), voxel(voxel_layer)
  {
    if (voxel) {
      layer = std::make_shared<nav2_costmap_2d::VoxelLayer>(map, unknown);
    } else {
      layer = std::make_shared<nav2_costmap_2d::ObstacleLayer>(
        map, "obstacle_layer", false, unknown);
    }
    if (composed && !voxel) {
      static_layer = std::make_shared<nav2_costmap_2d::StaticLayer>(map);
      map.addPlugin(static_layer);
    }
    map.addPlugin(layer);
    if (composed) {
      map.addPlugin(nav2_costmap_2d::makeInflation(map, 0.7, 3.0, 0.0, false, false));
    }
    map.resizeMap(width, height, resolution, x, y);
    auto footprint = nav2_costmap_2d::makeFootprintFromRadius(0.22);
    nav2_costmap_2d::padFootprint(footprint, 0.01);
    map.setFootprint(footprint);
  }
};
}

extern "C" void * raio_observation_costmap_create(bool voxel_layer, bool unknown,
  unsigned int width, unsigned int height, double resolution, double x, double y, bool composed)
{
  try {
    return new ObservationCostmap(voxel_layer, unknown, width, height, resolution, x, y, composed);
  } catch (...) {
    return nullptr;
  }
}

extern "C" int raio_observation_costmap_static(void * instance, const int8_t * cells)
{
  try {
    auto & data = *static_cast<ObservationCostmap *>(instance);
    if (!data.static_layer) {
      return -1;
    }
    auto & map = *data.map.getCostmap();
    nav_msgs::msg::OccupancyGrid grid;
    grid.header.frame_id = "map";
    grid.info.width = map.getSizeInCellsX();
    grid.info.height = map.getSizeInCellsY();
    grid.info.resolution = map.getResolution();
    grid.info.origin.position.x = map.getOriginX();
    grid.info.origin.position.y = map.getOriginY();
    grid.data.assign(cells, cells + grid.info.width * grid.info.height);
    data.static_layer->load(grid);
    return 0;
  } catch (...) {
    return -1;
  }
}

extern "C" void raio_observation_costmap_destroy(void * instance)
{
  delete static_cast<ObservationCostmap *>(instance);
}

extern "C" int raio_observation_costmap_update(void * instance, const double * pose,
  const double * sensor, const float * points, unsigned int count, double * metadata,
  unsigned char * costs, unsigned int * voxels)
{
  try {
    auto & data = *static_cast<ObservationCostmap *>(instance);
    nav2_costmap_2d::Observation observation;
    observation.origin_ = {sensor[0], sensor[1], sensor[2]};
    observation.cloud_ = std::make_shared<sensor_msgs::msg::PointCloud2>();
    observation.cloud_->points.reserve(count);
    for (unsigned int i = 0; i < count; ++i) {
      // ObservationBuffer filters by height in the costmap frame before raytracing.
      float z = points[3 * i + 2];
      if (z >= 0.0 && z <= 2.0) {
        observation.cloud_->points.push_back({points[3 * i], points[3 * i + 1], z});
      }
    }
    observation.cloud_->width = observation.cloud_->points.size();
    data.layer->observe(std::move(observation));
    data.map.updateMap(pose[0], pose[1], pose[2]);
    auto & grid = *data.map.getCostmap();
    metadata[0] = grid.getOriginX();
    metadata[1] = grid.getOriginY();
    std::copy_n(grid.getCharMap(), grid.getSizeInCellsX() * grid.getSizeInCellsY(), costs);
    if (data.voxel && voxels != nullptr) {
      auto & layer = static_cast<nav2_costmap_2d::VoxelLayer &>(*data.layer);
      std::copy_n(layer.voxels(), grid.getSizeInCellsX() * grid.getSizeInCellsY(), voxels);
    }
    return 0;
  } catch (...) {
    return -1;
  }
}

extern "C" int raio_observation_costmap_clear(void * instance)
{
  if (!instance) {
    return -1;
  }
  auto & map = static_cast<ObservationCostmap *>(instance)->map;
  auto * costmap = map.getCostmap();
  std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> guard(*costmap->getMutex());
  costmap->resetMap(0, 0, costmap->getSizeInCellsX(), costmap->getSizeInCellsY());
  try {
    for (const auto & plugin : *map.getPlugins()) {
      plugin->reset();
    }
    return 0;
  } catch (...) {
    return -1;
  }
}
