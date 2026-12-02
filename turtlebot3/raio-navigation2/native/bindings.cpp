#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <stdexcept>

#include "nav2_amcl/map/map.hpp"
#include "nav2_amcl/motion_model/differential_motion_model.hpp"
#include "nav2_amcl/sensors/laser/laser.hpp"
#include "nav2_navfn_planner/navfn.hpp"

namespace
{
pf_vector_t vector(const double * values)
{
  return {{values[0], values[1], values[2]}};
}

pf_vector_t random_pose(void * context)
{
  const auto * map = static_cast<const map_t *>(context);
  for (int attempt = 0; attempt < 10000; ++attempt) {
    int x = static_cast<int>(drand48() * map->size_x);
    int y = static_cast<int>(drand48() * map->size_y);
    if (map->cells[MAP_INDEX(map, x, y)].occ_state == -1) {
      return {{MAP_WXGX(map, x), MAP_WYGY(map, y), (2 * drand48() - 1) * M_PI}};
    }
  }
  return pf_vector_zero();
}

struct Localizer
{
  std::unique_ptr<map_t, decltype(&map_free)> map{map_alloc(), map_free};
  std::unique_ptr<pf_t, decltype(&pf_free)> filter{
    pf_alloc(500, 2000, 0, 0, random_pose), pf_free};
  std::unique_ptr<nav2_amcl::LikelihoodFieldModel> laser;
  nav2_amcl::DifferentialMotionModel motion;
  pf_vector_t previous{};
  bool initialized = false;

  Localizer(const int8_t * occupancy, int width, int height, double resolution,
    double x, double y, const double * initial, const double * mount)
  {
    map->size_x = width;
    map->size_y = height;
    map->scale = resolution;
    map->origin_x = x + (width / 2) * resolution;
    map->origin_y = y + (height / 2) * resolution;
    const auto cells = static_cast<size_t>(width) * height;
    map->cells = static_cast<map_cell_t *>(calloc(cells, sizeof(map_cell_t)));
    if (!map->cells) {
      throw std::bad_alloc();
    }
    for (size_t index = 0; index < cells; ++index) {
      map->cells[index].occ_state = occupancy[index];
    }
    auto covariance = pf_matrix_zero();
    covariance.m[0][0] = covariance.m[1][1] = 0.25;
    covariance.m[2][2] = std::pow(M_PI / 12, 2);
    filter->pop_err = 0.05;
    filter->pop_z = 0.99;
    pf_init(filter.get(), vector(initial), covariance);

    motion.initialize(0.2, 0.2, 0.2, 0.2, 0.2);
    laser = std::make_unique<nav2_amcl::LikelihoodFieldModel>(0.5, 0.5, 0.2, 2.0, 60, map.get());
    auto laser_pose = vector(mount);
    laser->SetLaserPose(laser_pose);
  }

  int update(const double * odom, const double * ranges, int count,
    double angle_min, double angle_step, double range_min, double range_max, double * output)
  {
    auto pose = vector(odom);
    if (initialized) {
      auto delta = pf_vector_sub(pose, previous);
      delta.v[2] = std::remainder(delta.v[2], 2 * M_PI);
      if (std::abs(delta.v[0]) <= 0.25 && std::abs(delta.v[1]) <= 0.25 &&
        std::abs(delta.v[2]) <= 0.2)
      {
        return 0;
      }
      motion.odometryUpdate(filter.get(), pose, delta);
    }

    nav2_amcl::LaserData scan;
    scan.laser = laser.get();
    scan.range_count = count;
    scan.range_max = range_max;
    scan.ranges = new double[count][2];
    for (int beam = 0; beam < count; ++beam) {
      double range = ranges[beam];
      scan.ranges[beam][0] = std::isfinite(range) && range > range_min ? range : range_max;
      scan.ranges[beam][1] = angle_min + beam * angle_step;
    }
    laser->sensorUpdate(filter.get(), &scan);
    pf_update_resample(filter.get(), map.get());
    previous = pose;
    initialized = true;

    double weight = 0;
    auto * particles = filter->sets + filter->current_set;
    for (int i = 0; i < particles->cluster_count; ++i) {
      double candidate;
      pf_vector_t mean;
      pf_matrix_t covariance;
      if (pf_get_cluster_stats(filter.get(), i, &candidate, &mean, &covariance) &&
        candidate > weight)
      {
        std::copy_n(mean.v, 3, output);
        weight = candidate;
      }
    }
    return weight > 0 ? 1 : -1;
  }
};
}  // namespace

extern "C" void * raio_amcl_create(const int8_t * occupancy, int width, int height,
  double resolution, double x, double y, const double * initial, const double * mount)
{
  try {
    return new Localizer(occupancy, width, height, resolution, x, y, initial, mount);
  } catch (...) {
    return nullptr;
  }
}

extern "C" void raio_amcl_destroy(void * instance)
{
  delete static_cast<Localizer *>(instance);
}

extern "C" int raio_amcl_update(void * instance, const double * odom,
  const double * ranges, int count, double angle_min, double angle_step,
  double range_min, double range_max, double * output)
{
  try {
    return static_cast<Localizer *>(instance)->update(
      odom, ranges, count, angle_min, angle_step, range_min, range_max, output);
  } catch (...) {
    return -1;
  }
}

extern "C" int raio_navfn_plan(const uint8_t * costs, int width, int height,
  int sx, int sy, int gx, int gy, float * positions, int capacity)
{
  auto inner_cell = [width, height](int x, int y) {
    return x > 0 && y > 0 && x < width - 1 && y < height - 1;
  };
  if (!inner_cell(sx, sy) || !inner_cell(gx, gy) ||
    costs[sy * width + sx] >= COST_OBS_ROS || costs[gy * width + gx] >= COST_OBS_ROS)
  {
    return 0;
  }

  try {
    nav2_navfn_planner::NavFn planner(width, height);
    planner.setCostmap(costs, true, false);
    int start[] = {sx, sy}, goal[] = {gx, gy};
    planner.setGoal(start);
    planner.setStart(goal);
    planner.calcNavFnDijkstra([]() {return false;}, true);
    int count = planner.calcPath(capacity);
    for (int i = 0; i < count; ++i) {
      int source = count - i - 1;
      positions[2 * i] = planner.getPathX()[source];
      positions[2 * i + 1] = planner.getPathY()[source];
    }
    return count;
  } catch (...) {
    return -1;
  }
}
