#pragma once

#include <atomic>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include "nav2_costmap_2d/costmap_2d.hpp"

namespace nav2_costmap_2d
{
class LayeredCostmap;

class Layer
{
public:
  explicit Layer(LayeredCostmap & parent, std::string name)
  : layered_costmap_(&parent), name_(std::move(name)) {}
  virtual ~Layer() = default;
  virtual void updateBounds(double, double, double, double *, double *, double *, double *) = 0;
  virtual void updateCosts(Costmap2D &, int, int, int, int) = 0;
  virtual void matchSize() {}
  virtual void reset() {}
  virtual void onFootprintChanged() {}
  bool isCurrent() const {return current_;}
  bool isEnabled() const {return enabled_;}
  const std::string & getName() const {return name_;}

protected:
  LayeredCostmap * layered_costmap_;
  bool enabled_ = true, current_ = false;

private:
  std::string name_;
};

struct InflationInfo
{
  double radius;
  unsigned char circumscribed_cost;
};
std::optional<InflationInfo> getInflationInfo(LayeredCostmap & map, const std::string & name);

std::shared_ptr<Layer> makeInflation(
  LayeredCostmap & map, double radius, double scaling, double inscribed,
  bool inflate_unknown, bool inflate_around_unknown);
}
