#include "test_zone_layer/test_zone_layer.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace test_zone_layer
{

void TestZoneLayer::onInitialize()
{
  const auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("TestZoneLayer could not lock its lifecycle node");
  }

  enabled_ = nav2_util::declare_or_get_parameter(node, name_ + ".enabled", true);
  center_x_ = nav2_util::declare_or_get_parameter(node, name_ + ".center_x", 1.0);
  center_y_ = nav2_util::declare_or_get_parameter(node, name_ + ".center_y", 0.5);
  radius_ = nav2_util::declare_or_get_parameter(node, name_ + ".radius", 0.5);
  const auto configured_cost =
    nav2_util::declare_or_get_parameter(node, name_ + ".cost", 254);

  if (radius_ < 0.0) {
    throw std::invalid_argument("TestZoneLayer radius must be non-negative");
  }
  if (configured_cost < 0 || configured_cost > nav2_costmap_2d::LETHAL_OBSTACLE) {
    throw std::invalid_argument("TestZoneLayer cost must be in the range 0 to 254");
  }

  zone_cost_ = static_cast<unsigned char>(configured_cost);
  current_ = true;

  RCLCPP_INFO(
    logger_,
    "TestZoneLayer initialized: enabled=%s center=(%.2f, %.2f) radius=%.2f cost=%u",
    enabled_ ? "true" : "false", center_x_, center_y_, radius_, zone_cost_);
}

void TestZoneLayer::reset()
{
  current_ = true;
}

bool TestZoneLayer::isClearable()
{
  return false;
}

void TestZoneLayer::updateBounds(
  double, double, double,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {
    return;
  }

  *min_x = std::min(*min_x, center_x_ - radius_);
  *min_y = std::min(*min_y, center_y_ - radius_);
  *max_x = std::max(*max_x, center_x_ + radius_);
  *max_y = std::max(*max_y, center_y_ + radius_);
}

void TestZoneLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }

  const double radius_squared = radius_ * radius_;
  for (int j = min_j; j < max_j; ++j) {
    for (int i = min_i; i < max_i; ++i) {
      double world_x;
      double world_y;
      master_grid.mapToWorld(
        static_cast<unsigned int>(i), static_cast<unsigned int>(j), world_x, world_y);

      const double dx = world_x - center_x_;
      const double dy = world_y - center_y_;
      if ((dx * dx) + (dy * dy) > radius_squared) {
        continue;
      }

      const auto old_cost = master_grid.getCost(i, j);
      if (old_cost == nav2_costmap_2d::NO_INFORMATION || old_cost < zone_cost_) {
        master_grid.setCost(i, j, zone_cost_);
      }
    }
  }
}

}  // namespace test_zone_layer

PLUGINLIB_EXPORT_CLASS(test_zone_layer::TestZoneLayer, nav2_costmap_2d::Layer)
