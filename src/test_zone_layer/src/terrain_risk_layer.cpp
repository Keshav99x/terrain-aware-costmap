#include "test_zone_layer/terrain_risk_layer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_util/node_utils.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_ros/buffer.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace test_zone_layer
{

namespace
{

double normalized(double value, double limit)
{
  return std::clamp(std::abs(value) / limit, 0.0, 1.0);
}

}  // namespace

double TerrainRiskLayer::calculateRisk(
  double slope_degrees,
  double slope_limit_degrees,
  double roughness,
  double roughness_limit,
  double step_height,
  double step_limit,
  double confidence,
  double slope_weight,
  double roughness_weight,
  double step_weight,
  double uncertainty_weight)
{
  if (slope_limit_degrees <= 0.0 || roughness_limit <= 0.0 || step_limit <= 0.0) {
    throw std::invalid_argument("Terrain feature limits must be positive");
  }
  if (confidence < 0.0 || confidence > 1.0 ||
    uncertainty_weight < 0.0 || uncertainty_weight > 1.0)
  {
    throw std::invalid_argument("Confidence and uncertainty weight must be in [0, 1]");
  }
  if (slope_weight < 0.0 || roughness_weight < 0.0 || step_weight < 0.0) {
    throw std::invalid_argument("Terrain feature weights must be non-negative");
  }

  const double weight_sum = slope_weight + roughness_weight + step_weight;
  if (weight_sum <= 0.0) {
    throw std::invalid_argument("At least one terrain feature weight must be positive");
  }

  const double geometric_risk =
    ((slope_weight * normalized(slope_degrees, slope_limit_degrees)) +
    (roughness_weight * normalized(roughness, roughness_limit)) +
    (step_weight * normalized(step_height, step_limit))) / weight_sum;
  const double uncertainty_risk = 1.0 - confidence;

  return std::clamp(
    ((1.0 - uncertainty_weight) * geometric_risk) +
    (uncertainty_weight * uncertainty_risk),
    0.0, 1.0);
}

unsigned char TerrainRiskLayer::riskToCost(double risk, double lethal_threshold)
{
  if (lethal_threshold <= 0.0 || lethal_threshold > 1.0) {
    throw std::invalid_argument("Lethal threshold must be in (0, 1]");
  }

  const double bounded_risk = std::clamp(risk, 0.0, 1.0);
  if (bounded_risk >= lethal_threshold) {
    return nav2_costmap_2d::LETHAL_OBSTACLE;
  }
  return static_cast<unsigned char>(std::lround(bounded_risk * 252.0));
}

bool TerrainRiskLayer::gridCellCost(
  int occupancy, double lethal_threshold, int unknown_cost, unsigned char & cost)
{
  if (occupancy < 0) {
    if (unknown_cost < 0) {
      return false;
    }
    cost = static_cast<unsigned char>(std::min(unknown_cost, 252));
    return true;
  }
  cost = riskToCost(static_cast<double>(occupancy) / 100.0, lethal_threshold);
  return true;
}

void TerrainRiskLayer::onInitialize()
{
  const auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("TerrainRiskLayer could not lock its lifecycle node");
  }

  enabled_ = nav2_util::declare_or_get_parameter(node, name_ + ".enabled", true);
  input_mode_ = nav2_util::declare_or_get_parameter(
    node, name_ + ".input_mode", std::string("static"));
  risk_grid_topic_ = nav2_util::declare_or_get_parameter(
    node, name_ + ".risk_grid_topic", std::string("/terrain/risk_grid"));
  grid_timeout_seconds_ = nav2_util::declare_or_get_parameter(
    node, name_ + ".grid_timeout_seconds", 2.0);
  center_x_ = nav2_util::declare_or_get_parameter(node, name_ + ".center_x", 1.0);
  center_y_ = nav2_util::declare_or_get_parameter(node, name_ + ".center_y", 0.5);
  radius_ = nav2_util::declare_or_get_parameter(node, name_ + ".radius", 0.75);
  const double slope_degrees =
    nav2_util::declare_or_get_parameter(node, name_ + ".slope_degrees", 28.0);
  const double slope_limit_degrees =
    nav2_util::declare_or_get_parameter(node, name_ + ".slope_limit_degrees", 30.0);
  const double roughness =
    nav2_util::declare_or_get_parameter(node, name_ + ".roughness", 0.16);
  const double roughness_limit =
    nav2_util::declare_or_get_parameter(node, name_ + ".roughness_limit", 0.20);
  const double step_height =
    nav2_util::declare_or_get_parameter(node, name_ + ".step_height", 0.16);
  const double step_limit =
    nav2_util::declare_or_get_parameter(node, name_ + ".step_limit", 0.20);
  const double confidence =
    nav2_util::declare_or_get_parameter(node, name_ + ".confidence", 0.20);
  const double slope_weight =
    nav2_util::declare_or_get_parameter(node, name_ + ".slope_weight", 0.45);
  const double roughness_weight =
    nav2_util::declare_or_get_parameter(node, name_ + ".roughness_weight", 0.35);
  const double step_weight =
    nav2_util::declare_or_get_parameter(node, name_ + ".step_weight", 0.20);
  const double uncertainty_weight =
    nav2_util::declare_or_get_parameter(node, name_ + ".uncertainty_weight", 0.25);
  lethal_threshold_ =
    nav2_util::declare_or_get_parameter(node, name_ + ".lethal_threshold", 0.90);
  unknown_cost_ =
    nav2_util::declare_or_get_parameter(node, name_ + ".unknown_cost", -1);

  if (input_mode_ != "static" && input_mode_ != "grid") {
    throw std::invalid_argument("TerrainRiskLayer input_mode must be 'static' or 'grid'");
  }
  if (radius_ < 0.0 || grid_timeout_seconds_ <= 0.0) {
    throw std::invalid_argument("TerrainRiskLayer radius and grid timeout must be valid");
  }

  if (input_mode_ == "static") {
    risk_score_ = calculateRisk(
      slope_degrees, slope_limit_degrees,
      roughness, roughness_limit,
      step_height, step_limit,
      confidence,
      slope_weight, roughness_weight, step_weight,
      uncertainty_weight);
    risk_cost_ = riskToCost(risk_score_, lethal_threshold_);
  } else {
    risk_grid_subscription_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      risk_grid_topic_, rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&TerrainRiskLayer::riskGridCallback, this, std::placeholders::_1));
  }
  current_ = true;

  if (input_mode_ == "static") {
    RCLCPP_INFO(
      logger_,
      "TerrainRiskLayer initialized in static mode: center=(%.2f, %.2f) radius=%.2f "
      "slope=%.1fdeg roughness=%.3fm step=%.3fm confidence=%.2f risk=%.3f cost=%u",
      center_x_, center_y_, radius_, slope_degrees, roughness, step_height,
      confidence, risk_score_, risk_cost_);
  } else {
    RCLCPP_INFO(
      logger_,
      "TerrainRiskLayer initialized in live grid mode: topic=%s timeout=%.2fs",
      risk_grid_topic_.c_str(), grid_timeout_seconds_);
  }
}

void TerrainRiskLayer::reset()
{
  current_ = true;
}

bool TerrainRiskLayer::isClearable()
{
  return false;
}

void TerrainRiskLayer::updateBounds(
  double, double, double,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {
    return;
  }

  if (input_mode_ == "grid") {
    nav_msgs::msg::OccupancyGrid::SharedPtr grid;
    {
      std::lock_guard<std::mutex> lock(risk_grid_mutex_);
      grid = latest_risk_grid_;
    }
    if (grid && updateGridTransform(*grid)) {
      updateGridBounds(*grid, min_x, min_y, max_x, max_y);
    }
    return;
  }

  *min_x = std::min(*min_x, center_x_ - radius_);
  *min_y = std::min(*min_y, center_y_ - radius_);
  *max_x = std::max(*max_x, center_x_ + radius_);
  *max_y = std::max(*max_y, center_y_ + radius_);
}

void TerrainRiskLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }


  if (input_mode_ == "grid") {
    nav_msgs::msg::OccupancyGrid::SharedPtr grid;
    {
      std::lock_guard<std::mutex> lock(risk_grid_mutex_);
      grid = latest_risk_grid_;
    }
    if (grid && grid_transform_valid_ && riskGridFresh(*grid)) {
      updateGridCosts(*grid, master_grid, min_i, min_j, max_i, max_j);
    }
    return;
  }

  if (risk_cost_ == nav2_costmap_2d::FREE_SPACE) {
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
      if (old_cost == nav2_costmap_2d::NO_INFORMATION || old_cost < risk_cost_) {
        master_grid.setCost(i, j, risk_cost_);
      }
    }
  }
}

void TerrainRiskLayer::riskGridCallback(
  const nav_msgs::msg::OccupancyGrid::SharedPtr message)
{
  if (message->info.resolution <= 0.0F || message->info.width == 0U ||
    message->info.height == 0U ||
    message->data.size() !=
    static_cast<std::size_t>(message->info.width) * message->info.height)
  {
    RCLCPP_WARN(logger_, "Rejected malformed terrain risk grid");
    return;
  }
  {
    std::lock_guard<std::mutex> lock(risk_grid_mutex_);
    latest_risk_grid_ = message;
  }
  current_ = true;
}

bool TerrainRiskLayer::riskGridFresh(const nav_msgs::msg::OccupancyGrid & grid) const
{
  const auto node = node_.lock();
  if (!node || rclcpp::Time(grid.header.stamp).nanoseconds() == 0) {
    return true;
  }
  const double age = (node->now() - rclcpp::Time(grid.header.stamp)).seconds();
  return age <= grid_timeout_seconds_;
}

bool TerrainRiskLayer::updateGridTransform(const nav_msgs::msg::OccupancyGrid & grid)
{
  grid_transform_valid_ = false;
  const std::string global_frame = layered_costmap_ ?
    layered_costmap_->getGlobalFrameID() : grid.header.frame_id;
  if (grid.header.frame_id.empty() || grid.header.frame_id == global_frame || tf_ == nullptr) {
    grid_to_global_x_ = 0.0;
    grid_to_global_y_ = 0.0;
    grid_to_global_cos_ = 1.0;
    grid_to_global_sin_ = 0.0;
    grid_transform_valid_ = true;
    return true;
  }
  try {
    const auto transform = tf_->lookupTransform(
      global_frame, grid.header.frame_id, tf2::TimePointZero);
    const auto & q = transform.transform.rotation;
    const double yaw = std::atan2(
      2.0 * ((q.w * q.z) + (q.x * q.y)), 1.0 - 2.0 * ((q.y * q.y) + (q.z * q.z)));
    grid_to_global_x_ = transform.transform.translation.x;
    grid_to_global_y_ = transform.transform.translation.y;
    grid_to_global_cos_ = std::cos(yaw);
    grid_to_global_sin_ = std::sin(yaw);
    grid_transform_valid_ = true;
  } catch (const tf2::TransformException & exception) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000, "TerrainRiskLayer cannot transform %s -> %s: %s",
      grid.header.frame_id.c_str(), global_frame.c_str(), exception.what());
  }
  return grid_transform_valid_;
}

void TerrainRiskLayer::gridToGlobal(
  double grid_x, double grid_y, double & global_x, double & global_y) const
{
  global_x = grid_to_global_x_ + (grid_to_global_cos_ * grid_x) - (grid_to_global_sin_ * grid_y);
  global_y = grid_to_global_y_ + (grid_to_global_sin_ * grid_x) + (grid_to_global_cos_ * grid_y);
}

void TerrainRiskLayer::updateGridBounds(
  const nav_msgs::msg::OccupancyGrid & grid,
  double * min_x, double * min_y, double * max_x, double * max_y) const
{
  const double width = static_cast<double>(grid.info.width) * grid.info.resolution;
  const double height = static_cast<double>(grid.info.height) * grid.info.resolution;
  const double x0 = grid.info.origin.position.x;
  const double y0 = grid.info.origin.position.y;
  for (const auto & [corner_x, corner_y] : {
      std::pair<double, double>{x0, y0}, {x0 + width, y0},
      {x0, y0 + height}, {x0 + width, y0 + height}})
  {
    double global_x;
    double global_y;
    gridToGlobal(corner_x, corner_y, global_x, global_y);
    *min_x = std::min(*min_x, global_x);
    *min_y = std::min(*min_y, global_y);
    *max_x = std::max(*max_x, global_x);
    *max_y = std::max(*max_y, global_y);
  }
}

void TerrainRiskLayer::updateGridCosts(
  const nav_msgs::msg::OccupancyGrid & grid,
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j) const
{
  writeGridToCostmap(
    grid, grid_to_global_x_, grid_to_global_y_, grid_to_global_cos_, grid_to_global_sin_,
    lethal_threshold_, unknown_cost_, master_grid, min_i, min_j, max_i, max_j);
}

void TerrainRiskLayer::writeGridToCostmap(
  const nav_msgs::msg::OccupancyGrid & grid,
  double tx, double ty, double cos_yaw, double sin_yaw,
  double lethal_threshold, int unknown_cost,
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  const double resolution = grid.info.resolution;
  const double origin_x = grid.info.origin.position.x;
  const double origin_y = grid.info.origin.position.y;
  const double width = static_cast<double>(grid.info.width) * resolution;
  const double height = static_cast<double>(grid.info.height) * resolution;

  // Restrict the loop to the costmap cells covered by the grid's footprint.
  double low_x = std::numeric_limits<double>::infinity();
  double low_y = low_x;
  double high_x = -low_x;
  double high_y = -low_x;
  for (const auto & [corner_x, corner_y] : {
      std::pair<double, double>{origin_x, origin_y}, {origin_x + width, origin_y},
      {origin_x, origin_y + height}, {origin_x + width, origin_y + height}})
  {
    const double x = tx + (cos_yaw * corner_x) - (sin_yaw * corner_y);
    const double y = ty + (sin_yaw * corner_x) + (cos_yaw * corner_y);
    low_x = std::min(low_x, x);
    low_y = std::min(low_y, y);
    high_x = std::max(high_x, x);
    high_y = std::max(high_y, y);
  }
  int cell_low_x;
  int cell_low_y;
  int cell_high_x;
  int cell_high_y;
  master_grid.worldToMapNoBounds(low_x, low_y, cell_low_x, cell_low_y);
  master_grid.worldToMapNoBounds(high_x, high_y, cell_high_x, cell_high_y);
  const int begin_i = std::max({0, min_i, cell_low_x});
  const int begin_j = std::max({0, min_j, cell_low_y});
  const int end_i = std::min({static_cast<int>(master_grid.getSizeInCellsX()), max_i,
      cell_high_x + 1});
  const int end_j = std::min({static_cast<int>(master_grid.getSizeInCellsY()), max_j,
      cell_high_y + 1});

  for (int j = begin_j; j < end_j; ++j) {
    for (int i = begin_i; i < end_i; ++i) {
      double world_x;
      double world_y;
      master_grid.mapToWorld(
        static_cast<unsigned int>(i), static_cast<unsigned int>(j), world_x, world_y);
      // Inverse planar transform: costmap frame -> grid frame.
      const double dx = world_x - tx;
      const double dy = world_y - ty;
      const double grid_x = (cos_yaw * dx) + (sin_yaw * dy) - origin_x;
      const double grid_y = (-sin_yaw * dx) + (cos_yaw * dy) - origin_y;
      if (grid_x < 0.0 || grid_y < 0.0 || grid_x >= width || grid_y >= height) {
        continue;
      }
      const auto column = std::min(
        static_cast<std::uint32_t>(grid_x / resolution), grid.info.width - 1U);
      const auto row = std::min(
        static_cast<std::uint32_t>(grid_y / resolution), grid.info.height - 1U);
      unsigned char terrain_cost;
      if (!gridCellCost(
          grid.data[static_cast<std::size_t>(row) * grid.info.width + column],
          lethal_threshold, unknown_cost, terrain_cost))
      {
        continue;
      }
      const auto old_cost = master_grid.getCost(i, j);
      if (old_cost == nav2_costmap_2d::NO_INFORMATION || old_cost < terrain_cost) {
        master_grid.setCost(i, j, terrain_cost);
      }
    }
  }
}

}  // namespace test_zone_layer

PLUGINLIB_EXPORT_CLASS(test_zone_layer::TerrainRiskLayer, nav2_costmap_2d::Layer)
