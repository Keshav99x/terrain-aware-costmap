#ifndef TEST_ZONE_LAYER__TERRAIN_RISK_LAYER_HPP_
#define TEST_ZONE_LAYER__TERRAIN_RISK_LAYER_HPP_

#include <memory>
#include <mutex>
#include <string>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "rclcpp/subscription.hpp"

namespace test_zone_layer
{

class TerrainRiskLayer : public nav2_costmap_2d::Layer
{
public:
  TerrainRiskLayer() = default;

  void reset() override;
  bool isClearable() override;

  void updateBounds(
    double robot_x,
    double robot_y,
    double robot_yaw,
    double * min_x,
    double * min_y,
    double * max_x,
    double * max_y) override;

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i,
    int min_j,
    int max_i,
    int max_j) override;

  static double calculateRisk(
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
    double uncertainty_weight);

  static unsigned char riskToCost(double risk, double lethal_threshold);

  // Cost for one risk-grid cell. Known cells (occupancy 0-100) map through
  // riskToCost. Unknown cells (occupancy < 0) get unknown_cost when it is in
  // [0, 252], or are skipped (returns false) when unknown_cost < 0.
  static bool gridCellCost(
    int occupancy, double lethal_threshold, int unknown_cost, unsigned char & cost);

  // Write a risk grid into a costmap. Every costmap cell in [min_i, max_i) x
  // [min_j, max_j) whose centre falls inside a grid cell takes that cell's
  // cost (never lowering an existing cost). The grid frame maps to the
  // costmap frame by a planar rotation (cos, sin) and translation (tx, ty).
  // Sampling per costmap cell keeps finer costmaps fully covered.
  static void writeGridToCostmap(
    const nav_msgs::msg::OccupancyGrid & grid,
    double tx, double ty, double cos_yaw, double sin_yaw,
    double lethal_threshold, int unknown_cost,
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j);

protected:
  void onInitialize() override;

  void riskGridCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr message);
  bool riskGridFresh(const nav_msgs::msg::OccupancyGrid & grid) const;
  // Planar transform from the risk grid frame to this costmap's global frame,
  // so the layer works in costmaps that use another frame (e.g. odom).
  bool updateGridTransform(const nav_msgs::msg::OccupancyGrid & grid);
  void gridToGlobal(double grid_x, double grid_y, double & global_x, double & global_y) const;
  void updateGridBounds(
    const nav_msgs::msg::OccupancyGrid & grid,
    double * min_x,
    double * min_y,
    double * max_x,
    double * max_y) const;
  void updateGridCosts(
    const nav_msgs::msg::OccupancyGrid & grid,
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i,
    int min_j,
    int max_i,
    int max_j) const;

  double center_x_{1.0};
  double center_y_{0.5};
  double radius_{0.75};
  double risk_score_{0.0};
  double lethal_threshold_{0.90};
  // Cost for unobserved cells inside the risk-grid window; -1 leaves them
  // to the costmap's own unknown handling.
  int unknown_cost_{-1};
  double grid_timeout_seconds_{2.0};
  unsigned char risk_cost_{nav2_costmap_2d::FREE_SPACE};
  std::string input_mode_{"static"};
  std::string risk_grid_topic_{"/terrain/risk_grid"};
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr risk_grid_subscription_;
  mutable std::mutex risk_grid_mutex_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_risk_grid_;
  bool grid_transform_valid_{false};
  double grid_to_global_x_{0.0};
  double grid_to_global_y_{0.0};
  double grid_to_global_cos_{1.0};
  double grid_to_global_sin_{0.0};
};

}  // namespace test_zone_layer

#endif  // TEST_ZONE_LAYER__TERRAIN_RISK_LAYER_HPP_
