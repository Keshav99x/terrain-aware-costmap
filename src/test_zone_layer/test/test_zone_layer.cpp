#include <cmath>
#include <limits>
#include <vector>

#include "gtest/gtest.h"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "pluginlib/class_loader.hpp"
#include "test_zone_layer/terrain_grid.hpp"
#include "test_zone_layer/terrain_risk_layer.hpp"
#include "test_zone_layer/test_zone_layer.hpp"

namespace test_zone_layer
{

class TestableTestZoneLayer : public TestZoneLayer
{
public:
  void configureForTest(
    bool enabled, double center_x, double center_y, double radius, unsigned char cost)
  {
    enabled_ = enabled;
    center_x_ = center_x;
    center_y_ = center_y;
    radius_ = radius;
    zone_cost_ = cost;
    current_ = true;
  }
};

TEST(TestZoneLayer, MarksOnlyCellsInsideCircle)
{
  nav2_costmap_2d::Costmap2D grid(20, 20, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  TestableTestZoneLayer layer;
  layer.configureForTest(true, 1.0, 1.0, 0.25, nav2_costmap_2d::LETHAL_OBSTACLE);

  layer.updateCosts(grid, 0, 0, 20, 20);

  EXPECT_EQ(grid.getCost(10, 10), nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_EQ(grid.getCost(0, 0), nav2_costmap_2d::FREE_SPACE);
}

TEST(TestZoneLayer, DisabledLayerDoesNotChangeGrid)
{
  nav2_costmap_2d::Costmap2D grid(10, 10, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  TestableTestZoneLayer layer;
  layer.configureForTest(false, 0.5, 0.5, 0.4, nav2_costmap_2d::LETHAL_OBSTACLE);

  layer.updateCosts(grid, 0, 0, 10, 10);

  EXPECT_EQ(grid.getCost(5, 5), nav2_costmap_2d::FREE_SPACE);
}

TEST(TestZoneLayer, DoesNotReduceExistingCost)
{
  nav2_costmap_2d::Costmap2D grid(10, 10, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  grid.setCost(5, 5, nav2_costmap_2d::LETHAL_OBSTACLE);
  TestableTestZoneLayer layer;
  layer.configureForTest(true, 0.55, 0.55, 0.2, 100);

  layer.updateCosts(grid, 0, 0, 10, 10);

  EXPECT_EQ(grid.getCost(5, 5), nav2_costmap_2d::LETHAL_OBSTACLE);
}

TEST(TestZoneLayer, ExpandsUpdateBoundsToCoverZone)
{
  TestableTestZoneLayer layer;
  layer.configureForTest(true, 2.0, -1.0, 0.5, nav2_costmap_2d::LETHAL_OBSTACLE);
  double min_x = std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();

  layer.updateBounds(0.0, 0.0, 0.0, &min_x, &min_y, &max_x, &max_y);

  EXPECT_DOUBLE_EQ(min_x, 1.5);
  EXPECT_DOUBLE_EQ(min_y, -1.5);
  EXPECT_DOUBLE_EQ(max_x, 2.5);
  EXPECT_DOUBLE_EQ(max_y, -0.5);
}

TEST(TestZoneLayer, CanBeCreatedThroughPluginlib)
{
  pluginlib::ClassLoader<nav2_costmap_2d::Layer> loader(
    "nav2_costmap_2d", "nav2_costmap_2d::Layer");

  const auto layer = loader.createSharedInstance("test_zone_layer::TestZoneLayer");

  ASSERT_NE(layer, nullptr);
  EXPECT_NE(dynamic_cast<TestZoneLayer *>(layer.get()), nullptr);
}

TEST(TerrainRiskLayer, HigherGeometricHazardProducesHigherRisk)
{
  const auto low_risk = TerrainRiskLayer::calculateRisk(
    5.0, 30.0, 0.02, 0.20, 0.02, 0.20, 0.9,
    0.45, 0.35, 0.20, 0.25);
  const auto high_risk = TerrainRiskLayer::calculateRisk(
    28.0, 30.0, 0.16, 0.20, 0.16, 0.20, 0.9,
    0.45, 0.35, 0.20, 0.25);

  EXPECT_LT(low_risk, high_risk);
}

TEST(TerrainRiskLayer, LowConfidenceRaisesRisk)
{
  const auto high_confidence = TerrainRiskLayer::calculateRisk(
    15.0, 30.0, 0.08, 0.20, 0.08, 0.20, 0.9,
    0.45, 0.35, 0.20, 0.25);
  const auto low_confidence = TerrainRiskLayer::calculateRisk(
    15.0, 30.0, 0.08, 0.20, 0.08, 0.20, 0.2,
    0.45, 0.35, 0.20, 0.25);

  EXPECT_LT(high_confidence, low_confidence);
}

TEST(TerrainRiskLayer, ConvertsSevereRiskToLethalCost)
{
  EXPECT_EQ(
    TerrainRiskLayer::riskToCost(0.95, 0.90),
    nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_EQ(TerrainRiskLayer::riskToCost(0.50, 0.90), 126);
}

TEST(TerrainRiskLayer, UnknownCellCostIsOptional)
{
  unsigned char cost = 0;
  EXPECT_FALSE(TerrainRiskLayer::gridCellCost(-1, 0.90, -1, cost));
  ASSERT_TRUE(TerrainRiskLayer::gridCellCost(-1, 0.90, 120, cost));
  EXPECT_EQ(cost, 120);
  ASSERT_TRUE(TerrainRiskLayer::gridCellCost(-1, 0.90, 400, cost));
  EXPECT_EQ(cost, 252);  // never lethal
  ASSERT_TRUE(TerrainRiskLayer::gridCellCost(50, 0.90, 120, cost));
  EXPECT_EQ(cost, 126);  // known cells unchanged
}

TEST(TerrainRiskLayer, FinerCostmapIsFullyCoveredByRiskGrid)
{
  // 0.10 m risk grid (2 x 2 cells, risk 0.5) into a 0.05 m costmap: every
  // costmap cell under the grid gets the cost, not just the cell centres.
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.resolution = 0.1F;
  grid.info.width = 2;
  grid.info.height = 2;
  grid.data = {50, 50, 50, 50};
  nav2_costmap_2d::Costmap2D costmap(8, 8, 0.05, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  TerrainRiskLayer::writeGridToCostmap(grid, 0.0, 0.0, 1.0, 0.0, 0.9, -1, costmap, 0, 0, 8, 8);
  for (unsigned int j = 0; j < 8; ++j) {
    for (unsigned int i = 0; i < 8; ++i) {
      EXPECT_EQ(costmap.getCost(i, j), (i < 4 && j < 4) ? 126 : 0) << i << "," << j;
    }
  }
}

TEST(TerrainRiskLayer, RiskGridIsRotatedIntoCostmapFrame)
{
  // One lethal cell at grid (0.15, 0.05); grid frame rotated +90 deg and
  // shifted by (1.0, 1.0): it lands at costmap (0.95, 1.15).
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.resolution = 0.1F;
  grid.info.width = 2;
  grid.info.height = 1;
  grid.data = {0, 100};
  nav2_costmap_2d::Costmap2D costmap(40, 40, 0.05, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  TerrainRiskLayer::writeGridToCostmap(
    grid, 1.0, 1.0, 0.0, 1.0, 0.9, -1, costmap, 0, 0, 40, 40);
  unsigned int mx;
  unsigned int my;
  ASSERT_TRUE(costmap.worldToMap(0.95, 1.15, mx, my));
  EXPECT_EQ(costmap.getCost(mx, my), nav2_costmap_2d::LETHAL_OBSTACLE);
  ASSERT_TRUE(costmap.worldToMap(0.95, 1.05, mx, my));
  EXPECT_EQ(costmap.getCost(mx, my), 0);  // the risk-0 cell
  ASSERT_TRUE(costmap.worldToMap(1.15, 1.15, mx, my));
  EXPECT_EQ(costmap.getCost(mx, my), 0);  // outside the grid
}

TEST(TerrainRiskLayer, CanBeCreatedThroughPluginlib)
{
  pluginlib::ClassLoader<nav2_costmap_2d::Layer> loader(
    "nav2_costmap_2d", "nav2_costmap_2d::Layer");

  const auto layer = loader.createSharedInstance("test_zone_layer::TerrainRiskLayer");

  ASSERT_NE(layer, nullptr);
  EXPECT_NE(dynamic_cast<TerrainRiskLayer *>(layer.get()), nullptr);
}

std::vector<TerrainPoint> makePlane(
  double resolution, double slope_x, double slope_y, double offset, int repeats = 8)
{
  std::vector<TerrainPoint> points;
  for (int y = -1; y <= 1; ++y) {
    for (int x = -1; x <= 1; ++x) {
      const double world_x = (static_cast<double>(x) + 0.5) * resolution;
      const double world_y = (static_cast<double>(y) + 0.5) * resolution;
      const double z = slope_x * world_x + slope_y * world_y + offset;
      for (int repeat = 0; repeat < repeats; ++repeat) {
        points.push_back(TerrainPoint{world_x, world_y, z});
      }
    }
  }
  return points;
}

TEST(TerrainGridModel, FitsSlopeFromElevationCells)
{
  TerrainGridModel::Config config;
  config.resolution = 0.1;
  TerrainGridModel model(config);
  model.update(
    makePlane(config.resolution, std::tan(15.0 * std::acos(-1.0) / 180.0), 0.0, 0.1),
    10.0);

  const auto descriptor = model.describeWorld(0.05, 0.05, 10.0);

  ASSERT_TRUE(descriptor.has_value());
  EXPECT_NEAR(descriptor->slope_degrees, 15.0, 0.2);
  EXPECT_NEAR(descriptor->roughness, 0.0, 1e-6);
  EXPECT_GT(descriptor->confidence, 0.9);
}

TEST(TerrainGridModel, DetectsRoughnessAndStepDiscontinuity)
{
  TerrainGridModel::Config config;
  config.resolution = 0.1;
  TerrainGridModel model(config);
  auto points = makePlane(config.resolution, 0.0, 0.0, 0.0);
  for (auto & point : points) {
    if (point.x > 0.1) {
      point.z += 0.18;
    }
  }
  model.update(points, 5.0);

  const auto descriptor = model.describeWorld(0.05, 0.05, 5.0);

  ASSERT_TRUE(descriptor.has_value());
  EXPECT_GT(descriptor->roughness, 0.03);
  EXPECT_NEAR(descriptor->step_height, 0.18, 1e-6);
}

TEST(TerrainGridModel, ConfidenceDecaysWithObservationAge)
{
  const double fresh = TerrainGridModel::temporalConfidence(40, 40.0, 0.0, 5.0, 1.0);
  const double stale = TerrainGridModel::temporalConfidence(40, 40.0, 5.0, 5.0, 1.0);

  EXPECT_DOUBLE_EQ(fresh, 1.0);
  EXPECT_NEAR(stale, std::exp(-1.0), 1e-9);
  EXPECT_LT(stale, fresh);
}

TEST(TerrainGridModel, ConfidenceUsesEachCellsOwnObservationAge)
{
  TerrainGridModel::Config config;
  config.resolution = 0.1;
  TerrainGridModel model(config);
  const auto initial = makePlane(config.resolution, 0.0, 0.0, 0.0);
  model.update(initial, 1.0);
  std::vector<TerrainPoint> neighbours_only;
  for (const auto & point : initial) {
    if (std::abs(point.x - 0.05) > 1e-6 || std::abs(point.y - 0.05) > 1e-6) {
      neighbours_only.push_back(point);
    }
  }
  model.update(neighbours_only, 6.0);

  const auto stale_center = model.describeWorld(0.05, 0.05, 6.0);
  const auto fresh_neighbour = model.describeWorld(0.15, 0.05, 6.0);

  ASSERT_TRUE(stale_center.has_value());
  ASSERT_TRUE(fresh_neighbour.has_value());
  EXPECT_LT(stale_center->confidence, fresh_neighbour->confidence);
  EXPECT_NEAR(stale_center->age_seconds, 5.0, 1e-9);
}

TEST(TerrainGridModel, OnlineCorrectionMovesElevationTowardNewMeasurement)
{
  TerrainGridModel::Config config;
  config.resolution = 0.1;
  config.update_alpha = 0.5;
  TerrainGridModel model(config);
  model.update(makePlane(config.resolution, 0.0, 0.0, 0.0), 1.0);
  model.update(makePlane(config.resolution, 0.0, 0.0, 0.20), 2.0);

  const auto descriptor = model.describeWorld(0.05, 0.05, 2.0);

  ASSERT_TRUE(descriptor.has_value());
  EXPECT_NEAR(descriptor->elevation, 0.10, 1e-6);
}

TEST(TerrainGridModel, PrunesExpiredTerrainMemory)
{
  TerrainGridModel::Config config;
  config.resolution = 0.1;
  config.stale_timeout_seconds = 3.0;
  TerrainGridModel model(config);
  model.update(makePlane(config.resolution, 0.0, 0.0, 0.0), 1.0);

  model.prune(5.0);

  EXPECT_EQ(model.cellCount(), 0U);
}

TEST(TerrainGridModel, ResidualRangeIgnoresUniformSlopeButSeesSteps)
{
  TerrainGridModel::Config config;
  config.resolution = 0.1;
  TerrainGridModel sloped(config);
  sloped.update(
    makePlane(config.resolution, std::tan(20.0 * std::acos(-1.0) / 180.0), 0.0, 0.0), 1.0);
  const auto slope = sloped.describeWorld(0.05, 0.05, 1.0);
  ASSERT_TRUE(slope.has_value());
  EXPECT_GT(slope->step_height, 0.07);
  EXPECT_NEAR(slope->residual_range, 0.0, 1e-6);

  TerrainGridModel stepped(config);
  auto points = makePlane(config.resolution, 0.0, 0.0, 0.0);
  for (auto & point : points) {
    if (point.x > 0.1) {
      point.z += 0.10;
    }
  }
  stepped.update(points, 1.0);
  const auto step = stepped.describeWorld(0.05, 0.05, 1.0);
  ASSERT_TRUE(step.has_value());
  // The 3x3 plane fit absorbs part of a sharp edge: a 0.10 m step at the
  // neighbourhood border yields about 0.045 m of residual range.
  EXPECT_NEAR(step->residual_range, 0.0447, 0.002);
}

TEST(TerrainGridModel, StepLimitNeedsEnoughSamplesButSlopeLimitDoesNot)
{
  TerrainGridModel::Config config;
  config.resolution = 0.1;
  config.lethal_step_min_samples = 1000000;

  config.lethal_slope_degrees = 20.0;
  const auto steep = makePlane(
    config.resolution, std::tan(25.0 * std::acos(-1.0) / 180.0), 0.0, 0.0);
  TerrainGridModel sloped(config);
  sloped.update(steep, 1.0);
  const auto slope_cell = sloped.describeWorld(0.05, 0.05, 1.0);
  ASSERT_TRUE(slope_cell.has_value());
  EXPECT_DOUBLE_EQ(slope_cell->risk, 1.0);  // slope limit is not gated

  config.lethal_slope_degrees = 0.0;
  config.lethal_step_height = 0.02;
  auto points = makePlane(config.resolution, 0.0, 0.0, 0.0);
  for (auto & point : points) {
    if (point.x > 0.1) {
      point.z += 0.10;
    }
  }
  TerrainGridModel sparse(config);
  sparse.update(points, 1.0);
  const auto weak = sparse.describeWorld(0.05, 0.05, 1.0);
  ASSERT_TRUE(weak.has_value());
  EXPECT_GT(weak->residual_range, 0.02);
  EXPECT_LT(weak->risk, 1.0);  // too few samples for the step limit

  config.lethal_step_min_samples = 1;
  TerrainGridModel dense(config);
  dense.update(points, 1.0);
  const auto strong = dense.describeWorld(0.05, 0.05, 1.0);
  ASSERT_TRUE(strong.has_value());
  EXPECT_DOUBLE_EQ(strong->risk, 1.0);
}

TEST(TerrainGridModel, CapabilityLimitsMakeCellsLethal)
{
  TerrainGridModel::Config config;
  config.resolution = 0.1;
  const auto steep = makePlane(
    config.resolution, std::tan(25.0 * std::acos(-1.0) / 180.0), 0.0, 0.0);

  TerrainGridModel unlimited(config);
  unlimited.update(steep, 1.0);
  const auto soft = unlimited.describeWorld(0.05, 0.05, 1.0);
  ASSERT_TRUE(soft.has_value());
  EXPECT_LT(soft->risk, 0.9);

  config.lethal_slope_degrees = 20.0;
  TerrainGridModel limited(config);
  limited.update(steep, 1.0);
  const auto hard = limited.describeWorld(0.05, 0.05, 1.0);
  ASSERT_TRUE(hard.has_value());
  EXPECT_DOUBLE_EQ(hard->risk, 1.0);
  EXPECT_EQ(TerrainRiskLayer::riskToCost(hard->risk, 0.9), nav2_costmap_2d::LETHAL_OBSTACLE);
}

}  // namespace test_zone_layer
