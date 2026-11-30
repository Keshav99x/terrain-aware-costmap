#ifndef TEST_ZONE_LAYER__TEST_ZONE_LAYER_HPP_
#define TEST_ZONE_LAYER__TEST_ZONE_LAYER_HPP_

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"

namespace test_zone_layer
{

class TestZoneLayer : public nav2_costmap_2d::Layer
{
public:
  TestZoneLayer() = default;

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

protected:
  void onInitialize() override;

  double center_x_{1.0};
  double center_y_{0.5};
  double radius_{0.5};
  unsigned char zone_cost_{nav2_costmap_2d::LETHAL_OBSTACLE};
};

}  // namespace test_zone_layer

#endif  // TEST_ZONE_LAYER__TEST_ZONE_LAYER_HPP_
