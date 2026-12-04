#ifndef TEST_ZONE_LAYER__TERRAIN_GRID_HPP_
#define TEST_ZONE_LAYER__TERRAIN_GRID_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <unordered_map>
#include <vector>

namespace test_zone_layer
{

struct TerrainPoint
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct TerrainDescriptor
{
  bool valid{false};
  double x{0.0};
  double y{0.0};
  double elevation{0.0};
  double slope_degrees{0.0};
  double roughness{0.0};
  double step_height{0.0};
  // Max minus min distance of neighbourhood heights from the fitted plane
  // (TMPU-style). Unlike step_height it is not inflated by a uniform slope.
  double residual_range{0.0};
  double confidence{0.0};
  double age_seconds{0.0};
  double risk{0.0};
  std::size_t sample_count{0};
};

class TerrainGridModel
{
public:
  struct Config
  {
    double resolution{0.10};
    double update_alpha{0.55};
    double confidence_samples{40.0};
    double observation_decay_seconds{5.0};
    double stale_timeout_seconds{15.0};
    int neighborhood_radius_cells{1};
    int minimum_neighbours{3};
    double slope_limit_degrees{30.0};
    double roughness_limit{0.20};
    double step_limit{0.20};
    double slope_weight{0.45};
    double roughness_weight{0.35};
    double step_weight{0.20};
    double uncertainty_weight{0.25};
    // Hard robot capability limits. A cell that exceeds either is assigned
    // risk 1.0 (lethal) regardless of the weighted score. Values <= 0 disable.
    double lethal_slope_degrees{0.0};
    double lethal_step_height{0.0};
    // The step limit applies only to cells whose neighbourhood holds at least
    // this many depth samples (0 = always). Sparse far cells give noisy
    // residuals; gating the slope limit too removed real hazards (5 Dec).
    std::size_t lethal_step_min_samples{0};
  };

  explicit TerrainGridModel(const Config & config);

  void update(const std::vector<TerrainPoint> & points, double stamp_seconds);
  void prune(double now_seconds);
  std::optional<TerrainDescriptor> describeWorld(
    double world_x, double world_y, double now_seconds) const;
  std::size_t cellCount() const;

  static double temporalConfidence(
    std::size_t sample_count,
    double confidence_samples,
    double age_seconds,
    double observation_decay_seconds,
    double neighbourhood_coverage);

private:
  struct CellKey
  {
    int x{0};
    int y{0};

    bool operator==(const CellKey & other) const
    {
      return x == other.x && y == other.y;
    }
  };

  struct CellKeyHash
  {
    std::size_t operator()(const CellKey & key) const;
  };

  struct Cell
  {
    double elevation{0.0};
    double variance{0.0};
    double last_observed{0.0};
    std::size_t sample_count{0};
  };

  struct Accumulator
  {
    double sum{0.0};
    double sum_squared{0.0};
    std::size_t count{0};
  };

  CellKey keyFor(double world_x, double world_y) const;
  double centerCoordinate(int index) const;
  std::optional<TerrainDescriptor> describeKey(
    const CellKey & key, double now_seconds) const;

  Config config_;
  std::unordered_map<CellKey, Cell, CellKeyHash> cells_;
};

}  // namespace test_zone_layer

#endif  // TEST_ZONE_LAYER__TERRAIN_GRID_HPP_
