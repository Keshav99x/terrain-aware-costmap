#include "test_zone_layer/terrain_grid.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "test_zone_layer/terrain_risk_layer.hpp"

namespace test_zone_layer
{

namespace
{

bool solveThreeByThree(
  std::array<std::array<double, 3>, 3> matrix,
  std::array<double, 3> rhs,
  std::array<double, 3> & solution)
{
  for (std::size_t column = 0; column < 3; ++column) {
    std::size_t pivot = column;
    for (std::size_t row = column + 1; row < 3; ++row) {
      if (std::abs(matrix[row][column]) > std::abs(matrix[pivot][column])) {
        pivot = row;
      }
    }
    if (std::abs(matrix[pivot][column]) < 1e-10) {
      return false;
    }
    std::swap(matrix[pivot], matrix[column]);
    std::swap(rhs[pivot], rhs[column]);

    const double diagonal = matrix[column][column];
    for (std::size_t item = column; item < 3; ++item) {
      matrix[column][item] /= diagonal;
    }
    rhs[column] /= diagonal;

    for (std::size_t row = 0; row < 3; ++row) {
      if (row == column) {
        continue;
      }
      const double factor = matrix[row][column];
      for (std::size_t item = column; item < 3; ++item) {
        matrix[row][item] -= factor * matrix[column][item];
      }
      rhs[row] -= factor * rhs[column];
    }
  }
  solution = rhs;
  return true;
}

}  // namespace

TerrainGridModel::TerrainGridModel(const Config & config)
: config_(config)
{
  if (config_.resolution <= 0.0 || config_.confidence_samples <= 0.0 ||
    config_.observation_decay_seconds <= 0.0 || config_.stale_timeout_seconds <= 0.0)
  {
    throw std::invalid_argument("Terrain grid resolution and time constants must be positive");
  }
  if (config_.update_alpha <= 0.0 || config_.update_alpha > 1.0) {
    throw std::invalid_argument("Terrain grid update_alpha must be in (0, 1]");
  }
  if (config_.neighborhood_radius_cells < 1 || config_.minimum_neighbours < 3) {
    throw std::invalid_argument("Terrain grid neighbourhood must support a plane fit");
  }
}

std::size_t TerrainGridModel::CellKeyHash::operator()(const CellKey & key) const
{
  const auto x = static_cast<std::uint64_t>(static_cast<std::int64_t>(key.x));
  const auto y = static_cast<std::uint64_t>(static_cast<std::int64_t>(key.y));
  return std::hash<std::uint64_t>{}((x << 32U) ^ (y & 0xffffffffULL));
}

TerrainGridModel::CellKey TerrainGridModel::keyFor(double world_x, double world_y) const
{
  return CellKey{
    static_cast<int>(std::floor(world_x / config_.resolution)),
    static_cast<int>(std::floor(world_y / config_.resolution))};
}

double TerrainGridModel::centerCoordinate(int index) const
{
  return (static_cast<double>(index) + 0.5) * config_.resolution;
}

void TerrainGridModel::update(
  const std::vector<TerrainPoint> & points, double stamp_seconds)
{
  std::unordered_map<CellKey, Accumulator, CellKeyHash> observations;
  for (const auto & point : points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    auto & accumulator = observations[keyFor(point.x, point.y)];
    accumulator.sum += point.z;
    accumulator.sum_squared += point.z * point.z;
    ++accumulator.count;
  }

  for (const auto & [key, observation] : observations) {
    if (observation.count == 0) {
      continue;
    }
    const double count = static_cast<double>(observation.count);
    const double measured_mean = observation.sum / count;
    const double measured_variance = std::max(
      0.0, (observation.sum_squared / count) - (measured_mean * measured_mean));

    auto [iterator, inserted] = cells_.try_emplace(key);
    auto & cell = iterator->second;
    if (inserted) {
      cell.elevation = measured_mean;
      cell.variance = measured_variance;
      cell.sample_count = observation.count;
    } else {
      const double delta = measured_mean - cell.elevation;
      cell.elevation += config_.update_alpha * delta;
      cell.variance =
        ((1.0 - config_.update_alpha) * cell.variance) +
        (config_.update_alpha * measured_variance) +
        (config_.update_alpha * (1.0 - config_.update_alpha) * delta * delta);
      const auto maximum_samples = static_cast<std::size_t>(
        std::ceil(config_.confidence_samples * 4.0));
      cell.sample_count = std::min(maximum_samples, cell.sample_count + observation.count);
    }
    cell.last_observed = stamp_seconds;
  }
}

void TerrainGridModel::prune(double now_seconds)
{
  for (auto iterator = cells_.begin(); iterator != cells_.end();) {
    if ((now_seconds - iterator->second.last_observed) > config_.stale_timeout_seconds) {
      iterator = cells_.erase(iterator);
    } else {
      ++iterator;
    }
  }
}

double TerrainGridModel::temporalConfidence(
  std::size_t sample_count,
  double confidence_samples,
  double age_seconds,
  double observation_decay_seconds,
  double neighbourhood_coverage)
{
  if (confidence_samples <= 0.0 || observation_decay_seconds <= 0.0) {
    throw std::invalid_argument("Confidence constants must be positive");
  }
  const double sample_confidence = std::clamp(
    static_cast<double>(sample_count) / confidence_samples, 0.0, 1.0);
  const double age_confidence = std::exp(
    -std::max(0.0, age_seconds) / observation_decay_seconds);
  return std::clamp(
    sample_confidence * age_confidence * std::clamp(neighbourhood_coverage, 0.0, 1.0),
    0.0, 1.0);
}

std::optional<TerrainDescriptor> TerrainGridModel::describeWorld(
  double world_x, double world_y, double now_seconds) const
{
  return describeKey(keyFor(world_x, world_y), now_seconds);
}

std::optional<TerrainDescriptor> TerrainGridModel::describeKey(
  const CellKey & key, double now_seconds) const
{
  const auto center_iterator = cells_.find(key);
  if (center_iterator == cells_.end()) {
    return std::nullopt;
  }

  struct Neighbour
  {
    double x;
    double y;
    double z;
    double variance;
  };
  std::vector<Neighbour> neighbours;
  std::size_t total_samples = 0;
  const int radius = config_.neighborhood_radius_cells;
  for (int y_offset = -radius; y_offset <= radius; ++y_offset) {
    for (int x_offset = -radius; x_offset <= radius; ++x_offset) {
      const CellKey neighbour_key{key.x + x_offset, key.y + y_offset};
      const auto iterator = cells_.find(neighbour_key);
      if (iterator == cells_.end()) {
        continue;
      }
      neighbours.push_back(Neighbour{
        centerCoordinate(neighbour_key.x),
        centerCoordinate(neighbour_key.y),
        iterator->second.elevation,
        iterator->second.variance});
      total_samples += iterator->second.sample_count;
    }
  }
  if (neighbours.size() < static_cast<std::size_t>(config_.minimum_neighbours)) {
    return std::nullopt;
  }

  std::array<std::array<double, 3>, 3> normal{};
  std::array<double, 3> rhs{};
  double minimum_height = std::numeric_limits<double>::infinity();
  double maximum_height = -std::numeric_limits<double>::infinity();
  for (const auto & neighbour : neighbours) {
    const std::array<double, 3> row{neighbour.x, neighbour.y, 1.0};
    for (std::size_t i = 0; i < 3; ++i) {
      rhs[i] += row[i] * neighbour.z;
      for (std::size_t j = 0; j < 3; ++j) {
        normal[i][j] += row[i] * row[j];
      }
    }
    minimum_height = std::min(minimum_height, neighbour.z);
    maximum_height = std::max(maximum_height, neighbour.z);
  }

  std::array<double, 3> plane{};
  if (!solveThreeByThree(normal, rhs, plane)) {
    return std::nullopt;
  }

  double squared_residual_sum = 0.0;
  double minimum_residual = std::numeric_limits<double>::infinity();
  double maximum_residual = -std::numeric_limits<double>::infinity();
  const double normal_length = std::sqrt((plane[0] * plane[0]) + (plane[1] * plane[1]) + 1.0);
  for (const auto & neighbour : neighbours) {
    const double predicted = (plane[0] * neighbour.x) + (plane[1] * neighbour.y) + plane[2];
    const double residual = neighbour.z - predicted;
    squared_residual_sum += (residual * residual) + neighbour.variance;
    // Perpendicular distance to the plane.
    minimum_residual = std::min(minimum_residual, residual / normal_length);
    maximum_residual = std::max(maximum_residual, residual / normal_length);
  }

  const double slope_degrees =
    std::atan(std::hypot(plane[0], plane[1])) * 180.0 / std::acos(-1.0);
  const double roughness = std::sqrt(
    squared_residual_sum / static_cast<double>(neighbours.size()));
  const double step_height = maximum_height - minimum_height;
  const double age_seconds = std::max(
    0.0, now_seconds - center_iterator->second.last_observed);
  const double expected_neighbours = static_cast<double>(
    ((2 * radius) + 1) * ((2 * radius) + 1));
  const double coverage = static_cast<double>(neighbours.size()) / expected_neighbours;
  const double confidence = temporalConfidence(
    total_samples, config_.confidence_samples, age_seconds,
    config_.observation_decay_seconds, coverage);
  const double residual_range = maximum_residual - minimum_residual;
  double risk = TerrainRiskLayer::calculateRisk(
    slope_degrees, config_.slope_limit_degrees,
    roughness, config_.roughness_limit,
    step_height, config_.step_limit,
    confidence,
    config_.slope_weight, config_.roughness_weight, config_.step_weight,
    config_.uncertainty_weight);
  const bool exceeds_slope =
    config_.lethal_slope_degrees > 0.0 && slope_degrees > config_.lethal_slope_degrees;
  const bool exceeds_step =
    config_.lethal_step_height > 0.0 && residual_range > config_.lethal_step_height &&
    total_samples >= config_.lethal_step_min_samples;
  if (exceeds_slope || exceeds_step) {
    risk = 1.0;
  }

  TerrainDescriptor descriptor;
  descriptor.valid = true;
  descriptor.x = centerCoordinate(key.x);
  descriptor.y = centerCoordinate(key.y);
  descriptor.elevation = center_iterator->second.elevation;
  descriptor.slope_degrees = slope_degrees;
  descriptor.roughness = roughness;
  descriptor.step_height = step_height;
  descriptor.residual_range = residual_range;
  descriptor.confidence = confidence;
  descriptor.age_seconds = age_seconds;
  descriptor.risk = risk;
  descriptor.sample_count = total_samples;
  return descriptor;
}

std::size_t TerrainGridModel::cellCount() const
{
  return cells_.size();
}

}  // namespace test_zone_layer
