#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "test_zone_layer/terrain_grid.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

namespace test_zone_layer
{

class TerrainElevationMapper : public rclcpp::Node
{
public:
  TerrainElevationMapper()
  : Node("terrain_elevation_mapper"),
    global_frame_(declare_parameter<std::string>("global_frame", "map")),
    robot_frame_(declare_parameter<std::string>("robot_frame", "base_link")),
    sensor_frame_override_(declare_parameter<std::string>(
        "sensor_frame_override", "camera_link")),
    input_topic_(declare_parameter<std::string>("input_topic", "/terrain/depth/points")),
    elevation_topic_(declare_parameter<std::string>(
        "elevation_topic", "/terrain/elevation_grid")),
    risk_topic_(declare_parameter<std::string>("risk_topic", "/terrain/risk_grid")),
    diagnostics_topic_(declare_parameter<std::string>(
        "diagnostics_topic", "/terrain/diagnostics")),
    width_(declare_parameter<int>("width_cells", 80)),
    height_(declare_parameter<int>("height_cells", 60)),
    min_elevation_(declare_parameter<double>("min_elevation", -0.10)),
    max_elevation_(declare_parameter<double>("max_elevation", 0.60)),
    max_sensor_range_(declare_parameter<double>("max_sensor_range", 5.0)),
    point_stride_(declare_parameter<int>("point_stride", 8)),
    publish_rate_(declare_parameter<double>("publish_rate", 2.0)),
    lethal_threshold_(declare_parameter<double>("lethal_threshold", 0.90)),
    model_(makeConfig())
  {
    if (width_ <= 0 || height_ <= 0 || point_stride_ <= 0 || publish_rate_ <= 0.0) {
      throw std::invalid_argument("Grid dimensions, point stride, and publish rate must be positive");
    }
    if (min_elevation_ >= max_elevation_ || max_sensor_range_ <= 0.0) {
      throw std::invalid_argument("Elevation and sensor range limits are invalid");
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, rclcpp::SensorDataQoS(),
      std::bind(&TerrainElevationMapper::cloudCallback, this, std::placeholders::_1));
    risk_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      risk_topic_, rclcpp::QoS(1).transient_local().reliable());
    elevation_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      elevation_topic_, rclcpp::QoS(1).transient_local().reliable());
    diagnostics_publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      diagnostics_topic_, rclcpp::QoS(10).reliable());

    const auto timer_period = std::chrono::duration<double>(1.0 / publish_rate_);
    publish_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(timer_period),
      std::bind(&TerrainElevationMapper::publishGrid, this));

    RCLCPP_INFO(
      get_logger(),
      "Live terrain mapper ready: input=%s sensor_frame=%s frame=%s "
      "rolling_grid=%dx%d resolution=%.2fm",
      input_topic_.c_str(), sensor_frame_override_.c_str(), global_frame_.c_str(),
      width_, height_, model_config_.resolution);
  }

private:
  TerrainGridModel::Config makeConfig()
  {
    TerrainGridModel::Config config;
    config.resolution = declare_parameter<double>("resolution", 0.10);
    config.update_alpha = declare_parameter<double>("update_alpha", 0.55);
    config.confidence_samples = declare_parameter<double>("confidence_samples", 40.0);
    config.observation_decay_seconds = declare_parameter<double>(
      "observation_decay_seconds", 5.0);
    config.stale_timeout_seconds = declare_parameter<double>("stale_timeout_seconds", 15.0);
    config.neighborhood_radius_cells = declare_parameter<int>(
      "neighborhood_radius_cells", 1);
    config.minimum_neighbours = declare_parameter<int>("minimum_neighbours", 3);
    config.slope_limit_degrees = declare_parameter<double>("slope_limit_degrees", 30.0);
    config.roughness_limit = declare_parameter<double>("roughness_limit", 0.20);
    config.step_limit = declare_parameter<double>("step_limit", 0.20);
    config.slope_weight = declare_parameter<double>("slope_weight", 0.45);
    config.roughness_weight = declare_parameter<double>("roughness_weight", 0.35);
    config.step_weight = declare_parameter<double>("step_weight", 0.20);
    config.uncertainty_weight = declare_parameter<double>("uncertainty_weight", 0.25);
    config.lethal_slope_degrees = declare_parameter<double>("lethal_slope_degrees", 0.0);
    config.lethal_step_height = declare_parameter<double>("lethal_step_height", 0.0);
    config.lethal_step_min_samples = static_cast<std::size_t>(std::max<int64_t>(
      0, declare_parameter<int64_t>("lethal_step_min_samples", 0)));
    model_config_ = config;
    return config;
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr message)
  {
    const std::string sensor_frame = sensor_frame_override_.empty() ?
      message->header.frame_id : sensor_frame_override_;
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_buffer_->lookupTransform(
        global_frame_, sensor_frame, message->header.stamp,
        rclcpp::Duration::from_seconds(0.15));
    } catch (const tf2::TransformException & exception) {
      ++transform_failures_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Waiting for point-cloud transform %s -> %s: %s",
        sensor_frame.c_str(), global_frame_.c_str(), exception.what());
      return;
    }

    sensor_msgs::msg::PointCloud2 transformed;
    tf2::doTransform(*message, transformed, transform);

    std::vector<TerrainPoint> accepted;
    const std::size_t point_count =
      static_cast<std::size_t>(transformed.width) * static_cast<std::size_t>(transformed.height);
    accepted.reserve(point_count / static_cast<std::size_t>(point_stride_) + 1U);
    sensor_msgs::PointCloud2ConstIterator<float> x_iterator(transformed, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y_iterator(transformed, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z_iterator(transformed, "z");
    sensor_msgs::PointCloud2ConstIterator<float> sensor_x_iterator(*message, "x");
    sensor_msgs::PointCloud2ConstIterator<float> sensor_y_iterator(*message, "y");
    sensor_msgs::PointCloud2ConstIterator<float> sensor_z_iterator(*message, "z");
    for (std::size_t index = 0; index < point_count;
      ++index, ++x_iterator, ++y_iterator, ++z_iterator,
      ++sensor_x_iterator, ++sensor_y_iterator, ++sensor_z_iterator)
    {
      if ((index % static_cast<std::size_t>(point_stride_)) != 0U) {
        continue;
      }
      const double x = *x_iterator;
      const double y = *y_iterator;
      const double z = *z_iterator;
      const double sensor_range = std::hypot(
        static_cast<double>(*sensor_x_iterator),
        std::hypot(
          static_cast<double>(*sensor_y_iterator),
          static_cast<double>(*sensor_z_iterator)));
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
        !std::isfinite(sensor_range) || sensor_range > max_sensor_range_ ||
        z < min_elevation_ || z > max_elevation_)
      {
        continue;
      }
      accepted.push_back(TerrainPoint{x, y, z});
    }

    const auto message_time = rclcpp::Time(message->header.stamp);
    const double stamp = message_time.nanoseconds() == 0 ? now().seconds() : message_time.seconds();
    model_.update(accepted, stamp);
    input_points_ = point_count;
    accepted_points_ = accepted.size();
    last_cloud_time_ = stamp;
    ++cloud_count_;
  }

  void publishGrid()
  {
    geometry_msgs::msg::TransformStamped robot_transform;
    try {
      robot_transform = tf_buffer_->lookupTransform(
        global_frame_, robot_frame_, rclcpp::Time(0, 0, get_clock()->get_clock_type()),
        rclcpp::Duration::from_seconds(0.10));
    } catch (const tf2::TransformException & exception) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Waiting for robot transform %s -> %s: %s",
        robot_frame_.c_str(), global_frame_.c_str(), exception.what());
      return;
    }

    const auto stamp = now();
    const double now_seconds = stamp.seconds();
    model_.prune(now_seconds);
    const double resolution = model_config_.resolution;
    const double robot_x = robot_transform.transform.translation.x;
    const double robot_y = robot_transform.transform.translation.y;
    const double origin_x = std::floor(
      (robot_x - (static_cast<double>(width_) * resolution / 2.0)) / resolution) * resolution;
    const double origin_y = std::floor(
      (robot_y - (static_cast<double>(height_) * resolution / 2.0)) / resolution) * resolution;

    nav_msgs::msg::OccupancyGrid risk_grid;
    risk_grid.header.stamp = stamp;
    risk_grid.header.frame_id = global_frame_;
    risk_grid.info.map_load_time = stamp;
    risk_grid.info.resolution = static_cast<float>(resolution);
    risk_grid.info.width = static_cast<std::uint32_t>(width_);
    risk_grid.info.height = static_cast<std::uint32_t>(height_);
    risk_grid.info.origin.position.x = origin_x;
    risk_grid.info.origin.position.y = origin_y;
    risk_grid.info.origin.orientation.w = 1.0;
    risk_grid.data.assign(static_cast<std::size_t>(width_ * height_), -1);

    std::vector<TerrainDescriptor> descriptors;
    descriptors.reserve(model_.cellCount());
    double max_risk = 0.0;
    double max_slope = 0.0;
    double max_roughness = 0.0;
    double max_step = 0.0;
    double confidence_sum = 0.0;
    std::size_t lethal_cells = 0;
    for (int row = 0; row < height_; ++row) {
      for (int column = 0; column < width_; ++column) {
        const double x = origin_x + (static_cast<double>(column) + 0.5) * resolution;
        const double y = origin_y + (static_cast<double>(row) + 0.5) * resolution;
        const auto descriptor = model_.describeWorld(x, y, now_seconds);
        if (!descriptor || !descriptor->valid) {
          continue;
        }
        const auto index = static_cast<std::size_t>((row * width_) + column);
        risk_grid.data[index] = static_cast<std::int8_t>(
          std::lround(std::clamp(descriptor->risk, 0.0, 1.0) * 100.0));
        descriptors.push_back(*descriptor);
        max_risk = std::max(max_risk, descriptor->risk);
        max_slope = std::max(max_slope, descriptor->slope_degrees);
        max_roughness = std::max(max_roughness, descriptor->roughness);
        max_step = std::max(max_step, descriptor->step_height);
        confidence_sum += descriptor->confidence;
        if (descriptor->risk >= lethal_threshold_) {
          ++lethal_cells;
        }
      }
    }
    risk_publisher_->publish(risk_grid);
    publishElevationCloud(descriptors, stamp);
    publishDiagnostics(
      descriptors.size(), lethal_cells, max_risk, max_slope, max_roughness, max_step,
      descriptors.empty() ? 0.0 : confidence_sum / static_cast<double>(descriptors.size()),
      now_seconds);

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Terrain grid live: clouds=%zu accepted=%zu/%zu stored=%zu published=%zu "
      "max_risk=%.3f max_slope=%.1fdeg max_roughness=%.3fm max_step=%.3fm",
      cloud_count_, accepted_points_, input_points_, model_.cellCount(), descriptors.size(),
      max_risk, max_slope, max_roughness, max_step);
  }

  void publishElevationCloud(
    const std::vector<TerrainDescriptor> & descriptors,
    const rclcpp::Time & stamp)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = global_frame_;
    cloud.height = 1;
    cloud.width = static_cast<std::uint32_t>(descriptors.size());
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(
      11,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "slope", 1, sensor_msgs::msg::PointField::FLOAT32,
      "roughness", 1, sensor_msgs::msg::PointField::FLOAT32,
      "step_height", 1, sensor_msgs::msg::PointField::FLOAT32,
      "confidence", 1, sensor_msgs::msg::PointField::FLOAT32,
      "risk", 1, sensor_msgs::msg::PointField::FLOAT32,
      "age", 1, sensor_msgs::msg::PointField::FLOAT32,
      "residual_range", 1, sensor_msgs::msg::PointField::FLOAT32,
      "samples", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(descriptors.size());

    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
    sensor_msgs::PointCloud2Iterator<float> slope(cloud, "slope");
    sensor_msgs::PointCloud2Iterator<float> roughness(cloud, "roughness");
    sensor_msgs::PointCloud2Iterator<float> step(cloud, "step_height");
    sensor_msgs::PointCloud2Iterator<float> confidence(cloud, "confidence");
    sensor_msgs::PointCloud2Iterator<float> risk(cloud, "risk");
    sensor_msgs::PointCloud2Iterator<float> age(cloud, "age");
    sensor_msgs::PointCloud2Iterator<float> residual_range(cloud, "residual_range");
    sensor_msgs::PointCloud2Iterator<float> samples(cloud, "samples");
    for (const auto & descriptor : descriptors) {
      *x = static_cast<float>(descriptor.x);
      *y = static_cast<float>(descriptor.y);
      *z = static_cast<float>(descriptor.elevation);
      *slope = static_cast<float>(descriptor.slope_degrees);
      *roughness = static_cast<float>(descriptor.roughness);
      *step = static_cast<float>(descriptor.step_height);
      *confidence = static_cast<float>(descriptor.confidence);
      *risk = static_cast<float>(descriptor.risk);
      *age = static_cast<float>(descriptor.age_seconds);
      *residual_range = static_cast<float>(descriptor.residual_range);
      *samples = static_cast<float>(descriptor.sample_count);
      ++x;
      ++y;
      ++z;
      ++slope;
      ++roughness;
      ++step;
      ++confidence;
      ++risk;
      ++age;
      ++residual_range;
      ++samples;
    }
    cloud.is_dense = true;
    elevation_publisher_->publish(cloud);
  }

  static diagnostic_msgs::msg::KeyValue diagnosticValue(
    const std::string & key, const std::string & value)
  {
    diagnostic_msgs::msg::KeyValue result;
    result.key = key;
    result.value = value;
    return result;
  }

  void publishDiagnostics(
    std::size_t published_cells,
    std::size_t lethal_cells,
    double max_risk,
    double max_slope,
    double max_roughness,
    double max_step,
    double mean_confidence,
    double now_seconds)
  {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "terrain_elevation_mapper";
    status.hardware_id = "gazebo_depth_camera";
    const double cloud_age = last_cloud_time_ > 0.0 ? now_seconds - last_cloud_time_ : -1.0;
    if (cloud_count_ == 0U || cloud_age > model_config_.stale_timeout_seconds) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = "Waiting for a fresh transformed depth cloud";
    } else {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      status.message = "Live sensor-derived terrain grid active";
    }
    status.values = {
      diagnosticValue("cloud_count", std::to_string(cloud_count_)),
      diagnosticValue("input_points", std::to_string(input_points_)),
      diagnosticValue("accepted_points", std::to_string(accepted_points_)),
      diagnosticValue("stored_cells", std::to_string(model_.cellCount())),
      diagnosticValue("published_cells", std::to_string(published_cells)),
      diagnosticValue("lethal_cells", std::to_string(lethal_cells)),
      diagnosticValue("max_risk", std::to_string(max_risk)),
      diagnosticValue("max_slope_degrees", std::to_string(max_slope)),
      diagnosticValue("max_roughness_m", std::to_string(max_roughness)),
      diagnosticValue("max_step_m", std::to_string(max_step)),
      diagnosticValue("mean_confidence", std::to_string(mean_confidence)),
      diagnosticValue("last_cloud_age_seconds", std::to_string(cloud_age)),
      diagnosticValue("transform_failures", std::to_string(transform_failures_))};
    array.status.push_back(status);
    diagnostics_publisher_->publish(array);
  }

  std::string global_frame_;
  std::string robot_frame_;
  std::string sensor_frame_override_;
  std::string input_topic_;
  std::string elevation_topic_;
  std::string risk_topic_;
  std::string diagnostics_topic_;
  int width_;
  int height_;
  double min_elevation_;
  double max_elevation_;
  double max_sensor_range_;
  int point_stride_;
  double publish_rate_;
  double lethal_threshold_;
  TerrainGridModel::Config model_config_;
  TerrainGridModel model_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr risk_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr elevation_publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_publisher_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  std::size_t cloud_count_{0};
  std::size_t input_points_{0};
  std::size_t accepted_points_{0};
  std::size_t transform_failures_{0};
  double last_cloud_time_{0.0};
};

}  // namespace test_zone_layer

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<test_zone_layer::TerrainElevationMapper>());
  rclcpp::shutdown();
  return 0;
}
