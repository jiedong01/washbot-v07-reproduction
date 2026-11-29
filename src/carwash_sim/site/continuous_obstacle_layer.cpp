#include <algorithm>
#include <cmath>
#include <limits>

#include "grid_ray.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/obstacle_layer.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace carwash_sim
{
namespace
{
double boundary_fraction(double start, double delta, double upper)
{
  if (delta > 0.0) {
    return (upper - start) / delta;
  }
  if (delta < 0.0) {
    return -start / delta;
  }
  return std::numeric_limits<double>::infinity();
}
}  // namespace

// Preserve Nav2's observation filters, marking, and layer combination. At 5 mm
// resolution, rounding a ray to cell endpoints can skip a previously marked
// cell even when the measured line visibly crosses it after the object moves.
class ContinuousObstacleLayer : public nav2_costmap_2d::ObstacleLayer
{
protected:
  void raytraceFreespace(
    const nav2_costmap_2d::Observation & observation, double * min_x, double * min_y,
    double * max_x, double * max_y) override
  {
    const Point sensor{(observation.origin_.x - origin_x_) / resolution_,
      (observation.origin_.y - origin_y_) / resolution_};
    if (sensor.x < 0.0 || sensor.x >= size_x_ || sensor.y < 0.0 || sensor.y >= size_y_) {
      RCLCPP_WARN(logger_, "Cannot clear lidar rays from outside the global costmap");
      return;
    }
    const Point upper{std::nextafter(static_cast<double>(size_x_), 0.0),
      std::nextafter(static_cast<double>(size_y_), 0.0)};
    const double min_cells = observation.raytrace_min_range_ / resolution_;
    const double max_cells = observation.raytrace_max_range_ / resolution_;
    auto * cells = getCharMap();
    auto x = sensor_msgs::PointCloud2ConstIterator<float>(*observation.cloud_, "x");
    auto y = sensor_msgs::PointCloud2ConstIterator<float>(*observation.cloud_, "y");
    for (; x != x.end(); ++x, ++y) {
      const double dx = (*x - observation.origin_.x) / resolution_;
      const double dy = (*y - observation.origin_.y) / resolution_;
      const double length = std::hypot(dx, dy);
      if (!std::isfinite(length) || length <= min_cells) {
        continue;
      }
      const double first = min_cells / length;
      const double last = std::min(
        {1.0, max_cells / length,
          boundary_fraction(sensor.x, dx, upper.x), boundary_fraction(sensor.y, dy, upper.y)});
      if (last <= first) {
        continue;
      }
      const Point from{sensor.x + first * dx, sensor.y + first * dy};
      const Point to{std::clamp(sensor.x + last * dx, 0.0, upper.x),
        std::clamp(sensor.y + last * dy, 0.0, upper.y)};
      trace_cells<false>(
        from, to, size_x_, [&](unsigned int cell) {
          cells[cell] = nav2_costmap_2d::FREE_SPACE;
          return true;
        });
      touch(
        origin_x_ + from.x * resolution_, origin_y_ + from.y * resolution_,
        min_x, min_y, max_x, max_y);
      touch(
        origin_x_ + to.x * resolution_, origin_y_ + to.y * resolution_,
        min_x, min_y, max_x, max_y);
    }
  }
};
}  // namespace carwash_sim

PLUGINLIB_EXPORT_CLASS(carwash_sim::ContinuousObstacleLayer, nav2_costmap_2d::Layer)
