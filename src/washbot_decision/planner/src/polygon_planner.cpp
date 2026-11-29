// Copyright 2026 WashBot contributors
// SPDX-License-Identifier: Apache-2.0

#include "washbot_planner/polygon_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <boost/geometry.hpp>
#include <boost/geometry/geometries/multi_polygon.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/geometries/polygon.hpp>
#include <boost/geometry/strategies/buffer.hpp>

namespace bg = boost::geometry;

namespace washbot_planner {
namespace {

using BoostPoint = bg::model::d2::point_xy<double>;
using BoostPolygon = bg::model::polygon<BoostPoint>;
using BoostMultiPolygon = bg::model::multi_polygon<BoostPolygon>;

constexpr double kGeometryEpsilon = 1.0e-8;
constexpr double kClearanceTolerance = 1.0e-5;
constexpr std::size_t kMaximumGeneratedPoints = 200000U;

bool finite_point(const Point2 &point) {
  return std::isfinite(point.x) && std::isfinite(point.y);
}

Point2 add(const Point2 &first, const Point2 &second) {
  return {first.x + second.x, first.y + second.y};
}

Point2 subtract(const Point2 &first, const Point2 &second) {
  return {first.x - second.x, first.y - second.y};
}

Point2 scale(const Point2 &point, const double factor) {
  return {point.x * factor, point.y * factor};
}

double norm(const Point2 &point) { return std::hypot(point.x, point.y); }

double dot(const Point2 &first, const Point2 &second) {
  return first.x * second.x + first.y * second.y;
}

Point2 normalized(const Point2 &point) {
  const double length = norm(point);
  if (length <= kGeometryEpsilon) {
    return {};
  }
  return scale(point, 1.0 / length);
}

double normalize_angle(double angle) {
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

BoostPolygon make_boost_polygon(const std::vector<Point2> &points) {
  BoostPolygon polygon;
  auto &ring = polygon.outer();
  ring.reserve(points.size() + 1U);
  for (const auto &point : points) {
    ring.emplace_back(point.x, point.y);
  }
  ring.emplace_back(points.front().x, points.front().y);
  bg::correct(polygon);
  return polygon;
}

std::vector<Point2> normalize_input_polygon(const std::vector<Point2> &input,
                                            std::string &error) {
  if (input.empty()) {
    error = "empty_polygon";
    return {};
  }

  std::vector<Point2> points = input;
  for (const auto &point : points) {
    if (!finite_point(point)) {
      error = "non_finite_vertex";
      return {};
    }
  }

  if (points.size() >= 2U &&
      point_distance(points.front(), points.back()) <= kGeometryEpsilon) {
    points.pop_back();
  }
  if (points.size() < 3U) {
    error = "polygon_requires_three_unique_vertices";
    return {};
  }

  for (std::size_t first = 0; first < points.size(); ++first) {
    for (std::size_t second = first + 1U; second < points.size(); ++second) {
      if (point_distance(points[first], points[second]) <= kGeometryEpsilon) {
        error = "duplicate_vertex";
        return {};
      }
    }
  }

  const BoostPolygon polygon = make_boost_polygon(points);
  std::string validity_reason;
  if (!bg::is_valid(polygon, validity_reason)) {
    error = "invalid_polygon: " + validity_reason;
    return {};
  }
  if (std::abs(bg::area(polygon)) <= kGeometryEpsilon) {
    error = "degenerate_polygon_area";
    return {};
  }

  std::vector<Point2> corrected;
  corrected.reserve(polygon.outer().size() - 1U);
  for (std::size_t index = 0; index + 1U < polygon.outer().size(); ++index) {
    corrected.push_back(
        {polygon.outer()[index].x(), polygon.outer()[index].y()});
  }
  return corrected;
}

std::vector<Point2> buffer_polygon(const BoostPolygon &vehicle,
                                   const double distance, std::string &error) {
  BoostMultiPolygon buffered;
  const bg::strategy::buffer::distance_symmetric<double> distance_strategy(
      distance);
  const bg::strategy::buffer::side_straight side_strategy;
  const bg::strategy::buffer::join_miter join_strategy(5.0);
  const bg::strategy::buffer::end_flat end_strategy;
  const bg::strategy::buffer::point_circle point_strategy(36);

  try {
    bg::buffer(vehicle, buffered, distance_strategy, side_strategy,
               join_strategy, end_strategy, point_strategy);
  } catch (const std::exception &exception) {
    error = std::string("offset_exception: ") + exception.what();
    return {};
  }

  if (buffered.empty()) {
    error = "offset_produced_no_polygon";
    return {};
  }
  if (buffered.size() != 1U) {
    error = "offset_produced_multiple_polygons";
    return {};
  }

  const auto &ring = buffered.front().outer();
  if (ring.size() < 4U) {
    error = "offset_polygon_is_degenerate";
    return {};
  }

  std::vector<Point2> result;
  result.reserve(ring.size() - 1U);
  for (std::size_t index = 0; index + 1U < ring.size(); ++index) {
    result.push_back({ring[index].x(), ring[index].y()});
  }
  return result;
}

void enforce_direction(std::vector<Point2> &points,
                       const PathDirection direction) {
  const bool currently_clockwise = signed_area(points) < 0.0;
  const bool want_clockwise = direction == PathDirection::kClockwise;
  if (currently_clockwise != want_clockwise) {
    std::reverse(points.begin(), points.end());
  }
}

bool curve_has_safe_clearance(const std::vector<Point2> &curve,
                              const BoostPolygon &vehicle,
                              const double required_distance) {
  for (const auto &point : curve) {
    const double clearance =
        bg::distance(BoostPoint(point.x, point.y), vehicle);
    if (!std::isfinite(clearance) ||
        clearance + kClearanceTolerance < required_distance) {
      return false;
    }
  }
  return true;
}

std::vector<Point2> rounded_offset_polygon(const std::vector<Point2> &ring,
                                           const BoostPolygon &vehicle,
                                           const PlannerOptions &options) {
  if (options.corner_radius <= kGeometryEpsilon) {
    return ring;
  }

  std::vector<Point2> rounded;
  rounded.reserve(ring.size() * 8U);
  const double curve_resolution =
      std::max(0.01, std::min(options.waypoint_spacing * 0.25,
                              options.corner_radius * 0.2));

  for (std::size_t index = 0; index < ring.size(); ++index) {
    const Point2 &previous = ring[(index + ring.size() - 1U) % ring.size()];
    const Point2 &vertex = ring[index];
    const Point2 &next = ring[(index + 1U) % ring.size()];

    const Point2 to_previous = subtract(previous, vertex);
    const Point2 to_next = subtract(next, vertex);
    const double previous_length = norm(to_previous);
    const double next_length = norm(to_next);
    if (previous_length <= kGeometryEpsilon ||
        next_length <= kGeometryEpsilon) {
      rounded.push_back(vertex);
      continue;
    }

    const Point2 previous_direction = normalized(to_previous);
    const Point2 next_direction = normalized(to_next);
    const double cosine =
        std::clamp(dot(previous_direction, next_direction), -1.0, 1.0);
    const double interior_angle = std::acos(cosine);
    if (interior_angle <= 1.0e-3 || std::abs(M_PI - interior_angle) <= 1.0e-3) {
      rounded.push_back(vertex);
      continue;
    }

    double tangent_distance =
        options.corner_radius / std::tan(interior_angle * 0.5);
    tangent_distance = std::min(tangent_distance,
                                0.45 * std::min(previous_length, next_length));
    if (!std::isfinite(tangent_distance) ||
        tangent_distance <= kGeometryEpsilon) {
      rounded.push_back(vertex);
      continue;
    }

    const Point2 start =
        add(vertex, scale(previous_direction, tangent_distance));
    const Point2 finish = add(vertex, scale(next_direction, tangent_distance));
    const double curve_length_estimate =
        point_distance(start, vertex) + point_distance(vertex, finish);
    const std::size_t sample_count =
        std::clamp<std::size_t>(static_cast<std::size_t>(std::ceil(
                                    curve_length_estimate / curve_resolution)),
                                4U, 200U);

    std::vector<Point2> curve;
    curve.reserve(sample_count + 1U);
    for (std::size_t sample = 0; sample <= sample_count; ++sample) {
      const double t =
          static_cast<double>(sample) / static_cast<double>(sample_count);
      const double one_minus_t = 1.0 - t;
      curve.push_back({
          one_minus_t * one_minus_t * start.x +
              2.0 * one_minus_t * t * vertex.x + t * t * finish.x,
          one_minus_t * one_minus_t * start.y +
              2.0 * one_minus_t * t * vertex.y + t * t * finish.y,
      });
    }

    if (curve_has_safe_clearance(curve, vehicle, options.wash_distance)) {
      rounded.insert(rounded.end(), curve.begin(), curve.end());
    } else {
      rounded.push_back(vertex);
    }
  }
  return rounded;
}

struct SampledPoint {
  Point2 point;
};

std::vector<SampledPoint>
sample_closed_polyline(const std::vector<Point2> &dense_ring,
                       const double maximum_spacing, std::string &error) {
  if (dense_ring.size() < 3U) {
    error = "rounded_offset_polygon_is_degenerate";
    return {};
  }

  std::vector<double> segment_lengths(dense_ring.size(), 0.0);
  double total_length = 0.0;
  for (std::size_t index = 0; index < dense_ring.size(); ++index) {
    const double length = point_distance(
        dense_ring[index], dense_ring[(index + 1U) % dense_ring.size()]);
    segment_lengths[index] = length;
    total_length += length;
  }
  if (!std::isfinite(total_length) || total_length <= kGeometryEpsilon) {
    error = "offset_path_has_zero_length";
    return {};
  }

  const std::size_t sample_count =
      static_cast<std::size_t>(std::ceil(total_length / maximum_spacing));
  if (sample_count < 3U || sample_count > kMaximumGeneratedPoints) {
    error = "requested_spacing_generates_unsupported_point_count";
    return {};
  }
  const double actual_spacing =
      total_length / static_cast<double>(sample_count);

  std::vector<SampledPoint> sampled;
  sampled.reserve(sample_count);
  std::size_t segment_index = 0U;
  double segment_start_distance = 0.0;

  for (std::size_t sample_index = 0; sample_index < sample_count;
       ++sample_index) {
    const double target_distance =
        actual_spacing * static_cast<double>(sample_index);
    while (segment_index + 1U < dense_ring.size() &&
           target_distance >
               segment_start_distance + segment_lengths[segment_index]) {
      segment_start_distance += segment_lengths[segment_index];
      ++segment_index;
    }

    const double segment_length = segment_lengths[segment_index];
    const Point2 &start = dense_ring[segment_index];
    const Point2 &finish = dense_ring[(segment_index + 1U) % dense_ring.size()];
    const double fraction =
        segment_length <= kGeometryEpsilon
            ? 0.0
            : std::clamp((target_distance - segment_start_distance) /
                             segment_length,
                         0.0, 1.0);
    sampled.push_back({{
        start.x + fraction * (finish.x - start.x),
        start.y + fraction * (finish.y - start.y),
    }});
  }
  return sampled;
}

void rotate_to_nearest_robot_point(std::vector<SampledPoint> &points,
                                   const Point2 &robot_position,
                                   std::size_t &nearest_source_index) {
  nearest_source_index = 0U;
  double nearest_distance = std::numeric_limits<double>::infinity();
  for (std::size_t index = 0; index < points.size(); ++index) {
    const double distance = point_distance(points[index].point, robot_position);
    if (distance < nearest_distance) {
      nearest_distance = distance;
      nearest_source_index = index;
    }
  }
  std::rotate(points.begin(),
              points.begin() +
                  static_cast<std::ptrdiff_t>(nearest_source_index),
              points.end());
}

std::vector<Waypoint> make_waypoints(const std::vector<SampledPoint> &sampled,
                                     const PlannerOptions &options) {
  std::vector<Waypoint> result;
  result.reserve(sampled.size() + 1U);
  std::vector<double> segment_yaws(sampled.size(), 0.0);

  for (std::size_t index = 0; index < sampled.size(); ++index) {
    const Point2 &current = sampled[index].point;
    const Point2 &next = sampled[(index + 1U) % sampled.size()].point;
    segment_yaws[index] = std::atan2(next.y - current.y, next.x - current.x);
  }

  for (std::size_t index = 0; index < sampled.size(); ++index) {
    const double previous_yaw =
        segment_yaws[(index + sampled.size() - 1U) % sampled.size()];
    const double heading_change =
        std::abs(normalize_angle(segment_yaws[index] - previous_yaw));
    const bool is_corner = heading_change > 0.01;
    result.push_back({
        sampled[index].point,
        segment_yaws[index],
        is_corner ? options.corner_speed : options.cruise_speed,
        is_corner,
    });
  }
  result.push_back(result.front());
  return result;
}

bool valid_options(const PlannerOptions &options, std::string &error) {
  if (!std::isfinite(options.wash_distance) || options.wash_distance <= 0.0) {
    error = "wash_distance_must_be_positive";
    return false;
  }
  if (!std::isfinite(options.waypoint_spacing) ||
      options.waypoint_spacing <= 0.0) {
    error = "waypoint_spacing_must_be_positive";
    return false;
  }
  if (!std::isfinite(options.corner_radius) || options.corner_radius < 0.0) {
    error = "corner_radius_must_be_nonnegative";
    return false;
  }
  if (!std::isfinite(options.corner_speed) || options.corner_speed < 0.0) {
    error = "corner_speed_must_be_nonnegative";
    return false;
  }
  if (!std::isfinite(options.cruise_speed) ||
      options.cruise_speed < options.corner_speed) {
    error = "cruise_speed_must_be_finite_and_not_below_corner_speed";
    return false;
  }
  return true;
}

}  // namespace

PathDirection parse_path_direction(const std::string &value) {
  if (value == "clockwise") {
    return PathDirection::kClockwise;
  }
  if (value == "counterclockwise") {
    return PathDirection::kCounterclockwise;
  }
  throw std::invalid_argument(
      "path_direction must be 'clockwise' or 'counterclockwise'");
}

std::string to_string(const PathDirection direction) {
  return direction == PathDirection::kClockwise ? "clockwise"
                                                : "counterclockwise";
}

PlanResult plan_washing_path(const std::vector<Point2> &input_polygon,
                             const Point2 &robot_position,
                             const PlannerOptions &options) {
  PlanResult result;
  if (!finite_point(robot_position)) {
    result.error = "robot_position_is_not_finite";
    return result;
  }
  if (!valid_options(options, result.error)) {
    return result;
  }

  result.path.vehicle_polygon =
      normalize_input_polygon(input_polygon, result.error);
  if (!result.error.empty()) {
    return result;
  }
  const BoostPolygon vehicle = make_boost_polygon(result.path.vehicle_polygon);
  auto offset = buffer_polygon(vehicle, options.wash_distance, result.error);
  if (!result.error.empty()) {
    return result;
  }
  enforce_direction(offset, options.direction);

  result.path.offset_polygon = rounded_offset_polygon(offset, vehicle, options);
  auto sampled = sample_closed_polyline(result.path.offset_polygon,
                                        options.waypoint_spacing, result.error);
  if (!result.error.empty()) {
    return result;
  }
  rotate_to_nearest_robot_point(sampled, robot_position,
                                result.path.nearest_source_index);
  result.path.waypoints = make_waypoints(sampled, options);
  result.ok = true;
  return result;
}

double signed_area(const std::vector<Point2> &points) {
  if (points.size() < 3U) {
    return 0.0;
  }
  double twice_area = 0.0;
  for (std::size_t index = 0; index < points.size(); ++index) {
    const Point2 &first = points[index];
    const Point2 &second = points[(index + 1U) % points.size()];
    twice_area += first.x * second.y - second.x * first.y;
  }
  return 0.5 * twice_area;
}

double point_distance(const Point2 &first, const Point2 &second) {
  return std::hypot(first.x - second.x, first.y - second.y);
}

double minimum_distance_to_polygon(const Point2 &point,
                                   const std::vector<Point2> &polygon) {
  if (polygon.size() < 3U || !finite_point(point)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const BoostPolygon boost_polygon = make_boost_polygon(polygon);
  return bg::distance(BoostPoint(point.x, point.y), boost_polygon);
}

}  // namespace washbot_planner
