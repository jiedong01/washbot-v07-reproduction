// Copyright 2026 WashBot contributors
// SPDX-License-Identifier: Apache-2.0

#ifndef WASHBOT_PLANNER__POLYGON_PLANNER_HPP_
#define WASHBOT_PLANNER__POLYGON_PLANNER_HPP_

#include <cstddef>
#include <string>
#include <vector>

namespace washbot_planner {

struct Point2 {
  double x{0.0};
  double y{0.0};
};

enum class PathDirection {
  kClockwise,
  kCounterclockwise,
};

struct PlannerOptions {
  double wash_distance{0.6};
  double waypoint_spacing{0.1};
  double corner_radius{0.3};
  double corner_speed{0.1};
  double cruise_speed{0.25};
  PathDirection direction{PathDirection::kClockwise};
};

struct Waypoint {
  Point2 position;
  double yaw{0.0};
  double recommended_speed{0.0};
  bool is_corner{false};
};

struct PlannedPath {
  std::vector<Point2> vehicle_polygon;
  std::vector<Point2> offset_polygon;
  std::vector<Waypoint> waypoints;
  std::size_t nearest_source_index{0};
};

struct PlanResult {
  bool ok{false};
  std::string error;
  PlannedPath path;
};

PathDirection parse_path_direction(const std::string &value);
std::string to_string(PathDirection direction);

PlanResult plan_washing_path(const std::vector<Point2> &input_polygon,
                             const Point2 &robot_position,
                             const PlannerOptions &options);

double signed_area(const std::vector<Point2> &points);
double point_distance(const Point2 &first, const Point2 &second);
double minimum_distance_to_polygon(const Point2 &point,
                                   const std::vector<Point2> &polygon);

}  // namespace washbot_planner

#endif  // WASHBOT_PLANNER__POLYGON_PLANNER_HPP_
