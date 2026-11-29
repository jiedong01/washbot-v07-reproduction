// Copyright 2026 WashBot contributors
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "washbot_planner/polygon_planner.hpp"

namespace wp = washbot_planner;

namespace {

const std::vector<wp::Point2> kRectangle{
    {0.0, 0.0}, {4.8, 0.0}, {4.8, 2.0}, {0.0, 2.0}};

wp::PlannerOptions options() {
  wp::PlannerOptions result;
  result.wash_distance = 0.6;
  result.waypoint_spacing = 0.1;
  result.corner_radius = 0.3;
  result.corner_speed = 0.1;
  result.cruise_speed = 0.25;
  return result;
}

void expect_spacing_and_clearance(const wp::PlanResult &result,
                                  const std::vector<wp::Point2> &polygon,
                                  const double maximum_spacing,
                                  const double required_clearance) {
  ASSERT_TRUE(result.ok) << result.error;
  ASSERT_GT(result.path.waypoints.size(), 4U);
  EXPECT_NEAR(wp::point_distance(result.path.waypoints.front().position,
                                 result.path.waypoints.back().position),
              0.0, 1.0e-9);
  for (std::size_t index = 0; index + 1U < result.path.waypoints.size();
       ++index) {
    const auto &waypoint = result.path.waypoints[index];
    EXPECT_LE(wp::point_distance(waypoint.position,
                                 result.path.waypoints[index + 1U].position),
              maximum_spacing + 1.0e-6);
    EXPECT_GE(wp::minimum_distance_to_polygon(waypoint.position, polygon),
              required_clearance - 2.0e-5);
    EXPECT_TRUE(std::isfinite(waypoint.yaw));
  }
}

std::vector<wp::Point2>
unique_waypoint_positions(const wp::PlanResult &result) {
  std::vector<wp::Point2> points;
  points.reserve(result.path.waypoints.size() - 1U);
  for (std::size_t index = 0; index + 1U < result.path.waypoints.size();
       ++index) {
    points.push_back(result.path.waypoints[index].position);
  }
  return points;
}

}  // namespace

TEST(PolygonPlanner, RectangleOffsetSpacingAndNearestStart) {
  auto configured = options();
  configured.direction = wp::PathDirection::kClockwise;
  const wp::Point2 robot{-0.62, 0.25};
  const auto result = wp::plan_washing_path(kRectangle, robot, configured);

  expect_spacing_and_clearance(result, kRectangle, configured.waypoint_spacing,
                               configured.wash_distance);
  EXPECT_LT(wp::point_distance(result.path.waypoints.front().position, robot),
            0.12);
  EXPECT_LT(wp::signed_area(unique_waypoint_positions(result)), 0.0);
  EXPECT_NEAR(result.path.waypoints.front().yaw,
              result.path.waypoints.back().yaw, 1.0e-9);
}

TEST(PolygonPlanner, SupportsBothDirectionsWithoutBreakingContinuity) {
  auto clockwise = options();
  clockwise.direction = wp::PathDirection::kClockwise;
  auto counterclockwise = clockwise;
  counterclockwise.direction = wp::PathDirection::kCounterclockwise;

  const auto clockwise_result =
      wp::plan_washing_path(kRectangle, {5.4, 1.0}, clockwise);
  const auto counter_result =
      wp::plan_washing_path(kRectangle, {5.4, 1.0}, counterclockwise);
  ASSERT_TRUE(clockwise_result.ok) << clockwise_result.error;
  ASSERT_TRUE(counter_result.ok) << counter_result.error;
  EXPECT_LT(wp::signed_area(unique_waypoint_positions(clockwise_result)), 0.0);
  EXPECT_GT(wp::signed_area(unique_waypoint_positions(counter_result)), 0.0);
  EXPECT_LT(wp::point_distance(clockwise_result.path.waypoints.front().position,
                               {5.4, 1.0}),
            0.12);
  EXPECT_LT(wp::point_distance(counter_result.path.waypoints.front().position,
                               {5.4, 1.0}),
            0.12);
}

TEST(PolygonPlanner, PlansATrapezoid) {
  const std::vector<wp::Point2> trapezoid{
      {0.0, 0.0}, {4.8, 0.2}, {4.35, 2.15}, {0.3, 2.0}};
  const auto configured = options();
  const auto result = wp::plan_washing_path(trapezoid, {-0.4, 0.0}, configured);
  expect_spacing_and_clearance(result, trapezoid, configured.waypoint_spacing,
                               configured.wash_distance);
}

TEST(PolygonPlanner, SupportsConfiguredWashDistances) {
  for (const double distance : {0.4, 0.6, 0.8}) {
    auto configured = options();
    configured.wash_distance = distance;
    configured.corner_radius = 0.0;
    const auto result =
        wp::plan_washing_path(kRectangle, {-1.0, 1.0}, configured);
    expect_spacing_and_clearance(result, kRectangle,
                                 configured.waypoint_spacing, distance);

    double minimum_x = std::numeric_limits<double>::infinity();
    double maximum_x = -std::numeric_limits<double>::infinity();
    for (const auto &point : result.path.offset_polygon) {
      minimum_x = std::min(minimum_x, point.x);
      maximum_x = std::max(maximum_x, point.x);
    }
    EXPECT_NEAR(minimum_x, -distance, 1.0e-6);
    EXPECT_NEAR(maximum_x, 4.8 + distance, 1.0e-6);
  }
}

TEST(PolygonPlanner, AcceptsOneRepeatedClosingPoint) {
  auto closed_rectangle = kRectangle;
  closed_rectangle.push_back(closed_rectangle.front());
  const auto result =
      wp::plan_washing_path(closed_rectangle, {-0.6, 0.0}, options());
  EXPECT_TRUE(result.ok) << result.error;
  EXPECT_EQ(result.path.vehicle_polygon.size(), 4U);
}

TEST(PolygonPlanner, RejectsInvalidPolygonsWithoutThrowing) {
  const std::vector<std::vector<wp::Point2>> invalid_polygons{
      {},
      {{0.0, 0.0}, {1.0, 0.0}},
      {{0.0, 0.0}, {1.0, 0.0}, {1.0, 0.0}, {0.0, 1.0}},
      {{0.0, 0.0}, {1.0, 1.0}, {0.0, 1.0}, {1.0, 0.0}},
      {{0.0, 0.0}, {1.0, 0.0}, {std::numeric_limits<double>::quiet_NaN(), 1.0}},
  };

  for (const auto &polygon : invalid_polygons) {
    const auto result = wp::plan_washing_path(polygon, {0.0, 0.0}, options());
    EXPECT_FALSE(result.ok);
    EXPECT_FALSE(result.error.empty());
  }
}

TEST(PolygonPlanner, RejectsInvalidParameters) {
  auto configured = options();
  configured.waypoint_spacing = 0.0;
  EXPECT_FALSE(wp::plan_washing_path(kRectangle, {0.0, 0.0}, configured).ok);
  configured = options();
  configured.wash_distance = -0.1;
  EXPECT_FALSE(wp::plan_washing_path(kRectangle, {0.0, 0.0}, configured).ok);
  configured = options();
  configured.corner_speed = 0.3;
  configured.cruise_speed = 0.2;
  EXPECT_FALSE(wp::plan_washing_path(kRectangle, {0.0, 0.0}, configured).ok);
}

TEST(PolygonPlanner, ProducesCornerSpeedRecommendations) {
  const auto result = wp::plan_washing_path(kRectangle, {-0.6, 0.0}, options());
  ASSERT_TRUE(result.ok) << result.error;
  const auto corner_count =
      std::count_if(result.path.waypoints.begin(), result.path.waypoints.end(),
                    [](const wp::Waypoint &point) { return point.is_corner; });
  const auto straight_count =
      std::count_if(result.path.waypoints.begin(), result.path.waypoints.end(),
                    [](const wp::Waypoint &point) { return !point.is_corner; });
  EXPECT_GT(corner_count, 0);
  EXPECT_GT(straight_count, 0);
}
