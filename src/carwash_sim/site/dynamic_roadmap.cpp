#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <numeric>
#include <queue>
#include <string>
#include <vector>

#include "grid_ray.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace carwash_sim
{
namespace
{
using Costmap = nav2_costmap_2d::Costmap2D;
using Clock = std::chrono::steady_clock;
using Index = unsigned int;
constexpr double kNodeSpacingM = 0.05;
constexpr double kPoseSpacingM = 0.025;
constexpr double kCostWeight = 3.0;
constexpr double kMaxTraversableCost = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE - 1;
constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr Index kNoNode = std::numeric_limits<Index>::max();

double distance(Point a, Point b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

bool blocked(unsigned char cost)
{
  return cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
}

double traversal_cost(double length, int sum, int count)
{
  return length * (1.0 + kCostWeight * sum / (count * kMaxTraversableCost));
}

class Roadmap
{
public:
  explicit Roadmap(const Costmap & map)
  : width_(map.getSizeInCellsX()), height_(map.getSizeInCellsY()), resolution_(map.getResolution()),
    stride_(std::max(1L, std::lround(kNodeSpacingM / resolution_))),
    columns_((width_ - 1) / stride_ + 1), rows_((height_ - 1) / stride_ + 1),
    adjacency_(columns_ * rows_)
  {
    // Connect a regular lattice in 16 directions, including slopes 1:2 and 2:1.
    // Topology depends on map geometry alone, so clearing can restore every edge.
    constexpr std::array<std::array<int, 2>, 8> offsets{{
      {1, 0}, {0, 1}, {1, 1}, {-1, 1}, {2, 1}, {-2, 1}, {1, 2}, {-1, 2}
    }};
    edges_.reserve(adjacency_.size() * offsets.size());
    for (int y = 0; y < rows_; ++y) {
      for (int x = 0; x < columns_; ++x) {
        const Index a = y * columns_ + x;
        for (const auto & offset : offsets) {
          const int nx = x + offset[0], ny = y + offset[1];
          if (nx < 0 || nx >= columns_ || ny >= rows_) {
            continue;
          }
          const Index b = ny * columns_ + nx;
          adjacency_[a].push_back(edges_.size());
          adjacency_[b].push_back(edges_.size());
          edges_.push_back({a, b, distance(point(a), point(b))});
        }
      }
    }

    // Build a packed reverse index from each traversed cell to its edges.
    std::vector<Index> ends(static_cast<std::size_t>(width_) * height_ + 1);
    for (auto & edge : edges_) {
      trace_cells<true>(
        point(edge.a), point(edge.b), width_, [&](Index cell) {
          ++ends[cell + 1];
          ++edge.cells;
          return true;
        });
    }
    std::partial_sum(ends.begin(), ends.end(), ends.begin());
    cell_edges_.resize(ends.back());
    for (Index id = 0; id < edges_.size(); ++id) {
      const auto & edge = edges_[id];
      trace_cells<true>(
        point(edge.a), point(edge.b), width_, [&](Index cell) {
          cell_edges_[ends[cell]++] = id;
          return true;
        });
    }
    Index first = 0;
    for (Index i = 0; i + 1 < ends.size(); ++i) {
      if (first != ends[i]) {
        cells_.push_back({i, first, ends[i], nav2_costmap_2d::FREE_SPACE});
        first = ends[i];
      }
    }
  }

  bool matches(const Costmap & map) const
  {
    return width_ == map.getSizeInCellsX() && height_ == map.getSizeInCellsY() &&
           resolution_ == map.getResolution();
  }

  std::size_t node_count() const {return adjacency_.size();}
  std::size_t edge_count() const {return edges_.size();}

  std::size_t update(const unsigned char * costs)
  {
    std::size_t changed = 0;
    for (auto & cell : cells_) {
      const auto cost = costs[cell.index];
      if (cost == cell.cost) {
        continue;
      }
      ++changed;
      const int block_delta = blocked(cost) - blocked(cell.cost);
      const int cost_delta = cost - cell.cost;
      for (Index i = cell.begin; i < cell.end; ++i) {
        auto & edge = edges_[cell_edges_[i]];
        edge.blocked_cells += block_delta;
        edge.cost_sum += cost_delta;
      }
      cell.cost = cost;
    }
    return changed;
  }

  std::vector<Point> route(Point start, Point goal, const unsigned char * costs) const
  {
    const Index target = adjacency_.size();
    std::vector<double> goal_links(target, kInfinity);
    for (Index id : nearby(goal)) {
      goal_links[id] = segment_cost(point(id), goal, costs);
    }

    struct Entry
    {
      double estimate, cost;
      Index id;
      bool operator>(const Entry & other) const {return estimate > other.estimate;}
    };
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
    std::vector<double> best(target + 1, kInfinity);
    std::vector<Index> parent(target + 1, kNoNode);
    const auto offer = [&](Index id, double cost, Index previous) {
        if (cost < best[id]) {
          best[id] = cost;
          parent[id] = previous;
          const double heuristic = id == target ? 0.0 : distance(point(id), goal);
          open.push({cost + heuristic, cost, id});
        }
      };

    offer(target, segment_cost(start, goal, costs), kNoNode);
    for (Index id : nearby(start)) {
      offer(id, segment_cost(start, point(id), costs), kNoNode);
    }
    while (!open.empty()) {
      const auto current = open.top();
      open.pop();
      if (current.cost > best[current.id]) {
        continue;
      }
      if (current.id == target) {
        std::vector<Point> result{goal};
        for (Index id = parent[target]; id != kNoNode; id = parent[id]) {
          result.push_back(point(id));
        }
        result.push_back(start);
        std::reverse(result.begin(), result.end());
        refine(result, costs);
        return result;
      }
      offer(target, current.cost + goal_links[current.id], current.id);
      for (Index id : adjacency_[current.id]) {
        const auto & edge = edges_[id];
        if (edge.blocked_cells == 0) {
          const Index next = current.id == edge.a ? edge.b : edge.a;
          offer(
            next, current.cost + traversal_cost(edge.length, edge.cost_sum, edge.cells),
            current.id);
        }
      }
    }
    return {};
  }

private:
  struct Edge
  {
    Index a, b;
    double length;
    int cells = 0, blocked_cells = 0, cost_sum = 0;
  };

  struct Cell
  {
    Index index, begin, end;
    unsigned char cost;
  };

  Point point(Index id) const
  {
    return {static_cast<double>(id % columns_ * stride_) + 0.5,
      static_cast<double>(id / columns_ * stride_) + 0.5};
  }

  std::vector<Index> nearby(Point xy) const
  {
    const int column = static_cast<int>(xy.x / stride_);
    const int row = static_cast<int>(xy.y / stride_);
    std::vector<Index> result;
    for (int y = std::max(0, row - 2); y <= std::min(rows_ - 1, row + 2); ++y) {
      for (int x = std::max(0, column - 2); x <= std::min(columns_ - 1, column + 2); ++x) {
        result.push_back(y * columns_ + x);
      }
    }
    return result;
  }

  double segment_cost(
    Point start, Point goal, const unsigned char * costs, double peak_weight = 0.0) const
  {
    int sum = 0, count = 0, peak = 0;
    if (!trace_cells<true>(
        start, goal, width_, [&](Index cell) {
          const int cost = costs[cell];
          sum += cost;
          ++count;
          peak = std::max(peak, cost);
          return !blocked(cost);
        }))
    {
      return kInfinity;
    }
    const double length = distance(start, goal);
    const double relative_peak = peak / kMaxTraversableCost;
    const double peak_squared = relative_peak * relative_peak;
    return traversal_cost(length, sum, count) + peak_weight * length * peak_squared * peak_squared;
  }

  void refine(std::vector<Point> & path, const unsigned char * costs) const
  {
    // Centre the lattice path within tight corridors at costmap resolution.
    // Penalize short stretches of high cost that can make the controller cut a corner.
    constexpr double peak_weight = 1.5;
    for (int pass = 0; pass < 2; ++pass) {
      for (std::size_t step = 1; step + 1 < path.size(); ++step) {
        const std::size_t i = pass == 0 ? step : path.size() - step - 1;
        const auto previous = path[i - 1], current = path[i], next = path[i + 1];
        const auto cost = [&](Point p) {
            return segment_cost(previous, p, costs, peak_weight) +
                   segment_cost(p, next, costs, peak_weight);
          };
        auto best = current;
        double best_cost = cost(current);
        const auto consider = [&](Point p) {
            const auto candidate_cost = cost(p);
            if (candidate_cost < best_cost) {
              best = p;
              best_cost = candidate_cost;
            }
          };
        consider({(previous.x + next.x) / 2.0, (previous.y + next.y) / 2.0});
        for (int y = -1; y <= 1; ++y) {
          for (int x = -1; x <= 1; ++x) {
            const Point candidate{current.x + x, current.y + y};
            if ((x || y) && candidate.x >= 0.0 && candidate.x < width_ &&
              candidate.y >= 0.0 && candidate.y < height_)
            {
              consider(candidate);
            }
          }
        }
        path[i] = best;
      }
    }
  }

  const Index width_, height_;
  const double resolution_;
  const int stride_, columns_, rows_;
  std::vector<std::vector<Index>> adjacency_;
  std::vector<Edge> edges_;
  std::vector<Cell> cells_;
  std::vector<Index> cell_edges_;
};

double elapsed_ms(Clock::time_point start)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}
}  // namespace

class DynamicRoadmap : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string,
    std::shared_ptr<tf2_ros::Buffer>,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    node_ = parent;
    costmap_ = costmap->getCostmap();
    frame_ = costmap->getGlobalFrameID();
  }

  void activate() override {}
  void deactivate() override {}
  void cleanup() override {roadmap_.reset();}

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override
  {
    const auto node = node_.lock();
    std::unique_lock<Costmap::mutex_t> lock(*costmap_->getMutex());
    const double ox = costmap_->getOriginX(), oy = costmap_->getOriginY();
    const double resolution = costmap_->getResolution();
    const auto grid_point = [&](const auto & p) {
        const Point point{(p.x - ox) / resolution, (p.y - oy) / resolution};
        if (!(point.x >= 0.0 && point.y >= 0.0 &&
          point.x < costmap_->getSizeInCellsX() && point.y < costmap_->getSizeInCellsY()))
        {
          throw nav2_core::PlannerException("Dynamic Roadmap endpoint lies outside the costmap");
        }
        return point;
      };
    const auto from = grid_point(start.pose.position), to = grid_point(goal.pose.position);
    if (!roadmap_ || !roadmap_->matches(*costmap_)) {
      const auto began = Clock::now();
      roadmap_ = std::make_unique<Roadmap>(*costmap_);
      RCLCPP_INFO(
        node->get_logger(), "Dynamic Roadmap built %zu nodes and %zu edges in %.1f ms",
        roadmap_->node_count(), roadmap_->edge_count(), elapsed_ms(began));
    }
    const auto began = Clock::now();
    const auto * costs = costmap_->getCharMap();
    const auto changed = roadmap_->update(costs);
    RCLCPP_DEBUG(
      node->get_logger(), "Dynamic Roadmap updated %zu cells in %.2f ms",
      changed, elapsed_ms(began));
    const auto points = roadmap_->route(from, to, costs);
    lock.unlock();
    if (points.empty()) {
      throw nav2_core::PlannerException("Dynamic Roadmap found no traversable route");
    }

    nav_msgs::msg::Path path;
    path.header.frame_id = frame_;
    path.header.stamp = node->now();
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    for (std::size_t i = 1; i < points.size(); ++i) {
      const auto a = points[i - 1], b = points[i];
      const int segments = std::ceil(distance(a, b) * resolution / kPoseSpacingM);
      const double yaw = std::atan2(b.y - a.y, b.x - a.x);
      pose.pose.orientation.z = std::sin(yaw / 2.0);
      pose.pose.orientation.w = std::cos(yaw / 2.0);
      for (int j = 0; j < segments; ++j) {
        const double fraction = static_cast<double>(j) / segments;
        pose.pose.position.x = ox + resolution * (a.x + fraction * (b.x - a.x));
        pose.pose.position.y = oy + resolution * (a.y + fraction * (b.y - a.y));
        path.poses.push_back(pose);
      }
    }
    path.poses.push_back(goal);
    path.poses.back().header = path.header;
    return path;
  }

private:
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  Costmap * costmap_ = nullptr;
  std::string frame_;
  std::unique_ptr<Roadmap> roadmap_;
};
}  // namespace carwash_sim

PLUGINLIB_EXPORT_CLASS(carwash_sim::DynamicRoadmap, nav2_core::GlobalPlanner)
