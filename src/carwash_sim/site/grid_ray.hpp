#ifndef CARWASH_SIM__GRID_RAY_HPP_
#define CARWASH_SIM__GRID_RAY_HPP_

#include <cmath>
#include <limits>

namespace carwash_sim
{
struct Point
{
  double x, y;
};

// Traverse a segment in continuous cell coordinates, with integer grid lines.
// Planning also checks cells that the centre line touches at a corner.
template<bool cover_corners, typename Visit>
bool trace_cells(Point from, Point to, unsigned int width, Visit visit)
{
  constexpr double infinity = std::numeric_limits<double>::infinity();
  const int end_x = static_cast<int>(to.x);
  const int end_y = static_cast<int>(to.y);
  int x = static_cast<int>(from.x);
  int y = static_cast<int>(from.y);
  const int step_x = to.x > from.x ? 1 : -1;
  const int step_y = to.y > from.y ? 1 : -1;
  const double dx = x == end_x ? infinity : 1.0 / std::abs(to.x - from.x);
  const double dy = y == end_y ? infinity : 1.0 / std::abs(to.y - from.y);
  double next_x = x == end_x ? infinity : std::abs(x + (step_x > 0) - from.x) * dx;
  double next_y = y == end_y ? infinity : std::abs(y + (step_y > 0) - from.y) * dy;
  while (visit(y * width + x)) {
    if (x == end_x && y == end_y) {
      return true;
    }
    if (next_x + 1e-10 < next_y) {
      x += step_x;
      next_x = x == end_x ? infinity : next_x + dx;
    } else if (next_y + 1e-10 < next_x) {
      y += step_y;
      next_y = y == end_y ? infinity : next_y + dy;
    } else {
      if constexpr (cover_corners) {
        if (!visit(y * width + x + step_x) || !visit((y + step_y) * width + x)) {
          return false;
        }
      }
      x += step_x;
      y += step_y;
      next_x = x == end_x ? infinity : next_x + dx;
      next_y = y == end_y ? infinity : next_y + dy;
    }
  }
  return false;
}
}  // namespace carwash_sim

#endif  // CARWASH_SIM__GRID_RAY_HPP_
