#include <vector>

#include "gtest/gtest.h"

#include "../site/grid_ray.hpp"

namespace carwash_sim
{
TEST(GridRay, ClearsCellCrossedByMeasuredV07Ray)
{
  // The absolute 5 mm grid coordinates from V07 after the box was removed.
  const Point sensor{1877.806, 940.922};
  const Point hit{1865.739, 1399.949};
  constexpr unsigned int width = 2030;
  constexpr unsigned int stale_cell = 1045 * width + 1875;
  bool observed = false;
  trace_cells<false>(
    sensor, hit, width, [&](unsigned int index) {
      observed |= index == stale_cell;
      return true;
    });
  EXPECT_TRUE(observed);
}

TEST(GridRay, ChecksCornerNeighborsForPlanningAndSkipsThemForClearing)
{
  constexpr unsigned int width = 2030;
  const Point start{1875.5, 1045.5}, end{1876.5, 1046.5};
  const unsigned int origin = 1045 * width + 1875;
  std::vector<unsigned int> planning, clearing;
  trace_cells<true>(
    start, end, width, [&](unsigned int index) {
      planning.push_back(index);
      return true;
    });
  trace_cells<false>(
    start, end, width, [&](unsigned int index) {
      clearing.push_back(index);
      return true;
    });
  EXPECT_EQ(
    planning, (std::vector<unsigned int>{origin, origin + 1, origin + width,
      origin + width + 1}));
  EXPECT_EQ(clearing, (std::vector<unsigned int>{origin, origin + width + 1}));
}
}  // namespace carwash_sim
