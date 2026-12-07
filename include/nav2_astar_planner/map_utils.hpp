#pragma once
#include <cmath>

namespace nav2_astar_planner
{

struct MapInfo { int width; int height; double res; double ox; double oy; };
struct WorldPt { double x; double y; };
struct Cell    { int x; int y; bool valid; };

inline WorldPt mapToWorld(int mx, int my, const MapInfo & m)
{
  return {m.ox + (mx + 0.5) * m.res,
          m.oy + (my + 0.5) * m.res};
}

inline Cell worldToMap(double wx, double wy, const MapInfo & m)
{
  const int mx = static_cast<int>(std::floor((wx - m.ox) / m.res));
  const int my = static_cast<int>(std::floor((wy - m.oy) / m.res));

  const bool valid = mx >= 0 && mx < m.width &&
                     my >= 0 && my < m.height;
  return {mx, my, valid};
}

}  // namespace nav2_astar_planner