#pragma once
#include <vector>
#include <queue>
#include <functional>
#include <cstdlib>     // std::abs
#include <limits>
#include <algorithm>   // std::reverse

namespace nav2_astar_planner {

struct Node {
  int idx;
  int f;
  bool operator>(const Node & other) const { return f > other.f; }
};

inline int manhattan(int a, int b, int width)
{
  int ax = a % width;
  int ay = a / width;
  int bx = b % width;
  int by = b / width;
  return std::abs(ax - bx) + std::abs(ay - by);
}

inline std::vector<int> astar(const std::vector<int> & grid, int width, int height,
                              int start, int goal)
{
  const int N = width * height;
  const int INF = std::numeric_limits<int>::max();
  std::vector<int> g(N, INF);
  std::vector<int> parent(N, -1);
  std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;   // min-heap

  g[start] = 0;
  open.push({start, manhattan(start, goal, width)});

  const int dx[4] = {1, -1, 0, 0};
  const int dy[4] = {0, 0, 1, -1};

  while (!open.empty()) {
    Node cur = open.top();
    open.pop();
    if (cur.idx == goal) break;

    int cx = cur.idx % width;
    int cy = cur.idx / width;

    for (int k = 0; k < 4; ++k) {
      int nx = cx + dx[k];
      int ny = cy + dy[k];
      if (nx < 0 || nx >= width || ny < 0 || ny >= height) continue;
      int n = ny * width + nx;
      if (grid[n] == 1) continue;
      int new_g = g[cur.idx] + 1;
        if (new_g < g[n]) {
            g[n] = new_g;
            parent[n] = cur.idx;
            open.push({n, new_g + manhattan(n, goal, width)});
        }
    }
  }

  if (g[goal] == INF) {
    return {};
  }
  std::vector<int> path;
  int current = goal;
  while (current != -1) {
    path.push_back(current);
    current = parent[current];
  }
  std::reverse(path.begin(), path.end());
  return path;
}

}  // namespace nav2_astar_planner