# nav2_astar_planner

[![CI](https://github.com/ydkishore30/nav2_astar_planner/actions/workflows/ci.yml/badge.svg)](https://github.com/ydkishore30/nav2_astar_planner/actions/workflows/ci.yml)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-blue)
![C++17](https://img.shields.io/badge/C%2B%2B-17-informational)
![License](https://img.shields.io/badge/license-Apache--2.0-green)

A* global planner for **Nav2**, written from scratch in C++ and loaded into `planner_server` as a `nav2_core::GlobalPlanner` plugin. The search and the map math are ROS-free header-only libraries with unit tests; the plugin is a thin wrapper around them.

![A* path planned around a wall in RViz](docs/demo.gif)

*The planner finds a path from the left room, through the gap at the top of the wall, to the goal in the right room. Grey bands are the costmap's inflation around obstacles.*

---

## Highlights

- **Nav2 plugin**: implements `configure / activate / deactivate / cleanup / createPlan` from `nav2_core::GlobalPlanner`, exported with `pluginlib`.
- **A\* from scratch**: 4-connected grid, Manhattan heuristic, `std::priority_queue` as a min-heap, parent links for path reconstruction.
- **Testable design**: search (`astar.hpp`) and world ↔ map conversion (`map_utils.hpp`) have no ROS dependency and are covered by **6 gtests**.
- **Runs in Nav2**: `map_server` + `planner_server` + `lifecycle_manager`, queried through the `ComputePathToPose` action; plans the demo map (80 × 50 cells) in about **2 ms**.
- **Clean build**: `-Wall -Wextra -Wpedantic` with zero warnings.

## How it works

```mermaid
flowchart LR
    G[ComputePathToPose<br/>goal] --> PS[planner_server]
    M[map_server<br/>/map] --> CM[global_costmap<br/>static + inflation]
    CM --> PS
    PS -->|createPlan| P[AStarGlobalPlanner]
    P --> W2M[worldToMap<br/>start, goal]
    W2M --> GR[costmap → 0/1 grid<br/>cost ≥ 253 = obstacle]
    GR --> A[astar]
    A --> M2W[mapToWorld<br/>cell centers]
    M2W --> PATH[nav_msgs/Path<br/>/plan]
```

1. **Start and goal → cells** with `Costmap2D::worldToMap`. A pose outside the map, or a goal inside an obstacle, returns an empty path (Nav2 reports the goal as aborted).
2. **Costmap → grid.** Cells with cost ≥ `INSCRIBED_INFLATED_OBSTACLE` (253) become obstacles. Inflation grows every wall by the robot radius (configuration space), so the search can treat the robot as a point.
3. **A\*** expands the open-list cell with the lowest `f = g + h` until the goal is popped or the open list is empty (goal unreachable).
4. **Cells → poses** at cell centers with `Costmap2D::mapToWorld`; the last pose takes the goal's orientation.

### Demo map

`maps/make_test_map.py` generates a 4.0 m × 2.5 m room (0.05 m/cell) split by a wall with a gap at the top:

```
 y=+1.25 ████████████████████████████████████████
         █                  ↑ gap                █
 y=+0.75 █                  █                    █
 y= 0    █    start ●       █        ● goal      █
         █   (−1.5, 0)      █       (1.5, 0)     █
 y=−1.25 ████████████████████████████████████████
       x=−2.0              x=0                 x=+2.0
```

With `robot_radius: 0.1`, the 0.10 m wall looks 0.30 m thick to the planner and the 0.45 m gap shrinks to 0.25 m of free space.

## Build

Requires ROS 2 Jazzy with Nav2 (`sudo apt install ros-jazzy-navigation2`).

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone https://github.com/ydkishore30/nav2_astar_planner.git
cd ~/ws
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select nav2_astar_planner
source install/setup.bash
```

## Run the demo

```bash
# Terminal 1: map_server + planner_server (with this plugin) + lifecycle_manager
ros2 launch nav2_astar_planner planner_test.launch.py

# Terminal 2: ask for a path
ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose \
  "{goal: {header: {frame_id: map}, pose: {position: {x: 1.5, y: 0.0}, orientation: {w: 1.0}}}, planner_id: GridBased, use_start: false}"

# Terminal 3: visualise (Fixed Frame: map; add /map, /global_costmap/costmap and /plan,
#             Durability Policy: Transient Local for the map displays)
rviz2
```

## Use it in your own Nav2 setup

```yaml
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_astar_planner::AStarGlobalPlanner"
```

## Tests

```bash
colcon test --packages-select nav2_astar_planner
colcon test-result --verbose
```

| Test | Checks |
|---|---|
| `AStar.AroundWall` | shortest path around a wall: correct start, goal and length |
| `AStar.NoPath` | goal sealed off → empty path |
| `MapUtils.MapToWorld` | cell → world coordinates of the cell center (with origin) |
| `MapUtils.WorldToMapInside` | world → cell for a point inside the map |
| `MapUtils.WorldToMapJustLeftOfMap` | a point just outside the map is rejected (`floor`, not a truncating cast) |
| `MapUtils.RoundTrip` | cell → world → cell returns the same cell for every cell |

## Design decisions and limitations

- **0/1 grid instead of graded costs.** Keeps the tested `astar()` independent of Nav2. The trade-off: the path may run right along the inflated edge of a wall, where Nav2's NavFn/Smac planners add cell cost to step cost and stay further away.
- **4-connected moves** give staircase-shaped diagonal segments; there is no smoothing step.
- **Copying the costmap** into a vector each call is simple and fast enough for small maps; a production planner would read `getCost()` directly during the search.
- **Unknown space is an obstacle** (cost 255 ≥ 253), the safe choice for a fully mapped environment.
- `cancel_checker` is not used yet; long searches on large maps can't be cancelled midway.

## Possible next steps

- Cost-aware A* (step cost = 1 + cell cost / k) to keep paths away from walls.
- 8-connected moves with an octile heuristic, plus path smoothing.
- Search the costmap directly instead of copying it; check `cancel_checker` inside the loop.
- Throw Nav2's planner exceptions (start/goal occupied, no valid path) instead of returning an empty path.
- Run with the full Nav2 stack (AMCL, controller, behavior tree) in Gazebo and on a real differential-drive robot.

## Package layout

```
nav2_astar_planner/
├── include/nav2_astar_planner/
│   ├── astar.hpp            # A* search (header-only, no ROS)
│   └── map_utils.hpp        # world ↔ map conversion (header-only, no ROS)
├── src/astar_global_planner.cpp   # Nav2 plugin
├── astar_global_planner.xml       # pluginlib description
├── test/                    # gtests
├── maps/                    # demo map + generator script
├── config/planner.yaml      # planner_server + global_costmap parameters
└── launch/planner_test.launch.py
```

## License

Apache-2.0
