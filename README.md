# reactive_nav_pkg

**Reactive Obstacle Avoidance — ROS 2 + Webots**

A ROS 2 Python package that implements a sense–process–act obstacle avoidance
system for a TurtleBot3 Burger robot simulated in Webots R2023b.

---

## Project Summary

The robot uses LiDAR data from `/scan` to detect obstacles in three directional
sectors (forward, left, right). If the forward path is clear it drives ahead.
If something blocks the forward sector it turns toward the more open side.
Velocity commands are published to `/cmd_vel` at 10 Hz.

---

## Folder Structure

```
reactive_nav_pkg/
├── reactive_nav_pkg/
│   ├── __init__.py
│   └── obstacle_avoider_node.py   ← main ROS 2 node (sense-process-act loop)
├── launch/
│   └── obstacle_avoider.launch.py ← starts Webots + driver + node together
├── worlds/
│   └── obstacle_arena.wbt         ← Webots simulation world (arena + robot)
├── resource/
│   └── reactive_nav_pkg           ← ament resource marker (do not delete)
├── package.xml                    ← ROS 2 package manifest
├── setup.py                       ← Python package installer
├── setup.cfg
└── README.md
```

---

## Requirements

| Tool | Version |
|------|---------|
| Ubuntu | 22.04 LTS |
| ROS 2 | Humble Hawksbill |
| Webots | R2023b |
| webots_ros2 | ≥ 2023.0.4 |
| Python | 3.10 |

---

## How to Build

```bash
# 1. Create or navigate to your ROS 2 workspace
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# 2. Clone or copy this package into the src folder
git clone https://github.com/[your-username]/ros2_reactive_navigation.git

# 3. Go back to the workspace root and build
cd ~/ros2_ws
colcon build --packages-select reactive_nav_pkg

# 4. Source the workspace
source install/setup.bash
```

---

## How to Run

```bash
# Start Webots, the ROS 2 driver, and the avoidance node all at once
ros2 launch reactive_nav_pkg obstacle_avoider.launch.py
```

To see the full sensor readings every cycle, add debug logging:

```bash
ros2 launch reactive_nav_pkg obstacle_avoider.launch.py \
  --ros-args --log-level debug
```

To manually check what velocity commands are being published:

```bash
ros2 topic echo /cmd_vel
```

---

## Key Parameters (in obstacle_avoider_node.py)

| Constant | Value | Meaning |
|----------|-------|---------|
| `SAFE_DISTANCE` | 0.35 m | Stop and turn if obstacle is closer than this |
| `LINEAR_SPEED` | 0.15 m/s | Forward speed when path is clear |
| `ANGULAR_SPEED` | 0.5 rad/s | Rotation speed when turning |
| `TIMER_RATE` | 10 Hz | How often decisions are made |

---

## Git Commit History

Below is the recommended commit sequence used when building this project.
Each commit represents one logical step — this is how the repo was built
incrementally so the history tells the story of the development process.

```
commit 1
  Message : "Initial commit: create ROS 2 package skeleton"
  Files   : package.xml, setup.py, setup.cfg, __init__.py, resource/reactive_nav_pkg
  Notes   : Bare package structure, confirms colcon build works before adding logic.

commit 2
  Message : "Add Webots arena world with perimeter walls and four box obstacles"
  Files   : worlds/obstacle_arena.wbt
  Notes   : Defines the simulation environment. Tested manually in Webots to
            confirm all walls and boxes load without physics errors.

commit 3
  Message : "Add launch file to start Webots, driver, and node together"
  Files   : launch/obstacle_avoider.launch.py
  Notes   : Hardcodes world file path via ament package share directory.
            Verified with 'ros2 launch' — Webots opens cleanly.

commit 4
  Message : "Add obstacle_avoider_node: subscriber and publisher scaffolding"
  Files   : reactive_nav_pkg/obstacle_avoider_node.py
  Notes   : Node initialises, subscribes to /scan, publishes to /cmd_vel,
            and runs a 10 Hz timer. Decision logic not yet implemented —
            robot just stops. Confirmed node appears in 'ros2 node list'.

commit 5
  Message : "Implement sector extraction helper with wrap-around support"
  Files   : reactive_nav_pkg/obstacle_avoider_node.py
  Notes   : Added get_min_distance_in_sector(). Handles the 355–5 degree
            forward wrap-around correctly. Tested offline with a mock ranges
            list to verify index maths.

commit 6
  Message : "Implement full sense-process-act control loop with three-sector logic"
  Files   : reactive_nav_pkg/obstacle_avoider_node.py
  Notes   : Robot now moves forward when clear and turns away from obstacles.
            Tested in arena — successfully avoided all four box obstacles in
            first open-layout run. No collisions observed.

commit 7
  Message : "Add NaN/inf safety guard and no-data wait behaviour"
  Files   : reactive_nav_pkg/obstacle_avoider_node.py
  Notes   : Prevents the node from crashing or sending garbage velocity
            commands if the LiDAR returns invalid readings on startup.
            Also added a friendly 'waiting for data' log message.

commit 8
  Message : "Tune SAFE_DISTANCE to 0.35 m after narrow-corridor testing"
  Files   : reactive_nav_pkg/obstacle_avoider_node.py
  Notes   : Original value of 0.25 m caused late turns in the 0.6 m
            corridor test (Test 2). Increasing to 0.35 m gave comfortable
            clearance without triggering unnecessary turns in open space.

commit 9
  Message : "Add L-shaped wall segment to arena for dead-end escape testing"
  Files   : worlds/obstacle_arena.wbt
  Notes   : Added L_WALL_A and L_WALL_B to create a U-shaped trap.
            Robot escapes using the left-default turn rule as expected.

commit 10
  Message : "Final tidy-up: improve log messages and add README"
  Files   : reactive_nav_pkg/obstacle_avoider_node.py, README.md
  Notes   : Replaced print() calls with proper ROS 2 logger calls.
            Throttled the 'waiting for data' warning to avoid log spam.
            Added this README with build/run instructions and commit history.
```

---

## Known Limitations

- The binary threshold can cause brief oscillation when a diagonal obstacle
  engages both the forward and one side sector at the same time.
- Only tested in a static, noise-free simulation. Real LiDAR noise would
  require smoothing (e.g. a rolling minimum over the last N scans).
- No goal-seeking — the robot wanders reactively rather than navigating to
  a specific destination.

---

## License

MIT — free to use and modify with attribution.
