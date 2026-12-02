# TurtleBot3 navigation with Raio

A TurtleBot3 Waffle drives to two goals in Gazebo Harmonic. Both runs use
the same world, robot, map, starting pose, and goals. The Raio application
runs the Nav2 **NavigateToPose** tree with the upstream AMCL, NavFn, and
MPPI algorithms, live costmaps, velocity smoothing, collision monitoring,
and recovery actions. The ROS 2 reference runs Nav2 1.3.14 on Jazzy.

## Watch the route

The videos show actual Gazebo runs at 2× speed with the same follow camera.
Select a frame to play its recording.

| Nav2 on Raio | Stock Nav2 on ROS 2 |
| --- | --- |
| [![TurtleBot3 completing the two goals with Nav2 on Raio](media/raio-nav2-follow.png)](media/raio-nav2-follow-2x.mp4) | [![TurtleBot3 completing the two goals with stock Nav2 on ROS 2](media/stock-nav2-follow.png)](media/stock-nav2-follow-2x.mp4) |

The paths below use the position estimates recorded for the videos. Dots
mark where each navigator reported success. Dashed circles show the 25 cm
position tolerance around each goal.

![Estimated TurtleBot3 paths on the saved map. Both runs complete both goals.](media/turtlebot3-routes.png)

## Results

Both stacks ran three alternating headless trials in a three-CPU container
on the same Intel Core i7-8700 host. Times are medians of the two goal durations
added together, from submission through success after initialization.
Simulated time comes from the Gazebo world clock.

| Stack | Goals reached | Simulated time (s) | Elapsed time (s) | Distance by wheel odometry (m) |
| --- | ---: | ---: | ---: | ---: |
| Nav2 on Raio | 6/6 | 17.18 | 17.18 | 5.91 |
| Stock Nav2 on ROS 2 | 6/6 | 17.36 | 19.78 | 5.97 |

These are route measurements. Elapsed time includes how quickly Gazebo
advances under each stack's process load. Gazebo advanced at a median of
1.00 simulated seconds per elapsed second on Raio and 0.87 on ROS 2 in
these trials.

## Node graphs

Raio reads the Gazebo clock, LiDAR, and wheel odometry directly. TF2 aligns
scans with odometry, AMCL estimates the pose on the map, and Nav2 updates
the global and rolling local costmaps from the live scans. The behavior tree
calls NavFn and MPPI. The velocity smoother and collision monitor process
the commands before Gazebo receives them.

![The live Raio node graph with labeled sensor, pose, costmap, recovery, and motor connections.](media/turtlebot3-nav2-raio-layout.svg)

![Raio graph from the live application with Gazebo, AMCL, layered costmaps, the behavior tree and action servers, velocity smoothing, and collision monitoring.](media/turtlebot3-nav2-raio-nodes.svg)

The ROS 2 graph shows the route's principal topics and actions captured
from the running Nav2 reference.

![ROS 2 topic and action connections observed in the running Nav2 reference.](media/turtlebot3-nav2-ros-nodes.svg)

The example covers the two-goal **NavigateToPose** mission, including the
tree's clear-costmap, spin, wait, and backup branches. Recovery actions
were exercised separately. Waypoint following, route-server navigation,
and docking are outside this example.

## Run

In a ROS 2 Jazzy environment, run [provision.sh](provision.sh) as root
to install the simulator, Nav2 packages, and the Raio virtual environment.
Building the native package requires CMake 3.24+ and C and C++ compilers.

```bash
turtlebot3/.venv/bin/python -m pip install turtlebot3/raio-navigation2
bash turtlebot3/run-turtlebot3.sh raio-nav2-full /tmp/turtlebot3-raio --gui
bash turtlebot3/run-turtlebot3.sh ros /tmp/turtlebot3-ros --gui
```

Use a fresh directory per run. Omit `--gui` for headless simulation. The
Raio application uses Gazebo Transport and TF2's standalone time buffer.
Its navigation logic and motor commands execute in Raio nodes. The Raio
launcher builds the Gazebo transport adapter against the Harmonic SDK in
the provisioned environment.

[The paired runner](paired.sh) runs three headless trials per stack.
[The summary script](validation/summarize_runs.py) validates goal success
and calculates the timing medians. Build with
`CMAKE_ARGS=-DRAIO_MPPI_AVX2=ON` on AVX2 and FMA-capable x86 for the same
MPPI build flags used in the measurements.

[The graph definition](turtlebot3_nav/graph.py) shows the live Raio nodes and
connections. Export the graph with `live_nav2.py --diagram`. It includes the tree's plan, follow, clear-costmap, spin, wait, and
backup branches. Waypoint following, route-server navigation, and docking
are outside the NavigateToPose example.

The `raio` and `raio-nav2` modes keep the smaller A* and AMCL/NavFn examples.
Their paths use the example's own follower and obstacle guard.


## Source layout

- [turtlebot3_nav/](turtlebot3_nav) contains the live Raio graph, Gazebo transport, and mission logic.
- [scripts/](scripts) contains the Raio Gazebo launcher and stock ROS 2 setup helpers.
- [gazebo/](gazebo) contains the native Gazebo transport adapter used by the Raio launchers.
- [raio-navigation2/](raio-navigation2) builds the native Nav2 package.
- [validation/](validation) checks the live example and generates the measured results and graphs.
