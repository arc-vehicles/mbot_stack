# MBot stack

The University of Michigan MBot's own navigation, run against ARC NEXUS's simulated MBots: one container per robot,
each in its own ROS 2 namespace (`mbot_101`, `mbot_102`, ...), so many MBots can map and explore a building at once.

Each container runs the MBot team's software from [mbot-project/mbot_ros2_ws](https://github.com/mbot-project/mbot_ros2_ws)
(ROS 2 Jazzy, as on the real robot):

| Node | What it does |
|---|---|
| `robot_state_publisher` | the MBot Classic URDF: `base_footprint` → `base_link` → `lidar_link`, `camera` |
| `slam_toolbox` (online async) | builds the robot's map from its lidar and odometry, publishes `map` → `odom` |
| nav2: controller (graceful), planner (Theta\*), behaviors, BT navigator | drives the robot to goals with the MBot team's `nav2_params.yaml` |
| frontier explorer (brute force or wavefront) | sends the robot to the edge of what it has mapped, until nothing is left |

The MBot team's packages are fetched at a pinned commit when the image is built; they are not part of this
repository.

## The simulator side

ARC NEXUS's MBots (`AFleetRobotPawn`, started with `-Robots=N` on the server) publish and read the real robot's
topics under the robot's namespace:

| Topic | Type | Direction |
|---|---|---|
| `/mbot_NNN/cmd_vel` | `geometry_msgs/Twist` | stack → robot |
| `/mbot_NNN/scan` | `sensor_msgs/LaserScan`, 720 points, 5.5 Hz, frame `lidar_link` | robot → stack |
| `/mbot_NNN/odom` | `nav_msgs/Odometry`, `odom` → `base_footprint`, 25 Hz | robot → stack |
| `/mbot_NNN/tf` | `tf2_msgs/TFMessage`, `odom` → `base_footprint`, 50 Hz, RELIABLE | robot → stack |
| `/mbot_NNN/imu` | `sensor_msgs/Imu`, frame `base_link`, 50 Hz | robot → stack |

The stack publishes `/mbot_NNN/map` and serves `/mbot_NNN/navigate_to_pose`.

## Build and run

```bash
docker build -t mbot-stack .

# one robot, fleet id 101, in a building
docker run -d --name mbot-stack-101 --network host -e ROS_DOMAIN_ID=0 \
  -e MBOT_ID=101 -e MBOT_LASER_RANGE=12 -e MBOT_MAP_RESOLUTION=0.05 -e MBOT_EXPLORER=wavefront mbot-stack
```

| Variable | Default | Meaning |
|---|---|---|
| `MBOT_ID` | `101` | the robot's fleet id: the stack runs in namespace `mbot_<id>` |
| `MBOT_EXPLORE` | `true` | run a frontier explorer (`false`: mapping and nav2 only, goals from outside) |
| `MBOT_EXPLORER` | `bruteforce` | `bruteforce` or `wavefront`, the MBot team's two explorers |
| `MBOT_LASER_RANGE` | the MBot team's 3 m | `slam_toolbox` maximum laser range, m |
| `MBOT_MAP_RESOLUTION` | the MBot team's 0.01 | `slam_toolbox` map cell size, m |

The defaults are the MBot team's, tuned for their classroom arenas, where walls are within 3 m. In a building
those settings give a map of single beams (720 beams are 9 cm apart at 10 m; the cells are 1 cm) and the explorer
stops at once. For buildings use **12 m and 0.05 m**, with the wavefront explorer.

## What this stack changes from the MBot team's launch

- **One robot per namespace.** Their launch files and parameters name `/scan`, `/odom`, `/tf`, `/tf_static` and `/map`
  absolutely, for one robot per ROS graph. Here every node runs in `mbot_NNN`, its parameter files rewritten under
  that namespace (`nav2_common` `RewrittenYaml`), `scan` and `odom` relative, `/tf` and `/tf_static` remapped to
  the namespace's.
- **`slam_toolbox` `map_name` is `map`**, relative: it defaults to `/map`.
- **The explorers' result check.** On Jazzy they read the wrong field of nav2's action result and logged every goal
  as failed, though nav2 reported it succeeded (`patch_explorer.py`). Their exploring is unchanged.
- **DDS over UDP only** (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`). Fast DDS's shared-memory transport does not reach
  across containers: without this the robots' stacks, the simulator and the fleet tools miss each other's messages
  without an error.

## Measured

One MBot in the atrium of the Robotics Building map, 10 minutes, 12 m and 0.05 m, on a 20-thread laptop:

| Explorer | Mapped | Goals reached | Collisions | CPU (one core = 100 %) | Memory |
|---|---|---|---|---|---|
| wavefront | 249 m², still growing | 55 of 57 | 0 | 93 % average, 135 % peak | 258 MB |
| brute force | 200 m², then no progress | 109 of 110 | 0 | 111 % average, 155 % peak | 254 MB |

The brute-force explorer always takes the nearest frontier: after five minutes it went back and forth between two
small unknown pockets 18 cm from the robot that the lidar cannot see into. The wavefront explorer only takes
frontiers it can reach through mapped free space and kept mapping.

## Watching a robot

`tools/mbot_monitor.py` prints, every `PERIOD` seconds, the area of the robot's map, its true path from the
simulator, its contacts, and its `cmd_vel` and scan rates:

```bash
docker run --rm --network host -e ROS_DOMAIN_ID=0 -e MBOT_ID=101 -e SECONDS=600 -e PERIOD=30 \
  -v $PWD/tools/mbot_monitor.py:/monitor.py:ro --entrypoint bash mbot-stack \
  -c 'source /opt/ros/jazzy/setup.bash && python3 /monitor.py'
```

## How to cite

If you use the MBot stack, please cite it. GitHub's "Cite this repository" button (from [`CITATION.cff`](CITATION.cff))
gives APA and BibTeX; or use:

**APA**

Sean Rice - University of Michigan. (2026). *MBot stack: the University of Michigan MBot's navigation for ARC NEXUS,
one container per robot* (Version 0.1.0) [Computer software]. https://github.com/arc-vehicles/mbot_stack

**BibTeX**

```bibtex
@software{mbot_stack,
  author  = {{Sean Rice - University of Michigan}},
  title   = {{MBot} stack: the University of Michigan {MBot}'s navigation for {ARC NEXUS}, one container per robot},
  year    = {2026},
  version = {0.1.0},
  url     = {https://github.com/arc-vehicles/mbot_stack}
}
```

The navigation it runs is the University of Michigan Robotics MBot project's
([mbot-project/mbot_ros2_ws](https://github.com/mbot-project/mbot_ros2_ws)), on Nav2 and slam_toolbox.

## License

[CC BY-NC 4.0](LICENSE). The MBot team's packages, fetched at build time, are theirs.
