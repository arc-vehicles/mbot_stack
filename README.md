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
| `MBOT_START_TIMEOUT` | `600` | seconds a start may take until nav2 reports its nodes active (with a discovery server: `120`) |
| `MBOT_START_TRIES` | `5` | starts before the container gives up and exits 1 |

The defaults are the MBot team's, tuned for their classroom arenas, where walls are within 3 m. In a building
those settings give a map of single beams (720 beams are 9 cm apart at 10 m; the cells are 1 cm) and the explorer
stops at once. For buildings use **12 m and 0.05 m**, with the wavefront explorer.

## Many robots

One container per robot, all on one ROS domain with the simulator. Two things make that work for dozens of robots on
a host and hundreds across hosts:

**A Fast DDS discovery server.** With ROS 2's default discovery every process announces itself to every other one:
the traffic grows with the square of the number of robots, and 24 robots on one host spend their first four minutes
in it (measured below). A discovery server tells each process only of those it shares a topic with: a robot's stack
then knows its own nodes and the simulator, nothing of the other robots, and nothing is sent by multicast. Start one
beside the simulator and name it to the simulator and to every stack:

```bash
# the server (any host the stacks and the simulator reach; here the simulator's, 192.168.1.10)
docker run -d --name mbot-discovery --network host --entrypoint bash mbot-stack \
  -c 'source /opt/ros/jazzy/setup.bash && exec fastdds discovery -i 0 -l 192.168.1.10 -p 11811'

# the simulator: the same variable in its environment (its Fast DDS reads it)
ROS_DISCOVERY_SERVER=192.168.1.10:11811 ./ArcNexusServer.sh ... -Robots=200

# each robot's stack
docker run -d --name mbot-stack-101 --network host -e ROS_DOMAIN_ID=0 -e ROS_DISCOVERY_SERVER=192.168.1.10:11811 \
  -e MBOT_START_TIMEOUT=120 -e MBOT_ID=101 -e MBOT_LASER_RANGE=12 -e MBOT_MAP_RESOLUTION=0.05 \
  -e MBOT_EXPLORER=wavefront mbot-stack
```

A tool that lists or echoes topics (`ros2 topic list`) needs `ROS_SUPER_CLIENT=TRUE` beside `ROS_DISCOVERY_SERVER`;
one that subscribes to named topics, like the monitors below, does not.

**A stack that starts again.** nav2's lifecycle manager brings its servers up once; when one request of that bringup
is lost on a busy host it aborts, and the stack would stay up without navigation. The container watches its own
start: when nav2 reports the abort, or has not reported its nodes active within `MBOT_START_TIMEOUT` seconds, it
starts the stack again, up to `MBOT_START_TRIES` times, and exits 1 if none came up. The default of 600 s suits
default discovery, where two dozen robots on a host need minutes to find their own nodes and a restart only adds
traffic; with a discovery server a start takes seconds, and 120 s recovers a stuck stack sooner.

A robot is four DDS participants (nav2 with `robot_state_publisher` in one process, `slam_toolbox`, the explorer,
launch). Fast DDS gives every participant on a host its own ports in the domain's range of 250: past about 120
participants on one host (30 robots) they run into the next domain's range, so leave the next domain id free.

For long runs give the containers a log limit (`--log-opt max-size=10m --log-opt max-file=2`).

## What this stack changes from the MBot team's launch

- **One robot per namespace.** Their launch files and parameters name `/scan`, `/odom`, `/tf`, `/tf_static` and `/map`
  absolutely, for one robot per ROS graph. Here every node runs in `mbot_NNN`, its parameter files rewritten under
  that namespace (`nav2_common` `RewrittenYaml`), `scan` and `odom` relative, `/tf` and `/tf_static` remapped to
  the namespace's.
- **`slam_toolbox` `map_name` is `map`**, relative: it defaults to `/map`.
- **The explorers' result check.** On Jazzy they read the wrong field of nav2's action result and logged every goal
  as failed, though nav2 reported it succeeded (`patch_explorer.py`).
- **The wavefront explorer's start cell.** It searched from the robot's own map cell and, when that cell was not free,
  waited for a map in which it was. `slam_toolbox` adds a scan only after 0.1 m or 0.2 rad of travel, so a robot that
  stopped on a cell no ray had crossed waited forever: in the building's atrium, after three minutes. It now starts
  from the nearest free cell within 0.5 m (`patch_explorer.py`). Otherwise their exploring is unchanged.
- **nav2 in one process.** `robot_state_publisher`, nav2's four servers and their lifecycle manager are components
  of one container process (each with its own executor thread) instead of six processes: fewer DDS participants.
- **`/parameter_events` in the robot's namespace.** Every C++ node publishes that topic and subscribes to it; on its
  global name every node of every robot is matched with every other robot's.
- **Launch's first requests wait 5 s.** Loading the nodes and configuring `slam_toolbox` are service calls answered
  once; Fast DDS drops an answer when it has not yet matched the caller's reply reader, and launch then waits forever.
- **DDS over UDP only** (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`). Fast DDS's shared-memory transport does not reach
  across containers: without this the robots' stacks, the simulator and the fleet tools miss each other's messages
  without an error.

## Measured

One MBot in the Robotics Building map, 10 minutes, 12 m and 0.05 m, wavefront explorer, on a 20-thread laptop:

| Start | Mapped | Goals reached | Collisions | CPU (one core = 100 %) | Memory |
|---|---|---|---|---|---|
| the atrium (the map's robot area) | 348 m² | 97 of 98 | 0 | 110 % average, 157 % peak | 265 MB |
| the Walk Lab | 346 m² | 59 of 67 | 0 | 95 % average, 159 % peak | 261 MB |

In the open atrium a third of the lidar's rays find nothing within 12 m. `slam_toolbox` clears no free space along a
ray without a return, so unknown cells stay close to the robot and the explorer's goals are short (median 0.32 m):
it maps the atrium in steps rather than strides.

The brute-force explorer always takes the nearest frontier: in the atrium it went back and forth between two small
unknown pockets 18 cm from the robot that the lidar cannot see into, and stopped mapping at 200 m². The wavefront
explorer only takes frontiers it can reach through mapped free space.

### 12 and 24 robots on one host

All robots in the atrium, their stacks and the simulator on the same 20-thread laptop, 10 minutes, all stacks started
within half a minute:

| Robots | Discovery | Stacks with nav2 up | UDP on the host | Mapped, median | CPU a stack | Memory a stack |
|---|---|---|---|---|---|---|
| 12, nine processes a robot (before the changes above) | default | 7 of 12 | 530,000 packets/s, 90,000 dropped/s for 4 minutes | 235 m² | 1.09 cores | 494 MB |
| 24 | default | 24 of 24, after 3 to 4.5 minutes | 120,000 to 220,000 packets/s for 4 minutes, then 23,000 | 182 m² | 0.59 cores | 399 MB |
| 24 | discovery server | 24 of 24, within 53 s | 10,000 packets/s | 205 m² in 8 minutes | 0.59 cores | 216 MB |

With 24 robots the laptop is the limit, not the stacks: every thread is busy and the simulator falls from 60 to
about 20 frames a second. A stack with a free core takes 0.7 to 0.8 of it (12 robots: 0.83), about half of that in the
explorer, which searches the whole map in Python.

The robots see each other only as lidar heads, 7 cm wide, as real MBots would: nearly all contacts in these runs are
robot against robot (720 of 723 with 24 robots).

## Watching a robot

`tools/mbot_monitor.py` prints, every `PERIOD` seconds, the area of the robot's map, its true path from the
simulator, its contacts, and its `cmd_vel` and scan rates:

```bash
docker run --rm --network host -e ROS_DOMAIN_ID=0 -e MBOT_ID=101 -e SECONDS=600 -e PERIOD=30 \
  -v $PWD/tools/mbot_monitor.py:/monitor.py:ro --entrypoint bash mbot-stack \
  -c 'source /opt/ros/jazzy/setup.bash && python3 /monitor.py'
```

`tools/mbot_fleet_monitor.py` does the same for many robots (`ROBOTS=101,102,...`): one line for the fleet every
`PERIOD` seconds, a line per robot at the end and the contacts by what was hit.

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
