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
| frontier explorer (brute force or wavefront) | sends the robot to the edge of what it has mapped, until nothing is left; the wavefront one is `building_explorer.py`, the MBot team's made light for many robots, and it rides elevators |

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
| `MBOT_IDS` | | `101-160` or `101,103,110-119`: all those robots' stacks in this one container (below) |
| `MBOT_ELEVATORS` | `true` | with the wavefront explorer: ride the building's elevators (`false`: stay on the floor) |
| `MBOT_FLOOR_SECONDS` | `180` | how long a robot explores a floor before it takes an elevator it meets |

The defaults are the MBot team's, tuned for their classroom arenas, where walls are within 3 m. In a building
those settings give a map of single beams (720 beams are 9 cm apart at 10 m; the cells are 1 cm) and the explorer
stops at once. For buildings use **12 m and 0.05 m**, with the wavefront explorer.

## Many robots

**One container per host.** `MBOT_IDS=101-200` runs a hundred robots' stacks in one container, started a second apart,
each robot's output in `/logs/mbot_<id>.log` inside it; the container itself prints the starts, the elevator rides and,
every minute, how many are up and how many goals they have reached.

**Fast DDS discovery servers.** With ROS 2's default discovery every process announces itself to every other one, and
the traffic grows with the square of the number of robots. A discovery server tells each process only of those it
shares a topic with: a robot's stack knows its own nodes and the simulator, nothing of the other robots, and nothing
is multicast. Give the container the host's own address and it runs the servers itself, one for every 12 robots
(`MBOT_PER_DISCOVERY`; a server that a hundred processes join at once never catches up: of 36 robots on one, 12 came up): the k-th at port + k, its
server id the address's last number + k.

```bash
# on 192.168.1.25: robots 101-200 and their nine discovery servers, ids 25 to 33
docker run -d --name mbots --network host -e ROS_DOMAIN_ID=101 -e ROS_DISCOVERY_SERVER=192.168.1.25:11811 -e MBOT_IDS=101-200 \
  -e MBOT_START_TIMEOUT=180 -e MBOT_LASER_RANGE=12 -e MBOT_MAP_RESOLUTION=0.05 -e MBOT_EXPLORER=wavefront mbot-stack

# the simulator: every host's servers, each at the place in the list that is its id
ROS_DISCOVERY_SERVER=$(python3 -c "L=['']*34; [L.__setitem__(25+k, f'192.168.1.25:{11811+k}') for k in range(9)]; print(';'.join(L))") \
  ARCIS_DDS_DOMAIN=101 ARCIS_DDS_SOCKET_MB=16 ./uom_ue5Server.sh /Game/FRB/Building -RobotFloors=1:40,2:20,3:20,4:20 -RobotSpacing=100
```

At most about **85 robots a host**. The load does not grow evenly: 45 robots took a third of an EPYC 9124 (28 threads), 84 took
70 %, 95 all of it; of a 124-thread host 80 took a quarter and 120 all. While the stacks start, a small host is full for some
five minutes. `fastdds.xml` lets a host hold more than the 100 processes at which Fast DDS stops looking for a
free port (25 robots: the next stack starts and hears nothing).

A tool that lists or echoes topics (`ros2 topic list`) needs `ROS_SUPER_CLIENT=TRUE` beside `ROS_DISCOVERY_SERVER`.

**A stack that starts again.** nav2's lifecycle manager brings its servers up once; when one request of that bringup
is lost on a busy host it aborts, and the stack would stay up without navigation. Each stack watches its own start:
when nav2 reports the abort, or has not reported its nodes active within `MBOT_START_TIMEOUT` seconds, it starts again,
up to `MBOT_START_TRIES` times.

## Elevators

In the Robotics Building the robots change floors by themselves. The elevators are ordinary ones, worked by their
buttons. Beside each button sticks a [SwitchBot Bot](https://www.switch-bot.com/products/switchbot-bot), a Bluetooth
button pusher of 43 x 37 x 24 mm that can be put up and taken off without touching the elevator; a robot near one
triggers it. `building_explorer.py` uses what a robot there would have:

| Topic | Direction | What |
|---|---|---|
| `/mbot_NNN/button_tags` | simulator → robot | the Bots it finds within 5 m in sight, where each and its doorway are, what became of a trigger; in a car with open doors, the floor number on the door jamb |
| `/mbot_NNN/press_button` | robot → simulator | `{"seq": 4, "id": "south_2_up"}`: trigger that Bot |
| `/mbot_NNN/scan` | simulator → robot | whether the doors stand open, who is in the way |

It calls from beside the doors, lets everybody out first, rides along the side wall, gets out where the jamb shows its
floor, and starts a new map there (the floors lie over one another; one map would mix them).

Two things are simpler than in the building: a Bot does not say where it is (a tag stuck next to it would), and the
MBot's wheels would not cross the gap at an elevator's sill.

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
- **The wavefront explorer.** `building_explorer.py` extends the MBot team's class. The same search on the whole map at
  once instead of cell by cell in Python; unknown specks under 0.25 m² between two rays are no frontier; a robot that has
  not moved for 7 s drops its goal, drives half a meter where its lidar sees the most room and goes elsewhere.
- **Rays without a return** reach `slam_toolbox` (`scan_clear`) as free space up to 12 m. It ignores them otherwise, and in
  a hall the space they crossed stays unknown right up to the robot, which then explores it half a step at a time.
- **What is too near to be seen.** The lidar's shortest range is 15 cm and the robot's nose is 5 cm ahead of it: against a wall
  the rays come back empty, as from an open hall, and read as free space the wall was erased and the robot pushed on into it.
  `building_explorer.py` remembers what it saw within half a meter and gives nav2 (`scan_nav`) those rays as something 16 cm
  away; `slam_toolbox` gets them as not looked at.
- **Other robots.** The lidar's plane meets another MBot only at its lidar, 7 cm wide, and a chair at its legs. In `scan_nav`
  anything that narrow standing by itself has a body of 13 cm round it.
- **A robot that does not get on** (7 s in one place with a goal) drops the goal, backs off 15 cm when its nose is on something,
  turns to where its lidar sees room and drives there, further each time it did not help. One with nothing left to explore
  drives to an elevator it passed, or on to some place of its map.
- **In a building** (`MBOT_LASER_RANGE` over 5 m) `slam_toolbox` redraws its map every 4 s and keeps a scan every 0.25 m, not
  every second and 0.1 m: it draws the whole map from every scan it kept each time.
- **Room for other robots.** nav2's costmaps clear old marks with rays that have no return, and the robot counts as 11 cm in
  radius, not 9: its rear corners are 16 cm out, and another robot shows only its lidar's head.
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

(Measured before rays without a return counted as free space, above: that robot drove 23 m in its ten minutes.)

The brute-force explorer always takes the nearest frontier: in the atrium it went back and forth between two small
unknown pockets 18 cm from the robot that the lidar cannot see into, and stopped mapping at 200 m². The wavefront
explorer only takes frontiers it can reach through mapped free space.

### 500 robots on six hosts

The Robotics Building's four levels, 22 minutes, the simulator on one machine (2x Xeon Silver 4410Y), the stacks in one
container on each of six hosts, 80 to 84 robots on each:

| | |
|---|---|
| Stacks up | 500 of 500, the last after about five minutes |
| Driving, after the start | 80 % of the time; the typical robot 169 m, nine of ten more than 127 m |
| Stopped for good | 1 |
| Goals reached | 12,754 |
| Driven | 82 km |
| Elevator rides from one floor to another | 51, by 48 robots |
| Robots that fell | none (low boards stand across the stairs and exits) |
| Simulator | 17 frames a second, every lidar at 5 scans a second |
| Network out of the simulator | 200 Mb/s |
| A robot's stack | 0.2 to 0.3 of an EPYC thread, 0.27 GB |

A stack that is up is not a robot that drives: an earlier run of the same day had 495 stacks up, and the typical robot drove a
tenth of the time, its nose on a wall or against another robot (what was changed: the notes above). Look at how far they go.

Two elevators are few for 500 robots: most that want one give up waiting and go on exploring their floor.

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
