"""One MBot's stack in its namespace (mbot_NNN): robot_state_publisher (the MBot URDF), slam_toolbox (online async
mapping, the MBot team's parameters), nav2 (controller, planner, behaviors, BT navigator with the MBot team's
nav2_params.yaml) and, with explore:=true, the MBot team's brute-force frontier explorer.

The MBot team's files name /scan, /odom, /tf and /tf_static absolutely (one robot per ROS graph): here every node runs
in the robot's namespace, its parameter files rewritten under it (nav2_common RewrittenYaml) with scan, odom relative,
and /tf, /tf_static remapped to the namespace's, as the sim's MBots publish them (/mbot_NNN/scan, /mbot_NNN/odom,
/mbot_NNN/tf with odom -> base_footprint; cmd_vel read on /mbot_NNN/cmd_vel).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition
from nav2_common.launch import RewrittenYaml


def launch_setup(context):
    ns = LaunchConfiguration("namespace")
    explore = LaunchConfiguration("explore")
    nav_share = get_package_share_directory("mbot_navigation")
    desc_share = get_package_share_directory("mbot_description")
    remaps = [("/tf", "tf"), ("/tf_static", "tf_static")]

    nav2_params = RewrittenYaml(source_file=os.path.join(nav_share, "config", "nav2_params.yaml"), root_key=ns,
                                param_rewrites={"topic": "scan", "odom_topic": "odom", "scan_topic": "scan"},
                                convert_types=True)
    # laser_range (m): slam_toolbox's max_laser_range. The MBot team's 3 m suits their classroom arenas; in a building
    # with walls further off the first map is a sliver and their explorer finds no frontier and stops. Empty: theirs.
    slam_rewrites = {"scan_topic": "scan"}
    laser_range = LaunchConfiguration("laser_range").perform(context)
    if laser_range:
        laser_range = f"{float(laser_range):.1f}"   # slam_toolbox's ranges are doubles: "12" would be an integer
        slam_rewrites.update({"max_laser_range": laser_range, "scan_buffer_maximum_scan_distance": laser_range})
    # map_resolution (m): slam_toolbox's map cells. Theirs is 1 cm, with 3 m beams 2.6 cm apart; at a building's 12 m the
    # 720 beams are 9 cm apart, a 1 cm map a web of single beams. Empty: theirs.
    map_resolution = LaunchConfiguration("map_resolution").perform(context)
    if map_resolution:
        slam_rewrites["resolution"] = f"{float(map_resolution):.3f}"
    slam_params = RewrittenYaml(source_file=os.path.join(nav_share, "config", "slam_toolbox_online_async.yaml"),
                                root_key=ns, param_rewrites=slam_rewrites, convert_types=True)
    robot_description = ParameterValue(
        Command(["xacro ", os.path.join(desc_share, "urdf", "mbot_classic.urdf.xacro")]), value_type=str)

    slam = LifecycleNode(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox",
                         namespace=ns, output="screen", remappings=remaps,
                         # map_name defaults to "/map" (slam_toolbox 2.8): relative, the robot's own /mbot_NNN/map
                         parameters=[slam_params, {"use_lifecycle_manager": False, "use_sim_time": False,
                                                   "map_name": "map"}])
    slam_configure = EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                                                 transition_id=Transition.TRANSITION_CONFIGURE))
    slam_activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state="configuring", goal_state="inactive",
        entities=[EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                                              transition_id=Transition.TRANSITION_ACTIVATE))]))

    def nav(pkg, exe, name):
        return Node(package=pkg, executable=exe, name=name, namespace=ns, output="screen", remappings=remaps,
                    parameters=[nav2_params])

    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher", namespace=ns, output="screen",
             remappings=remaps, parameters=[{"robot_description": robot_description, "use_sim_time": False}]),
        slam, slam_configure, slam_activate,
        nav("nav2_controller", "controller_server", "controller_server"),
        nav("nav2_planner", "planner_server", "planner_server"),
        nav("nav2_behaviors", "behavior_server", "behavior_server"),
        nav("nav2_bt_navigator", "bt_navigator", "bt_navigator"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation",
             namespace=ns, output="screen",
             parameters=[{"use_sim_time": False, "autostart": True,
                          "node_names": ["controller_server", "planner_server", "behavior_server", "bt_navigator"]}]),
        # explorer: the MBot team's two, bruteforce (nearest frontier) or wavefront (nearest frontier reachable through
        # mapped free space); their README switches between them
        Node(package="mbot_navigation",
             executable=LaunchConfiguration("explorer").perform(context) + "_frontier_explorer.py", name="frontier_explorer",
             namespace=ns, output="screen", remappings=remaps, parameters=[{"use_sim_time": False}],
             condition=IfCondition(explore)),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="mbot_101"),
        DeclareLaunchArgument("explore", default_value="true"),
        DeclareLaunchArgument("laser_range", default_value=""),
        DeclareLaunchArgument("map_resolution", default_value=""),
        DeclareLaunchArgument("explorer", default_value="bruteforce"),
        OpaqueFunction(function=launch_setup),
    ])
