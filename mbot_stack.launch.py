"""One MBot's stack in its namespace (mbot_NNN): robot_state_publisher (the MBot URDF), slam_toolbox (online async
mapping, the MBot team's parameters), nav2 (controller, planner, behaviors, BT navigator with the MBot team's
nav2_params.yaml) and, with explore:=true, one of the MBot team's frontier explorers.

The MBot team's files name /scan, /odom, /tf and /tf_static absolutely (one robot per ROS graph): here every node runs
in the robot's namespace, its parameter files rewritten under it (nav2_common RewrittenYaml) with scan, odom relative,
and /tf, /tf_static remapped to the namespace's, as the sim's MBots publish them (/mbot_NNN/scan, /mbot_NNN/odom,
/mbot_NNN/tf with odom -> base_footprint; cmd_vel read on /mbot_NNN/cmd_vel).

Many robots on one ROS domain (measured: 12 stacks of nine processes each did not all start):
- robot_state_publisher, nav2's four servers and their lifecycle manager run in one process
  (component_container_isolated: every node keeps its own executor thread), so a robot is four DDS participants
  (that process, slam_toolbox, the explorer, launch) instead of nine;
- /parameter_events stays in the robot's namespace: every rclcpp node publishes it and subscribes to it, so on the
  global name every node of every robot is matched, reliably, with every other robot's;
- launch's first requests (load the nodes, configure slam_toolbox) go out 5 s after the processes start: a service
  answers once, and Fast DDS drops the answer when it has not yet matched the client's reply reader; launch then
  waits forever (entrypoint.sh restarts a stack that still does not come up).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, LifecycleNode, LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode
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
    # /parameter_events is global: every rclcpp node publishes it and subscribes to it (its time source), so with many
    # robots on one domain every node is matched, reliably, with every other robot's; kept in the robot's namespace
    remaps = [("/tf", "tf"), ("/tf_static", "tf_static"), ("/parameter_events", "parameter_events")]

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

    def comp(pkg, plugin, name, params):
        return ComposableNode(package=pkg, plugin=plugin, name=name, namespace=ns, parameters=params,
                              remappings=remaps)

    # one process for robot_state_publisher, nav2 and its lifecycle manager; the nodes are loaded 5 s after it starts
    container = ComposableNodeContainer(
        name="mbot_container", namespace=ns, package="rclcpp_components", executable="component_container_isolated",
        output="screen", remappings=remaps, composable_node_descriptions=[])
    load = TimerAction(period=5.0, actions=[LoadComposableNodes(target_container=f"/{ns.perform(context)}/mbot_container",
                                                                composable_node_descriptions=[
            comp("robot_state_publisher", "robot_state_publisher::RobotStatePublisher", "robot_state_publisher",
                 [{"robot_description": robot_description, "use_sim_time": False}]),
            comp("nav2_controller", "nav2_controller::ControllerServer", "controller_server", [nav2_params]),
            comp("nav2_planner", "nav2_planner::PlannerServer", "planner_server", [nav2_params]),
            comp("nav2_behaviors", "behavior_server::BehaviorServer", "behavior_server", [nav2_params]),
            comp("nav2_bt_navigator", "nav2_bt_navigator::BtNavigator", "bt_navigator", [nav2_params]),
            comp("nav2_lifecycle_manager", "nav2_lifecycle_manager::LifecycleManager", "lifecycle_manager_navigation",
                 [{"use_sim_time": False, "autostart": True,
                   "node_names": ["controller_server", "planner_server", "behavior_server", "bt_navigator"]}]),
        ])])

    return [
        slam, TimerAction(period=5.0, actions=[slam_configure]), slam_activate,
        container, load,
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
