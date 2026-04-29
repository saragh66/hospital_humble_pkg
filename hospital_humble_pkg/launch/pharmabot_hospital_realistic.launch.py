#!/usr/bin/env python3
"""
pharmabot_hospital_realistic.launch.py
=======================================
ROS 2 Humble  +  Gazebo Fortress (ignition-fortress)  +  Nav2 Humble
Ubuntu 22.04 compatible — TurtleBot3 Burger

Dependencies (apt):
  ros-humble-turtlebot3*
  ros-humble-turtlebot3-simulations
  ros-humble-nav2-bringup
  ros-humble-ros-gz-sim          (or ros-humble-ros-ign-gazebo)
  ros-humble-ros-gz-bridge       (or ros-humble-ros-ign-bridge)
  ros-humble-robot-state-publisher
  ros-humble-rviz2

Usage:
  export TURTLEBOT3_MODEL=burger
  export IGN_GAZEBO_RESOURCE_PATH=<path_to_your_pkg>/models:$IGN_GAZEBO_RESOURCE_PATH
  ros2 launch pharmabot_system pharmabot_hospital_realistic.launch.py

  # Optional overrides:
  ros2 launch pharmabot_system pharmabot_hospital_realistic.launch.py \\
      use_rviz:=true  world:=/abs/path/to/hospital_realistic.world

Nav2 Goal poses (map frame, origin = map YAML origin):
  Pharmacy (home) : x=-12.0, y= 4.0,  yaw=0.0
  Room N1         : x= 10.5, y= 6.5,  yaw=-1.5708
  Room N2         : x= 15.5, y= 6.5,  yaw=-1.5708
  Room N3         : x= 20.5, y= 6.5,  yaw=-1.5708
  Room S1         : x= 10.5, y=-6.5,  yaw= 1.5708
  Room S2         : x= 15.5, y=-6.5,  yaw= 1.5708
"""

import os
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# ──────────────────────────────────────────────────────────────────────────────
#  Package name — change this to match your ROS2 package
# ──────────────────────────────────────────────────────────────────────────────
PACKAGE_NAME = "pharmabot_system"

# ──────────────────────────────────────────────────────────────────────────────
#  Inline RViz config (no external file needed)
# ──────────────────────────────────────────────────────────────────────────────
RVIZ_CONFIG = """\
Panels:
  - Class: rviz_common/Displays
    Help Height: 78
    Name: Displays
    Property Tree Widget:
      Expanded: ~
      Splitter Ratio: 0.5
    Tree Height: 557
  - Class: rviz_common/Selection
    Name: Selection
  - Class: rviz_common/Tool Properties
    Expanded:
      - /2D Goal Pose1
    Name: Tool Properties
  - Class: rviz_common/Views
    Expanded:
      - /Current View1
    Name: Views
  - Class: nav2_rviz_plugins/Nav2Panel
    Name: Navigation 2
Visualization Manager:
  Class: ""
  Displays:
    - Alpha: 0.5
      Cell Size: 1
      Class: rviz_default_plugins/Grid
      Color: 160; 160; 164
      Enabled: true
      Name: Grid
      Reference Frame: <Fixed Frame>
    - Alpha: 0.7
      Class: rviz_default_plugins/Map
      Color Scheme: map
      Draw Behind: false
      Enabled: true
      Name: Map
      Topic:
        Depth: 1
        Durability Policy: Transient Local
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /map
      Update Topic:
        Depth: 1
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /map_updates
    - Alpha: 0.45
      Class: rviz_default_plugins/Map
      Color Scheme: costmap
      Draw Behind: false
      Enabled: true
      Name: Global Costmap
      Topic:
        Depth: 1
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /global_costmap/costmap
    - Alpha: 0.45
      Class: rviz_default_plugins/Map
      Color Scheme: costmap
      Draw Behind: false
      Enabled: true
      Name: Local Costmap
      Topic:
        Depth: 1
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /local_costmap/costmap
    - Class: rviz_default_plugins/RobotModel
      Enabled: true
      Name: RobotModel
      Description Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /robot_description
    - Class: rviz_default_plugins/LaserScan
      Color: 255; 30; 30
      Enabled: true
      Name: LaserScan
      Size (m): 0.05
      Style: Spheres
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /scan
    - Class: rviz_default_plugins/Path
      Color: 25; 255; 0
      Enabled: true
      Name: Global Path
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /plan
    - Class: rviz_default_plugins/Path
      Color: 0; 12; 255
      Enabled: true
      Name: Local Path
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /local_plan
    - Class: rviz_default_plugins/PoseWithCovariance
      Enabled: true
      Name: AMCL Pose
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /amcl_pose
    - Class: rviz_default_plugins/Axes
      Enabled: true
      Length: 0.3
      Name: Axes
      Radius: 0.01
      Reference Frame: base_link
  Enabled: true
  Global Options:
    Background Color: 48; 48; 48
    Fixed Frame: map
    Frame Rate: 30
  Name: root
  Tools:
    - Class: rviz_default_plugins/Interact
      Hide Inactive Objects: true
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Select
    - Class: rviz_default_plugins/FocusCamera
    - Class: rviz_default_plugins/Measure
      Line color: 128; 128; 0
    - Class: nav2_rviz_plugins/GoalTool
    - Class: rviz_default_plugins/PublishPoint
      Single click: true
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /clicked_point
  Value: true
  Views:
    Current:
      Class: rviz_default_plugins/TopDownOrtho
      Enable Stereo Rendering:
        Stereo Eye Separation: 0.06
        Stereo Focal Distance: 1
        Swap Stereo Eyes: false
        Value: false
      Near Clip Distance: 0.01
      Scale: 28
      Target Frame: <Fixed Frame>
      Value: TopDownOrtho (rviz_default_plugins)
      X: 2
      Y: 0
    Saved: ~
Window Geometry:
  Displays:
    collapsed: false
  Height: 900
  Hide Left Dock: false
  Hide Right Dock: false
  Navigation 2:
    collapsed: false
  QMainWindow State: 000000ff00000000fd00000004000000000000013700000327fc0200000008fb0000001200530065006c006500630074006900
  Tool Properties:
    collapsed: false
  Views:
    collapsed: false
  Width: 1400
  X: 0
  Y: 0
"""


def generate_launch_description():
    # ── Resolve package path ───────────────────────────────────────────────────
    pkg_share = get_package_share_directory(PACKAGE_NAME)
    pkg = Path(pkg_share)

    # ── Launch arguments ───────────────────────────────────────────────────────
    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time", default_value="true",
        description="Use /clock from Gazebo simulation"
    )
    declare_use_rviz = DeclareLaunchArgument(
        "use_rviz", default_value="true",
        description="Launch RViz2"
    )
    declare_world = DeclareLaunchArgument(
        "world",
        default_value=str(pkg / "worlds" / "hospital_realistic.world"),
        description="Absolute path to Gazebo world file"
    )
    declare_map = DeclareLaunchArgument(
        "map",
        default_value=str(pkg / "maps" / "hospital_realistic.yaml"),
        description="Absolute path to Nav2 map YAML"
    )
    declare_params = DeclareLaunchArgument(
        "params_file",
        default_value=str(pkg / "config" / "nav2_params.yaml"),
        description="Absolute path to Nav2 params YAML"
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_rviz     = LaunchConfiguration("use_rviz")
    world_file   = LaunchConfiguration("world")
    map_file     = LaunchConfiguration("map")
    params_file  = LaunchConfiguration("params_file")

    # ── Environment: Ignition resource path ───────────────────────────────────
    # Gazebo Fortress on Ubuntu 22.04 uses IGN_GAZEBO_RESOURCE_PATH
    set_ign_resource_path = SetEnvironmentVariable(
        "IGN_GAZEBO_RESOURCE_PATH",
        str(pkg / "models"),
    )

    # ── Robot description via xacro ───────────────────────────────────────────
    # On Humble, TurtleBot3 urdf is turtlebot3_burger.urdf (no .xacro extension)
    # Fallback: try xacro first, then plain urdf
    tb3_desc_share = get_package_share_directory("turtlebot3_description")
    urdf_xacro = os.path.join(tb3_desc_share, "urdf", "turtlebot3_burger.urdf")

    robot_description_content = Command(
        [FindExecutable(name="xacro"), " ", urdf_xacro]
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description_content,
            "use_sim_time": use_sim_time,
        }],
    )

    # ── Gazebo Fortress ───────────────────────────────────────────────────────
    # On Humble: package is ros_gz_sim (or ros_ign_gazebo in older installs)
    # The launch file is gz_sim.launch.py / ign_gazebo.launch.py
    # We try ros_gz_sim first; if not found the user can swap to ros_ign_gazebo.
    try:
        gazebo_pkg = get_package_share_directory("ros_gz_sim")
        gazebo_launch = os.path.join(gazebo_pkg, "launch", "gz_sim.launch.py")
        if not os.path.exists(gazebo_launch):
            raise FileNotFoundError
    except Exception:
        gazebo_pkg = get_package_share_directory("ros_ign_gazebo")
        gazebo_launch = os.path.join(gazebo_pkg, "launch", "ign_gazebo.launch.py")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_launch),
        launch_arguments={
            # -r  = run immediately,  -v 1 = low verbosity
            "gz_args": ["-r -v 1 ", world_file],
        }.items(),
    )

    # ── Spawn TurtleBot3 at pharmacy (delay for Gazebo to load) ───────────────
    # On Humble: executable is in ros_gz_sim package, node is 'create'
    spawn_robot = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                name="spawn_turtlebot3",
                output="screen",
                arguments=[
                    "-name",  "turtlebot3_burger",
                    "-topic", "/robot_description",
                    "-x", "-12.0",
                    "-y",  "4.0",
                    "-z",  "0.05",
                    "-Y",  "0.0",
                ],
            )
        ],
    )

    # ── ROS ↔ Gazebo bridge ────────────────────────────────────────────────────
    # Humble bridge topic syntax: /topic@ros_type[ignition_type
    #   [ = ros subscriber (ign→ros),  ] = ros publisher (ros→ign)
    #   Use ignition.msgs.* (not gz.msgs.*) for Fortress
    ros_gz_bridge = TimerAction(
        period=6.0,
        actions=[
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="ros_gz_bridge",
                output="screen",
                arguments=[
                    # Clock: Ignition→ROS
                    "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
                    # LiDAR scan: Ignition→ROS
                    "/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan",
                    # Odometry: Ignition→ROS
                    "/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry",
                    # TF: Ignition→ROS
                    "/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V",
                    # cmd_vel: ROS→Ignition
                    "/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist",
                    # Joint states: Ignition→ROS
                    "/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model",
                ],
                parameters=[{"use_sim_time": use_sim_time}],
            )
        ],
    )

    # ── Nav2 Bringup ──────────────────────────────────────────────────────────
    nav2_bringup_dir = get_package_share_directory("nav2_bringup")
    nav2_launch_file = os.path.join(nav2_bringup_dir, "launch", "bringup_launch.py")

    nav2 = TimerAction(
        period=9.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_launch_file),
                launch_arguments={
                    "map":          map_file,
                    "use_sim_time": use_sim_time,
                    "params_file":  params_file,
                    "autostart":    "true",
                }.items(),
            )
        ],
    )

    # ── RViz2 ─────────────────────────────────────────────────────────────────
    rviz_config_path = "/tmp/pharmabot_hospital.rviz"

    write_rviz_config = ExecuteProcess(
        cmd=["bash", "-c", f"cat > {rviz_config_path} << 'RVIZEOF'\n{RVIZ_CONFIG}\nRVIZEOF"],
        output="screen",
    )

    rviz2 = TimerAction(
        period=11.0,
        actions=[
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_config_path],
                parameters=[{"use_sim_time": use_sim_time}],
                output="screen",
                condition=IfCondition(use_rviz),
            )
        ],
    )

    # ── PharmaBot nodes ───────────────────────────────────────────────────────
    pharmabot_dispatcher = TimerAction(
        period=13.0,
        actions=[
            Node(
                package=PACKAGE_NAME,
                executable="pharmabot_dispatcher",
                name="pharmabot_dispatcher",
                output="screen",
                parameters=[
                    {"use_sim_time": use_sim_time},
                    {"delivery_goals": [
                        "pharmacy,-12.0,4.0,0.0",
                        "room_n1,10.5,6.5,-1.5708",
                        "room_n2,15.5,6.5,-1.5708",
                        "room_n3,20.5,6.5,-1.5708",
                        "room_s1,10.5,-6.5,1.5708",
                        "room_s2,15.5,-6.5,1.5708",
                    ]},
                ],
            )
        ],
    )

    pharmabot_priority = TimerAction(
        period=13.5,
        actions=[
            Node(
                package=PACKAGE_NAME,
                executable="priority_manager",
                name="priority_manager",
                output="screen",
                parameters=[{"use_sim_time": use_sim_time}],
            )
        ],
    )

    pharmabot_dashboard = TimerAction(
        period=14.0,
        actions=[
            Node(
                package=PACKAGE_NAME,
                executable="pharmabot_dashboard",
                name="pharmabot_dashboard",
                output="screen",
                parameters=[{"use_sim_time": use_sim_time}],
            )
        ],
    )

    # ── Assemble LaunchDescription ─────────────────────────────────────────────
    return LaunchDescription([
        # Declarations
        declare_use_sim_time,
        declare_use_rviz,
        declare_world,
        declare_map,
        declare_params,

        # Environment
        set_ign_resource_path,

        # Pre-launch: write RViz config
        write_rviz_config,

        # Core sim
        robot_state_publisher,  # t=0
        gazebo,                 # t=0 (Gazebo starts immediately)
        spawn_robot,            # t=5  (Gazebo needs ~4s to load the world)
        ros_gz_bridge,          # t=6  (bridge after robot spawned)
        nav2,                   # t=9  (Nav2 after bridge is up)
        rviz2,                  # t=11 (RViz after Nav2 starts)

        # PharmaBot application nodes
        pharmabot_dispatcher,   # t=13
        pharmabot_priority,     # t=13.5
        pharmabot_dashboard,    # t=14
    ])
