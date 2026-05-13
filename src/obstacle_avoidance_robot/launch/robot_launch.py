"""
robot_launch.py

Main launch file for the autonomous obstacle avoidance robot.

This file:
  1. Reads the robot URDF/Xacro and converts it to a string
  2. Launches Gazebo Harmonic with our custom world
  3. Spawns the robot into the simulation
  4. Starts robot_state_publisher with the robot description
  5. Bridges Gazebo topics to ROS2 topics (LiDAR, cmd_vel, odom)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    ExecuteProcess,
    TimerAction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    Command,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import xacro


def generate_launch_description():
    """
    This function is called by ROS2 launch system.
    It returns a LaunchDescription containing all nodes/processes to start.
    """

    # ================================================================
    # PACKAGE PATHS
    # ================================================================
    # get_package_share_directory finds the installed package location
    # After building with colcon, packages are installed to:
    # ~/ros2_ws/install/<package_name>/share/<package_name>/
    pkg_path = get_package_share_directory('obstacle_avoidance_robot')

    # Full path to our robot URDF file
    urdf_file = os.path.join(pkg_path, 'urdf', 'robot.urdf.xacro')

    # Full path to our Gazebo world file
    world_file = os.path.join(pkg_path, 'worlds', 'obstacle_world.sdf')

    # ================================================================
    # PROCESS XACRO → URDF
    # ================================================================
    # xacro.process_file() expands all xacro macros and properties
    # and returns a pure URDF XML document object
    robot_description_doc = xacro.process_file(urdf_file)

    # Convert to a string — this is what robot_state_publisher needs
    robot_description_string = robot_description_doc.toxml()

    # ================================================================
    # LAUNCH ARGUMENTS
    # These can be overridden on the command line:
    # ros2 launch ... use_sim_time:=true
    # ================================================================
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    # ================================================================
    # NODE 1: robot_state_publisher
    #
    # This node:
    # - Takes the robot URDF description
    # - Reads joint states (wheel positions)
    # - Publishes TF transforms for every link in the robot
    # - Required for RViz to display the robot model correctly
    # ================================================================
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description_string,
        }]
    )

    # ================================================================
    # PROCESS 1: Start Gazebo Harmonic
    #
    # gz sim -r <world_file>
    #   -r means "run immediately" (don't pause on startup)
    # ================================================================
    start_gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file],
        output='screen',
        # Pass environment variables needed by Gazebo
        additional_env={
            'GZ_SIM_RESOURCE_PATH': os.path.join(pkg_path, '..'),
        }
    )

    # ================================================================
    # PROCESS 2: Spawn the robot in Gazebo
    #
    # We use gz service to call Gazebo's spawn entity service.
    # We write the URDF to a temp file first, then pass it to gz.
    # ================================================================

    # Write robot description to a temporary file for spawning
    # (Gazebo needs a file path, not a string)
    robot_desc_file_path = '/tmp/robot_description.urdf'
    with open(robot_desc_file_path, 'w') as f:
        f.write(robot_description_string)

    spawn_robot = ExecuteProcess(
        cmd=[
            'gz', 'service',
            '-s', '/world/obstacle_world/create',
            '--reqtype', 'gz.msgs.EntityFactory',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '5000',
            '--req',
            f'sdf_filename: "{robot_desc_file_path}", '
            'name: "obstacle_avoidance_robot", '
            'pose: {position: {x: 0, y: 0, z: 0.1}}'
        ],
        output='screen',
    )

    # ================================================================
    # NODE 2: ros_gz_bridge
    #
    # This critical node bridges topics between:
    # - Gazebo (internal gz-transport topics)
    # - ROS2 (standard ROS2 topics)
    #
    # Without this bridge, your ROS2 nodes cannot see Gazebo data!
    #
    # Format: "gz_topic@ros_msg_type[gz_msg_type"
    #   [ means: data flows FROM Gazebo TO ROS2
    #   ] means: data flows FROM ROS2 TO Gazebo
    #   @ means: bidirectional
    # ================================================================
    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            # LiDAR: Gazebo → ROS2
            # Gazebo publishes on /lidar, ROS2 will see it as /scan
            '/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',

            # cmd_vel: ROS2 → Gazebo
            # Our node publishes on /cmd_vel, Gazebo drive plugin reads it
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',

            # Odometry: Gazebo → ROS2
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',

            # Clock: Gazebo → ROS2 (for sim time synchronization)
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',

            # TF: Gazebo → ROS2 (transforms published by diff drive)
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        ],
        remappings=[
            # Remap /lidar topic to /scan so our node sees it as /scan
            ('/lidar', '/scan'),
        ]
    )

    # ================================================================
    # TIMER: Delay spawning
    #
    # Gazebo needs a few seconds to fully initialize before we can
    # spawn the robot. We delay spawn_robot by 3 seconds.
    # ================================================================
    delayed_spawn = TimerAction(
        period=5.0,  # Wait 3 seconds after launch
        actions=[spawn_robot]
    )

    delayed_bridge = TimerAction(
        period=8.0,  # Start bridge after 2 seconds
        actions=[ros_gz_bridge]
    )

    # ================================================================
    # ASSEMBLE AND RETURN THE LAUNCH DESCRIPTION
    # All items in this list are started when you run this launch file
    # ================================================================
    return LaunchDescription([
        declare_use_sim_time,          # Register the argument
        robot_state_publisher_node,    # Start robot_state_publisher immediately
        start_gazebo,                  # Start Gazebo immediately
        delayed_bridge,            # Start bridge after 2s
        delayed_spawn,                 # Spawn robot after 3s
    ])