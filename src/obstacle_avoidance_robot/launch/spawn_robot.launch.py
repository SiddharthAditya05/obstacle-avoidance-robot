"""
spawn_robot.launch.py

Alternative robot spawning using ros_gz_sim's create node.
Use this if the ExecuteProcess spawn method doesn't work.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro


def generate_launch_description():

    pkg_path = get_package_share_directory('obstacle_avoidance_robot')
    urdf_file = os.path.join(pkg_path, 'urdf', 'robot.urdf.xacro')

    robot_description_doc = xacro.process_file(urdf_file)
    robot_description_string = robot_description_doc.toxml()

    # Using ros_gz_sim's create node to spawn
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'obstacle_avoidance_robot',
            '-string', robot_description_string,
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.1',
            '-R', '0.0',
            '-P', '0.0',
            '-Y', '0.0',
        ],
        output='screen',
    )

    return LaunchDescription([spawn_entity])