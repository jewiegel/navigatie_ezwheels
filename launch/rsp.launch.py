import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

import xacro


def generate_launch_description():

    # Check if we're told to use sim time
    use_sim_time = LaunchConfiguration('use_sim_time')

    def robot_state_publisher(context):
        # with_cart (uit sim.launch.py, anders false): kar rijdt vast mee in Gazebo
        with_cart = context.launch_configurations.get('with_cart', 'false')
        xacro_file = os.path.join(
            get_package_share_directory('my_bot'), 'description', 'robot.urdf.xacro')
        robot_description_config = xacro.process_file(
            xacro_file, mappings={'with_cart': with_cart}).toxml()
        params = {'robot_description': robot_description_config, 'use_sim_time': use_sim_time}
        return [Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[params]
        )]


    # Launch!
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use sim time if true'),

        OpaqueFunction(function=robot_state_publisher)
    ])
