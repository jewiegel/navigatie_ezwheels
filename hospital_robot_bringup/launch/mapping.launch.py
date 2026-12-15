# Copyright 2026 Improvia
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Map a Gazebo world with SLAM while driving with an Xbox controller.

Starts the world (my_bot/launch_sim.launch.py), slam_toolbox in mapping mode, the Xbox
teleop (hold X, left stick) and RViz. No Nav2 and no AMCL. Save the map with
map_saver_cli, see StartenSImulatie.md (Kaart maken).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Gazebo needs a few seconds before /clock, the lidar and /tf exist.
SLAM_START_DELAY_S = 8.0


def generate_launch_description():
    my_bot = get_package_share_directory('my_bot')
    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value='ziekenhuis_merged.sdf',
            description='Wereld in my_bot/worlds, bv. hospital_aws.sdf'),
        # x/y/yaw (startpose) komen als globale launch-argumenten door naar launch_sim.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(my_bot, 'launch', 'launch_sim.launch.py')),
            launch_arguments={'world': LaunchConfiguration('world')}.items()),
        # Controller vóór het starten aansluiten: de container merkt een later
        # aangesloten controller niet op (geen udev).
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('teleop_twist_joy'), 'launch',
                'teleop-launch.py')),
            launch_arguments={'joy_config': 'xbox'}.items()),
        Node(
            package='rviz2', executable='rviz2', output='log',
            arguments=['-d', os.path.join(my_bot, 'config', 'setup.rviz')],
            parameters=[{'use_sim_time': True}]),
        TimerAction(period=SLAM_START_DELAY_S, actions=[
            Node(
                package='slam_toolbox', executable='async_slam_toolbox_node',
                name='slam_toolbox', output='screen',
                # Zelfde instellingen als bij het rijden, alleen in mapping-modus en zonder
                # oude kaart om op verder te bouwen (map_file_name).
                parameters=[
                    os.path.join(my_bot, 'config', 'mapper_params_online_async.yaml'),
                    {'mode': 'mapping', 'map_file_name': '', 'use_sim_time': True}]),
        ]),
    ])
