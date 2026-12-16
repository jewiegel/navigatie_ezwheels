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
Frontier-exploratie in Gazebo: slam_toolbox (mapping), Nav2 en frontier_explorer.
mode_manager start in modus exploratie (modes.yaml): GridBased + ExplorationFollowPath (MPPI),
exacte robotvorm, inflation 0.8/1.5. Ziekenhuis-BT met explore_timing.yaml: na
blockade_attempts ABORTED, zodat frontier_explorer een andere frontier kiest.
Start exploratie met: ros2 run frontier_exploration_ros2 frontier_exploration_ctl start
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Gazebo needs a few seconds before /clock, the lidar and /tf exist; earlier gives TF errors.
NAV_START_DELAY_S = 8.0


def _include(package, launch_file, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory(package), 'launch', launch_file)),
        launch_arguments=arguments.items())


def generate_launch_description():
    my_bot = get_package_share_directory('my_bot')
    return LaunchDescription([
        DeclareLaunchArgument(
            'timing_file',
            default_value=os.path.join(
                get_package_share_directory('hospital_robot_bringup'), 'config',
                'explore_timing.yaml'),
            description='Timing parameters (navigation.*)'),
        DeclareLaunchArgument(
            'world', default_value='ziekenhuis_merged.sdf',
            description='Wereld in my_bot/worlds, bv. hospital_aws.sdf (AWS-ziekenhuis) of hospital_aws_people.sdf (met lopende mensen)'),
        DeclareLaunchArgument(
            'foxglove', default_value='true', description='Start foxglove_bridge on port 8765'),

        # x/y/yaw (startpose) komen als globale launch-argumenten door naar launch_sim.
        _include('my_bot', 'launch_sim.launch.py', {'world': LaunchConfiguration('world')}),

        Node(
            package='rviz2', executable='rviz2', output='log',
            arguments=['-d', os.path.join(my_bot, 'config', 'setup.rviz')],
            parameters=[{'use_sim_time': True}]),
        Node(
            package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
            output='log', parameters=[{'port': 8765, 'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('foxglove'))),

        TimerAction(period=NAV_START_DELAY_S, actions=[
            _include('slam_toolbox', 'online_async_launch.py', {
                'use_sim_time': 'true',
                'slam_params_file': os.path.join(my_bot, 'config', 'mapper_params_explore.yaml'),
            }),
            _include('hospital_robot_bringup', 'navigation.launch.py', {
                'timing_file': LaunchConfiguration('timing_file'),
                'use_sim_time': 'true',
            }),
            Node(
                package='my_bot', executable='ModeManagerNode.py', name='mode_manager',
                output='screen', parameters=[{
                    'use_sim_time': True, 'default_mode': 'exploratie',
                    'robot_radius': 0.35,   # als in sim.launch.py (alleen voor de kar-footprint)
                }]),
            # /laser_1/scan_nav voor de costmaps en collision_monitor.
            Node(
                package='my_bot', executable='CartModeNode.py', name='cart_mode',
                output='screen', parameters=[{'use_sim_time': True}]),
            Node(
                package='frontier_exploration_ros2', executable='frontier_explorer',
                name='frontier_explorer', output='screen',
                parameters=[os.path.join(my_bot, 'config', 'frontier_explorer_params.yaml'),
                            {'use_sim_time': True}]),
            # Twee klikken "Publish Point" in RViz = virtuele muur in beide costmaps.
            Node(
                package='my_bot', executable='WallClickNode.py', name='wall_click',
                output='screen', parameters=[{'use_sim_time': True}]),
        ]),
    ])
