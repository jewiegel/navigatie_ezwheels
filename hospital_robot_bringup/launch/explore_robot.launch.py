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
Frontier-exploratie op de echte robot: slam_toolbox (mapping), Nav2 en frontier_explorer.

Zelfde instellingen als explore.launch.py (sim), maar zonder Gazebo/RViz, met echte tijd
en nav2_params_robot.yaml. Verwacht van het platform: /laser_1/scan_filtered, /odom en
TF odom -> base_footprint -> base_link -> laser_1. Geen AMCL: slam_toolbox levert map -> odom.
De explorer start zelf (autostart). Vanaf de HMI: robot/mapping/start en robot/mapping/stop (Start/StopMappingInput).
Kaart opslaan: ros2 run nav2_map_server map_saver_cli -f <pad>/<naam>
Zet eerst de ziekenhuisstack (supervisor: hospital-robot) stil; terug: supervisorctl start hospital-robot.
"""

import os

from ament_index_python.packages import get_package_share_directory
from hospital_robot_bringup.bt_template import write_temp_yaml
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

# Zelfde frame als nav2_params_robot.yaml (footprint is in base_link); sim gebruikt base_footprint.
ROBOT_FRAME = 'base_link'
FRONT_SCAN = '/laser_1/scan_front'


def _nav2_params_front_scan(path):
    """nav2_params_robot.yaml met de costmaps op de 200°-scan; robot.launch.py houdt de volle scan."""
    with open(path) as f:
        params = yaml.safe_load(f)
    params['local_costmap']['local_costmap']['ros__parameters']['voxel_layer']['scan']['topic'] = FRONT_SCAN
    params['global_costmap']['global_costmap']['ros__parameters']['obstacle_layer']['scan']['topic'] = FRONT_SCAN
    return write_temp_yaml(params, 'explore_nav2_params_')


def generate_launch_description():
    my_bot = get_package_share_directory('my_bot')
    # Ziekenhuisstack draait AMCL: die en slam_toolbox publiceren anders allebei map -> odom.
    stop_hospital = ExecuteProcess(
        cmd=['supervisorctl', 'stop', 'hospital-robot'], output='screen')
    return LaunchDescription([
        DeclareLaunchArgument(
            'foxglove', default_value='true', description='Start foxglove_bridge on port 8765'),
        # EZ-Way (odom, TF, lidar) draait op CycloneDDS; een root-shell valt anders terug op FastDDS.
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
        stop_hospital,
        RegisterEventHandler(OnProcessExit(target_action=stop_hospital, on_exit=[
        Node(
            package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
            output='screen',
            parameters=[os.path.join(my_bot, 'config', 'mapper_params_explore.yaml'),
                        {'use_sim_time': False, 'base_frame': ROBOT_FRAME,
                         'scan_topic': FRONT_SCAN}]),
        # Voorste 200° van de lidar voor SLAM en costmaps (alleen bij verkennen): config/front_scan_filter.yaml.
        Node(
            package='laser_filters', executable='scan_to_scan_filter_chain',
            name='front_scan_filter',
            parameters=[os.path.join(get_package_share_directory('hospital_robot_bringup'),
                                     'config', 'front_scan_filter.yaml')],
            remappings=[('scan', '/laser_1/scan_filtered'), ('scan_filtered', FRONT_SCAN)]),
        # Ziekenhuis-BT: geen spin/backup (lidar blind achter), na blockade_attempts ABORTED,
        # zodat frontier_explorer de frontier onderdrukt.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('hospital_robot_bringup'), 'launch',
                'navigation.launch.py')),
            launch_arguments={
                'params_file': _nav2_params_front_scan(
                    os.path.join(my_bot, 'config', 'nav2_params_robot.yaml')),
                'use_sim_time': 'false',
                'timing_file': os.path.join(get_package_share_directory('hospital_robot_bringup'),
                                            'config', 'explore_timing.yaml'),
            }.items()),
        Node(
            package='frontier_exploration_ros2', executable='frontier_explorer',
            name='frontier_explorer', output='screen',
            parameters=[os.path.join(my_bot, 'config', 'frontier_explorer_params.yaml'),
                        {'use_sim_time': False, 'robot_base_frame': ROBOT_FRAME,
                         'autostart': True}]),   # direct verkennen, geen frontier_exploration_ctl start
        # Modus exploratie (modes_robot.yaml): ExplorationFollowPath, exacte robotvorm.
        Node(
            package='my_bot', executable='ModeManagerNode.py', name='mode_manager', output='screen',
            parameters=[{
                'modes_file': os.path.join(my_bot, 'config', 'modes_robot.yaml'),
                'default_mode': 'exploratie',
                'robot_radius': 0.22,   # als in robot.launch.py (alleen voor de kar-footprint)
            }]),
        # /laser_1/scan_nav voor collision_monitor (costmaps: FRONT_SCAN, zie boven).
        Node(
            package='my_bot', executable='CartModeNode.py', name='cart_mode', output='screen',
            parameters=[{'fov_deg': 220.0}]),   # als in robot.launch.py
        Node(package='my_bot', executable='PlanVizNode.py', name='plan_viz', output='screen'),
        # Ook hier de HMI-bridge: de stopknop (robot/mapping/stop) moet aankomen terwijl de
        # ziekenhuisstack (met zijn bridge) uit staat. Zie StartMappingInput.
        Node(package='my_bot', executable='HMIBridgeNode.py', name='hmi_bridge', output='screen',
             parameters=[{'mapping_active': True}]),
        Node(
            package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
            output='log', parameters=[{'port': 8765}],
            condition=IfCondition(LaunchConfiguration('foxglove'))),
        ])),
    ])
