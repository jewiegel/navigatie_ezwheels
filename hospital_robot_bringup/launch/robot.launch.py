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
Real robot: hospital navigation stack without Gazebo and RViz.

Starts AMCL on the given map, Nav2 with the hospital behavior trees
(navigation.launch.py, config/nav2_params_robot.yaml), the route_manager, the
MissionManagerNode, the turn_detector, the signal_manager, the mode_manager and cart_mode nodes and optionally the HMI bridge
and the foxglove_bridge.

Expects the robot platform (EZ-Wheel / EZ-Way) to provide the hardware side:
lidar on /laser_1/scan_filtered, /odom, TF odom -> base_link -> laser_1 and
a driver listening on /cmd_vel. The EZ-Way navigation ("automatic mode") must not
run at the same time: it cannot load the hospital BT plugins.
"""

import os

from ament_index_python.packages import get_package_share_directory
from hospital_robot_bringup.start_pose import last_pose_file, start_pose
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

# Echte kar en robot in meter, gedeeld door dock_cart, mode_manager en cart_mode.
CART_LENGTH = 0.72      # buitenmaat kar in de rijrichting
CART_WIDTH = 0.860      # buitenmaat kar dwars
DRIVE_IN_EXTRA = 0.35   # gedockt: base_link zoveel voorbij het kar-midden
DOCK_OFFSET_Y = 0.0     # gedockt: base_link zoveel links (+) / rechts (-) van de kar-as
SENSOR_X = 0.0          # inductieve sensor t.o.v. base_link, + = vooruit. NAMETEN op de robot


def _include(package, launch_file, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory(package), 'launch', launch_file)),
        launch_arguments=arguments.items())


def _localization(context, params_file):
    """
    Start AMCL op de kaart, plus pose_saver.

    Startpose: de laatst opgeslagen pose (<kaart>_last_pose.yaml naast de kaart, van
    pose_saver; na uitval staat de robot zo weer ongeveer goed), anders 'initial_pose:
    [x, y, yaw]' in de map-yaml (map_server negeert die regel), anders initial_pose uit
    params_file. Weggezet of verkeerd? Verwijder <kaart>_last_pose.yaml.
    """
    map_file = LaunchConfiguration('map').perform(context)
    pose, source = start_pose(map_file)
    if pose is not None:
        params_file = RewrittenYaml(source_file=params_file, convert_types=True, param_rewrites={
            f'amcl.ros__parameters.initial_pose.{key}': str(float(value))
            for key, value in zip(('x', 'y', 'yaw'), pose)})
    return [
        LogInfo(msg=f'AMCL-startpose {pose} uit {source}' if pose is not None
                else 'AMCL-startpose uit de Nav2-params'),
        _include('my_bot', 'localization_launch.py', {
            'map': LaunchConfiguration('map'),
            'params_file': params_file,
            'use_sim_time': 'false',
        }),
        Node(
            package='my_bot', executable='PoseSaverNode.py', name='pose_saver', output='screen',
            parameters=[{'pose_file': last_pose_file(map_file)}]),
    ]


def _route_manager(context):
    # Without routes_file: maps/<name>.yaml -> maps/routes/<name>_routes.yaml. A missing
    # file just means no routes yet; route_draft/save creates it.
    routes_file = LaunchConfiguration('routes_file').perform(context)
    if not routes_file:
        map_file = LaunchConfiguration('map').perform(context)
        name = os.path.splitext(os.path.basename(map_file))[0]
        routes_file = os.path.join(os.path.dirname(map_file), 'routes', f'{name}_routes.yaml')
    return [Node(
        package='my_bot', executable='RouteManagerServer.py', name='route_manager',
        output='screen', parameters=[{'routes_file': routes_file}])]


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory('my_bot'), 'config', 'nav2_params_robot.yaml')
    return LaunchDescription([
        # No default on purpose: the robot must use a map of the real building.
        DeclareLaunchArgument('map', description='Map yaml of the real building for AMCL'),
        # Not in install/: that is overwritten by the next build, losing saved routes.
        DeclareLaunchArgument(
            'routes_file', default_value='',
            description='Routes file of the route_manager (read and written), absolute path. '
                        'Empty: <map dir>/routes/<map name>_routes.yaml'),
        DeclareLaunchArgument(
            'timing_file',
            default_value=os.path.join(
                get_package_share_directory('hospital_robot_bringup'), 'config', 'timing.yaml'),
            description='Timing parameters (navigation.*)'),
        DeclareLaunchArgument(
            'foxglove', default_value='true', description='Start foxglove_bridge on port 8765'),
        DeclareLaunchArgument(
            'hmi', default_value='true', description='Start the HMI bridge (MQTT)'),
        DeclareLaunchArgument(
            'coupler', default_value='true',
            description='true: kar-klink via micro-ROS (CouplerNode; micro-ROS agent apart '
                        'starten). false: dock_cart zonder klink'),
        DeclareLaunchArgument(
            'hmi_broker', default_value='localhost', description='MQTT broker of the HMI'),
        DeclareLaunchArgument(
            'hmi_start_route', default_value='bruh',
            description='Route started by the HMI start button (empty: button does nothing)'),

        OpaqueFunction(function=_localization, args=[params_file]),
        _include('hospital_robot_bringup', 'navigation.launch.py', {
            'params_file': params_file,
            'timing_file': LaunchConfiguration('timing_file'),
            'use_sim_time': 'false',
        }),
        OpaqueFunction(function=_route_manager),
        Node(
            package='my_bot', executable='MissionManagerNode.py', name='mission_manager',
            output='screen'),
        Node(
            package='my_bot', executable='TurnDetectorNode.py', name='turn_detector',
            output='screen'),
        Node(
            package='my_bot', executable='SignalManagerNode.py', name='signal_manager',
            output='screen'),
        Node(
            package='my_bot', executable='WaypointTaskNode.py', name='waypoint_tasks',
            output='screen',
            # Maten van de echte kar en robot in meter. Uitleg: WaypointTaskNode.py.
            parameters=[{
                'dock_cart.cart_length': CART_LENGTH,
                'dock_cart.cart_width': CART_WIDTH,
                'dock_cart.search_margin': 0.25, # ROI tot zover buiten de kar (AMCL-fout)
                # Lidar ziet alleen de voorkant van de wielen: zoveel verder ligt het echte
                # midden. 0.055 = ingemeten in Gazebo (zelfde wielen). NAMETEN op de echte kar:
                # na het docken: staat de robot X cm te kort, tel X/100 erbij op.
                'dock_cart.depth_offset': 0.055,
                'dock_cart.robot_half_width': 0.275,  # halve breedte robot (buitenkant wielen)
                'dock_cart.drive_in_extra': DRIVE_IN_EXTRA,
                'dock_cart.dock_offset_y': DOCK_OFFSET_Y,
                'dock_cart.sensor_x': SENSOR_X,   # koppelbout zoeken: waar de sensor onder de kar komt
                'dock_cart.axle_x': 0.13,        # draaipunt robot (midden wielas) t.o.v. base_link
                'dock_cart.use_coupler': LaunchConfiguration('coupler'),
            }]),
        Node(
            # Kar-klink: inductieve sensor + servo op de microcontroller (micro-ROS).
            # Uitleg en firmware-interface: CouplerNode.py. Servostanden: NAMETEN op de klink.
            package='my_bot', executable='CouplerNode.py', name='coupler', output='screen',
            parameters=[{'open_deg': 90.0, 'closed_deg': 0.0}],
            condition=IfCondition(LaunchConfiguration('coupler'))),
        Node(
            package='my_bot', executable='ModeManagerNode.py', name='mode_manager', output='screen',
            # Navigatiemodus (normaal / kar) uit modes_robot.yaml. Uitleg: ModeManagerNode.py.
            parameters=[{
                'modes_file': os.path.join(
                    get_package_share_directory('my_bot'), 'config', 'modes_robot.yaml'),
                'cart_length': CART_LENGTH,
                'cart_width': CART_WIDTH,
                'cart_center_x': -DRIVE_IN_EXTRA,
                'cart_center_y': -DOCK_OFFSET_Y,
                'footprint_margin': 0.05,   # voetafdruk Nav2: kleiner dan het wielfilter (margin)
                'robot_radius': 0.22,   # kar-footprint minstens zo groot als de robot
            }]),
        Node(
            package='my_bot', executable='CartModeNode.py', name='cart_mode', output='screen',
            # Met kar: kar-wielen uit de scan voor Nav2. Uitleg: CartModeNode.py.
            parameters=[{
                'cart_length': CART_LENGTH,
                'cart_width': CART_WIDTH,
                'cart_center_x': -DRIVE_IN_EXTRA,
                'cart_center_y': -DOCK_OFFSET_Y,
                'margin': 0.13,         # gedraaide zwenkwielen + beugel steken zover buiten de kar uit
                'fov_deg': 220.0,       # kijkhoek scan voor Nav2 (lidar zelf: 264 graden)
            }]),
        Node(
            package='my_bot', executable='HMIBridgeNode.py', name='hmi_bridge',
            output='screen',
            parameters=[{
                'broker_host': LaunchConfiguration('hmi_broker'),
                'start_route_name': LaunchConfiguration('hmi_start_route'),
            }],
            condition=IfCondition(LaunchConfiguration('hmi'))),
        Node(
            package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
            # include_hidden: feedback van dock_cart/undock_cart (Foxglove-tabblad Klink)
            output='log', parameters=[{'port': 8765, 'include_hidden': True}],
            condition=IfCondition(LaunchConfiguration('foxglove'))),
    ])
