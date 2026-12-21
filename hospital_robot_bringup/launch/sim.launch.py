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
Gazebo test of the hospital behavior tree.

Starts the hospital world (my_bot/launch_sim.launch.py), RViz, AMCL on the
hospital map, Nav2 with the hospital behavior tree (navigation.launch.py), the
route_manager, the MissionManagerNode, the turn_detector, the signal_manager and
optionally the foxglove_bridge.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

# Gazebo needs a few seconds before /clock, the lidar and /tf exist; earlier gives TF errors.
NAV_START_DELAY_S = 8.0
CART_POSE = (6.0, 6.6, 0.0)   # vaste plek van de kar (map = Gazebo-wereld), in de lege kamer
# with_cart: kar-midden t.o.v. base_link; de robot steekt voor de kar uit, als in het echt.
# Moet gelijk zijn aan SIM_CART_CENTER_X in models/rolcontainer/maak_model.py (meerijdende_kar.xacro).
SIM_CART_CENTER_X = -0.30
# Losse kar: gedockt staat base_link zoveel voorbij het kar-midden; de robot steekt dan aan de
# achterkant (koppelstuk) uit de kar, zoals de echte robot (robot.launch.py DRIVE_IN_EXTRA).
SIM_DRIVE_IN_EXTRA = 0.30
# Inductieve sensor t.o.v. base_link: voor en iets links, zoals op de echte robot. Gedockt staat
# hij boven kar-x 0.35: de achterrand. Standaardbout (maak_model.py BOLT_X/Y): (0.30, 0.08).
SIM_SENSOR = (0.05, 0.08)
CART_WIDTH = {'false': 0.845, 'true': 0.95}   # breed_kar: models/rolcontainer/model_breed.sdf


def _cart(context):
    """Kar, mode_manager en cart_mode.

    with_cart:=true: de kar zit vanaf de start vast aan de robot (meerijdende_kar.xacro in
    het robotmodel, zonder natuurkunde) en mode_manager begint gekoppeld (modus kar).
    Anders staat de kar los op CART_POSE (kar_docken). dock_cart vergrendelt de klink via
    coupler (CouplerNode, zelfde als op de robot); sim_coupler_hardware speelt de
    microcontroller met sensor en servo en koppelt de kar in Gazebo (DetachableJoint) als de
    klink dichtgaat om de koppelbout."""
    with_cart = context.launch_configurations['with_cart'].lower() == 'true'
    wide = context.launch_configurations['breed_kar'].lower()
    # Losse kar (kar_docken): tot dock_cart de gemeten plek meldt (cart/center).
    center = {'cart_center_x': SIM_CART_CENTER_X if with_cart else -SIM_DRIVE_IN_EXTRA,
              'cart_width': CART_WIDTH[wide]}
    cart_mode = [
        Node(
            package='my_bot', executable='ModeManagerNode.py', name='mode_manager',
            output='screen', parameters=[{
                'use_sim_time': True, 'attached': with_cart,
                'robot_radius': 0.35,   # kar-footprint minstens zo groot als de robot (sim-model)
                **center,
                'footprint_margin': 0.05,   # als robot.launch.py; 0.13 was in krappe ruimtes te ruim
                # modes_file: standaard config/modes.yaml (inflation als in nav2_params.yaml)
            }]),
        Node(
            package='my_bot', executable='CartModeNode.py', name='cart_mode',
            output='screen', parameters=[{'use_sim_time': True, **center}]),
    ]
    if with_cart:
        return cart_mode
    return cart_mode + [
        Node(
            package='ros_gz_sim', executable='create', output='log',
            arguments=['-name', 'kar', '-x', str(CART_POSE[0]), '-y', str(CART_POSE[1]),
                       '-Y', str(CART_POSE[2]), '-file',
                       os.path.join(get_package_share_directory('my_bot'), 'models',
                                    'rolcontainer',
                                    'model_breed.sdf' if wide == 'true' else 'model.sdf')]),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='kar_bridge',
            output='log', arguments=[
                '/kar/attach@std_msgs/msg/Empty]ignition.msgs.Empty',
                '/kar/detach@std_msgs/msg/Empty]ignition.msgs.Empty',
                '/kar/state@std_msgs/msg/String[ignition.msgs.StringMsg',
                # Echte posities voor de gesimuleerde koppelsensor
                '/model/my_bot/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
                '/model/kar/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            ]),
        Node(
            package='my_bot', executable='CouplerNode.py', name='coupler',
            output='screen', parameters=[{'use_sim_time': True}]),
        Node(
            package='my_bot', executable='SimCouplerHardwareNode.py', name='sim_coupler_hardware',
            output='screen', parameters=[{
                'use_sim_time': True,
                # Koppelbout t.o.v. het kar-midden (x = rijrichting van de gedockte robot, y links).
                # Verder dan SIM_DRIVE_IN_EXTRA + SIM_SENSOR x (0.35) komt de sensor niet.
                'sensor_x': SIM_SENSOR[0], 'sensor_y': SIM_SENSOR[1],
                'bolt_x': float(context.launch_configurations['bolt_x']),
                'bolt_y': float(context.launch_configurations['bolt_y']),
                'detect_radius': 0.006,   # LJ12A3-4: 12 mm breed, ziet de bout maar een paar mm
            }]),
    ]


def _localization(context):
    """AMCL begint waar Gazebo de robot neerzet: x, y, yaw (map = Gazebo-wereld in de sim)."""
    pose = [float(context.launch_configurations[key]) for key in ('x', 'y', 'yaw')]
    params = RewrittenYaml(
        source_file=os.path.join(get_package_share_directory('my_bot'), 'config',
                                 'nav2_params.yaml'),
        convert_types=True, param_rewrites={
            f'amcl.ros__parameters.initial_pose.{key}': str(value)
            for key, value in zip(('x', 'y', 'yaw'), pose)})
    return [
        LogInfo(msg=f'Robot en AMCL beginnen op {pose} (x, y, yaw)'),
        _include('my_bot', 'localization_launch.py', {
            'map': LaunchConfiguration('map'),
            'params_file': params,
            'use_sim_time': 'true',
        }),
    ]


def _include(package, launch_file, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory(package), 'launch', launch_file)),
        launch_arguments=arguments.items())


def generate_launch_description():
    my_bot = get_package_share_directory('my_bot')
    return LaunchDescription([
        # Eerst: de standaard van map leest world.
        DeclareLaunchArgument(
            'world', default_value='ziekenhuis_merged.sdf',
            description='Wereld in my_bot/worlds, bv. hospital_aws.sdf (AWS-ziekenhuis) of hospital_aws_people.sdf (met lopende mensen)'),
        # Kaart volgt de wereld (zoals de startpose in launch_sim); overschrijfbaar met map:=.
        DeclareLaunchArgument(
            'map', default_value=PythonExpression([
                "'/ros2_ws/maps/hospital_aws.yaml' if '", LaunchConfiguration('world'),
                "'.startswith('hospital_aws') else '/ros2_ws/maps/ziekenhuis.yaml'"]),
            description='Map for AMCL (standaard passend bij world)'),
        DeclareLaunchArgument(
            'timing_file',
            default_value=os.path.join(
                get_package_share_directory('hospital_robot_bringup'), 'config', 'timing.yaml'),
            description='Timing parameters (navigation.*)'),
        DeclareLaunchArgument(
            'routes_file',
            # Source tree, not install/: routes saved with route_draft/save must survive a build.
            default_value='/ros2_ws/src/navigatie_ezwheels/config/routes.yaml',
            description='Routes file of the route_manager (read and written)'),
        DeclareLaunchArgument(
            'foxglove', default_value='true', description='Start foxglove_bridge on port 8765'),
        DeclareLaunchArgument(
            'bolt_x', default_value='0.30',
            description='Koppelbout t.o.v. het kar-midden in de rijrichting (m): standaard achterin '
                        'naast het koppelstuk (als in Gazebo); de sensor komt tot 0.35'),
        DeclareLaunchArgument(
            'bolt_y', default_value='0.08',
            description='Koppelbout opzij, + = links (m): standaard op de lijn van de sensor'),
        DeclareLaunchArgument(
            'breed_kar', default_value='false',
            description='true: testkar 0.95 m breed (meer ruimte opzij: meer zoeken naar de bout)'),
        DeclareLaunchArgument(
            'with_cart', default_value='false',
            description='true: robot start met de kar al gekoppeld (rijden met kar testen)'),

        # x/y/yaw (startpose) komen als globale launch-argumenten door naar launch_sim.
        _include('my_bot', 'launch_sim.launch.py', {'world': LaunchConfiguration('world')}),

        Node(
            package='rviz2', executable='rviz2', output='log',
            arguments=['-d', os.path.join(my_bot, 'config', 'setup.rviz')],
            parameters=[{'use_sim_time': True}]),
        Node(
            package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
            # include_hidden: feedback van dock_cart/undock_cart (Foxglove-tabblad Klink)
            output='log', parameters=[{'port': 8765, 'use_sim_time': True, 'include_hidden': True}],
            condition=IfCondition(LaunchConfiguration('foxglove'))),

        TimerAction(period=NAV_START_DELAY_S, actions=[
            OpaqueFunction(function=_localization),
            _include('hospital_robot_bringup', 'navigation.launch.py', {
                'timing_file': LaunchConfiguration('timing_file'),
                'use_sim_time': 'true',
            }),
            Node(
                package='my_bot', executable='RouteManagerServer.py', name='route_manager',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'routes_file': LaunchConfiguration('routes_file'),
                }]),
            Node(
                package='my_bot', executable='MissionManagerNode.py', name='mission_manager',
                output='screen', parameters=[{'use_sim_time': True}]),
            Node(
                package='my_bot', executable='TurnDetectorNode.py', name='turn_detector',
                output='screen', parameters=[{'use_sim_time': True}]),
            Node(
                package='my_bot', executable='SignalManagerNode.py', name='signal_manager',
                output='screen', parameters=[{'use_sim_time': True}]),
            Node(
                package='my_bot', executable='WaypointTaskNode.py', name='waypoint_tasks',
                output='screen', parameters=[{
                    'use_sim_time': True,
                    # with_cart: kar zit vast in het robotmodel, er is geen klink
                    'dock_cart.use_coupler': PythonExpression(
                        ["'", LaunchConfiguration('with_cart'), "'.lower() != 'true'"]),
                    'dock_cart.sensor_x': SIM_SENSOR[0],
                    'dock_cart.drive_in_extra': SIM_DRIVE_IN_EXTRA,
                    'dock_cart.cart_width': PythonExpression(
                        [str(CART_WIDTH), "['", LaunchConfiguration('breed_kar'), "'.lower()]"]),
                }]),
            # Standaardmaten = de gesimuleerde kar en robot (drive_in_extra 0).
            OpaqueFunction(function=_cart),
        ]),
    ])
