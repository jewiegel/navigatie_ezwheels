"""Koppelen aan de kar testen in Gazebo, zonder kaart, AMCL en Nav2 (licht en snel).

Start de kale ziekenhuiswereld met de robot op het uitlijnpunt van route kar_docken (4,0; 6,6),
recht voor de kar op (6,0; 6,6), en alles voor dock_cart / undock_cart met de klink:
coupler (CouplerNode, zoals op de robot), sim_coupler_hardware (speelt de microcontroller
met sensor en servo) en waypoint_tasks. map -> odom is vast (map = wereld): geen AMCL nodig.

Meekijken: Foxglove → ws://localhost:8765, layout config/foxglove_layout.json, tabblad Klink.

mode_manager en de operator ontbreken: test/koppel_scenario.py speelt die, of doe het met de
hand (zie StartenSImulatie.md, 'Klink').

  ros2 launch hospital_robot_bringup koppel_sim.launch.py            (gui:=false: zonder venster)
  python3 /ros2_ws/src/navigatie_ezwheels/test/koppel_scenario.py    (tweede shell; 'fouten': foutgevallen)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

START = ('4.0', '6.6', '0.0')     # waypoint 'kamer' van route kar_docken
CART = ('6.0', '6.6', '0.0')      # CART_POSE in sim.launch.py


def generate_launch_description():
    my_bot = get_package_share_directory('my_bot')

    def node(executable, name):
        return Node(package='my_bot', executable=executable, name=name, output='screen',
                    parameters=[{'use_sim_time': True}])

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='false: Gazebo zonder venster'),
        DeclareLaunchArgument('foxglove', default_value='true',
                              description='foxglove_bridge op poort 8765 (layout: tabblad Klink)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(my_bot, 'launch', 'launch_sim.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui'),
                              'x': START[0], 'y': START[1], 'yaw': START[2]}.items()),
        Node(package='ros_gz_sim', executable='create', output='log',
             arguments=['-name', 'kar', '-x', CART[0], '-y', CART[1], '-Y', CART[2], '-file',
                        os.path.join(my_bot, 'models', 'rolcontainer', 'model.sdf')]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='kar_bridge', output='log',
             arguments=['/kar/attach@std_msgs/msg/Empty]ignition.msgs.Empty',
                        '/kar/detach@std_msgs/msg/Empty]ignition.msgs.Empty',
                        '/kar/state@std_msgs/msg/String[ignition.msgs.StringMsg',
                        '/model/my_bot/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
                        '/model/kar/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry']),
        # Geen AMCL: map = wereld, en odom begint op de startpose.
        Node(package='tf2_ros', executable='static_transform_publisher', output='log',
             arguments=['--x', START[0], '--y', START[1], '--yaw', START[2],
                        '--frame-id', 'map', '--child-frame-id', 'odom']),
        node('CouplerNode.py', 'coupler'),
        node('SimCouplerHardwareNode.py', 'sim_coupler_hardware'),
        node('WaypointTaskNode.py', 'waypoint_tasks'),
        # include_hidden: de feedback van dock_cart/undock_cart (welke stap) staat op verborgen
        # action-topics.
        Node(package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
             output='log', parameters=[{'port': 8765, 'use_sim_time': True, 'include_hidden': True}],
             condition=IfCondition(LaunchConfiguration('foxglove'))),
    ])
