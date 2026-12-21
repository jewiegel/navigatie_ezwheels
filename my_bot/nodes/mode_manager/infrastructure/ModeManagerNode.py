#!/usr/bin/env python3
"""ModeManagerNode: wisselt de navigatiemodus (profielen uit modes.yaml).

Een modus zet Nav2 in één keer goed: planner, controller, goal checker, voetafdruk en inflation
(Nav2Configurator), en de lokalisatie (LifecycleLocalizationSwitcher). Voorwaarden per modus,
bv. cart_coupled: de kar-modus kan alleen met gekoppelde kar.

Koppelen gaat ook hierlangs: dock_cart roept cart/set_attached aan; dan wordt cart/attached True
(CartModeNode filtert de kar-wielen uit de scan) en gaat de modus naar cart_mode uit modes.yaml.
Loskoppelen (nog geen actie): ros2 service call /cart/set_attached std_srvs/srv/SetBool "{data: false}"

Interface:
  service  set_mode           (my_bot_interfaces/SetMode)  modus op naam, bv. "{mode: kar}"
  service  cart/set_attached  (std_srvs/SetBool)  kar gekoppeld of niet, en de bijbehorende modus
  pub      mode               (std_msgs/String, transient_local)  huidige modus
  pub      cart/attached      (std_msgs/Bool, transient_local)  zie Ros2CartMonitor
  sub      cart/center        (geometry_msgs/Point, transient_local)  van dock_cart: gemeten
                              kar-midden t.o.v. base_link; vervangt cart_center_x/y
  verder   selectors, footprints en costmap-clients: zie Nav2Configurator;
           lifecycle-clients: zie LifecycleLocalizationSwitcher

Parameters (base_link, meter; standaard de kar en robot uit de simulatie):
  modes_file               profielen       (share/my_bot/config/modes.yaml)
  cart_length, cart_width  buitenmaat kar                                     (0.70, 0.845)
  cart_center_x            kar-midden t.o.v. base_link = -dock_cart.drive_in_extra  (0.0)
  cart_center_y            idem opzij = -dock_cart.dock_offset_y  (0.0)
  footprint_margin         marge om de kar in de voetafdruk voor Nav2           (0.13)
  robot_radius             minimale halve maat van de kar-footprint (robot zelf)  (0.22)
                           Footprints zonder kar staan per modus in modes_file.
  attached                 beginstand: True = start met de kar al gekoppeld    (False)
  default_mode             overschrijft default_mode uit modes_file, bv. exploratie ('' = file)
"""
import dataclasses
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import Point
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import SetBool

from cart_mode import CartGeometry
from my_bot_interfaces.srv import SetMode
from mode_manager.application import CartCoupled, ModeManager
from mode_manager.domain import Result
from mode_manager.infrastructure.LifecycleLocalizationSwitcher import LifecycleLocalizationSwitcher
from mode_manager.infrastructure.Nav2Configurator import Nav2Configurator
from mode_manager.infrastructure.ProfileLoader import ProfileLoader
from mode_manager.infrastructure.Ros2CartMonitor import Ros2CartMonitor


class ModeManagerNode(Node):

    def __init__(self):
        super().__init__('mode_manager')

        def param(name, default):
            return self.declare_parameter(name, default).value

        config = ProfileLoader.load(param('modes_file', os.path.join(
            get_package_share_directory('my_bot'), 'config', 'modes.yaml')))
        cart = CartGeometry(param('cart_length', 0.70), param('cart_width', 0.845),
                            param('cart_center_x', 0.0), param('footprint_margin', 0.13),
                            center_y=param('cart_center_y', 0.0))
        robot_radius = param('robot_radius', 0.22)
        self._cart_geometry, self._robot_radius = cart, robot_radius
        default_mode = param('default_mode', '') or config.default_mode

        self._cart = Ros2CartMonitor(self)
        self._nav = Nav2Configurator(self, cart.footprint(robot_radius))
        self._manager = ModeManager(
            config.profiles, default_mode, config.cart_mode,
            preconditions=[CartCoupled(self._cart)],
            nav=self._nav,
            localization=LifecycleLocalizationSwitcher(self, config.localization_nodes))
        self._mode_pub = self.create_publisher(
            String, 'mode', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(SetMode, 'set_mode', self._on_set_mode)
        self.create_service(SetBool, 'cart/set_attached', self._on_set_attached)
        self.create_subscription(
            Point, 'cart/center', self._on_cart_center,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        attached = param('attached', False)
        self._cart.set_coupled(attached)
        self._report(self._manager.follow_cart(attached))

    def _on_set_mode(self, req, res):
        result = self._report(self._manager.request(req.mode))
        res.success, res.message = result.success, result.message
        return res

    def _on_cart_center(self, msg: Point):
        self._cart_geometry = dataclasses.replace(
            self._cart_geometry, center_x=msg.x, center_y=msg.y)
        self._nav.set_cart_footprint(self._cart_geometry.footprint(self._robot_radius))
        self.get_logger().info(f'Kar-midden t.o.v. base_link: x={msg.x:+.3f}, y={msg.y:+.3f} m')

    def _on_set_attached(self, req, res):
        self._cart.set_coupled(req.data)
        result = self._report(self._manager.follow_cart(req.data))
        res.success = result.success
        res.message = ('kar gekoppeld' if req.data else 'kar losgekoppeld') + f', {result.message}'
        return res

    def _report(self, result: Result) -> Result:
        if result.success:
            self._mode_pub.publish(String(data=self._manager.current))
            self.get_logger().info(result.message)
        else:
            self.get_logger().error(result.message)
        return result


def main():
    rclpy.init()
    node = ModeManagerNode()
    # Meerdere threads: de LifecycleLocalizationSwitcher wacht in een service-callback op antwoord.
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
