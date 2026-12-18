#!/usr/bin/env python3
"""Ros2CartMonitor: houdt bij of de kar gekoppeld is en meldt dat op cart/attached.

  pub  cart/attached  (std_msgs/Bool, transient_local)  CartModeNode (scanfilter) en
                      dock_cart/undock_cart volgen dit

dock_cart meldt het via cart/set_attached (ModeManagerNode), nadat de klink vergrendeld is
(CouplerNode: inductieve sensor + servo). Dit is de navigatiekant; de klink zelf staat op
coupler/state.
"""
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

from mode_manager.application import CartMonitor


class Ros2CartMonitor(CartMonitor):

    def __init__(self, node: Node):
        self._coupled = False
        self._pub = node.create_publisher(
            Bool, 'cart/attached', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def set_coupled(self, coupled: bool):
        self._coupled = coupled
        self._pub.publish(Bool(data=coupled))

    def is_coupled(self) -> bool:
        return self._coupled
