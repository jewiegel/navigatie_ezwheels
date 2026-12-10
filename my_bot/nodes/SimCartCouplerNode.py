#!/usr/bin/env python3
"""SimCartCouplerNode (alleen simulatie): de robot neemt de kar in Gazebo mee zolang
cart/attached True is.

Stuurt de DetachableJoint van de robot (gazebo_control.xacro) bij tot de werkelijke stand
(/kar/state) gelijk is aan de gewenste. Zolang de werkelijke stand onbekend is (Gazebo of de
kar nog niet klaar, of de eerste melding gemist) stuurt hij de gewenste stand elke seconde:
de plugin koppelt bij het opstarten vanzelf, ver van de kar.

Interface:
  sub  cart/attached  (std_msgs/Bool, transient_local)  gewenst, van ModeManagerNode
  sub  /kar/state     (std_msgs/String)  'attached' / 'detached', via ros_gz_bridge
  pub  /kar/attach, /kar/detach  (std_msgs/Empty)  via ros_gz_bridge naar de plugin
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Empty, String


class SimCartCouplerNode(Node):

    def __init__(self):
        super().__init__('sim_cart_coupler')
        self._wanted = False   # ModeManagerNode begint zonder kar
        self._actual = None    # onbekend tot /kar/state iets meldt
        self._attach = self.create_publisher(Empty, '/kar/attach', 10)
        self._detach = self.create_publisher(Empty, '/kar/detach', 10)
        self.create_subscription(
            Bool, 'cart/attached', self._on_wanted, QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/kar/state', self._on_state, 10)
        self.create_timer(1.0, self._sync)

    def _on_wanted(self, msg: Bool):
        self._wanted = msg.data
        self._sync()

    def _on_state(self, msg: String):
        self._actual = msg.data == 'attached'
        self.get_logger().info(f'Kar in Gazebo: {msg.data}')
        self._sync()

    def _sync(self):
        if self._actual != self._wanted:
            (self._attach if self._wanted else self._detach).publish(Empty())


def main():
    rclpy.init()
    node = SimCartCouplerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
