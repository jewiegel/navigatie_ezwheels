#!/usr/bin/env python3
"""WallClickNode: twee klikken met "Publish Point" (RViz) of de publish-tool (Foxglove) = een virtuele muur.

Klik 1 = begin, klik 2 = eind. De muur gaat als WKT-lijn naar de virtual_layer van beide costmaps,
zodat de planner (global) en MPPI (local) er allebei niet doorheen gaan. Muren blijven tot je
`ros2 service call /global_costmap/virtual_layer/clear_all std_srvs/srv/Trigger` doet (idem local).

Interface:
  sub  /clicked_point                          (geometry_msgs/PointStamped), in frame map
  pub  /global_costmap/virtual_layer/shapes    (std_msgs/String)
  pub  /local_costmap/virtual_layer/shapes     (std_msgs/String)
"""
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


def wall_wkt(p1, p2, thickness):
    return f'LINESTRING({p1.x:.3f} {p1.y:.3f}, {p2.x:.3f} {p2.y:.3f}) [COST:254] [THICKNESS:{thickness:.2f}]'


class WallClickNode(Node):
    def __init__(self):
        super().__init__('wall_click')
        self.thickness = self.declare_parameter('thickness', 0.2).value
        self.pubs = [self.create_publisher(String, f'/{c}/virtual_layer/shapes', 10)
                     for c in ('global_costmap', 'local_costmap')]
        self.first = None
        self.create_subscription(PointStamped, '/clicked_point', self.on_click, 10)

    def on_click(self, msg: PointStamped):
        # shortcut: geen TF, klikken moeten in map liggen (Fixed Frame = map); anders uitbreiden met tf2
        if msg.header.frame_id != 'map':
            self.get_logger().warn(f"Klik in frame '{msg.header.frame_id}' genegeerd: zet Fixed Frame op map")
            return
        if self.first is None:
            self.first = msg.point
            self.get_logger().info(f'Muur begin ({msg.point.x:.2f}, {msg.point.y:.2f}); klik het eindpunt')
            return
        wkt = wall_wkt(self.first, msg.point, self.thickness)
        self.first = None
        for pub in self.pubs:
            pub.publish(String(data=wkt))
        self.get_logger().info(f'Muur geplaatst: {wkt}')


def main():
    rclpy.init()
    node = WallClickNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
