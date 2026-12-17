#!/usr/bin/env python3
"""PlanVizNode: /plan van Nav2 opnieuw publiceren met een frame_id op elke pose, voor Foxglove.

NavFn laat pose.header.frame_id leeg; Foxglove tekent een Path alleen als alle poses
hetzelfde frame hebben als het pad. Nav2 zelf blijft /plan gebruiken.

Interface:
  sub  plan      (nav_msgs/Path)
  pub  plan_viz  (nav_msgs/Path)  zelfde pad, elke pose krijgt de header van het pad
"""
import rclpy
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class PlanVizNode(Node):
    def __init__(self):
        super().__init__('plan_viz')
        self.pub = self.create_publisher(Path, 'plan_viz', 10)
        self.create_subscription(Path, 'plan', self.on_plan, 10)

    def on_plan(self, msg: Path):
        for pose in msg.poses:
            pose.header = msg.header
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = PlanVizNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
