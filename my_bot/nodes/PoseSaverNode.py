#!/usr/bin/env python3
"""PoseSaverNode: bewaart elke seconde de laatste AMCL-pose, voor een herstart na uitval.

robot.launch.py start AMCL daarna op deze pose (in plaats van de startpose van de kaart),
zodat de robot na een crash of stroomuitval weer ongeveer goed staat.

Interface:
  sub  amcl_pose  (geometry_msgs/PoseWithCovarianceStamped)

Parameters:
  pose_file  yaml waarin 'initial_pose: [x, y, yaw]' komt (map-frame), zelfde vorm als in de
             map-yaml. robot.launch.py: <kaartmap>/<kaartnaam>_last_pose.yaml
  period_s   hoe vaak opslaan                                                  (1.0)
"""
import math
import os
import tempfile

import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

# Pas opnieuw schrijven bij zoveel verschil: geen schrijfactie per seconde als hij stilstaat.
MIN_MOVE_M = 0.01
MIN_TURN_RAD = math.radians(0.5)


def pose_from_msg(msg: PoseWithCovarianceStamped) -> tuple[float, float, float]:
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return p.x, p.y, yaw


def moved(a, b) -> bool:
    if a is None or b is None:
        return True
    turn = abs(math.atan2(math.sin(a[2] - b[2]), math.cos(a[2] - b[2])))
    return math.hypot(a[0] - b[0], a[1] - b[1]) >= MIN_MOVE_M or turn >= MIN_TURN_RAD


def save_pose(path: str, pose: tuple[float, float, float]):
    """Schrijf atomair: bij uitval tijdens het schrijven blijft het vorige bestand heel."""
    directory = os.path.dirname(os.path.abspath(path))
    os.makedirs(directory, exist_ok=True)
    with tempfile.NamedTemporaryFile('w', dir=directory, suffix='.tmp', delete=False) as f:
        yaml.safe_dump({'initial_pose': [round(v, 4) for v in pose]}, f, default_flow_style=None)
        f.flush()
        os.fsync(f.fileno())
    os.replace(f.name, path)


class PoseSaverNode(Node):
    def __init__(self):
        super().__init__('pose_saver')
        self._path = self.declare_parameter('pose_file', '').value
        if not self._path:
            raise ValueError('parameter pose_file is leeg')
        self._latest = None
        self._saved = None
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._on_pose, 10)
        self.create_timer(self.declare_parameter('period_s', 1.0).value, self._save)
        self.get_logger().info(f'pose opslaan in {self._path}')

    def _on_pose(self, msg: PoseWithCovarianceStamped):
        self._latest = pose_from_msg(msg)

    def _save(self):
        if self._latest is None or not moved(self._latest, self._saved):
            return
        try:
            save_pose(self._path, self._latest)
            self._saved = self._latest
        except OSError as e:
            self.get_logger().error(f'pose opslaan mislukt: {e}', throttle_duration_sec=30.0)


def main():
    rclpy.init()
    node = PoseSaverNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
