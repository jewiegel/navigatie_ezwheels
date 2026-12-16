"""Unittests voor PoseSaverNode (opslaan van de AMCL-pose) — zonder draaiende ROS.

Draaien:  python3 -m unittest discover -s test -p "test_pose_saver*" -v   (vanuit navigatie_ezwheels/)
"""
import math
import os
import sys
import tempfile
import unittest

import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'my_bot', 'nodes'))

from PoseSaverNode import moved, pose_from_msg, save_pose  # noqa: E402


class TestPoseSaver(unittest.TestCase):

    def test_yaw_from_quaternion(self):
        msg = PoseWithCovarianceStamped()
        msg.pose.pose.position.x, msg.pose.pose.position.y = 1.5, -2.0
        msg.pose.pose.orientation.z = math.sin(-1.2 / 2)
        msg.pose.pose.orientation.w = math.cos(-1.2 / 2)
        x, y, yaw = pose_from_msg(msg)
        self.assertEqual((x, y), (1.5, -2.0))
        self.assertAlmostEqual(yaw, -1.2)

    def test_moved(self):
        self.assertTrue(moved((0, 0, 0), None))
        self.assertFalse(moved((0.005, 0, 0.005), (0, 0, 0)))
        self.assertTrue(moved((0.02, 0, 0), (0, 0, 0)))
        self.assertTrue(moved((0, 0, 0.02), (0, 0, 0)))
        self.assertFalse(moved((0, 0, math.pi - 0.001), (0, 0, -math.pi + 0.001)))  # rond +-pi

    def test_save_pose_same_format_as_map_yaml(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, 'sub', 'kaart_last_pose.yaml')
            save_pose(path, (1.23456, -2.0, 0.5))
            save_pose(path, (3.0, 4.0, -0.25))   # overschrijven
            with open(path) as f:
                self.assertEqual(yaml.safe_load(f), {'initial_pose': [3.0, 4.0, -0.25]})
            self.assertEqual(os.listdir(os.path.dirname(path)), ['kaart_last_pose.yaml'])


if __name__ == '__main__':
    unittest.main()
