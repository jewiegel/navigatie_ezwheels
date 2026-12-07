"""Unittests voor het meten van een deuropening (pass_door) — zonder ROS.

Draaien:  python3 -m unittest discover -s test -p "test_door*" -v   (vanuit navigatie_ezwheels/)
"""
import math
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'my_bot')))

from actions.docking import compose, transform  # noqa: E402
from actions.door import find_door  # noqa: E402


def wall_with_door(door, width, step=0.02, noise=0.005, seed=1, wall=1.2):
    """Scanpunten (odom) van de voorkant van een muur met een opening van width, plus de
    binnenkanten van de posten (muur 0,15 m dik). door: deur-frame in odom."""
    rnd = random.Random(seed)
    pts = [(0.0, s * (width / 2 + k * step)) for s in (-1, 1) for k in range(int(wall / step))]
    pts += [(d * step, s * width / 2) for s in (-1, 1) for d in range(1, 8)]
    return [transform(door, (x + rnd.gauss(0, noise), y + rnd.gauss(0, noise))) for x, y in pts]


class FindDoorTest(unittest.TestCase):
    DOOR = (3.0, -2.0, math.radians(100))

    def test_measures_center_direction_and_width_despite_wrong_prior(self):
        prior = compose(self.DOOR, (0.15, 0.25, math.radians(6)))   # AMCL/route ernaast
        pose, width, why = find_door(wall_with_door(self.DOOR, 1.45), prior, 1.16)
        self.assertIsNone(why)
        self.assertAlmostEqual(pose[0], self.DOOR[0], delta=0.02)
        self.assertAlmostEqual(pose[1], self.DOOR[1], delta=0.02)
        self.assertAlmostEqual(pose[2], self.DOOR[2], delta=math.radians(1.0))
        self.assertAlmostEqual(width, 1.45, delta=0.03)

    def test_too_narrow_door_is_rejected(self):
        pose, width, why = find_door(wall_with_door(self.DOOR, 0.85), self.DOOR, 1.16)
        self.assertIsNone(pose)
        self.assertIn('geen opening', why)

    def test_picks_opening_nearest_to_expected_center(self):
        # Twee deuren naast elkaar (2,6 m hart op hart); verwachting 0,4 m naast de eerste.
        points = wall_with_door(self.DOOR, 1.4, wall=0.6) + wall_with_door(
            compose(self.DOOR, (0.0, 2.6, 0.0)), 1.4, seed=2, wall=0.6)
        pose, _, why = find_door(points, compose(self.DOOR, (0.0, 0.4, 0.0)), 1.16)
        self.assertIsNone(why)
        self.assertAlmostEqual(math.hypot(pose[0] - self.DOOR[0], pose[1] - self.DOOR[1]),
                               0.0, delta=0.03)


if __name__ == '__main__':
    unittest.main()
