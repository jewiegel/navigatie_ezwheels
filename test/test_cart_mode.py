"""Unittests voor rijden met de kar (voetafdruk, kar-wielen uit de scan) — zonder ROS.

Draaien:  python3 -m unittest discover -s test -p "test_cart_mode*" -v   (vanuit navigatie_ezwheels/)
"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'my_bot')))

from cart_mode import CartGeometry, circle_footprint, fov_slice, mask_scan  # noqa: E402

LIDAR = (0.30, 0.0, 0.0)                     # laser_link in base_link (simulatie)
SIM = CartGeometry(0.70, 0.845)              # gedockt: kar-midden op base_link
REAL = CartGeometry(0.70, 0.845, center_x=-0.30)
SIDE = CartGeometry(0.70, 0.845, center_x=-0.35, center_y=0.05)  # robot 5 cm rechts van de as
# Zwenkwiel naar buiten gedraaid: draai-as (0.31, 0.35) + naloop + beugeluiteinde (0.03 + 0.12).
# Naar voren gedraaid kwam dit in de simulatie buiten de oude marge (0.08) en blokkeerde draaien.
REACH = 0.03 + 0.12
SWIVELLED_WHEEL = (0.31, 0.35 + REACH)
FORWARD_WHEEL = (0.31 + REACH, -0.35)


def inside_polygon(p, poly):
    """Even-odd regel; ook goed voor de punten van een convexe veelhoek."""
    x, y = p
    inside = False
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def ray(point, sensor=LIDAR):
    """(hoek, afstand) van een punt in base_link, gezien vanaf de lidar."""
    dx, dy = point[0] - sensor[0], point[1] - sensor[1]
    return math.atan2(dy, dx) - sensor[2], math.hypot(dx, dy)


class TestCartGeometry(unittest.TestCase):

    def test_contains_wheels_also_swivelled(self):
        for x, y in ((0.31, 0.35), (-0.31, -0.35), SWIVELLED_WHEEL, FORWARD_WHEEL):
            self.assertTrue(SIM.contains(x, y), (x, y))

    def test_cart_beside_the_robot_moves_the_wheel_filter(self):
        self.assertTrue(SIDE.contains(-0.35 + 0.31, 0.05 + 0.35 + 0.12))     # wiel links, gedraaid
        self.assertFalse(SIDE.contains(-0.35, 0.05 - 0.4225 - 0.14))        # net naast rechts

    def test_not_contains_things_next_to_the_cart(self):
        self.assertFalse(SIM.contains(0.0, 0.62))   # muur naast de kar
        self.assertFalse(SIM.contains(0.62, 0.0))   # iets voor de kar

    def test_footprint_covers_cart_wheels_and_robot(self):
        for cart in (SIM, REAL, SIDE):
            poly = cart.footprint(robot_radius=0.22)
            cx, cy = cart.center_x, cart.center_y
            for p in ((cx + 0.31, cy + 0.35), (cx - 0.31, cy - 0.35),
                      (cx + 0.31, cy + SWIVELLED_WHEEL[1]), (cx + FORWARD_WHEEL[0], cy - 0.35),
                      (0.21, 0.0), (-0.21, 0.0), (0.0, 0.21)):
                self.assertTrue(inside_polygon(p, poly), (cart, p))

    def test_footprint_counter_clockwise(self):
        poly = REAL.footprint(0.22)
        area = sum(x1 * y2 - x2 * y1 for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]))
        self.assertGreater(area, 0)

    def test_circle_footprint_contains_robot_radius(self):
        poly = circle_footprint(0.22)
        for i in range(36):
            a = math.radians(10 * i)
            self.assertTrue(inside_polygon((0.219 * math.cos(a), 0.219 * math.sin(a)), poly))


class TestMaskScan(unittest.TestCase):

    def scan_of(self, points, sensor=LIDAR, n=361):
        """Scan van -90 tot +90 graden; elk punt valt op de dichtstbijzijnde straal."""
        angle_min, inc = -math.pi / 2, math.pi / (n - 1)
        ranges = [math.inf] * n
        for p in points:
            a, r = ray(p, sensor)
            ranges[round((a - angle_min) / inc)] = r
        return ranges, angle_min, inc

    def test_wheels_removed_wall_kept(self):
        wall = (2.0, 0.4)
        ranges, a0, inc = self.scan_of([(0.31, 0.35), (0.31, -0.35), SWIVELLED_WHEEL,
                                        FORWARD_WHEEL, wall])
        out = mask_scan(ranges, a0, inc, LIDAR, SIM)
        self.assertEqual(sum(math.isfinite(r) for r in out), 1)
        a, r = ray(wall)
        self.assertAlmostEqual(out[round((a - a0) / inc)], r)

    def test_sensor_pose_is_used(self):
        # Lidar achterstevoren (yaw pi): zelfde wiel in base_link, andere straal.
        sensor = (0.30, 0.0, math.pi)
        ranges, a0, inc = self.scan_of([(-0.31, 0.35)], sensor, n=721)
        self.assertEqual(mask_scan(ranges, a0, inc, sensor, SIM).count(math.inf), 721)

    def test_nan_and_inf_left_alone(self):
        out = mask_scan([math.nan, math.inf, 5.0], 0.0, 0.1, LIDAR, SIM)
        self.assertTrue(math.isnan(out[0]))
        self.assertEqual(out[1:], [math.inf, 5.0])


class TestFovSlice(unittest.TestCase):

    def test_real_lidar_220(self):
        # urg_node: -2.3 .. 2.3 rad, 0.25 graad per straal.
        inc = math.radians(0.25)
        n = round(4.6 / inc) + 1
        i0, i1 = fov_slice(-2.3, inc, n, math.radians(220))
        self.assertLessEqual(abs(-2.3 + i0 * inc), math.radians(110) + 1e-9)
        self.assertGreater(abs(-2.3 + (i0 - 1) * inc), math.radians(110))
        self.assertLessEqual(-2.3 + (i1 - 1) * inc, math.radians(110) + 1e-9)
        self.assertGreater(-2.3 + i1 * inc, math.radians(110))

    def test_boundary_ray_included(self):
        self.assertEqual(fov_slice(-1.0, 0.5, 5, 1.0), (1, 4))   # stralen -0.5, 0, 0.5

    def test_wider_than_scan_keeps_all(self):
        self.assertEqual(fov_slice(-2.3, 0.01, 461, 2 * math.pi), (0, 461))


if __name__ == '__main__':
    unittest.main()
