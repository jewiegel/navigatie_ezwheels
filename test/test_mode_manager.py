"""Unittests voor de mode_manager (ModeManager, voorwaarden, modes.yaml) — zonder ROS.

Draaien:  python3 -m unittest discover -s test -p "test_mode_manager*" -v   (vanuit navigatie_ezwheels/)
"""
import os
import sys
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'my_bot', 'nodes'))

from mode_manager.application import (  # noqa: E402
    CartCoupled, CartMonitor, LocalizationSwitcher, ModeManager, NavConfigurator)
from mode_manager.domain import FootprintType, LocalizationType, Result  # noqa: E402
from mode_manager.infrastructure.ProfileLoader import ProfileLoader  # noqa: E402


class FakeCart(CartMonitor):
    def __init__(self):
        self.coupled = False

    def is_coupled(self):
        return self.coupled


class FakeNav(NavConfigurator):
    def __init__(self, result=Result.ok()):
        self.applied, self.result = [], result

    def apply(self, profile):
        self.applied.append(profile.name)
        return self.result


class FakeLocalization(LocalizationSwitcher):
    def __init__(self):
        self.switches = []

    def switch(self, source, target):
        self.switches.append((source, target))
        return Result.ok()


def make(nav=None, path=os.path.join(ROOT, 'config', 'modes.yaml')):
    config = ProfileLoader.load(path)
    cart, nav, loc = FakeCart(), nav or FakeNav(), FakeLocalization()
    manager = ModeManager(config.profiles, config.default_mode, config.cart_mode,
                          [CartCoupled(cart)], nav, loc)
    return manager, cart, nav, loc


class TestModeManager(unittest.TestCase):

    def test_cart_mode_needs_coupled_cart(self):
        manager, cart, nav, _ = make()
        result = manager.request('kar')
        self.assertFalse(result.success)
        self.assertIn('kar niet gekoppeld', result.message)
        self.assertEqual(nav.applied, [])
        cart.coupled = True
        self.assertTrue(manager.request('kar').success)
        self.assertEqual((manager.current, nav.applied), ('kar', ['kar']))

    def test_follow_cart(self):
        manager, cart, nav, _ = make()
        self.assertTrue(manager.follow_cart(False).success)
        cart.coupled = True
        self.assertTrue(manager.follow_cart(True).success)
        cart.coupled = False
        self.assertTrue(manager.follow_cart(False).success)
        self.assertEqual(nav.applied, ['normaal', 'kar', 'normaal'])

    def test_unknown_mode(self):
        manager, _, nav, _ = make()
        result = manager.request('vliegen')
        self.assertFalse(result.success)
        self.assertIn('normaal', result.message)   # noemt de bekende modi
        self.assertIsNone(manager.current)

    def test_same_mode_not_reapplied(self):
        manager, _, nav, _ = make()
        manager.request('normaal')
        self.assertTrue(manager.request('normaal').success)
        self.assertEqual(nav.applied, ['normaal'])

    def test_nav_failure_keeps_old_mode(self):
        manager, cart, nav, _ = make()
        manager.request('normaal')
        nav.result = Result.fail('kapot')
        cart.coupled = True
        result = manager.request('kar')
        self.assertFalse(result.success)
        self.assertIn('kapot', result.message)
        self.assertEqual(manager.current, 'normaal')

    def test_same_localization_not_switched(self):
        manager, cart, _, loc = make()
        cart.coupled = True
        manager.request('normaal')
        manager.request('kar')
        self.assertEqual(loc.switches, [])   # beide AMCL

    def test_unknown_precondition_rejected(self):
        config = ProfileLoader.load(os.path.join(ROOT, 'config', 'modes.yaml'))
        with self.assertRaisesRegex(ValueError, 'cart_coupled'):
            ModeManager(config.profiles, config.default_mode, config.cart_mode, [], FakeNav(),
                        FakeLocalization())


class TestProfileLoader(unittest.TestCase):

    def test_sim_and_robot_files(self):
        sim = ProfileLoader.load(os.path.join(ROOT, 'config', 'modes.yaml'))
        robot = ProfileLoader.load(os.path.join(ROOT, 'config', 'modes_robot.yaml'))
        kar = sim.profiles['kar']
        self.assertEqual((kar.planner, kar.controller, kar.goal_checker),
                         ('CartPlanner', 'CartFollowPath', 'cart_goal_checker'))
        self.assertEqual(kar.footprint, FootprintType.CART)
        self.assertEqual(kar.preconditions, ('cart_coupled',))
        self.assertEqual(sim.profiles['normaal'].inflation_radius, 0.55)
        self.assertEqual(robot.profiles['normaal'].inflation_radius, 0.40)
        self.assertEqual(sim.localization_nodes, {LocalizationType.AMCL: ['amcl']})

    def load_text(self, text):
        with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
            f.write(text)
        try:
            return ProfileLoader.load(f.name)
        finally:
            os.unlink(f.name)

    def test_invalid_files(self):
        base = ('default_mode: a\ncart_mode: a\nlocalization_nodes: {AMCL: [amcl]}\nmodes:\n'
                '  a: {planner: P, controller: C, goal_checker: G, footprint: %s, '
                'inflation: [0.5, 3.0], localization: %s}\n')
        self.assertEqual(self.load_text(base % ('robot', 'AMCL')).default_mode, 'a')
        for footprint, localization in (('driehoek', 'AMCL'), ('robot', 'GPS')):
            with self.assertRaises(ValueError):
                self.load_text(base % (footprint, localization))
        with self.assertRaisesRegex(ValueError, 'ontbreekt'):
            self.load_text('default_mode: a\ncart_mode: a\nlocalization_nodes: {AMCL: [amcl]}\n'
                           'modes:\n  a: {planner: P}\n')


if __name__ == '__main__':
    unittest.main()
