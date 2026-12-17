"""Unittests voor de mode_manager (ModeManager, voorwaarden, modes.yaml) — zonder ROS.

Draaien:  python3 -m unittest discover -s test -p "test_mode_manager*" -v   (vanuit navigatie_ezwheels/)
"""
import os
import sys
import tempfile
import unittest

import yaml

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
    def __init__(self, result=Result.ok()):
        self.switches, self.result = [], result

    def switch(self, source, target):
        self.switches.append((source, target))
        return self.result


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

    def test_exploration_switches_localization(self):
        manager, _, nav, loc = make()
        manager.request('normaal')
        self.assertTrue(manager.request('exploratie').success)
        self.assertEqual(loc.switches, [(LocalizationType.AMCL, LocalizationType.SLAM)])
        self.assertTrue(manager.request('normaal').success)
        self.assertEqual(loc.switches[-1], (LocalizationType.SLAM, LocalizationType.AMCL))
        self.assertEqual(nav.applied, ['normaal', 'exploratie', 'normaal'])

    def test_localization_failure_keeps_old_mode(self):
        manager, _, nav, loc = make()
        manager.request('normaal')
        loc.result = Result.fail('slam_toolbox/change_state niet bereikbaar')
        result = manager.request('exploratie')
        self.assertFalse(result.success)
        self.assertIn('slam_toolbox', result.message)
        self.assertEqual((manager.current, nav.applied), ('normaal', ['normaal']))
        # Geen wissel gedaan: de volgende poging probeert opnieuw vanaf AMCL.
        loc.result = Result.ok()
        manager.request('exploratie')
        self.assertEqual(loc.switches[-1], (LocalizationType.AMCL, LocalizationType.SLAM))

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
        self.assertEqual(sim.profiles['normaal'].inflation, ((0.55, 3.0), (0.55, 3.0)))
        self.assertEqual(robot.profiles['normaal'].inflation, ((0.40, 3.0), (0.40, 3.0)))
        self.assertEqual(sim.localization_nodes, {LocalizationType.AMCL: ['amcl'],
                                                  LocalizationType.SLAM: ['slam_toolbox']})
        for config in (sim, robot):
            explore = config.profiles['exploratie']
            self.assertEqual((explore.controller, explore.footprint, explore.localization),
                             ('ExplorationFollowPath', FootprintType.POLYGON, LocalizationType.SLAM))
            # Eigen vorm van de exploratie-branch: lokaal de robot met beugel, globaal de rechthoek.
            local, global_ = explore.polygons
            self.assertEqual(len(local), 19)
            self.assertEqual(global_, ((0.22, 0.245), (0.22, -0.245), (-0.38, -0.245), (-0.38, 0.245)))
            normaal = config.profiles['normaal']
            self.assertEqual(normaal.footprint, FootprintType.POLYGON)
            self.assertEqual(normaal.polygons[0], normaal.polygons[1])   # één lijst: beide costmaps
            self.assertEqual(len(normaal.polygons[0]), 16)
        self.assertEqual(sim.profiles['normaal'].polygons[0][0], (0.357, 0.0))
        self.assertEqual(robot.profiles['normaal'].polygons[0][0], (0.224, 0.0))

    def test_normal_footprint_matches_nav2_params(self):
        # Beginwaarde in de Nav2-params = footprint van de standaardmodus (geen sprong bij starten).
        for modes, params in (('modes.yaml', 'nav2_params.yaml'),
                              ('modes_robot.yaml', 'nav2_params_robot.yaml')):
            config = ProfileLoader.load(os.path.join(ROOT, 'config', modes))
            with open(os.path.join(ROOT, 'config', params)) as f:
                nav2 = yaml.safe_load(f)
            for i, costmap in enumerate(('local_costmap', 'global_costmap')):
                ring = yaml.safe_load(nav2[costmap][costmap]['ros__parameters']['footprint'])
                self.assertEqual(config.profiles['normaal'].polygons[i],
                                 tuple(tuple(p) for p in ring), f'{modes} {costmap}')

    def test_modes_use_existing_nav2_plugins(self):
        for modes, params in (('modes.yaml', 'nav2_params.yaml'),
                              ('modes_robot.yaml', 'nav2_params_robot.yaml')):
            config = ProfileLoader.load(os.path.join(ROOT, 'config', modes))
            with open(os.path.join(ROOT, 'config', params)) as f:
                nav2 = yaml.safe_load(f)
            planners = nav2['planner_server']['ros__parameters']['planner_plugins']
            controller = nav2['controller_server']['ros__parameters']
            for profile in config.profiles.values():
                with self.subTest(modes=modes, mode=profile.name):
                    self.assertIn(profile.planner, planners)
                    self.assertIn(profile.controller, controller['controller_plugins'])
                    self.assertIn(profile.goal_checker, controller['goal_checker_plugins'])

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
        square = '[[1, 1], [-1, 1], [-1, -1], [1, -1]]'
        self.assertEqual(self.load_text(base % (square, 'AMCL')).default_mode, 'a')
        self.assertEqual(self.load_text(base % ('cart', 'AMCL')).profiles['a'].footprint,
                         FootprintType.CART)
        per_costmap = self.load_text(base % ('{local_costmap: %s, global_costmap: %s}' % (
            square, '[[2, 2], [-2, 2], [-2, -2]]'), 'AMCL')).profiles['a']
        self.assertEqual(per_costmap.polygons[1], ((2.0, 2.0), (-2.0, 2.0), (-2.0, -2.0)))
        for footprint, localization in (('driehoek', 'AMCL'), ('robot', 'AMCL'), (square, 'GPS'),
                                        ('[[1, 1], [2, 2]]', 'AMCL'),          # te weinig punten
                                        ('{local_costmap: %s}' % square, 'AMCL')):  # global mist
            with self.subTest(footprint=footprint, localization=localization):
                with self.assertRaises(ValueError):
                    self.load_text(base % (footprint, localization))
        split = base.replace('inflation: [0.5, 3.0]', 'inflation: %s') % (
            square, '{local_costmap: [1.0, 2.5], global_costmap: [0.6, 4.0]}', 'AMCL')
        self.assertEqual(self.load_text(split).profiles['a'].inflation, ((1.0, 2.5), (0.6, 4.0)))
        for inflation in ('[0.5]', '{local_costmap: [1.0, 2.5]}'):   # radius of global mist
            with self.subTest(inflation=inflation), self.assertRaises(ValueError):
                self.load_text(base.replace('inflation: [0.5, 3.0]', 'inflation: %s')
                               % (square, inflation, 'AMCL'))
        with self.assertRaisesRegex(ValueError, 'ontbreekt'):
            self.load_text('default_mode: a\ncart_mode: a\nlocalization_nodes: {AMCL: [amcl]}\n'
                           'modes:\n  a: {planner: P}\n')


if __name__ == '__main__':
    unittest.main()
