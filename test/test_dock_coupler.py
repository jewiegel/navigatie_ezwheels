"""Unittests voor de klinkstappen van dock_cart, met nagebootste robot en coupler/lock.

Heeft ROS nodig (rclpy, berichten): in de container draaien; zonder ROS overgeslagen.
Draaien:  python3 -m unittest discover -s test -p "test_dock_coupler*" -v
"""
import os
import sys
import unittest
from types import SimpleNamespace
from unittest import mock

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'my_bot')))

try:
    import rclpy  # noqa: F401
except ImportError:
    raise unittest.SkipTest('geen ROS')

from actions.docking import DockCarTask as module  # noqa: E402
from actions.docking import compose  # noqa: E402

NOT_SEEN = 'koppelbout niet gedetecteerd: de robot staat niet goed onder de kar'


class FakeDock(module.DockCarTask):
    """Robot rijdt perfect; de bout is te zien als de as binnen 5 mm van bolt_x staat."""

    def __init__(self, pose=(0.43, 0.03, 0.0), bolt_x=0.43, replies=()):
        self.pose, self.bolt_x = pose, bolt_x
        self._cart = (0.0, 0.0, 0.0)
        self._log = mock.Mock()
        self.replies, self.calls = list(replies), []
        self._coupler = SimpleNamespace(wait_for_service=lambda timeout_sec: True,
                                        call_async=lambda request: self.calls.append(request.data))

    @property
    def _bolt(self):
        return abs(self.pose[0] - self.bolt_x) < 0.005

    def _axle(self):
        return self.pose

    def _publish(self, v, w):
        self.pose = compose(self.pose, (v * module.LOOP_S, 0.0, w * module.LOOP_S))

    def _stop(self):
        pass

    def _check_cancel(self):
        pass

    def _wait(self, future, timeout):
        success, message = self.replies.pop(0)
        return SimpleNamespace(success=success, message=message)


@mock.patch.object(module.time, 'sleep', lambda s: None)
class TestDockCoupler(unittest.TestCase):

    def test_bout_kwijt_kruipt_terug_in_eigen_baan(self):
        dock = FakeDock(bolt_x=0.41)
        dock._recover_bolt(lambda text: None)
        self.assertTrue(dock._bolt)
        self.assertAlmostEqual(dock.pose[1], 0.03, places=4)   # niet naar de rijlijn gestuurd
        self.assertEqual(dock._cart, (0.0, 0.0, 0.0))

    def test_bout_in_beeld_rijdt_niet(self):
        dock = FakeDock()
        dock._recover_bolt(lambda text: None)
        self.assertEqual(dock.pose, (0.43, 0.03, 0.0))

    def test_terugzoeken_is_begrensd(self):
        dock = FakeDock(bolt_x=0.0)
        dock._recover_bolt(lambda text: None)
        self.assertFalse(dock._bolt)
        self.assertGreater(dock.pose[0], 0.43 - module.BOLT_HOME_M - 0.005)

    def test_geweigerd_zonder_bout_vraagt_opnieuw(self):
        dock = FakeDock(replies=[(False, NOT_SEEN), (True, 'kar vergrendeld')])
        dock._lock_coupler(True)
        self.assertEqual(dock.calls, [True, True])

    def test_na_drie_keer_mislukt(self):
        dock = FakeDock(replies=[(False, NOT_SEEN)] * 5)
        with self.assertRaises(module._Abort):
            dock._lock_coupler(True)
        self.assertEqual(len(dock.calls), module.LOCK_ATTEMPTS)

    def test_andere_fout_niet_opnieuw(self):
        for message in ('microcontroller niet bereikbaar (geen sensorberichten)',
                        'koppelbout weg tijdens het sluiten: klink weer open'):
            dock = FakeDock(replies=[(False, message)] * 3)
            with self.assertRaises(module._Abort):
                dock._lock_coupler(True)
            self.assertEqual(len(dock.calls), 1, message)

    def undock(self, use_coupler, cart_follows=False):
        dock = FakeDock(pose=(0.0, 0.0, 0.0), bolt_x=0.0, replies=[(True, 'klink open')])
        steps = []
        dock._use_coupler, dock._exit, dock._attached, dock._extra = use_coupler, None, True, 0.35
        dock._docking = mock.Mock()
        dock._to_exact = lambda target, feedback: steps.append('exact')
        dock._set_cart = lambda attached: steps.append(f'kar {attached}')
        dock._wait_for_operator = lambda feedback, question: steps.append('operator')
        lock = dock._lock_coupler
        dock._lock_coupler = lambda closed: (steps.append(f'klink {closed}'), lock(closed))
        if cart_follows:
            type(dock)._bolt, seen = True, type(dock)._bolt
            self.addCleanup(setattr, FakeDock, '_bolt', seen)
        result = dock.undock({'x': 0.0, 'y': 0.0, 'yaw': 0.0}, lambda text: None, lambda: False)
        return result, steps, dock.pose[0]

    def test_undock_met_klink_vraagt_operator_niet(self):
        result, steps, x = self.undock(use_coupler=True)
        self.assertTrue(result.success, result.message)
        self.assertEqual(steps, ['exact', 'klink False', 'kar False'])
        self.assertAlmostEqual(x, -1.35, delta=0.01)

    def test_undock_zonder_klink_vraagt_operator(self):
        result, steps, _ = self.undock(use_coupler=False)
        self.assertTrue(result.success, result.message)
        self.assertEqual(steps, ['exact', 'operator', 'kar False'])

    def test_undock_stopt_als_de_kar_meerijdt(self):
        result, _, x = self.undock(use_coupler=True, cart_follows=True)
        self.assertFalse(result.success)
        self.assertGreater(x, -0.12)


if __name__ == '__main__':
    unittest.main()
