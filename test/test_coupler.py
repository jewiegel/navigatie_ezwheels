"""Unittests voor de kar-klink (koppelstappen en gesimuleerde hardware) — zonder ROS.

Draaien:  python3 -m unittest discover -s test -p "test_coupler*" -v   (vanuit navigatie_ezwheels/)
"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'my_bot')))

from coupler import (  # noqa: E402
    BOLT_NOT_READY, Coupler, CouplerConfig, CouplerState, SimHardware, SimHardwareConfig)

DT = 0.05


class Rig:
    """Coupler + gesimuleerde hardware met een virtuele klok, zoals de nodes ze koppelen."""

    def __init__(self, bolt=True, online=True):
        self.t = 0.0
        self.coupler = Coupler(CouplerConfig())
        self.hw = SimHardware(SimHardwareConfig())
        self.bolt = bolt
        self.online = online
        self.events = []

    def run(self, seconds):
        for _ in range(round(seconds / DT)):
            self.t += DT
            if self.coupler.servo_deg is not None:
                self.hw.command(self.coupler.servo_deg)
            self.hw.step(DT)
            self.hw.update_latch(self.bolt)
            if self.online:
                self.coupler.on_bolt(self.bolt, self.t)
            event = self.coupler.update(self.t)
            if event:
                self.events.append(event)

    def until_done(self, limit=5.0):
        for _ in range(round(limit / DT)):
            self.run(DT)
            result = self.coupler.take_result()
            if result is not None:
                return result
        raise AssertionError(f'geen resultaat binnen {limit} s (stand {self.coupler.state})')


class TestCoupler(unittest.TestCase):

    def test_start_unknown_and_servo_untouched(self):
        rig = Rig()
        rig.run(1.0)
        self.assertIs(rig.coupler.state, CouplerState.ONBEKEND)
        self.assertIsNone(rig.coupler.servo_deg)
        self.assertIsNone(rig.hw.target)

    def test_lock_full_sequence(self):
        """Bout gezien -> servo dicht -> reistijd -> vergrendeld, en de klink houdt de bout."""
        rig = Rig()
        rig.run(0.5)
        started, _ = rig.coupler.request_lock(rig.t)
        self.assertTrue(started)
        self.assertIs(rig.coupler.state, CouplerState.SLUITEN)
        t0 = rig.t
        self.assertEqual(rig.until_done(), (True, 'kar vergrendeld'))
        self.assertIs(rig.coupler.state, CouplerState.VERGRENDELD)
        # Worst-case reistijd 90 graden = 0,27 s x 1,5; de echte servo is dan al dicht.
        self.assertGreaterEqual(rig.t - t0, CouplerConfig().travel_s(0, 90) - 1e-9)
        self.assertTrue(rig.hw.latch_closed)
        self.assertTrue(rig.hw.latched)

    def test_lock_refused_without_bolt(self):
        rig = Rig(bolt=False)
        rig.run(0.5)
        started, message = rig.coupler.request_lock(rig.t)
        self.assertFalse(started)
        self.assertIn('niet gedetecteerd', message)
        self.assertTrue(message.startswith(BOLT_NOT_READY))   # dock_cart vraagt dan opnieuw
        self.assertIsNone(rig.coupler.servo_deg)

    def test_lock_needs_stable_bolt(self):
        rig = Rig(bolt=False)
        rig.run(0.5)
        rig.bolt = True
        rig.run(0.1)
        started, message = rig.coupler.request_lock(rig.t)
        self.assertFalse(started)
        self.assertTrue(message.startswith(BOLT_NOT_READY))
        rig.run(0.2)
        self.assertTrue(rig.coupler.request_lock(rig.t)[0])

    def test_bolt_lost_while_closing_reopens(self):
        rig = Rig()
        rig.run(0.5)
        rig.coupler.request_lock(rig.t)
        rig.run(0.1)
        rig.bolt = False
        success, message = rig.until_done()
        self.assertFalse(success)
        self.assertIn('weg tijdens het sluiten', message)
        rig.run(1.0)
        self.assertIs(rig.coupler.state, CouplerState.OPEN)
        self.assertEqual(rig.coupler.servo_deg, CouplerConfig().open_deg)
        self.assertIsNone(rig.coupler.take_result())   # geen tweede (schijn)resultaat

    def test_unlock(self):
        rig = Rig()
        rig.run(0.5)
        rig.coupler.request_lock(rig.t)
        rig.until_done()
        self.assertTrue(rig.coupler.request_unlock(rig.t)[0])
        self.assertEqual(rig.until_done(), (True, 'klink open'))
        self.assertIs(rig.coupler.state, CouplerState.OPEN)
        self.assertFalse(rig.hw.latched)

    def test_unlock_from_unknown_counts_full_stroke(self):
        rig = Rig()
        rig.run(0.5)
        t0 = rig.t
        rig.coupler.request_unlock(rig.t)
        rig.until_done()
        self.assertGreaterEqual(rig.t - t0, CouplerConfig().travel_s(90, 0) - 1e-9)

    def test_already_locked_and_already_open(self):
        rig = Rig()
        rig.run(0.5)
        rig.coupler.request_lock(rig.t)
        rig.until_done()
        self.assertEqual(rig.coupler.request_lock(rig.t), (False, 'al vergrendeld'))
        rig.coupler.request_unlock(rig.t)
        rig.until_done()
        self.assertEqual(rig.coupler.request_unlock(rig.t), (False, 'al open'))

    def test_busy_refuses_new_request(self):
        rig = Rig()
        rig.run(0.5)
        rig.coupler.request_lock(rig.t)
        started, message = rig.coupler.request_unlock(rig.t)
        self.assertFalse(started)
        self.assertIn('bezig', message)

    def test_cart_lost_while_locked_is_fault(self):
        rig = Rig()
        rig.run(0.5)
        rig.coupler.request_lock(rig.t)
        rig.until_done()
        rig.bolt = False
        rig.run(4.5)
        self.assertIs(rig.coupler.state, CouplerState.VERGRENDELD)   # korter dan 5 s: hobbel
        rig.run(0.6)
        self.assertIs(rig.coupler.state, CouplerState.FOUT)
        self.assertIn('los geraakt', rig.coupler.reason)
        self.assertEqual(rig.coupler.servo_deg, CouplerConfig().closed_deg)   # niets aangeraakt
        self.assertTrue(rig.coupler.request_unlock(rig.t)[0])   # operator kan wel openen

    def test_offline_refuses(self):
        rig = Rig(online=False)
        rig.run(1.0)
        started, message = rig.coupler.request_lock(rig.t)
        self.assertFalse(started)
        self.assertIn('niet bereikbaar', message)

    def test_offline_while_moving_is_fault(self):
        rig = Rig()
        rig.run(0.5)
        rig.coupler.request_lock(rig.t)
        rig.online = False
        success, message = rig.until_done()
        self.assertFalse(success)
        self.assertIn('reageert niet', message)
        self.assertIs(rig.coupler.state, CouplerState.FOUT)


class TestSimHardware(unittest.TestCase):

    def test_servo_speed(self):
        hw = SimHardware(SimHardwareConfig(s_per_60deg=0.16))
        hw.command(90)
        t = 0.0
        while hw.angle < 90:
            hw.step(0.01)
            t += 0.01
        self.assertAlmostEqual(t, 0.24, delta=0.011)

    def test_servo_clamped(self):
        hw = SimHardware(SimHardwareConfig())
        hw.command(250)
        self.assertEqual(hw.target, 180.0)
        hw.command(-10)
        self.assertEqual(hw.target, 0.0)

    def test_no_command_no_motion(self):
        hw = SimHardware(SimHardwareConfig())
        hw.step(1.0)
        self.assertEqual(hw.angle, 0.0)

    def test_bolt_detection_geometry(self):
        hw = SimHardware(SimHardwareConfig(detect_radius=0.02))
        cart = (6.0, 6.6, 0.3)
        self.assertTrue(hw.bolt_detected((6.0, 6.6, 0.0), cart))
        self.assertTrue(hw.bolt_detected((6.015, 6.6, 1.0), cart))
        self.assertFalse(hw.bolt_detected((6.03, 6.6, 0.0), cart))
        self.assertFalse(hw.bolt_detected(None, cart))

    def test_bolt_offset_rotates_with_cart(self):
        hw = SimHardware(SimHardwareConfig(bolt_xy=(0.10, 0.0)))
        cart = (0.0, 0.0, math.pi / 2)    # bout ligt dan op (0, 0.10)
        self.assertTrue(hw.bolt_detected((0.0, 0.10, 0.0), cart))
        self.assertFalse(hw.bolt_detected((0.10, 0.0, 0.0), cart))

    def test_empty_latch_does_not_hold(self):
        hw = SimHardware(SimHardwareConfig())
        hw.command(90)
        hw.step(1.0)
        self.assertFalse(hw.update_latch(bolt=False))   # dicht zonder bout: lege klink
        self.assertFalse(hw.update_latch(bolt=True))    # bout komt later: niet gegrepen

    def test_latch_grabs_when_closing_over_bolt(self):
        hw = SimHardware(SimHardwareConfig())
        hw.command(90)
        hw.step(1.0)
        self.assertTrue(hw.update_latch(bolt=True))
        hw.command(0)
        hw.step(0.02)                                  # 7,5 graden open
        self.assertTrue(hw.update_latch(bolt=True))    # nog binnen latch_tol: houdt vast
        hw.step(1.0)
        self.assertFalse(hw.update_latch(bolt=True))   # open: los


if __name__ == '__main__':
    unittest.main()
