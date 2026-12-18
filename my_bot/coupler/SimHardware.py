"""Gesimuleerde koppelhardware, zonder ROS: wat de microcontroller met sensor en servo in het
echt doet. Mechanica is niet realistisch, de logica wel.

  - Servo: draait met s_per_60deg naar het commando (geen feedback naar buiten, zoals echt).
  - Sensor: True als het sensorpunt op de robot binnen detect_radius van de koppelbout op de
    kar ligt (horizontaal; de 4 mm schakelafstand in de hoogte zit vast in de mechanica).
  - Klink: grijpt de bout als de servo binnen latch_tol_deg van dicht komt terwijl de bout
    erboven zit. Dicht zonder bout = lege klink: de kar rijdt niet mee.
"""
import math
from dataclasses import dataclass


@dataclass
class SimHardwareConfig:
    open_deg: float = 0.0
    closed_deg: float = 90.0
    s_per_60deg: float = 0.16       # nominaal (datasheet 0,14-0,18)
    latch_tol_deg: float = 10.0     # zo dicht bij 'dicht' grijpt de klink de bout
    sensor_xy: tuple = (0.0, 0.0)   # sensor t.o.v. de oorsprong van de robot (base_link)
    bolt_xy: tuple = (0.0, 0.0)     # koppelbout t.o.v. het midden van de kar
    detect_radius: float = 0.02     # m


def _point(pose, xy):
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    return x + c * xy[0] - s * xy[1], y + s * xy[0] + c * xy[1]


class SimHardware:

    def __init__(self, config: SimHardwareConfig):
        self.cfg = config
        self.angle = config.open_deg   # zonder PWM blijft de servo waar hij staat
        self.target = None             # None = nog geen commando ontvangen
        self.latched = False           # klink houdt de bout vast (Gazebo: kar gekoppeld)
        self._was_closed = False

    def command(self, deg):
        self.target = min(180.0, max(0.0, float(deg)))   # de firmware begrenst ook

    def step(self, dt):
        if self.target is None:
            return
        max_step = 60.0 / self.cfg.s_per_60deg * dt
        delta = self.target - self.angle
        self.angle = self.target if abs(delta) <= max_step else self.angle + math.copysign(max_step, delta)

    def bolt_detected(self, robot_pose, cart_pose):
        """robot_pose, cart_pose: (x, y, yaw) in de wereld; None = (nog) onbekend."""
        if robot_pose is None or cart_pose is None:
            return False
        sx, sy = _point(robot_pose, self.cfg.sensor_xy)
        bx, by = _point(cart_pose, self.cfg.bolt_xy)
        return math.hypot(sx - bx, sy - by) <= self.cfg.detect_radius

    @property
    def latch_closed(self):
        return abs(self.angle - self.cfg.closed_deg) <= self.cfg.latch_tol_deg

    def update_latch(self, bolt):
        """Klink grijpt de bout op het moment dat hij dicht gaat met de bout erboven; laat los
        als hij open gaat. Een klink die al leeg dicht staat, pakt een bout die er later onder
        komt niet. Geeft of de kar vast zit."""
        closed = self.latch_closed
        if not closed:
            self.latched = False
        elif not self._was_closed and bolt:
            self.latched = True
        self._was_closed = closed
        return self.latched
