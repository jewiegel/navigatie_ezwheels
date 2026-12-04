#!/usr/bin/env python3
"""Rekenwerk voor rijden met de kar, zonder ROS: voetafdruk voor Nav2 en lidarpunten van
de kar wegfilteren. Alles in base_link (x vooruit, y links)."""
import math
from dataclasses import dataclass

from actions.docking import transform


@dataclass(frozen=True)
class CartGeometry:
    """De gekoppelde kar t.o.v. base_link.

    center_x: kar-midden t.o.v. base_link (= -dock_cart.drive_in_extra).
    margin: zover steken de zwenkwielen (gedraaid) buiten de buitenmaat uit. Een zwenkwiel
    reikt naloop + beugeluiteinde (0.03 + 0.12) rond zijn as op 0.31: tot 0.46, dus 0.11
    voorbij de kar (0.35); plus 2 cm lidarruis."""
    length: float
    width: float
    center_x: float = 0.0
    margin: float = 0.13

    def contains(self, x: float, y: float) -> bool:
        """Ligt punt (x, y) op de kar, wielen inbegrepen?"""
        return (abs(x - self.center_x) <= self.length / 2 + self.margin
                and abs(y) <= self.width / 2 + self.margin)

    def footprint(self, robot_radius: float) -> list[tuple[float, float]]:
        """Rechthoek om kar en robot samen (tegen de klok in), voor Nav2."""
        front = max(self.center_x + self.length / 2 + self.margin, robot_radius)
        back = min(self.center_x - self.length / 2 - self.margin, -robot_radius)
        half_y = max(self.width / 2 + self.margin, robot_radius)
        return [(front, half_y), (back, half_y), (back, -half_y), (front, -half_y)]


def circle_footprint(radius: float, sides: int = 16) -> list[tuple[float, float]]:
    """Robot zonder kar: veelhoek om robot_radius, zodat Nav2 rekent als nu (robot_radius)."""
    # Hoekpunten op radius/cos: de zijden raken de cirkel, de robot valt er dus binnen.
    r = radius / math.cos(math.pi / sides)
    return [(r * math.cos(2 * math.pi * i / sides), r * math.sin(2 * math.pi * i / sides))
            for i in range(sides)]


def mask_scan(ranges, angle_min: float, angle_increment: float, sensor_pose,
              cart: CartGeometry) -> list[float]:
    """Stralen die op de kar vallen worden +inf ('geen echo', REP 117): AMCL en de costmaps
    slaan ze over, zonder vrij te ruimen achter het wiel. sensor_pose = lidar in base_link."""
    out = list(ranges)
    for i, r in enumerate(out):
        if math.isfinite(r):
            a = angle_min + i * angle_increment
            if cart.contains(*transform(sensor_pose, (r * math.cos(a), r * math.sin(a)))):
                out[i] = math.inf
    return out
