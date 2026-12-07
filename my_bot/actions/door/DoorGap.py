#!/usr/bin/env python3
"""Een deuropening meten in scanpunten, zonder ROS.

Deur-frame: oorsprong midden in de opening op de voorkant van de muur, x = rijrichting
door de deur, y = langs de muur. Punten (x, y) en poses (x, y, theta) in odom.
"""
import math

import numpy as np

from ..docking import compose, inverse, transform

WALL_BAND = 0.35    # m: punten zo ver voor/achter de verwachte muurlijn tellen als muur
SEARCH_HALF = 1.3   # m: zo ver opzij van het verwachte midden zoeken naar de posten
FIT_SKIP = 0.08     # m: naast de post niet fitten (binnenkant van de post, afgeronde hoek)
FIT_SPAN = 0.6      # m: zoveel muur per kant gebruiken voor de richting
MIN_FIT_POINTS = 4


def find_door(points, prior, min_width: float):
    """Zoekt de opening van minstens min_width het dichtst bij het midden van prior (deur-
    pose in odom, AMCL + route: decimeters en enkele graden ernaast).

    Geeft (pose, breedte, None) of (None, None, reden). pose: gemeten deur-frame in odom,
    richting loodrecht op de muur (fit door de muur naast beide posten).
    """
    inv = inverse(prior)
    rel = [transform(inv, p) for p in points]
    wall = sorted(y for x, y in rel if abs(x) <= WALL_BAND and abs(y) <= SEARCH_HALF)
    gaps = [(lo, hi) for lo, hi in zip(wall, wall[1:]) if hi - lo >= min_width]
    if not gaps:
        widest = max((hi - lo for lo, hi in zip(wall, wall[1:])), default=0.0)
        return None, None, (f'geen opening van {100 * min_width:.0f} cm (breedste '
                            f'{100 * widest:.0f} cm, {len(wall)} muurpunten)')
    lo, hi = min(gaps, key=lambda g: abs(g[0] + g[1]))
    side = np.array([(x, y) for x, y in rel if abs(x) <= WALL_BAND and (
        hi + FIT_SKIP <= y <= hi + FIT_SPAN or lo - FIT_SPAN <= y <= lo - FIT_SKIP)])
    if len(side) < MIN_FIT_POINTS:
        return None, None, f'te weinig muur naast de posten ({len(side)} punten)'
    a, b = np.polyfit(side[:, 1], side[:, 0], 1)   # muur: x = a*y + b
    mid = (lo + hi) / 2
    pose = compose(prior, (a * mid + b, mid, -math.atan(a)))
    # Opnieuw in het gemeten frame: de binnenkant van de posten staat nu recht.
    inv = inverse(pose)
    ys = [y for x, y in (transform(inv, p) for p in points)
          if abs(x) <= WALL_BAND and abs(y) <= SEARCH_HALF]
    lo, hi = max((y for y in ys if y < 0), default=lo - mid), min((y for y in ys if y > 0),
                                                                    default=hi - mid)
    return compose(pose, (0.0, (lo + hi) / 2, 0.0)), hi - lo, None
