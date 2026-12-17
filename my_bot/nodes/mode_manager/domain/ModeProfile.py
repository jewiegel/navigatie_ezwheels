#!/usr/bin/env python3
"""Een navigatiemodus: welke Nav2-plugins, voetafdruk, inflation en lokalisatie bij elkaar horen."""
from dataclasses import dataclass
from enum import Enum


class LocalizationType(Enum):
    AMCL = 'AMCL'
    SLAM = 'SLAM'   # slam_toolbox (exploratie): bouwt de kaart terwijl hij rijdt


class FootprintType(Enum):
    CART = 'cart'         # rechthoek om robot en kar, uit de kar-maten (launch-parameters)
    POLYGON = 'polygon'   # vaste hoekpunten uit modes.yaml, per costmap


@dataclass(frozen=True)
class ModeProfile:
    name: str
    planner: str        # planner_plugins in de Nav2-params
    controller: str     # controller_plugins
    goal_checker: str   # goal_checker_plugins
    footprint: FootprintType
    # (local_costmap, global_costmap), elk (inflation_radius, cost_scaling_factor)
    inflation: tuple
    localization: LocalizationType
    preconditions: tuple[str, ...] = ()   # namen van Preconditions, bv. cart_coupled
    # POLYGON: (local_costmap, global_costmap), elk een tuple van (x, y) in base_link
    polygons: tuple = ()
