#!/usr/bin/env python3
"""Een navigatiemodus: welke Nav2-plugins, voetafdruk, inflation en lokalisatie bij elkaar horen."""
from dataclasses import dataclass
from enum import Enum


class LocalizationType(Enum):
    AMCL = 'AMCL'


class FootprintType(Enum):
    ROBOT = 'robot'   # cirkel van robot_radius
    CART = 'cart'     # rechthoek om robot en kar


@dataclass(frozen=True)
class ModeProfile:
    name: str
    planner: str        # planner_plugins in de Nav2-params
    controller: str     # controller_plugins
    goal_checker: str   # goal_checker_plugins
    footprint: FootprintType
    inflation_radius: float
    cost_scaling_factor: float
    localization: LocalizationType
    preconditions: tuple[str, ...] = ()   # namen van Preconditions, bv. cart_coupled
