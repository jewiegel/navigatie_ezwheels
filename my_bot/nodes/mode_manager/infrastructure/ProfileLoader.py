#!/usr/bin/env python3
"""Leest modes.yaml (zie config/modes.yaml) en controleert het bij het starten."""
from dataclasses import dataclass

import yaml

from mode_manager.domain import FootprintType, LocalizationType, ModeProfile

COSTMAPS = ('local_costmap', 'global_costmap')

KEYS = {'planner', 'controller', 'goal_checker', 'footprint', 'inflation', 'localization'}


@dataclass(frozen=True)
class ModesConfig:
    profiles: dict[str, ModeProfile]
    default_mode: str
    cart_mode: str
    localization_nodes: dict[LocalizationType, list[str]]


class ProfileLoader:

    @staticmethod
    def load(path: str) -> ModesConfig:
        with open(path) as f:
            data = yaml.safe_load(f) or {}
        try:
            profiles = {name: ProfileLoader._profile(name, spec)
                        for name, spec in data['modes'].items()}
            nodes = {LocalizationType(kind): list(names)
                     for kind, names in data['localization_nodes'].items()}
            config = ModesConfig(profiles, data['default_mode'], data['cart_mode'], nodes)
        except (KeyError, ValueError, TypeError, AttributeError) as e:
            raise ValueError(f'{path}: {e}') from e
        for profile in profiles.values():
            if profile.localization not in nodes:
                raise ValueError(f'{path}: modus {profile.name}: geen localization_nodes voor '
                                 f'{profile.localization.value}')
        return config

    @staticmethod
    def _profile(name: str, spec: dict) -> ModeProfile:
        missing = KEYS - spec.keys()
        if missing:
            raise ValueError(f'modus {name}: ontbreekt {sorted(missing)}')
        radius, scaling = spec['inflation']
        footprint, polygons = ProfileLoader._footprint(name, spec['footprint'])
        return ModeProfile(
            name=name, planner=spec['planner'], controller=spec['controller'],
            goal_checker=spec['goal_checker'], footprint=footprint, polygons=polygons,
            inflation_radius=float(radius), cost_scaling_factor=float(scaling),
            localization=LocalizationType(spec['localization']),
            preconditions=tuple(spec.get('preconditions', ())))

    @staticmethod
    def _footprint(name: str, spec) -> tuple[FootprintType, tuple]:
        """'cart', één lijst hoekpunten (beide costmaps) of {local_costmap: .., global_costmap: ..}."""
        if spec == FootprintType.CART.value:
            return FootprintType.CART, ()
        per_costmap = spec if isinstance(spec, dict) else dict.fromkeys(COSTMAPS, spec)
        if not isinstance(spec, (list, dict)) or set(per_costmap) != set(COSTMAPS):
            raise ValueError(f'modus {name}: footprint moet cart, een lijst [[x, y], ...] of '
                             f'{{local_costmap: .., global_costmap: ..}} zijn')
        polygons = tuple(tuple((float(x), float(y)) for x, y in per_costmap[c]) for c in COSTMAPS)
        if any(len(points) < 3 for points in polygons):
            raise ValueError(f'modus {name}: footprint heeft minstens 3 hoekpunten nodig')
        return FootprintType.POLYGON, polygons
