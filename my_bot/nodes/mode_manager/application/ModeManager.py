#!/usr/bin/env python3
"""ModeManager: schakelt tussen ModeProfiles, zonder ROS.

Volgorde bij wisselen: voorwaarden, dan lokalisatie (alleen als de soort verandert), dan Nav2.
Mislukt een stap, dan blijft de vorige modus de huidige.
"""
from mode_manager.application.Ports import LocalizationSwitcher, NavConfigurator, Precondition
from mode_manager.domain import ModeProfile, Result


class ModeManager:

    def __init__(self, profiles: dict[str, ModeProfile], default_mode: str, cart_mode: str,
                 preconditions: list[Precondition], nav: NavConfigurator,
                 localization: LocalizationSwitcher):
        self._preconditions = {p.name: p for p in preconditions}
        for profile in profiles.values():
            missing = set(profile.preconditions) - self._preconditions.keys()
            if missing:
                raise ValueError(f'modus {profile.name}: onbekende voorwaarde(n) {sorted(missing)}')
        for name in (default_mode, cart_mode):
            if name not in profiles:
                raise ValueError(f'modus "{name}" staat niet in de profielen')
        self._profiles = profiles
        self._default_mode = default_mode
        self._cart_mode = cart_mode
        self._nav = nav
        self._localization = localization
        self._current: ModeProfile | None = None
        # De launch start de lokalisatie van de standaardmodus.
        self._localization_type = profiles[default_mode].localization

    @property
    def current(self) -> str | None:
        return self._current.name if self._current else None

    def request(self, name: str) -> Result:
        profile = self._profiles.get(name)
        if profile is None:
            return Result.fail(f'onbekende modus "{name}" (bekend: {", ".join(self._profiles)})')
        if profile == self._current:
            return Result.ok(f'modus {name} was al actief')
        for precondition in profile.preconditions:
            check = self._preconditions[precondition].check()
            if not check.success:
                return Result.fail(f'modus {name}: {check.message}')
        if profile.localization != self._localization_type:
            switched = self._localization.switch(self._localization_type, profile.localization)
            if not switched.success:
                return Result.fail(f'modus {name}: lokalisatie: {switched.message}')
            self._localization_type = profile.localization
        applied = self._nav.apply(profile)
        if not applied.success:
            return Result.fail(f'modus {name}: Nav2: {applied.message}')
        self._current = profile
        return Result.ok(f'modus {name}' + (f' ({applied.message})' if applied.message else ''))

    def follow_cart(self, coupled: bool) -> Result:
        """Kar gekoppeld of losgekoppeld: naar de kar-modus of terug naar de standaard."""
        return self.request(self._cart_mode if coupled else self._default_mode)
