#!/usr/bin/env python3
"""Wat de ModeManager van buiten nodig heeft; de ROS-kant staat in infrastructure/."""
from abc import ABC, abstractmethod

from mode_manager.domain import LocalizationType, ModeProfile, Result


class NavConfigurator(ABC):
    """Zet Nav2 in de stand van een profiel (plugins, voetafdruk, inflation)."""

    @abstractmethod
    def apply(self, profile: ModeProfile) -> Result:
        pass


class LocalizationSwitcher(ABC):
    """Wisselt van lokalisatie, bv. de lifecycle-nodes van de ene soort uit, de andere aan."""

    @abstractmethod
    def switch(self, source: LocalizationType, target: LocalizationType) -> Result:
        pass


class CartMonitor(ABC):

    @abstractmethod
    def is_coupled(self) -> bool:
        pass


class Precondition(ABC):
    """Voorwaarde voor een modus; profielen noemen hem bij name (modes.yaml: preconditions)."""
    name: str

    @abstractmethod
    def check(self) -> Result:
        pass
