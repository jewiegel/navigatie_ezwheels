#!/usr/bin/env python3

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Callable


@dataclass
class TaskResult:
    success: bool
    message: str = ''


class WaypointTaskServerBase(ABC):
    """Eén waypoint-actie. WaypointTaskNode biedt hem aan als action server met de naam
    task_name (my_bot_interfaces/action/WaypointTask); de mission_manager roept hem aan
    via de TaskRegistry."""

    def __init__(self, task_name: str):
        self.task_name = task_name

    def run(self, params: dict, feedback: Callable[[str], None],
            cancelled: Callable[[], bool], attempt: int = 0) -> TaskResult:
        """Wat WaypointTaskNode aanroept: bij een herhaling eerst on_retry, dan execute."""
        if attempt > 0:
            prepared = self.on_retry(params, feedback, cancelled, attempt)
            if not prepared.success:
                return TaskResult(False, f'herhaling {attempt}: {prepared.message}')
        return self.execute(params, feedback, cancelled)

    @abstractmethod
    def execute(self, params: dict, feedback: Callable[[str], None],
                cancelled: Callable[[], bool]) -> TaskResult:
        """Blokkeert tot de actie klaar is. feedback(tekst) meldt de huidige stap;
        cancelled() wordt True als de actie afgebroken moet worden."""

    @abstractmethod
    def on_retry(self, params: dict, feedback: Callable[[str], None],
                 cancelled: Callable[[], bool], attempt: int) -> TaskResult:
        """Vóór een herhaling (max_retries in routes.yaml): de vorige poging is mislukt en de
        robot staat waar die eindigde. Zet hem klaar voor execute, bv. terug naar de
        startplek. attempt: 1 = eerste herhaling. Mislukt = execute wordt niet gestart.
        Niets nodig: return TaskResult(True)."""
