#!/usr/bin/env python3

class ActionSpecification():
    """Actie op een waypoint. type is een naam uit de TaskRegistry, params gaan naar het actiedoel.
    max_retries: zo vaak opnieuw proberen na mislukken; daarna stopt de missie (WAITING_OPERATOR)."""

    def __init__(self, type: str, params: dict = None, on_failure=None, max_retries: int = 1):
        self.type = type
        self.params = params or {}
        self.on_failure = on_failure   # nog niet gebruikt: mislukt is altijd stoppen (MissionStateMachine)
        self.max_retries = max_retries
