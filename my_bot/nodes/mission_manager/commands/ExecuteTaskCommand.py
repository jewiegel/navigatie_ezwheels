#!/usr/bin/env python3

from route_manager import ActionSpecification
from .Command import Command


class ExecuteTaskCommand(Command):

    def __init__(self, task: ActionSpecification, attempt: int = 0):
        self.task = task
        self.attempt = attempt   # 0 = eerste poging, n = n-de herhaling

    def execute(self, ports):
        ports.tasks.execute(self.task, self.attempt)
