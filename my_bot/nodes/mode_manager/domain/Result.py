#!/usr/bin/env python3
from dataclasses import dataclass


@dataclass(frozen=True)
class Result:
    success: bool
    message: str = ''

    @staticmethod
    def ok(message: str = '') -> 'Result':
        return Result(True, message)

    @staticmethod
    def fail(message: str) -> 'Result':
        return Result(False, message)
