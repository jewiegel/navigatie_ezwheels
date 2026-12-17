"""Unittests voor WaypointTaskServerBase.run: bij een herhaling eerst on_retry, dan execute.

Draaien:  python3 -m unittest discover -s test -p "test_waypoint_task_base*" -v   (vanuit navigatie_ezwheels/)
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'my_bot')))

from actions import TaskResult, WaypointTaskServerBase  # noqa: E402


class FakeTask(WaypointTaskServerBase):
    def __init__(self, retry_ok=True):
        super().__init__('fake')
        self.calls, self.retry_ok = [], retry_ok

    def execute(self, params, feedback, cancelled):
        self.calls.append('execute')
        return TaskResult(True, 'klaar')

    def on_retry(self, params, feedback, cancelled, attempt):
        self.calls.append(f'on_retry {attempt}')
        return TaskResult(self.retry_ok, '' if self.retry_ok else 'staat verkeerd')


def run(task, attempt):
    return task.run({}, lambda _: None, lambda: False, attempt)


class TestWaypointTaskBase(unittest.TestCase):

    def test_first_attempt_only_executes(self):
        task = FakeTask()
        self.assertTrue(run(task, 0).success)
        self.assertEqual(task.calls, ['execute'])

    def test_retry_prepares_first(self):
        task = FakeTask()
        self.assertEqual(run(task, 2), TaskResult(True, 'klaar'))
        self.assertEqual(task.calls, ['on_retry 2', 'execute'])

    def test_failed_preparation_skips_execute(self):
        task = FakeTask(retry_ok=False)
        self.assertEqual(run(task, 1), TaskResult(False, 'herhaling 1: staat verkeerd'))
        self.assertEqual(task.calls, ['on_retry 1'])

    def test_on_retry_is_required(self):
        class NoRetry(WaypointTaskServerBase):
            def execute(self, params, feedback, cancelled):
                return TaskResult(True)

        with self.assertRaises(TypeError):
            NoRetry('zonder_on_retry')


if __name__ == '__main__':
    unittest.main()
