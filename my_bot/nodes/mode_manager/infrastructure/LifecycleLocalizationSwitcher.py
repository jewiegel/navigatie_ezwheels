#!/usr/bin/env python3
"""LifecycleLocalizationSwitcher: wisselt van lokalisatie door lifecycle-nodes uit en aan te zetten.

  client  /<node>/change_state  (lifecycle_msgs/ChangeState)  per node uit localization_nodes
          in modes.yaml: eerst die van de oude soort deactivate, dan die van de nieuwe activate.
          Is één van die services er niet (bv. slam_toolbox: geen lifecycle-node, of niet
          gestart), dan wordt niets omgezet: de oude lokalisatie blijft draaien.

Wacht op de antwoorden: de node moet met een MultiThreadedExecutor draaien (zie ModeManagerNode).
"""
import threading

from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from mode_manager.application import LocalizationSwitcher
from mode_manager.domain import LocalizationType, Result

TIMEOUT_S = 5.0


class LifecycleLocalizationSwitcher(LocalizationSwitcher):

    def __init__(self, node: Node, nodes: dict[LocalizationType, list[str]]):
        self._node = node
        self._nodes = nodes
        self._group = ReentrantCallbackGroup()
        self._clients = {}

    def switch(self, source: LocalizationType, target: LocalizationType) -> Result:
        if source == target:
            return Result.ok()
        # shortcut: een node onder een lifecycle_manager met bond (zoals amcl nu) ziet deactivate
        # als uitval en zet de hele groep uit; bij een tweede soort die nodes een eigen
        # lifecycle_manager zonder bond geven (bond_timeout: 0.0), of via die manager schakelen.
        for name in self._nodes.get(source, []) + self._nodes.get(target, []):
            if not self._client(name).wait_for_service(timeout_sec=2.0):
                return Result.fail(f'{name}/change_state niet bereikbaar: lokalisatie blijft '
                                   f'{source.value}')
        for name in self._nodes.get(source, []):
            result = self._change_state(name, Transition.TRANSITION_DEACTIVATE)
            if not result.success:
                return result
        for name in self._nodes.get(target, []):
            result = self._change_state(name, Transition.TRANSITION_ACTIVATE)
            if not result.success:
                return result
        return Result.ok(f'lokalisatie {source.value} -> {target.value}')

    def _client(self, name: str):
        if name not in self._clients:
            self._clients[name] = self._node.create_client(
                ChangeState, f'/{name}/change_state', callback_group=self._group)
        return self._clients[name]

    def _change_state(self, name: str, transition: int) -> Result:
        client = self._client(name)
        if not client.wait_for_service(timeout_sec=2.0):
            return Result.fail(f'{name}/change_state niet bereikbaar')
        done = threading.Event()
        future = client.call_async(ChangeState.Request(transition=Transition(id=transition)))
        future.add_done_callback(lambda _: done.set())
        if not done.wait(TIMEOUT_S) or not future.result().success:
            return Result.fail(f'{name}: overgang {transition} mislukt')
        return Result.ok()
