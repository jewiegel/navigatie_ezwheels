#!/usr/bin/env python3

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty

from hmi_bridge.outputs.MqttOutput import MqttOutput

TOPIC = 'robot/outputs/explore_status'
# ID van de multistate-lamp (NV4 D0080)
READY, MAPPING, COMPLETE = b'1', b'2', b'4'


class ExploreStatusOutput(MqttOutput):
    """Exploratiestatus: "1" = klaar om te scannen, "2" = bezig met mappen, "4" = voltooid.

    Mappen = de node frontier_explorer draait (alleen in explore-robot). Zo klopt de lamp ook
    als die stack crasht of met de hand gestart is; DDS ziet een node pas na 1-3 s.
    Voltooid = exploration_complete (completion_event_enabled in frontier_explorer_params.yaml);
    blijft staan tot frontier_explorer stopt."""

    def setup(self, ctx):
        super().setup(ctx)
        self.checked, self.mapping, self.complete = None, False, False
        # Zelfde QoS als de explorer: transient_local, dus ook na een herstart van de bridge.
        ctx.create_subscription(
            Empty, 'exploration_complete', self._on_complete,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _on_complete(self, msg):
        self.complete = True

    def payloads(self, now):
        if self.checked is None or now - self.checked >= 1.0:   # node-lijst niet elke 50 ms
            self.checked = now
            mapping = 'frontier_explorer' in self.ctx.get_node_names()
            if self.mapping and not mapping:
                self.complete = False       # explorer gestopt: volgende exploratie begint schoon
            self.mapping = mapping
        if not self.mapping:
            return {TOPIC: READY}
        return {TOPIC: COMPLETE if self.complete else MAPPING}
