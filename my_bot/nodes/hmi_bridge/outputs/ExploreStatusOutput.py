#!/usr/bin/env python3

from datetime import datetime

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty

from hmi_bridge.inputs.StartMappingInput import run
from hmi_bridge.outputs.MqttOutput import MqttOutput

TOPIC = 'robot/outputs/explore_status'
# ID van de multistate-lamp (NV4 D0080)
READY, MAPPING, COMPLETE = b'0', b'1', b'3'
# slam_toolbox schrijft <naam>.pgm + <naam>.yaml; timeout: ros2 service call wacht anders eeuwig.
SAVE_MAP = ('timeout 30 ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap '
            '"{{name: {{data: \'{}\'}}}}"')


class ExploreStatusOutput(MqttOutput):
    """Exploratiestatus: "0" = klaar om te scannen, "1" = bezig met mappen, "3" = voltooid.

    Mappen = de node frontier_explorer draait (alleen in explore-robot). Zo klopt de lamp ook
    als die stack crasht of met de hand gestart is; DDS ziet een node pas na 1-3 s.
    Voltooid = exploration_complete (completion_event_enabled in frontier_explorer_params.yaml);
    blijft staan tot frontier_explorer stopt. Bij voltooid slaat hij de kaart op in map_dir als
    scan_<datum>_<tijd>.pgm/.yaml; nooit over de kaart van hospital-robot heen."""

    def setup(self, ctx):
        super().setup(ctx)
        self.checked, self.mapping, self.complete = None, False, False
        self.map_dir = ctx.declare_parameter(
            'map_dir', '/home/ezway/Navigatie_Koen_opgeschoond/maps').value
        self.run = run
        # Zelfde QoS als de explorer: transient_local, dus ook na een herstart van de bridge.
        ctx.create_subscription(
            Empty, 'exploration_complete', self._on_complete,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _on_complete(self, msg):
        # shortcut: na een herstart van de bridge komt het (transient_local) bericht opnieuw en
        # volgt een tweede scan_-bestand; onschuldig, anders onthouden welke al opgeslagen is
        if self.complete:
            return
        self.complete = True
        name = f'{self.map_dir}/scan_{datetime.now():%Y-%m-%d_%H%M}'
        self.ctx.get_logger().info(f'Exploratie voltooid: kaart opslaan als {name}')
        self.run(SAVE_MAP.format(name))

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
