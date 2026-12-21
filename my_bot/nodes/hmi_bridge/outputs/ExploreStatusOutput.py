#!/usr/bin/env python3

from datetime import datetime

from action_msgs.msg import GoalStatus, GoalStatusArray
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty

from hmi_bridge.inputs.StartMappingInput import run
from hmi_bridge.outputs.MqttOutput import MqttOutput

TOPIC = 'robot/outputs/explore_status'
# ID van de multistate-lamp (NV4 D0080)
READY, MAPPING, UNREACHABLE, COMPLETE, CRASHED = b'0', b'1', b'2', b'3', b'4'
ABORTS_FOR_ERROR = 3    # zoveel mislukte doelen achter elkaar = "doel niet bereikbaar"
# slam_toolbox schrijft <naam>.pgm + <naam>.yaml; timeout: ros2 service call wacht anders eeuwig.
SAVE_MAP = ('timeout 30 ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap '
            '"{{name: {{data: \'{}\'}}}}"')


class ExploreStatusOutput(MqttOutput):
    """Exploratiestatus: "0" = klaar om te scannen, "1" = bezig met mappen,
    "2" = doel niet bereikbaar, "3" = voltooid, "4" = exploratie gecrasht.

    Mappen = de node frontier_explorer draait (alleen in explore-robot). Zo klopt de lamp ook
    als die stack crasht of met de hand gestart is; DDS ziet een node pas na 1-3 s.
    Voltooid = exploration_complete (completion_event_enabled in frontier_explorer_params.yaml);
    blijft staan tot frontier_explorer stopt. Bij voltooid slaat hij de kaart op in map_dir als
    scan_<datum>_<tijd>.pgm/.yaml; nooit over de kaart van hospital-robot heen.
    Niet bereikbaar = ABORTS_FOR_ERROR keer ABORTED achter elkaar op navigate_to_pose (CANCELED
    is normaal: de explorer kiest vaak een betere frontier); weg zodra een doel slaagt.
    Gecrasht = frontier_explorer verdwenen zonder stopknop; blijft staan tot de stopknop."""

    def setup(self, ctx):
        super().setup(ctx)
        self.checked, self.mapping, self.complete = None, False, False
        self.expected = False           # explorer gezien en niet via de stopknop gestopt
        self.aborts, self.finished = 0, set()   # goal-id's waarvan de eindstatus al geteld is
        self.map_dir = ctx.declare_parameter(
            'map_dir', '/home/ezway/Navigatie_Koen_opgeschoond/maps').value
        self.run = run
        # Zelfde QoS als de explorer: transient_local, dus ook na een herstart van de bridge.
        ctx.create_subscription(
            Empty, 'exploration_complete', self._on_complete,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))

        ctx.create_subscription(
            GoalStatusArray, 'navigate_to_pose/_action/status', self._on_nav_status, 10)

    def _on_nav_status(self, msg):
        if not self.mapping:            # hospital-robot gebruikt dezelfde actie
            return
        for s in msg.status_list:
            goal = bytes(s.goal_info.goal_id.uuid)
            if s.status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED,
                                GoalStatus.STATUS_CANCELED) or goal in self.finished:
                continue
            self.finished.add(goal)
            if s.status == GoalStatus.STATUS_SUCCEEDED:
                self.aborts = 0
            elif s.status == GoalStatus.STATUS_ABORTED:
                self.aborts += 1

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
            if mapping:
                self.expected, self.ctx.mapping_stop_requested = True, False
            elif getattr(self.ctx, 'mapping_stop_requested', False):
                self.expected = False
            if self.mapping and not mapping:
                # explorer weg: volgende exploratie begint schoon
                self.complete, self.aborts, self.finished = False, 0, set()
            self.mapping = mapping
        if not self.mapping:
            # shortcut: na een herstart van de bridge is een crash pas te zien als de explorer
            # daarna nog gezien is; voor een echte bron supervisorctl status explore-robot lezen
            return {TOPIC: CRASHED if self.expected else READY}
        if self.complete:
            return {TOPIC: COMPLETE}
        return {TOPIC: UNREACHABLE if self.aborts >= ABORTS_FOR_ERROR else MAPPING}
