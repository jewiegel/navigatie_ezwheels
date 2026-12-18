#!/usr/bin/env python3

from hmi_bridge.outputs.MqttOutput import MqttOutput

TOPIC = 'robot/outputs/explore_status'
READY, MAPPING = b'1', b'2'     # ID van de multistate-lamp (NV4 D0080)


class ExploreStatusOutput(MqttOutput):
    """Exploratiestatus: "1" = klaar om te scannen, "2" = bezig met mappen.

    Mappen = de node frontier_explorer draait (alleen in explore-robot). Zo klopt de lamp ook
    als die stack crasht of met de hand gestart is; DDS ziet een node pas na 1-3 s."""

    def setup(self, ctx):
        super().setup(ctx)
        self.checked, self.mapping = None, False

    def payloads(self, now):
        if self.checked is None or now - self.checked >= 1.0:   # node-lijst niet elke 50 ms
            self.checked = now
            self.mapping = 'frontier_explorer' in self.ctx.get_node_names()
        return {TOPIC: MAPPING if self.mapping else READY}
