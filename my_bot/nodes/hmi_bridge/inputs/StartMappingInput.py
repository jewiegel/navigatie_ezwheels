#!/usr/bin/env python3

import subprocess

from hmi_bridge.inputs.MqttInput import MqttInput

# supervisor-programma's in de container (~/.config/ez-way/supervisor/*.conf)
START_MAPPING = 'supervisorctl stop hospital-robot; supervisorctl start explore-robot'
STOP_MAPPING = 'supervisorctl stop explore-robot; supervisorctl start hospital-robot'


class StartMappingInput(MqttInput):
    """Mapping-register van de HMI: "1" = navigatie uit, exploratie aan; "0" = andersom.

    Alleen een verandering telt (de HMI kan het register herhalen), en een eerste "0" na het
    opstarten van de bridge doet niets: dan draait de navigatie al."""

    topic = 'robot/mapping'

    def setup(self, ctx):
        super().setup(ctx)
        self.state = b'0'
        # Popen wacht niet: supervisorctl stop duurt seconden en de bridge-lus moet doorlopen
        self.run = lambda cmd: subprocess.Popen(cmd, shell=True)

    def on_message(self, payload):
        try:
            value = b'1' if int(payload) == 1 else b'0' if int(payload) == 0 else None
        except ValueError:      # D-register als decimale tekst; vulnullen ("00001") mogen
            value = None
        if value is None:
            self.ctx.get_logger().warn(f'HMI: mapping-register onbekende waarde {payload!r}')
            return
        if value == self.state:
            return
        self.state = value
        start = value == b'1'
        self.ctx.get_logger().info(f'HMI: mapping {"starten" if start else "stoppen"}')
        self.run(START_MAPPING if start else STOP_MAPPING)
