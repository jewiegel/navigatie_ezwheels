#!/usr/bin/env python3

import subprocess

from hmi_bridge.inputs.MqttInput import MqttInput, pressed

# Supervisor wisselt de stacks; deze bridge is een eigen supervisor-programma (hmi-bridge) en
# blijft dus draaien. "stop" wacht tot de stack uit is: AMCL en slam_toolbox mogen niet tegelijk
# draaien. ";" en geen "&&": stop van een programma dat al uit staat geeft een foutcode.
START_MAPPING = 'supervisorctl stop hospital-robot; supervisorctl start explore-robot'
STOP_MAPPING = 'supervisorctl stop explore-robot; supervisorctl start hospital-robot'
LOG_FILE = '/tmp/mapping.log'   # uitvoer van de wissel; de stacks loggen in ~/.local/ez-way/log/


def run(cmd):
    # Popen wacht niet: stoppen duurt seconden en mag de ROS-thread van de bridge niet blokkeren.
    subprocess.Popen(cmd, shell=True, stdout=open(LOG_FILE, 'ab'), stderr=subprocess.STDOUT)


class StartMappingInput(MqttInput):
    """Startknop mapping ("1") -> navigatie uit, exploratie aan (supervisor).

    Nog eens drukken terwijl de exploratie draait doet niets: supervisor start hem niet dubbel."""

    topic = 'robot/mapping/start'

    def setup(self, ctx):
        super().setup(ctx)
        self.run = run

    def on_message(self, payload):
        if pressed(payload):
            self.ctx.get_logger().info('HMI: mapping starten')
            self.run(START_MAPPING)


class StopMappingInput(MqttInput):
    """Stopknop mapping ("1") -> exploratie uit, navigatie weer aan (supervisor).

    Zonder exploratie onschuldig: explore-robot staat al uit en hospital-robot draait al."""

    topic = 'robot/mapping/stop'

    def setup(self, ctx):
        super().setup(ctx)
        self.run = run

    def on_message(self, payload):
        if pressed(payload):
            self.ctx.get_logger().info('HMI: mapping stoppen')
            self.ctx.mapping_stop_requested = True    # ExploreStatusOutput: gestopt, niet gecrasht
            self.run(STOP_MAPPING)
