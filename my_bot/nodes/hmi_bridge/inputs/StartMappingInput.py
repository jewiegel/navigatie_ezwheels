#!/usr/bin/env python3

import subprocess

from hmi_bridge.inputs.MqttInput import MqttInput, pressed

# explore_robot.launch.py stopt zelf de ziekenhuisstack (supervisor: hospital-robot) en start
# zijn eigen hmi_bridge; die vangt daarna de stopknop op.
START_MAPPING = 'ros2 launch hospital_robot_bringup explore_robot.launch.py'
LOG_FILE = '/tmp/mapping.log'   # uitvoer van exploratie en wissel; tail -f /tmp/mapping.log
# [e]: het patroon matcht niet de eigen shell, die de tekst "[e]xplore..." bevat.
# Wachten tot de exploratie echt uit is: AMCL en slam_toolbox mogen niet tegelijk draaien.
STOP_MAPPING = ('pkill -INT -f "[e]xplore_robot.launch.py"; '
                'while pgrep -f "[e]xplore_robot.launch.py" > /dev/null; do sleep 1; done; '
                'supervisorctl start hospital-robot')


def run(cmd):
    # Popen wacht niet (stoppen duurt seconden); start_new_session: overleeft het stoppen van
    # de stack van deze bridge. Eigen log: stdout van de bridge verdwijnt met zijn stack.
    subprocess.Popen(cmd, shell=True, start_new_session=True,
                     stdout=open(LOG_FILE, 'ab'), stderr=subprocess.STDOUT)


class StartMappingInput(MqttInput):
    """Startknop mapping ("1") -> navigatie uit, exploratie aan.

    Alleen in de ziekenhuisstack (mapping_active False) en maar één keer: deze bridge stopt
    daarna met zijn stack. In de exploratiestack (mapping_active True) doet hij niets."""

    topic = 'robot/mapping/start'

    def setup(self, ctx):
        super().setup(ctx)
        self.armed = not ctx.declare_parameter('mapping_active', False).value
        self.run = run

    def on_message(self, payload):
        if not pressed(payload) or not self.armed:
            return
        self.armed = False
        self.ctx.get_logger().info('HMI: mapping starten')
        self.run(START_MAPPING)


class StopMappingInput(MqttInput):
    """Stopknop mapping ("1") -> exploratie uit, navigatie weer aan.

    Mag in elke stack: zonder exploratie doet pkill niets en draait hospital-robot al."""

    topic = 'robot/mapping/stop'

    def setup(self, ctx):
        super().setup(ctx)
        self.run = run

    def on_message(self, payload):
        if pressed(payload):
            self.ctx.get_logger().info('HMI: mapping stoppen')
            self.run(STOP_MAPPING)
