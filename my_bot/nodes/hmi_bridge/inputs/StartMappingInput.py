#!/usr/bin/env python3

import subprocess

from hmi_bridge.inputs.MqttInput import MqttInput

# explore_robot.launch.py stopt zelf de ziekenhuisstack (supervisor: hospital-robot) en start
# zijn eigen hmi_bridge; die vangt daarna de "0" op.
START_MAPPING = 'ros2 launch hospital_robot_bringup explore_robot.launch.py'
LOG_FILE = '/tmp/mapping.log'   # uitvoer van exploratie en wissel; tail -f /tmp/mapping.log
# [e]: het patroon matcht niet de eigen shell, die de tekst "[e]xplore..." bevat.
# Wachten tot de exploratie echt uit is: AMCL en slam_toolbox mogen niet tegelijk draaien.
STOP_MAPPING = ('pkill -INT -f "[e]xplore_robot.launch.py"; '
                'while pgrep -f "[e]xplore_robot.launch.py" > /dev/null; do sleep 1; done; '
                'supervisorctl start hospital-robot')


class StartMappingInput(MqttInput):
    """Mapping-register van de HMI: "1" = navigatie uit, exploratie aan; "0" = andersom.

    Alleen een verandering telt (de HMI kan het register herhalen). De beginwaarde is de stack
    waarin deze bridge draait (parameter mapping_active): ziekenhuisstack "0", exploratie "1".
    Op de robot draait deze bridge in de ziekenhuisstack én in de exploratiestack; de
    commando's draaien in een eigen sessie, zodat ze het stoppen van die stacks overleven."""

    topic = 'robot/mapping'

    def setup(self, ctx):
        super().setup(ctx)
        self.state = b'1' if ctx.declare_parameter('mapping_active', False).value else b'0'
        # Popen wacht niet (stoppen duurt seconden); start_new_session: los van deze bridge.
        # Eigen log: de stdout van deze bridge verdwijnt als zijn stack stopt (anders SIGPIPE).
        self.run = lambda cmd: subprocess.Popen(
            cmd, shell=True, start_new_session=True,
            stdout=open(LOG_FILE, 'ab'), stderr=subprocess.STDOUT)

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
