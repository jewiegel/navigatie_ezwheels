#!/usr/bin/env python3
"""Koppelscenario in Gazebo: doorloopt de koppelstappen en controleert elke stap.

Eerst starten:  ros2 launch hospital_robot_bringup koppel_sim.launch.py
Dan, in een tweede shell (container):
  python3 /ros2_ws/src/navigatie_ezwheels/test/koppel_scenario.py          normaal verloop
  python3 /ros2_ws/src/navigatie_ezwheels/test/koppel_scenario.py fouten   sensor kapot, servo
                                                                            hangt, microcontroller weg
Elke run begint met de robot voor de kar: start koppel_sim.launch.py daarvoor opnieuw.

Normaal: onder de kar rijden (dock_cart) -> bout gedetecteerd -> servo dicht -> kar rijdt mee
-> servo open (undock_cart) -> kar los en blijft staan.

Speelt zelf mode_manager (cart/set_attached + cart/attached) en de operator (operator/confirm).
Exitcode 0 = alle controles OK.
"""
import json
import math
import sys
import threading
import time

import rclpy
from my_bot_interfaces.action import WaypointTask
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Twist, Vector3
from std_srvs.srv import SetBool

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Scenario(Node):
    def __init__(self):
        super().__init__('koppel_scenario', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.bolt = None
        self.state = None
        self.kar = None
        self.robot = None
        self.gz = None
        self.create_subscription(Bool, 'coupler/bolt_detected', lambda m: setattr(self, 'bolt', m.data), qos_profile_sensor_data)
        self.create_subscription(String, 'coupler/state', lambda m: setattr(self, 'state', m.data), LATCHED)
        self.create_subscription(String, '/kar/state', lambda m: setattr(self, 'gz', m.data), 10)
        self.create_subscription(Odometry, '/model/kar/odometry', lambda m: setattr(self, 'kar', self._xy(m)), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/model/my_bot/odometry', lambda m: setattr(self, 'robot', self._xy(m)), qos_profile_sensor_data)
        self.attached_pub = self.create_publisher(Bool, 'cart/attached', LATCHED)
        self.attached_pub.publish(Bool(data=False))
        self.create_service(SetBool, 'cart/set_attached', self._set_attached)
        self.lock = self.create_client(SetBool, 'coupler/lock')
        self.confirm = self.create_client(SetBool, 'operator/confirm')
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.dock = ActionClient(self, WaypointTask, 'dock_cart')
        self.undock = ActionClient(self, WaypointTask, 'undock_cart')

    @staticmethod
    def _xy(m):
        return (m.pose.pose.position.x, m.pose.pose.position.y)

    def _set_attached(self, req, res):
        self.attached_pub.publish(Bool(data=req.data))
        res.success, res.message = True, 'stub mode_manager'
        return res


def call(client, data, timeout=15.0):
    assert client.wait_for_service(timeout_sec=10.0), client.srv_name
    fut = client.call_async(SetBool.Request(data=data))
    t = time.monotonic()
    while not fut.done() and time.monotonic() - t < timeout:
        time.sleep(0.05)
    return fut.result()


def run_action(node, client, params, timeout=180.0):
    assert client.wait_for_server(timeout_sec=20.0)
    steps = []

    def on_feedback(fb):
        status = fb.feedback.status
        steps.append(status)
        print(f'    feedback: {status}', flush=True)
        if status.startswith('wachten op de operator'):
            threading.Thread(target=lambda: print('    operator:', call(node.confirm, True).message, flush=True)).start()

    goal = client.send_goal_async(WaypointTask.Goal(params_json=json.dumps(params)), feedback_callback=on_feedback)
    while not goal.done():
        time.sleep(0.05)
    result = goal.result().get_result_async()
    t = time.monotonic()
    while not result.done() and time.monotonic() - t < timeout:
        time.sleep(0.1)
    return result.result().result, steps


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def set_fault(value):
    import subprocess
    out = subprocess.run(['ros2', 'param', 'set', '/sim_coupler_hardware', 'fault', value],
                         capture_output=True, text=True).stdout.strip()
    print(f'    fout nagebootst: {value or "geen"} ({out})', flush=True)


def faults(node, check):
    print('\n== sensor kapot: dock_cart moet stoppen bij vergrendelen ==', flush=True)
    set_fault('sensor_uit')
    time.sleep(0.5)
    res, steps = run_action(node, node.dock, {'x': 6.0, 'y': 6.6, 'yaw': 0.0})
    check('dock_cart mislukt', not res.success, f'({res.message})')
    check('reden: bout niet gedetecteerd', 'niet gedetecteerd' in res.message)
    check('kar niet vast in Gazebo', node.gz != 'attached', f'({node.gz})')

    print('\n== sensor weer goed: met de hand vergrendelen ==', flush=True)
    set_fault('')
    time.sleep(0.5)
    r = call(node.lock, True)
    check('vergrendeld', r.success, f'({r.message})')
    node.attached_pub.publish(Bool(data=True))    # mode_manager-stub: gekoppeld
    time.sleep(1.0)
    check('kar vast in Gazebo', node.gz == 'attached', f'({node.gz})')

    print('\n== servo hangt: undock_cart moet zien dat de kar meerijdt ==', flush=True)
    set_fault('servo_vast')
    kar0 = node.kar
    res, steps = run_action(node, node.undock, {})
    check('undock_cart mislukt', not res.success, f'({res.message})')
    check('reden: kar rijdt mee', 'rijdt' in res.message and 'mee' in res.message)
    moved = dist(node.kar, kar0)
    check('gestopt na ~10 cm (niet de hele meter)', 0.05 < moved < 0.25, f'(kar {100 * moved:.0f} cm meegesleept)')

    print('\n== servo weer goed, operator opent de klink, undock_cart hervatten ==', flush=True)
    set_fault('')
    r = call(node.lock, False)
    check('klink open', r.success, f'({r.message})')
    time.sleep(1.0)
    check('kar los in Gazebo', node.gz == 'detached', f'({node.gz})')
    kar1 = node.kar
    res, steps = run_action(node, node.undock, {})
    check('undock_cart hervat en gelukt', res.success, f'({res.message})')
    check('kar bleef staan', dist(node.kar, kar1) < 0.02, f'({100 * dist(node.kar, kar1):.1f} cm)')
    check('bout niet meer gezien', node.bolt is False)

    print('\n== microcontroller weg: vergrendelen geweigerd ==', flush=True)
    set_fault('mcu_weg')
    time.sleep(1.0)
    r = call(node.lock, True)
    check('geweigerd', not r.success and 'niet bereikbaar' in r.message, f'({r.message})')
    set_fault('')


def main():
    rclpy.init()
    node = Scenario()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    ok = []

    def check(name, cond, detail=''):
        ok.append(cond)
        print(f'[{"OK" if cond else "FOUT"}] {name} {detail}', flush=True)

    t = time.monotonic()
    while (node.kar is None or node.robot is None or node.bolt is None or node.state is None) and time.monotonic() - t < 60:
        time.sleep(0.2)
    check('topics', node.kar is not None and node.bolt is not None, f'state={node.state}')
    time.sleep(2.0)
    # /kar/state komt eenmalig bij het opstarten (niet latched): None = geen wijziging sindsdien.
    check('start: kar los in Gazebo', node.gz in (None, 'detached'), f'({node.gz})')
    check('start: geen bout gezien (robot voor de kar)', node.bolt is False)

    r = call(node.lock, True)
    check('vergrendelen zonder bout geweigerd', not r.success, f'({r.message})')
    if 'fouten' in sys.argv:
        faults(node, check)
        print(f'\n{sum(ok)}/{len(ok)} controles OK', flush=True)
        rclpy.try_shutdown()
        sys.exit(0 if all(ok) else 1)

    print('\n== dock_cart ==', flush=True)
    res, steps = run_action(node, node.dock, {'x': 6.0, 'y': 6.6, 'yaw': 0.0})
    check('dock_cart gelukt', res.success, f'({res.message})')
    check('stap "klink vergrendelen" doorlopen', 'klink vergrendelen' in steps)
    check('bout gedetecteerd', node.bolt is True)
    check('klink vergrendeld', node.state == 'vergrendeld', f'({node.state})')
    time.sleep(1.0)
    check('kar vast in Gazebo', node.gz == 'attached', f'({node.gz})')

    print('\n== kar rijdt mee: 0,4 m vooruit ==', flush=True)
    kar0, robot0 = node.kar, node.robot
    for _ in range(int(2.0 / 0.05)):
        node.cmd.publish(Twist(linear=Vector3(x=0.2)))
        time.sleep(0.05)
    node.cmd.publish(Twist())
    time.sleep(1.5)
    moved_r, moved_k = dist(node.robot, robot0), dist(node.kar, kar0)
    check('robot reed', moved_r > 0.2, f'({moved_r:.2f} m)')
    check('kar reed mee', abs(moved_k - moved_r) < 0.03, f'(kar {moved_k:.2f} m)')
    check('bout nog steeds gedetecteerd', node.bolt is True)
    check('klink nog vergrendeld', node.state == 'vergrendeld', f'({node.state})')

    print('\n== undock_cart ==', flush=True)
    kar1 = node.kar
    res, steps = run_action(node, node.undock, {})
    check('undock_cart gelukt', res.success, f'({res.message})')
    check('klink open', node.state == 'open', f'({node.state})')
    time.sleep(1.0)
    check('kar los in Gazebo', node.gz == 'detached', f'({node.gz})')
    check('kar bleef staan', dist(node.kar, kar1) < 0.02, f'({100 * dist(node.kar, kar1):.1f} cm)')
    check('bout niet meer gezien', node.bolt is False)
    check('robot onder de kar uit', dist(node.robot, node.kar) > 0.8, f'({dist(node.robot, node.kar):.2f} m)')

    print(f'\n{sum(ok)}/{len(ok)} controles OK', flush=True)
    rclpy.try_shutdown()
    sys.exit(0 if all(ok) else 1)


if __name__ == '__main__':
    main()
