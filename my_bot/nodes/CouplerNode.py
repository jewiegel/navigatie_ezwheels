#!/usr/bin/env python3
"""CouplerNode: koppelt de kar met de klink. De stappen staan in coupler/Coupler.py; deze node
is alleen de ROS-kant. Draait hetzelfde in de simulatie en op de robot.

Hardware-interface (micro-ROS op de microcontroller; in de simulatie SimCouplerHardwareNode).
Alleen std_msgs, zodat de firmware geen eigen berichten nodig heeft:
  sub  coupler/bolt_detected  (std_msgs/Bool, best effort)  inductieve sensor, ~20 Hz, ook als
       hartslag: blijft hij hw_timeout_s weg, dan is de microcontroller weg
  pub  coupler/servo_angle    (std_msgs/Float32)  servostand in graden (0-180). Elke 0,2 s
       herhaald (gemiste berichten, herstart van de microcontroller). Bij het opstarten van
       deze node niets: stand onbekend, de klink mag niet vanzelf opengaan met een kar eraan.
       De firmware zet de klink wél open (open_deg) bij het opstarten van de ESP zelf.

Voor de rest van de robot:
  service  coupler/lock   (std_srvs/SetBool)  true = vergrendelen, false = ontgrendelen.
           Antwoordt pas als de klink klaar is (~0,5 s); success=False met de reden als het
           niet kan of mislukt. Al vergrendeld / al open: success=True.
  pub      coupler/state  (std_msgs/String, transient_local)  onbekend, open, sluiten,
           vergrendeld, openen of fout (met reden: 'fout: ...')

  client   cart/set_attached (std_srvs/SetBool, ModeManagerNode): false als de bout bij een
           dichte klink bolt_lost_s (5 s) weg is: de kar is los, de robot rijdt weer zonder kar.

Parameters: open_deg (0), closed_deg (90), s_per_60deg (0.18, worst case), travel_margin (1.5),
bolt_stable_s (0.2), hw_timeout_s (0.5), bolt_lost_s (5.0). Zie CouplerConfig.
"""
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import SetBool

from coupler import Coupler, CouplerConfig, CouplerState

UPDATE_S = 0.05
REPEAT_S = 0.2


class CouplerNode(Node):

    def __init__(self):
        super().__init__('coupler')
        defaults = CouplerConfig()
        self._cfg = CouplerConfig(**{
            name: float(self.declare_parameter(name, getattr(defaults, name)).value)
            for name in ('open_deg', 'closed_deg', 's_per_60deg', 'travel_margin',
                         'bolt_stable_s', 'hw_timeout_s', 'bolt_lost_s')})
        self._coupler = Coupler(self._cfg)
        self._lock = threading.Lock()
        self._last_state = None
        cb = ReentrantCallbackGroup()

        self._servo = self.create_publisher(Float32, 'coupler/servo_angle', 10)
        self._state = self.create_publisher(
            String, 'coupler/state', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # Best effort: past bij zowel een best-effort als een reliable micro-ROS-publisher.
        self.create_subscription(Bool, 'coupler/bolt_detected', self._on_bolt,
                                 qos_profile_sensor_data, callback_group=cb)
        self.create_service(SetBool, 'coupler/lock', self._on_lock, callback_group=cb)
        self._set_attached = self.create_client(SetBool, 'cart/set_attached', callback_group=cb)
        self.create_timer(UPDATE_S, self._update, callback_group=cb)
        self.create_timer(REPEAT_S, self._repeat_servo, callback_group=cb)
        self._publish_state()
        self.get_logger().info(
            f'Klink: open {self._cfg.open_deg:.0f} graden, dicht {self._cfg.closed_deg:.0f} graden; '
            'stand onbekend tot de eerste opdracht')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_bolt(self, msg: Bool):
        with self._lock:
            was = self._coupler.bolt
            self._coupler.on_bolt(msg.data, self._now())
        if msg.data != was:
            self.get_logger().info(f'Koppelbout {"gedetecteerd" if msg.data else "weg"}')

    def _update(self):
        with self._lock:
            was = self._coupler.state
            event = self._coupler.update(self._now())
            lost = was is CouplerState.VERGRENDELD and self._coupler.state is CouplerState.FOUT
        if lost:   # alleen door een weggevallen bout: kar los, Nav2 weer zonder kar
            if self._set_attached.service_is_ready():
                self._set_attached.call_async(SetBool.Request(data=False))
            else:
                self.get_logger().error('kar los, maar mode_manager niet bereikbaar '
                                        '(cart/set_attached): modus staat nog op kar')
        if event:
            # Elke ernst op een eigen regel: rclpy weigert wisselende ernst per aanroepplek.
            if self._coupler.state is CouplerState.FOUT:
                self.get_logger().error(event)
            else:
                self.get_logger().info(event)
        self._publish_state()

    def _repeat_servo(self):
        with self._lock:
            deg = self._coupler.servo_deg
        if deg is not None:
            self._servo.publish(Float32(data=float(deg)))

    def _publish_state(self):
        with self._lock:
            state, reason = self._coupler.state, self._coupler.reason
        text = f'fout: {reason}' if state is CouplerState.FOUT else state.value
        if text != self._last_state:
            self._last_state = text
            self._state.publish(String(data=text))

    def _on_lock(self, request, response):
        what = 'vergrendelen' if request.data else 'ontgrendelen'
        with self._lock:
            now = self._now()
            started, message = (self._coupler.request_lock if request.data
                                else self._coupler.request_unlock)(now)
            deg = self._coupler.servo_deg
        if not started:
            response.success = message in ('al vergrendeld', 'al open')
            response.message = message
            self._log_result(response.success, f'{what}: {message}')
            return response
        self.get_logger().info(f'{what}: servo naar {deg:.0f} graden')
        self._servo.publish(Float32(data=float(deg)))
        self._publish_state()
        # Wachten op de afloop. Wandtijd als vangnet: travel + hartslag-timeout + ruim.
        limit = time.monotonic() + 3.0 * self._cfg.travel_s(0, 180) + 2 * self._cfg.hw_timeout_s + 2.0
        result = None
        while result is None and time.monotonic() < limit:
            time.sleep(UPDATE_S)
            with self._lock:
                result = self._coupler.take_result()
        response.success, response.message = result or (False, f'{what}: time-out')
        self._log_result(response.success, f'{what}: {response.message}')
        return response

    def _log_result(self, success, text):
        if success:
            self.get_logger().info(text)
        else:
            self.get_logger().warn(text)


def main():
    rclpy.init()
    node = CouplerNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
