#!/usr/bin/env python3
"""SimCouplerHardwareNode (alleen simulatie): doet wat de microcontroller met de inductieve
sensor en de servo in het echt doet, met dezelfde topics als de micro-ROS-firmware. De
CouplerNode merkt geen verschil. Logica in coupler/SimHardware.py.

  - Sensor: echte posities uit Gazebo (OdometryPublisher op robot en kar): True als het
    sensorpunt op de robot binnen detect_radius van de koppelbout ligt.
  - Servo: draait met s_per_60deg naar coupler/servo_angle.
  - Klink: grijpt de bout als hij dicht gaat met de bout erboven. Dan koppelt hij de kar in
    Gazebo (DetachableJoint, gazebo_control.xacro): de robot neemt de kar mee. Open = los.
    De DetachableJoint koppelt bij het opstarten vanzelf; deze node maakt dat ongedaan.

Interface:
  sub  coupler/servo_angle    (std_msgs/Float32)   van CouplerNode
  pub  coupler/bolt_detected  (std_msgs/Bool, best effort, 20 Hz)
  sub  /model/my_bot/odometry, /model/kar/odometry  (nav_msgs/Odometry, wereld; ros_gz_bridge)
  sub  /kar/state             (std_msgs/String)  'attached' / 'detached'
  pub  /kar/attach, /kar/detach  (std_msgs/Empty)
  pub  coupler/sim/servo_deg  (std_msgs/Float32)  gesimuleerde servostand, om mee te kijken
       (de echte servo heeft geen feedback: niet gebruiken in de logica)
  pub  coupler/sim/markers    (visualization_msgs/MarkerArray, map, 2 Hz)  koppelbout (rood;
       groen als de sensor hem ziet) en sensor (blauw), om mee te kijken in Foxglove/RViz

Parameters: open_deg (0), closed_deg (90), s_per_60deg (0.16), latch_tol_deg (10),
sensor_x/sensor_y (0, 0: t.o.v. base_link), bolt_x/bolt_y (0, 0: t.o.v. het kar-midden),
detect_radius (0.02 m). Zie SimHardwareConfig.

Fouten nabootsen (tijdens het draaien te zetten), parameter fault:
  ''            normaal
  servo_vast    servo negeert commando's (klink blijft staan; zonder feedback merkt de
                CouplerNode dat niet: undock_cart moet het zien aan de bout)
  sensor_uit    sensor geeft altijd False (kabelbreuk)
  sensor_aan    sensor geeft altijd True (vastgeplakt / metaal ervoor)
  mcu_weg       geen sensorberichten meer (microcontroller hangt of USB los)
Voorbeeld: ros2 param set /sim_coupler_hardware fault servo_vast
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Bool, Empty, Float32, String
from visualization_msgs.msg import Marker, MarkerArray

from coupler import SimHardware, SimHardwareConfig
from coupler.SimHardware import _point

RATE_HZ = 20.0
RESEND_S = 1.0
FAULTS = {'', 'servo_vast', 'sensor_uit', 'sensor_aan', 'mcu_weg'}


def _pose(msg: Odometry):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class SimCouplerHardwareNode(Node):

    def __init__(self):
        super().__init__('sim_coupler_hardware')

        def param(name, default):
            return float(self.declare_parameter(name, default).value)

        d = SimHardwareConfig()
        self._hw = SimHardware(SimHardwareConfig(
            open_deg=param('open_deg', d.open_deg), closed_deg=param('closed_deg', d.closed_deg),
            s_per_60deg=param('s_per_60deg', d.s_per_60deg),
            latch_tol_deg=param('latch_tol_deg', d.latch_tol_deg),
            sensor_xy=(param('sensor_x', 0.0), param('sensor_y', 0.0)),
            bolt_xy=(param('bolt_x', 0.0), param('bolt_y', 0.0)),
            detect_radius=param('detect_radius', d.detect_radius)))
        self._robot = self._cart = None
        self._actual = None      # Gazebo: kar gekoppeld? None = nog niets gehoord
        self._last_sent = None   # (gewenst, tijd) van het laatste attach/detach
        self._bolt = None
        self._fault = ''
        self.declare_parameter('fault', '')
        self.add_on_set_parameters_callback(self._on_params)

        self._bolt_pub = self.create_publisher(Bool, 'coupler/bolt_detected', qos_profile_sensor_data)
        self._angle_pub = self.create_publisher(Float32, 'coupler/sim/servo_deg', 10)
        self._attach = self.create_publisher(Empty, '/kar/attach', 10)
        self._detach = self.create_publisher(Empty, '/kar/detach', 10)
        self.create_subscription(Float32, 'coupler/servo_angle', self._on_servo, 10)
        self.create_subscription(Odometry, '/model/my_bot/odometry',
                                 lambda m: setattr(self, '_robot', _pose(m)), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/model/kar/odometry',
                                 lambda m: setattr(self, '_cart', _pose(m)), qos_profile_sensor_data)
        self.create_subscription(String, '/kar/state', self._on_state, 10)
        self._dt = 1.0 / RATE_HZ
        self.create_timer(self._dt, self._tick)
        self._markers = self.create_publisher(MarkerArray, 'coupler/sim/markers', 1)
        self.create_timer(0.5, self._show)

    def _on_params(self, params):
        for p in params:
            if p.name == 'fault':
                if p.value not in FAULTS:
                    return SetParametersResult(
                        successful=False, reason=f'fault moet een van {sorted(FAULTS)} zijn')
                self._fault = p.value
                self.get_logger().warn(f'Fout nagebootst: {p.value or "geen (normaal)"}')
        return SetParametersResult(successful=True)

    def _on_servo(self, msg: Float32):
        if self._fault != 'servo_vast':
            self._hw.command(msg.data)

    def _on_state(self, msg: String):
        self._actual = msg.data == 'attached'
        self.get_logger().info(f'Kar in Gazebo: {msg.data}')

    def _tick(self):
        self._hw.step(self._dt)
        bolt = self._hw.bolt_detected(self._robot, self._cart)
        if bolt != self._bolt and self._robot is not None and self._cart is not None:
            self._bolt = bolt
            self.get_logger().info(f'Sensor: koppelbout {"gedetecteerd" if bolt else "weg"}')
        wanted = self._hw.update_latch(bolt)
        sensor = {'sensor_uit': False, 'sensor_aan': True}.get(self._fault, bolt)
        if self._fault != 'mcu_weg':
            self._bolt_pub.publish(Bool(data=sensor))
        self._angle_pub.publish(Float32(data=float(self._hw.angle)))
        self._sync(wanted)

    def _show(self):
        """Bout en sensor in map (Gazebo-wereld = map in de simulatie). De bout iets groter
        dan echt (detect_radius), anders is hij niet te zien."""
        if self._robot is None or self._cart is None:
            return
        cfg = self._hw.cfg
        found = bool(self._bolt)
        items = [('bout', _point(self._cart, cfg.bolt_xy), 0.32, max(0.02, 2 * cfg.detect_radius),
                  (0.1, 0.9, 0.1) if found else (0.9, 0.1, 0.1)),
                 ('sensor', _point(self._robot, cfg.sensor_xy), 0.30, 0.012, (0.1, 0.3, 1.0))]
        out = MarkerArray()
        for i, (ns, (x, y), z, size, (r, g, b)) in enumerate(items):
            m = Marker(ns=ns, id=i, type=Marker.SPHERE, action=Marker.ADD)
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = size
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 1.0
            out.markers.append(m)
        self._markers.publish(out)

    def _sync(self, wanted):
        """Gazebo bijsturen tot de koppeling gelijk is aan de klink. Zolang de stand onbekend is
        of afwijkt: opnieuw sturen, hooguit elke RESEND_S."""
        if self._actual == wanted:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._last_sent and self._last_sent[0] == wanted and now - self._last_sent[1] < RESEND_S:
            return
        self._last_sent = (wanted, now)
        (self._attach if wanted else self._detach).publish(Empty())
        if wanted:
            self.get_logger().info('Klink dicht om de bout: kar vast')


def main():
    rclpy.init()
    node = SimCouplerHardwareNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
