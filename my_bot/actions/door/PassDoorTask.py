#!/usr/bin/env python3

import math
import threading
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from ..docking import axis_cmd, compose, inverse, point_cmd, points_in_lane, rotate_cmd, \
    stable_points, transform, wrap
from ..WaypointTaskServerBase import TaskResult, WaypointTaskServerBase
from .DoorGap import find_door

APPROACH_M = 1.6     # Nav2 brengt base_link zover voor het deurmidden
# Daar hoeft hij niet precies te staan (de deur wordt gemeten): zo dichtbij is genoeg. Met kar
# kost de laatste decimeters zijwaarts anders een heel manoeuvre dat de controller niet haalt.
APPROACH_TOL_XY, APPROACH_TOL_TH = 0.5, math.radians(25)
STAGE_M = 1.1        # daar op de as van de deur zetten, opnieuw meten, dan rechtdoor
CLEARANCE = 0.03     # m: minstens zoveel vrij per kant naast de voetafdruk
SCANS = 20
STABLE_FRACTION = 0.3
SETTLE_S = 0.5
MAX_RANGE_M = 3.5
V_MAX = 0.12
NAV_TIMEOUT_S = 180.0
LOOP_S = 0.05


class _Abort(Exception):
    pass


def _pose_2d(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    return (t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


class PassDoorTask(WaypointTaskServerBase):
    """Rijdt recht door het midden van een smalle deur (met kar: weinig speling).

    params: x, y, yaw = midden van de deuropening (map), yaw = rijrichting erdoor;
    through = zover voorbij het deurmidden stopt base_link (standaard 1.0 m).

    1. Nav2 naar APPROACH_M voor de deur (grof: AMCL zit er decimeters naast); binnen
       APPROACH_TOL is genoeg.
    2. Stilstaan, de posten meten in de scan (DoorGap): midden en richting van de opening.
       Te smal voor de voetafdruk plus CLEARANCE: afbreken. Vanaf hier odometrie, geen AMCL.
    3. STAGE_M voor de deur op de as zetten en recht draaien; opnieuw meten (dichterbij).
    4. Iets in de doorgang (mens, kar)? Afbreken. Anders rechtdoor tot through, op de as.

    De scan is /laser_1/scan_nav: met kar zijn de kar-wielen eruit (CartModeNode). De breedte
    van de voetafdruk komt uit de parameter pass_door.half_width (met kar: halve kar-breedte).
    """

    def __init__(self, node, callback_group=None):
        super().__init__('pass_door')
        self._node = node
        self._log = node.get_logger()
        # shortcut: vaste breedte (kar); zonder kar is de deur dan strenger dan nodig.
        # Ophalen uit cart/attached + CartGeometry als ook zonder kar smalle deuren nodig zijn.
        self._half_width = node.declare_parameter('pass_door.half_width', 0.5525).value
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, node)
        self._cmd = node.create_publisher(Twist, 'cmd_vel', 10)
        self._nav = ActionClient(node, NavigateToPose, 'navigate_to_pose',
                                 callback_group=callback_group)
        node.create_subscription(LaserScan, '/laser_1/scan_nav', self._on_scan, 10,
                                 callback_group=callback_group)
        self._lock = threading.Lock()
        self._scans = None
        self._door = None          # gemeten deur-frame in odom
        self._cancelled = lambda: False

    def execute(self, params, feedback, cancelled):
        try:
            target = (float(params['x']), float(params['y']), float(params.get('yaw', 0.0)))
            through = float(params.get('through', 1.0))
        except (KeyError, TypeError, ValueError):
            return TaskResult(False, 'pass_door heeft params x, y (en yaw) nodig: deurmidden in map')
        self._cancelled = cancelled
        try:
            feedback('naar de deur')
            self._navigate(compose(target, (-APPROACH_M, 0.0, 0.0)))
            try:
                odom_map = _pose_2d(self._tf.lookup_transform('odom', 'map', Time()))
            except TransformException as e:
                raise _Abort(f'geen map -> odom ({e})')
            feedback('deur meten')
            evidence = []
            self._door = self._measure(compose(odom_map, target), evidence)
            feedback('uitlijnen voor de deur')
            self._run(lambda: point_cmd(self._base(), transform(self._door, (-STAGE_M, 0.0))))
            self._run(lambda: self._rotate_cmd())
            self._door = self._measure(self._door, evidence)
            # Rijbaan van de uitlijnplek tot through, zo breed als de voetafdruk.
            lane = compose(self._door, ((through - STAGE_M) / 2, 0.0, 0.0))
            blocking = points_in_lane(evidence, lane, (through + STAGE_M) / 2, self._half_width)
            if blocking:
                raise _Abort(f'{len(blocking)} scanpunten in de doorgang: iets staat in de deur')
            feedback('door de deur')
            self._run(lambda: axis_cmd(self._rel(self._base()), through, v_max=V_MAX))
            _, y, th = self._rel(self._base())
            message = (f'door de deur: {1000 * y:+.0f} mm van de as, '
                       f'{math.degrees(th):+.1f} graden')
            self._log.info(message)
            return TaskResult(True, message)
        except _Abort as e:
            self._log.warn(f'pass_door mislukt: {e}')
            return TaskResult(False, str(e))
        finally:
            self._stop()
            with self._lock:
                self._scans = None
            self._door = None

    # ── Meten ─────────────────────────────────────────────────────────────────

    def _measure(self, prior, evidence):
        """Stilstaand SCANS scans; stabiele punten bij evidence (odom); deur zoeken rond prior."""
        self._stop()
        time.sleep(SETTLE_S)
        with self._lock:
            self._scans = []
        deadline = time.monotonic() + 10.0
        while True:
            self._check_cancel()
            with self._lock:
                if len(self._scans) >= SCANS:
                    scans, self._scans = self._scans, None
                    break
            if time.monotonic() > deadline:
                raise _Abort('geen lidarscans')
            time.sleep(LOOP_S)
        per_scan = []
        for scan in scans:
            try:
                sensor = _pose_2d(self._tf.lookup_transform(
                    'odom', scan.header.frame_id, Time.from_msg(scan.header.stamp),
                    timeout=Duration(seconds=0.5)))
            except TransformException as e:
                raise _Abort(f'geen odom -> lidar ({e})')
            per_scan.append([
                transform(sensor, (r * math.cos(scan.angle_min + i * scan.angle_increment),
                                   r * math.sin(scan.angle_min + i * scan.angle_increment)))
                for i, r in enumerate(scan.ranges)
                if scan.range_min < r < min(scan.range_max, MAX_RANGE_M)])
        evidence += stable_points(per_scan, min_fraction=STABLE_FRACTION)
        door, width, why = find_door(evidence, prior, 2 * (self._half_width + CLEARANCE))
        if door is None:
            raise _Abort(f'deur niet gevonden: {why}')
        e = compose(inverse(prior), door)
        self._log.info(f'Deur gemeten: {100 * width:.0f} cm breed, {100 * e[1]:+.1f} cm opzij, '
                       f'{math.degrees(e[2]):+.1f} graden van de verwachting')
        return door

    def _on_scan(self, scan: LaserScan):
        with self._lock:
            if self._scans is not None:
                self._scans.append(scan)

    # ── Rijden ────────────────────────────────────────────────────────────────

    def _navigate(self, pose):
        if not self._nav.wait_for_server(timeout_sec=5.0):
            raise _Abort('Nav2 navigate_to_pose niet beschikbaar')
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = pose[0], pose[1]
        goal.pose.pose.orientation.z = math.sin(pose[2] / 2)
        goal.pose.pose.orientation.w = math.cos(pose[2] / 2)
        handle = self._wait(self._nav.send_goal_async(goal), 10.0)
        if not handle.accepted:
            raise _Abort('Nav2 weigert het doel voor de deur')
        result = handle.get_result_async()
        deadline = time.monotonic() + NAV_TIMEOUT_S
        while not result.done():
            try:
                self._check_cancel()
                if time.monotonic() > deadline:
                    raise _Abort('time-out')
            except _Abort:
                handle.cancel_goal_async()
                raise
            if self._near(pose):
                handle.cancel_goal_async()
                return
            time.sleep(LOOP_S)
        if result.result().status != GoalStatus.STATUS_SUCCEEDED and not self._near(pose):
            raise _Abort(f'Nav2 kwam niet voor de deur (status {result.result().status})')

    def _near(self, pose):
        try:
            x, y, th = _pose_2d(self._tf.lookup_transform('map', 'base_link', Time()))
        except TransformException:
            return False
        return (math.hypot(x - pose[0], y - pose[1]) <= APPROACH_TOL_XY
                and abs(wrap(th - pose[2])) <= APPROACH_TOL_TH)

    def _run(self, command):
        """command() geeft (v, w) of None (klaar); herhalen tot klaar."""
        while True:
            self._check_cancel()
            out = command()
            if out is None:
                self._stop()
                return
            msg = Twist()
            msg.linear.x, msg.angular.z = float(out[0]), float(out[1])
            self._cmd.publish(msg)
            time.sleep(LOOP_S)

    def _rotate_cmd(self):
        w = rotate_cmd(self._rel(self._base())[2], tol=math.radians(1.0))
        return None if w is None else (0.0, w)

    def _base(self):
        try:
            return _pose_2d(self._tf.lookup_transform('odom', 'base_link', Time()))
        except TransformException as e:
            raise _Abort(f'geen odom -> base_link ({e})')

    def _rel(self, pose):
        return compose(inverse(self._door), pose)

    def _stop(self):
        self._cmd.publish(Twist())

    def _check_cancel(self):
        if self._cancelled():
            raise _Abort('geannuleerd')

    def _wait(self, future, timeout):
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        deadline = time.monotonic() + timeout
        while not done.wait(LOOP_S):
            self._check_cancel()
            if time.monotonic() > deadline:
                raise _Abort('time-out')
        return future.result()
