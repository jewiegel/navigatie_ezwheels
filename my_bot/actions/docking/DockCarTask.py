#!/usr/bin/env python3

import json
import math
import os
import threading
import time

from geometry_msgs.msg import Point, Twist
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from coupler import BOLT_NOT_READY

from . import (
    axis_cmd, bolt_lanes, compose, drive_heading, free_lanes, inverse, measure_cart, points_in_lane,
    rotate_cmd, stable_points, transform)
from ..WaypointTaskServerBase import TaskResult, WaypointTaskServerBase

STAGE_M = 1.0             # daar precies op de as uitlijnen, dan recht naar binnen
# Rest stuurt het rechtdoor naar binnen rijden bij (1 m tot de kar, convergeert in ~0,3 m).
STAGE_TOL_Y, STAGE_TOL_TH = 0.02, math.radians(1.5)
FINAL_TOL_XY, FINAL_TOL_TH = 0.015, math.radians(1.5)
STAGE_ATTEMPTS = 3
CHECK_MARGIN = 0.06       # nameting: zoveel mag de kar van de vorige meting liggen
SCANS = 30                # stilstaand zoveel scans nemen ...
STABLE_FRACTION = 0.3     # ... en alleen punten houden die in 30% ervan terugkomen
SETTLE_S = 0.5            # na stoppen even wachten voor de eerste scan
LANE_MARGIN = 0.02        # m: punten zo dicht bij de robot: waarschuwing; geen zoekbaan voor de bout
LANE_BLOCK_POINTS = 5     # zoveel punten binnen de robotbreedte = obstakel: niet inrijden
MAX_RANGE_M = 3.0
LOOP_S = 0.05
# undock_cart: exact op de opgegeven plek voor het loskoppelen
UNDOCK_TOL_XY, UNDOCK_TOL_TH = 0.01, math.radians(0.5)
UNDOCK_ATTEMPTS = 3
UNDOCK_MAX_OFFSET = 0.5   # m: verder weg heeft Nav2 hem niet bij de plek gebracht
# dock_cart herhaling na "kar niet gevonden": kijkplek op de as van de kar
VIEW_STEP_M, VIEW_MAX_M = 0.5, 2.5   # per herhaling zoveel verder terug, hooguit zover
VIEW_MAX_OFFSET = 1.0                # m: verder van de kijkplek = waypoint klopt niet
# Opzij corrigeren zonder zijwaarts te schuiven (diff-drive): steken, STEEK_M achteruit langs
# de lijn en weer vooruit, beide met koerscorrectie naar de lijn. 0,5 m: 10 cm opzij -> ~5 mm.
STEEK_M = 0.5
STEEK_MAX_Y = 0.10   # verder opzij: eerst recht naar het punt rijden
RELEASE_CHECK_M = 0.10    # undock: zo ver achteruit moet de koppelbout uit de sensor zijn
COUPLER_TIMEOUT_S = 8.0   # coupler/lock antwoordt na de reistijd van de klink (~0,5 s)
# Koppelbout zoeken (_find_bolt): vegen met BOLT_SWEEP_V, erover heen geschoten: kruipend
# (BOLT_SEARCH_V) tot BOLT_HOME_M terug. Niet verder vooruit dan de inrijdiepte: daar tikt de
# robot het koppelstuk al aan.
BOLT_SWEEP_V, BOLT_SEARCH_V, BOLT_HOME_M = 0.05, 0.02, 0.03
BOLT_STABLE_S = 0.3       # CouplerNode sluit pas als de bout 0,2 s stabiel gezien is
# Vergrendelen geweigerd omdat de bout niet stabiel in beeld is: zo vaak en zo lang ertussen
LOCK_ATTEMPTS, LOCK_RETRY_S = 3, 0.5
# Banen opzij, BOLT_LANE_STEP uit elkaar (sensor ~12 mm breed) tot hooguit BOLT_LANE_MAX; banen
# waar de robot niet tussen de wielen past (lidar) vallen af.
BOLT_LANE_STEP, BOLT_LANE_MAX = 0.01, 0.08


class _Abort(Exception):
    pass


def _pose_2d(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    return (t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


class DockCarTask(WaypointTaskServerBase):
    """Rijdt de robot nauwkeurig midden onder de kar.

    params: x, y, yaw = pose van het midden van de robot als hij gedockt is (map-frame):
    midden onder de kar, yaw = rijrichting onder de kar. De robot rijdt erin vanaf de
    kant tegenover yaw.

    1. Het waypoint met deze actie is de startplek: recht voor de kar, met de neus ernaartoe.
       Er wordt niet eerst nog met Nav2 heen gereden: meten gebeurt waar hij staat.
    2. Stilstaan en de kar meten in een ROI rond de opgegeven plek (zie CartRoi): de vrije
       rijbaan, en links en rechts daarvan de voor- en achterwielen; het midden daartussen is
       de middellijn. Vanaf dan geldt de gemeten kar-pose (odom-frame), niet meer AMCL.
    3. Precies op de as van de kar zetten, STAGE_M ervoor, met de juiste richting (opzij
       corrigeren door te steken, zie _drive_to); daar
       opnieuw meten met de punten van beide plekken samen, en zo nodig opnieuw uitlijnen.
    4. Recht naar binnen tot het midden op odometrie; richting bijdraaien. Onder de kar
       ziet de lidar de wielen maar half (rand van het blikveld): daar niet meten.

    Diepte: de lidar ziet alleen de voorkant van de wielen; depth_offset corrigeert dat
    (één keer inmeten).

    Elke meting wordt bewaard in ~/.ros/dock_cart_<tijd>.json (punten, verwachting, uitkomst).

    Herhaling (max_retries in de route) na "kar niet gevonden": eerst naar de kijkplek waar hij
    hoort te staan: op de as van de verwachte kar (params), retry_view voor het kar-midden, met
    de neus recht naar de kar; elke volgende herhaling VIEW_STEP_M verder terug (meer kar in
    beeld). Vanaf daar opnieuw meten. Rijden op odometrie via cmd_vel, ook achteruit: de lidar
    kijkt naar voren, dus achter de robot moet het vrij zijn.
    5. Met klink (use_coupler): bij de start van dock_cart de klink open (stap 1); na het inrijden de koppelbout
       zoeken met de inductieve sensor (_find_bolt): de bout bepaalt de plek. Dan de klink
       vergrendelen (coupler/lock, CouplerNode). Bout niet gevonden: mislukt, en max_retries
       probeert opnieuw. Zonder klink (bv. with_cart): deze stap overslaan.

    Vanaf stap 2 tot het einde staat docking/active op True (signal_manager: alarmlichten).
    Gelukt: cart/set_attached (ModeManagerNode) gaat op True: kar-modus, Nav2 rekent met de kar.
    Dan nog couple_forward (standaard 5 cm) recht vooruit, met de kar mee. Zonder klink wacht hij
    daarna op de operator (operator/confirm, std_srvs/SetBool): false = mislukt. Met klink is de
    sensor de controle: geen operator.
    """

    def __init__(self, node, callback_group=None):
        super().__init__('dock_cart')
        self._node = node
        self._log = node.get_logger()

        def param(name, default):
            return node.declare_parameter(f'dock_cart.{name}', default).value

        # Maten van de kar (standaard de echte kar, ook nagebouwd in de simulatie) en de robot
        # (standaard de gesimuleerde).
        self._cart_half = (param('cart_length', 0.70) / 2, param('cart_width', 0.845) / 2)
        # Midden van de wielpunten ligt zoveel voor het echte midden van de kar (in de
        # rijrichting): de lidar ziet alleen de voorkant van de wielen.
        self._depth_offset = param('depth_offset', 0.055)   # ingemeten in Gazebo (3 proeven)
        self._axle_x = param('axle_x', 0.13)   # wielas t.o.v. base_link: hier draait de robot om
        self._half_width = param('robot_half_width', 0.245)   # buitenkant van de robot
        # base_link eindigt zoveel voorbij het kar-midden (langere robot: verder doorrijden)
        self._extra = param('drive_in_extra', 0.0)
        # base_link gedockt zoveel links (+) / rechts (-) van de kar-as (bout uit het midden)
        self._offset_y = param('dock_offset_y', 0.0)
        # Inductieve sensor t.o.v. base_link in de rijrichting: waar de bout gezocht wordt.
        self._sensor_x = param('sensor_x', 0.0)
        # Na het koppelen nog zoveel recht vooruit (kar vast tegen de koppeling trekken).
        self._couple_forward = param('couple_forward', 0.05)
        # Zo ver mag de kar van de opgegeven plek staan (AMCL-fout + fout in de route).
        self._margin = param('search_margin', 0.25)
        # Herhaling na "kar niet gevonden": kijkplek zover voor het verwachte kar-midden.
        self._retry_view = param('retry_view', 1.5)
        # Klink met sensor (CouplerNode). false: geen klink, alleen cart/set_attached.
        self._use_coupler = param('use_coupler', True)
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, node)
        self._cmd = node.create_publisher(Twist, 'cmd_vel', 10)
        self._docking = node.create_publisher(
            Bool, 'docking/active', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._docking.publish(Bool(data=False))
        self._markers = node.create_publisher(
            MarkerArray, 'dock_cart/markers',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._set_attached = node.create_client(SetBool, 'cart/set_attached',
                                                callback_group=callback_group)
        self._coupler = node.create_client(SetBool, 'coupler/lock', callback_group=callback_group)
        self._bolt = False
        self._bolt_seen = False   # sinds _sweep begon (vangt een kort pulsje)
        node.create_subscription(Bool, 'coupler/bolt_detected', self._on_bolt,
                                 qos_profile_sensor_data, callback_group=callback_group)
        # Gemeten kar-midden t.o.v. base_link bij het koppelen: de bout bepaalt waar de robot onder
        # de kar staat; mode_manager (voetafdruk) en cart_mode (wielfilter) volgen dit.
        self._center_pub = node.create_publisher(
            Point, 'cart/center', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(LaserScan, '/laser_1/scan_filtered', self._on_scan, 10,
                                 callback_group=callback_group)
        self._attached = False
        self._exit = None          # (as-pose bij loskoppelen in odom, afstand): undock bezig
        self._entry = None         # as-pose (odom) waar het inrijden begon; None = niet onder de kar
        self._confirm = None       # threading.Event zolang op de operator gewacht wordt
        self._confirmed = False
        node.create_service(SetBool, 'operator/confirm', self._on_confirm,
                            callback_group=callback_group)
        node.create_subscription(
            Bool, 'cart/attached', lambda m: setattr(self, '_attached', m.data),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=callback_group)
        self._lock = threading.Lock()
        self._scans = None         # lijst tijdens een meting, anders None
        self._cart = None          # gemeten pose van de kar (= doelpose) in odom
        self._evidence = []        # stabiele punten van alle meetplekken van deze poging (odom)
        self._not_found = False    # vorige poging: kar niet gevonden (on_retry: rondkijken)
        self._cancelled = lambda: False

    # ── Actie ─────────────────────────────────────────────────────────────────

    def execute(self, params, feedback, cancelled):
        try:
            target = (float(params['x']), float(params['y']), float(params.get('yaw', 0.0)))
        except (KeyError, TypeError, ValueError):
            return TaskResult(False, 'dock_cart heeft params x, y (en yaw) nodig: kar in map')
        self._cancelled = cancelled
        self._entry = None
        self._not_found = False
        try:
            self._docking.publish(Bool(data=True))
            if self._use_coupler:   # dicht (kar los, stand onbekend) houdt de bout tegen
                feedback('klink openen')
                self._lock_coupler(False)
            feedback('kar zoeken')
            try:
                odom_map = _pose_2d(self._tf.lookup_transform('odom', 'map', Time()))
            except TransformException as e:
                raise _Abort(f'geen map -> odom ({e})')
            self._evidence = []
            self._cart = self._measure(compose(odom_map, target), self._margin)
            for attempt in range(1, STAGE_ATTEMPTS + 1):
                feedback(f'uitlijnen voor de kar (poging {attempt})')
                cart = self._cart   # robot-midden STAGE_M voor de gedockte plek
                self._drive_to(compose(cart, (-STAGE_M, self._offset_y, 0.0)), STAGE_TOL_Y / 2)
                self._cart = cart
                self._cart = self._measure(self._cart, CHECK_MARGIN)
                _, y, th = self._rel(self._axle())
                y -= self._offset_y
                self._log.info(f'Uitgelijnd voor de kar: y={1000 * y:+.1f} mm, '
                               f'hoek={math.degrees(th):+.2f} graden')
                if abs(y) <= STAGE_TOL_Y and abs(th) <= STAGE_TOL_TH:
                    break
            else:
                # Echte robot: meting en regelaar halen de tolerantie niet altijd terwijl hij er
                # goed voor staat. Gewoon inrijden: axis_cmd stuurt onderweg naar de middellijn;
                # de rijbaancontrole hieronder blijft.
                self._log.warn(f'Uitlijnen niet binnen {1000 * STAGE_TOL_Y:.0f} mm / '
                               f'{math.degrees(STAGE_TOL_TH):.1f} graden na {STAGE_ATTEMPTS} '
                               'pogingen; toch inrijden')
            # Vanaf hier is self._cart de rijlijn: dock_offset_y opzij van de kar-as.
            self._cart = compose(self._cart, (0.0, self._offset_y, 0.0))
            # Iets in de rijbaan onder de kar (naar binnen gedraaid wiel, beugel, iets op de
            # vloer)? Direct op de scanpunten, niet op de geschatte wielen.
            # Alleen onder de kar zelf: verder dan de achterkant van de kar komt de robot niet.
            # Tot de achterkant van de kar plus drive_in_extra (daar komt base_link).
            # Stoppen alleen bij een echt obstakel: minstens LANE_BLOCK_POINTS punten binnen de
            # robotbreedte (naar binnen gedraaid wiel). Losse randpunten van wielbeugels of
            # punten in de LANE_MARGIN: alleen waarschuwen (echte robot: wielen ~32 cm uit het
            # midden, robot 27,5 cm, dus weinig speling).
            blocking = points_in_lane(self._evidence, self._cart, self._cart_half[0] + self._extra,
                                      self._half_width)
            if len(blocking) >= LANE_BLOCK_POINTS:
                x, y, _ = self._rel((*blocking[0], 0.0))
                raise _Abort(f'iets in de rijbaan onder de kar ({len(blocking)} scanpunten, '
                             f'o.a. kar-frame x {x:+.2f}, y {y:+.2f}): naar binnen gedraaid '
                             'zwenkwiel? Rechtzetten en opnieuw proberen')
            near = points_in_lane(self._evidence, self._cart, self._cart_half[0] + self._extra,
                                  self._half_width + LANE_MARGIN)
            if near:
                ys = sorted(f'{100 * self._rel((*p, 0.0))[1]:+.1f}' for p in near)
                self._log.warn(f'{len(near)} scanpunt(en) dicht bij de rijbaan (kar-frame y in cm: '
                               f'{", ".join(ys[:8])}); toch inrijden')
            feedback('onder de kar rijden')
            self._entry = self._axle()
            end_x = self._axle_x + self._extra
            if self._use_coupler:
                self._find_bolt(end_x, feedback)   # rijdt zelf in, vegend over de kar
            else:
                self._run(lambda: axis_cmd(self._rel(self._axle()), end_x))
            self._run(lambda: self._rotate_cmd())
            if self._use_coupler:
                self._recover_bolt(feedback)
            x, y, th = self._rel(self._base())
            x -= self._extra
            message = (f'gedockt: afwijking x={1000 * x:+.1f} mm, y={1000 * y:+.1f} mm, '
                       f'hoek={math.degrees(th):+.2f} graden (odometrie t.o.v. de laatste meting)')
            offset = 0.0 if self._use_coupler else math.hypot(x, y)   # met klink: de bout
            if offset > FINAL_TOL_XY or abs(th) > FINAL_TOL_TH:
                raise _Abort('te onnauwkeurig ' + message)
            if self._use_coupler:
                feedback('klink vergrendelen')
                self._lock_coupler(True)
            cart_center = compose(self._cart, (0.0, -self._offset_y, 0.0))   # rijlijn -> kar-as
            cx, cy, _ = compose(inverse(self._base()), cart_center)
            self._center_pub.publish(Point(x=cx, y=cy))
            self._set_cart(True)
            self._log.info(message)
            if self._couple_forward > 0.0:
                feedback(f'gekoppeld: {100 * self._couple_forward:.0f} cm vooruit')
                ahead = self._rel(self._axle())[0] + self._couple_forward
                self._run(lambda: axis_cmd(self._rel(self._axle()), ahead))
            if not self._use_coupler:   # zonder sensor is de operator de enige controle
                self._wait_for_operator(feedback, 'zit de kar goed vast?')
            self._entry = None
            return TaskResult(True, message)
        except _Abort as e:
            self._log.warn(f'dock_cart mislukt: {e}')
            return TaskResult(False, str(e))
        finally:
            self._stop()
            self._docking.publish(Bool(data=False))
            with self._lock:
                self._scans = None
            self._cart = None

    def on_retry(self, params, feedback, cancelled, attempt):
        """Vorige poging mislukt onder de kar (te onnauwkeurig, operator: niet goed): eerst
        recht terug naar de uitlijnplek, STAGE_M voor de kar, waar hij vandaan kwam. Onder de
        kar meet de lidar de wielen maar half. Gekoppeld? Dan eerst toestemming van de operator
        en loskoppelen, zoals bij undock_cart (klink open, bout moet loskomen). Kar niet gevonden: achteruit en rondkijken
        (_look_again). Anders mislukt voor het inrijden: hij staat al voor de kar."""
        if self._entry is None:
            if self._not_found:
                return self._look_again(params, feedback, cancelled, attempt)
            return TaskResult(True, 'staat nog voor de kar')
        self._cancelled = cancelled
        self._cart = self._entry   # frame: x langs de inrijlijn, 0 = uitlijnplek
        try:
            x, y, th = self._rel(self._axle())
            if not (-0.05 <= x <= STAGE_M + self._extra + self._couple_forward + 0.10
                    and abs(y) <= 0.10
                    and abs(th) <= math.radians(10)):
                raise _Abort('robot staat niet meer op de inrijlijn (weggereden?): zet hem '
                             'met de hand voor de kar en start opnieuw')
            self._docking.publish(Bool(data=True))
            if self._use_coupler:   # ook als set_attached mislukte: de klink kan al dicht zijn
                self._lock_coupler(False)
            if self._attached:
                if not self._use_coupler:   # met klink: de bout moet loskomen (_drive_out_cmd)
                    self._wait_for_operator(feedback, 'is de kar los? Dan rijdt de robot '
                                            'achteruit voor een nieuwe poging')
                self._set_cart(False)
                time.sleep(SETTLE_S)
            feedback(f'herhaling {attempt}: terug naar de uitlijnplek voor de kar')
            start_x = self._rel(self._axle())[0]
            if self._bolt:   # de bout moet loskomen, anders rijdt de kar mee
                self._run(lambda: self._drive_out_cmd(0.0, start_x))
            else:   # bout gemist: onderweg kan de sensor er alsnog overheen komen, dat is goed
                self._run(lambda: axis_cmd(self._rel(self._axle()), 0.0))
            self._entry = None
            return TaskResult(True, 'terug op de uitlijnplek')
        except _Abort as e:
            self._log.warn(f'dock_cart herhaling {attempt}: {e}')
            return TaskResult(False, str(e))
        finally:
            self._stop()
            self._docking.publish(Bool(data=False))
            self._cart = None

    def _look_again(self, params, feedback, cancelled, attempt):
        """Kar niet gezien: naar de kijkplek op de as van de verwachte kar (zie klasse-docstring)
        en recht naar de kar kijken."""
        try:
            cart = (float(params['x']), float(params['y']), float(params.get('yaw', 0.0)))
        except (KeyError, TypeError, ValueError):
            return TaskResult(False, 'dock_cart heeft params x, y (en yaw) nodig: kar in map')
        self._cancelled = cancelled
        try:
            try:
                odom_map = _pose_2d(self._tf.lookup_transform('odom', 'map', Time()))
            except TransformException as e:
                raise _Abort(f'geen map -> odom ({e})')
            view = min(self._retry_view + (attempt - 1) * VIEW_STEP_M, VIEW_MAX_M)
            goal = compose(odom_map, compose(cart, (-view, 0.0, 0.0)))   # robot-midden, odom
            x, y, _ = compose(inverse(goal), self._base())
            if math.hypot(x, y) > VIEW_MAX_OFFSET:
                raise _Abort(f'robot staat {math.hypot(x, y):.2f} m van de kijkplek voor de kar '
                             f'(max {VIEW_MAX_OFFSET} m): klopt het waypoint of x, y, yaw?')
            self._docking.publish(Bool(data=True))
            feedback(f'herhaling {attempt}: kar niet gezien, naar de kijkplek {view:.1f} m '
                     'recht voor de kar')
            self._drive_to(goal, STAGE_TOL_Y)
            self._not_found = False
            return TaskResult(True, f'op de kijkplek {view:.1f} m voor de kar, neus naar de kar')
        except _Abort as e:
            self._log.warn(f'dock_cart herhaling {attempt}: {e}')
            return TaskResult(False, str(e))
        finally:
            self._stop()
            self._docking.publish(Bool(data=False))
            self._cart = None

    def undock(self, params, feedback, cancelled):
        """Kar loskoppelen en recht achteruit onder de kar uit rijden (de kar is alleen aan
        de voorkant open). params: x, y, yaw = pose van het midden van de robot (map) waar de
        kar moet blijven staan; distance (m, optioneel): standaard STAGE_M, zoals dock_cart.

        Eerst exact op x, y, yaw (_to_exact): binnen UNDOCK_TOL_XY en UNDOCK_TOL_TH, anders
        mislukt. Dan de klink open (coupler/lock false); zonder klink in plaats daarvan
        toestemming van de operator (operator/confirm; false = mislukt, robot blijft staan). Dan loskoppelen (mode_manager: modus normaal) en
        achteruit. Na RELEASE_CHECK_M achteruit moet de koppelbout uit de sensor zijn; ziet hij
        hem nog, dan rijdt de kar mee: stoppen. Achteruit op odometrie via cmd_vel: de lidar
        kijkt alleen naar voren en de collision_monitor zou de kar-wielen als obstakel zien."""
        try:
            target = (float(params['x']), float(params['y']), float(params['yaw']))
            distance = float(params.get('distance', STAGE_M + self._extra))
        except (KeyError, TypeError, ValueError):
            return TaskResult(False, 'undock_cart heeft params x, y, yaw nodig (midden van de '
                                     'robot in map, waar de kar blijft) en optioneel distance (m)')
        if not 0.0 < distance <= 2.0:
            return TaskResult(False, f'undock_cart: distance {distance} m, moet 0-2 m zijn')
        self._cancelled = cancelled
        try:
            if self._exit is not None and not self._attached and self._on_exit_line():
                # Vorige keer onderbroken (geannuleerd, fout): kar is al los, de robot staat
                # nog (half) onder de kar. Afmaken naar hetzelfde eindpunt.
                self._docking.publish(Bool(data=True))
                self._log.info('undock_cart: onderbroken loskoppeling afmaken')
            else:
                self._exit = None
                if not self._attached:
                    raise _Abort('geen kar gekoppeld (cart/attached is False): niets los te koppelen')
                self._docking.publish(Bool(data=True))
                self._to_exact(target, feedback)
                if self._use_coupler:
                    feedback('klink openen')
                    self._lock_coupler(False)
                else:   # zonder klink moet iemand de kar losmaken
                    self._wait_for_operator(feedback, 'is de kar los? Dan rijdt de robot achteruit')
                feedback('kar loskoppelen')
                self._set_cart(False)
                time.sleep(SETTLE_S)
                # frame: de as van de robot nu, x vooruit; eindpunt distance erachter
                self._exit = (self._axle(), distance)
            feedback('achteruit onder de kar uit rijden')
            self._cart, distance = self._exit
            # Bout-controle vanaf hier: na een onderbroken undock (kar meegesleept, klink daarna
            # open) begint dit stuk met de bout nog boven de sensor.
            start_x = self._rel(self._axle())[0]
            self._run(lambda: self._drive_out_cmd(-distance, start_x))
            self._exit = None
            x, y, _ = self._rel(self._axle())
            message = (f'losgekoppeld en {-x:.2f} m achteruit gereden '
                       f'(opzij {1000 * y:+.1f} mm)')
            self._log.info(message)
            return TaskResult(True, message)
        except _Abort as e:
            self._log.warn(f'undock_cart mislukt: {e}')
            return TaskResult(False, str(e))
        finally:
            self._stop()
            self._docking.publish(Bool(data=False))
            self._cart = None

    def _to_exact(self, target, feedback):
        """Met de kar exact naar target (midden van de robot in map): de wielas recht naar zijn
        punt (vooruit of achteruit, wat minder draaien kost), dan op de plek naar yaw draaien.
        Draaien gaat om de wielas, dus die komt op target + axle_x. Opnieuw tot het binnen
        UNDOCK_TOL_XY / UNDOCK_TOL_TH ligt, anders mislukt. Exact t.o.v. de kaart zoals AMCL
        hem nu schat: vastgezet bij het begin (odom), AMCL-sprongen onderweg tellen niet."""
        try:
            goal = compose(_pose_2d(self._tf.lookup_transform('odom', 'map', Time())), target)
        except TransformException as e:
            raise _Abort(f'geen map -> odom ({e})')
        x, y, th = compose(inverse(goal), self._base())
        if math.hypot(x, y) > UNDOCK_MAX_OFFSET:
            raise _Abort(f'robot staat {math.hypot(x, y):.2f} m van de undock-plek (max '
                         f'{UNDOCK_MAX_OFFSET} m): het waypoint ligt te ver van x, y')
        for attempt in range(1, UNDOCK_ATTEMPTS + 1):
            feedback(f'exact op de undock-plek zetten (poging {attempt})')
            self._drive_to(goal, UNDOCK_TOL_XY / 2)
            x, y, th = compose(inverse(goal), self._base())
            message = (f'undock-plek: afwijking x={1000 * x:+.1f} mm, y={1000 * y:+.1f} mm, '
                       f'hoek={math.degrees(th):+.2f} graden')
            self._log.info(message)
            if math.hypot(x, y) <= UNDOCK_TOL_XY and abs(th) <= UNDOCK_TOL_TH:
                return
        raise _Abort(f'niet exact op de undock-plek na {UNDOCK_ATTEMPTS} pogingen: {message}')

    def _drive_to(self, goal, tol_y):
        """Robot-midden naar goal (odom), zonder kleine zijwaartse stukjes: daar komt een
        diff-drive niet verder mee. Frame: de wielas op het doel (goal + axle_x, daar draait
        hij om), x in de richting van goal.
        1. Meer dan STEEK_MAX_Y opzij: eerst recht naar het punt (vooruit of achteruit).
        2. Op de plek naar de richting van goal draaien.
        3. Nog meer dan tol_y opzij: steken, STEEK_M achteruit langs de lijn (stuurt al naar
           de lijn toe). Dan langs de lijn naar het punt, weer draaien."""
        axle_goal = compose(goal, (self._axle_x, 0.0, 0.0))
        self._cart = axle_goal
        if abs(self._rel(self._axle())[1]) > STEEK_MAX_Y:
            point = axle_goal[:2]
            self._cart = (*point, drive_heading(self._axle(), point))
            self._run(lambda: self._rotate_cmd())
            self._run(lambda: axis_cmd(self._rel(self._axle()), 0.0))
            self._cart = axle_goal
        self._run(lambda: self._rotate_cmd())
        if abs(self._rel(self._axle())[1]) > tol_y:
            self._log.info(f'{100 * self._rel(self._axle())[1]:+.1f} cm naast de lijn: steken')
            self._run(lambda: axis_cmd(self._rel(self._axle()), -STEEK_M))
        self._run(lambda: axis_cmd(self._rel(self._axle()), 0.0))
        self._run(lambda: self._rotate_cmd())

    def _find_bolt(self, end_x, feedback):
        """Koppelbout zoeken met de inductieve sensor, overal waar de sensor onder de kar kan
        komen: van start_x (sensor boven de rand van de kar) tot de inrijdiepte end_x (frame
        self._cart; verder niet: daar tikt de robot het koppelstuk aan). Per baan vooruit vegen
        (_sweep). Eerst de eigen baan, dan banen opzij in stapjes (bolt_lanes: eerst de kant naar
        de as toe; alleen waar de lidar onder de kar ruimte zag voor de robot): achteruit naar
        start_x en intussen naar de nieuwe baan sturen, dan weer vooruit vegen.
        Niet gevonden: mislukt (max_retries probeert opnieuw)."""
        cart = self._cart
        start_x = min(end_x, -self._cart_half[0] + self._axle_x - self._sensor_x)
        self._run(lambda: axis_cmd(self._rel(self._axle()), start_x))
        y0 = self._rel(self._axle())[1]
        # Strenger dan de eigen baan: opzij raakt de robot anders de zwenkwielen en duwt de kar weg.
        lanes = [None] + free_lanes(   # None: de eigen baan
            bolt_lanes(y0, BOLT_LANE_STEP, BOLT_LANE_MAX), self._evidence, cart,
            self._cart_half[0] + self._extra, self._half_width + LANE_MARGIN)
        self._log.info('koppelbout zoeken: banen opzij die passen (cm): '
                       + (', '.join(f'{100 * y:+.0f}' for y in lanes[1:]) or 'geen'))
        try:
            for lane in lanes:
                if lane is None:
                    feedback('koppelbout zoeken in de eigen baan')
                else:
                    feedback(f'koppelbout zoeken {100 * lane:+.0f} cm opzij')
                    self._cart = compose(cart, (0.0, lane, 0.0))
                    self._run(lambda: axis_cmd(self._rel(self._axle()), start_x))
                if self._sweep(end_x):
                    break
        finally:
            self._cart = cart
        if not self._bolt:
            raise _Abort(f'koppelbout niet gevonden (sensor) tussen {100 * (end_x - start_x):.0f} '
                         f'cm voor de inrijdiepte en de inrijdiepte, tot {100 * BOLT_LANE_MAX:.0f} '
                         'cm opzij (voor zover de robot daar tussen de wielen past)')
        time.sleep(BOLT_STABLE_S)
        x, y, _ = self._rel(self._axle())
        self._log.info(f'koppelbout gevonden op {100 * (x - end_x):+.1f} cm voor/achter en '
                       f'{100 * y:+.1f} cm opzij van de inrijdiepte op de rijlijn')

    def _sweep(self, stop_x):
        """Vooruit naar stop_x (BOLT_SWEEP_V) en stoppen zodra de sensor de bout ziet, ook een
        kort pulsje (_bolt_seen). Erover heen geschoten: kruipend terug tot hij hem weer ziet,
        hooguit BOLT_HOME_M. Geeft True als de sensor de bout nu ziet."""
        self._bolt_seen = False
        self._run(lambda: None if self._bolt_seen else axis_cmd(
            self._rel(self._axle()), stop_x, v_max=BOLT_SWEEP_V))
        if not self._bolt_seen:
            return False
        time.sleep(SETTLE_S)   # verse sensorberichten na het stoppen
        self._creep_back_to_bolt()
        return self._bolt

    def _creep_back_to_bolt(self):
        """Kruipend terug tot de sensor de bout ziet, hooguit BOLT_HOME_M."""
        back = self._rel(self._axle())[0] - BOLT_HOME_M
        self._run(lambda: None if self._bolt else axis_cmd(
            self._rel(self._axle()), back, v_max=BOLT_SEARCH_V))

    def _recover_bolt(self, feedback):
        """Na het rechtdraaien: de sensor kan van de bout geschoven zijn. Dan kruipend terug, in
        de baan waar de robot nu staat (niet naar de rijlijn sturen: de bout kan opzij zitten)."""
        time.sleep(BOLT_STABLE_S)   # verse sensorberichten na het draaien
        if self._bolt:
            return
        feedback('koppelbout kwijt na het rechtdraaien: terugzoeken')
        cart = self._cart
        self._cart = compose(cart, (0.0, self._rel(self._axle())[1], 0.0))
        try:
            self._creep_back_to_bolt()
        finally:
            self._cart = cart
        time.sleep(BOLT_STABLE_S)

    def _on_bolt(self, msg):
        self._bolt = msg.data
        self._bolt_seen = self._bolt_seen or msg.data

    def _drive_out_cmd(self, stop_x, start_x):
        """Achteruit naar stop_x (frame self._cart); na RELEASE_CHECK_M (vanaf start_x) moet de
        koppelbout uit de sensor zijn, anders rijdt de kar mee: de servo heeft geen feedback, dit is de enige
        controle dat de klink echt open is."""
        rel = self._rel(self._axle())
        driven = start_x - rel[0]
        if self._use_coupler and driven > RELEASE_CHECK_M and self._bolt:
            raise _Abort(f'koppelbout na {100 * driven:.0f} cm nog in de sensor: de kar rijdt '
                         'mee (klink niet open?). Gestopt')
        return axis_cmd(rel, stop_x)

    def _lock_coupler(self, lock):
        """Klink vergrendelen of openen via CouplerNode; wacht tot hij klaar is. Geweigerd omdat
        de bout niet stabiel in beeld is: tot LOCK_ATTEMPTS keer; elke andere fout: mislukt."""
        what = 'klink vergrendelen' if lock else 'klink openen'
        if not self._coupler.wait_for_service(timeout_sec=2.0):
            raise _Abort(f'{what}: coupler niet bereikbaar (coupler/lock)')
        for attempt in range(1, LOCK_ATTEMPTS + 1):
            response = self._wait(self._coupler.call_async(SetBool.Request(data=lock)),
                                  COUPLER_TIMEOUT_S)
            if (response.success or attempt == LOCK_ATTEMPTS
                    or not response.message.startswith(BOLT_NOT_READY)):
                break
            self._log.info(f'{what}: {response.message}; opnieuw ({attempt}/{LOCK_ATTEMPTS})')
            time.sleep(LOCK_RETRY_S)
        if not response.success:
            raise _Abort(f'{what}: {response.message}')
        self._log.info(f'{what}: {response.message}')

    def _on_exit_line(self):
        """Staat de robot nog op de lijn van de onderbroken loskoppeling? Is hij intussen
        weggereden (met de hand, Nav2), dan niet blind naar het oude punt rijden."""
        start, distance = self._exit
        x, y, th = compose(inverse(start), self._axle())
        return -distance - 0.05 <= x <= 0.05 and abs(y) <= 0.10 and abs(th) <= math.radians(10)

    # ── Stappen ───────────────────────────────────────────────────────────────

    def _wait_for_operator(self, feedback, question):
        """Stilstaan tot de operator antwoordt via operator/confirm (std_srvs/SetBool):
        true = goed, verder; false = niet goed: actie mislukt, de missie stopt."""
        event = threading.Event()
        with self._lock:
            self._confirm = event
        self._log.info(f'Wachten op de operator: {question} Antwoord: ros2 service call '
                       '/operator/confirm std_srvs/srv/SetBool "{data: true}" (false = niet goed)')
        feedback(f'wachten op de operator: {question}')
        try:
            while not event.wait(LOOP_S):
                self._check_cancel()
        finally:
            with self._lock:
                self._confirm = None
        if not self._confirmed:
            raise _Abort(f'operator: niet goed ({question})')

    def _on_confirm(self, request, response):
        with self._lock:
            waiting = self._confirm is not None
            if waiting:
                self._confirmed = request.data
                self._confirm.set()
        response.success = waiting
        response.message = (('goed: verder' if request.data else 'niet goed: missie stopt')
                            if waiting else 'er wordt niet op de operator gewacht')
        return response

    def _set_cart(self, attached):
        """mode_manager: met kar rekent Nav2 met de grote voetafdruk en filtert cart_mode de
        kar-wielen uit de scan; zonder kar weer normaal."""
        what = 'koppelen' if attached else 'loskoppelen'
        if not self._set_attached.wait_for_service(timeout_sec=2.0):
            raise _Abort(f'{what}: mode_manager niet bereikbaar (cart/set_attached)')
        response = self._wait(self._set_attached.call_async(SetBool.Request(data=attached)), 5.0)
        if not response.success:
            raise _Abort(f'{what}: mode_manager weigert: {response.message}')

    def _run(self, command):
        """command() geeft (v, w) of None (klaar); herhalen tot klaar."""
        while True:
            self._check_cancel()
            out = command()
            if out is None:
                self._stop()
                return
            self._publish(*out)
            time.sleep(LOOP_S)

    def _rotate_cmd(self):
        w = rotate_cmd(self._rel(self._axle())[2])
        return None if w is None else (0.0, w)

    # ── Kar meten met de lidar ────────────────────────────────────────────────

    def _measure(self, prior, margin):
        """Stilstaand SCANS scans nemen, de stabiele punten erbij nemen (samen met die van
        eerdere meetplekken) en de kar meten in de ROI: kar plus margin rond prior (odom).
        Geeft de pose van de kar in odom."""
        self._stop()
        time.sleep(SETTLE_S)
        with self._lock:
            self._scans = []
        # ROS-tijd: in een trage simulatie komen de scans in wandtijd veel langzamer binnen.
        clock = self._node.get_clock()
        start, wall = clock.now(), time.monotonic()
        deadline = start + Duration(seconds=10.0)
        while True:
            self._check_cancel()
            with self._lock:
                if len(self._scans) >= SCANS:
                    scans, self._scans = self._scans, None
                    break
            if clock.now() > deadline:
                with self._lock:
                    got = len(self._scans)
                raise _Abort(f'geen lidarscans: {got} van {SCANS} in 10 s ROS-tijd '
                             f'({time.monotonic() - wall:.0f} s wandtijd)')
            time.sleep(LOOP_S)

        per_scan = []
        for scan in scans:
            try:
                sensor = _pose_2d(self._tf.lookup_transform(
                    'odom', scan.header.frame_id, Time.from_msg(scan.header.stamp),
                    timeout=Duration(seconds=0.5)))
            except TransformException as e:
                raise _Abort(f'geen odom -> lidar ({e})')
            points = []
            for i, r in enumerate(scan.ranges):
                if scan.range_min < r < min(scan.range_max, MAX_RANGE_M):
                    a = scan.angle_min + i * scan.angle_increment
                    points.append(transform(sensor, (r * math.cos(a), r * math.sin(a))))
            per_scan.append(points)
        self._evidence += stable_points(per_scan, min_fraction=STABLE_FRACTION)

        result, why = measure_cart(self._evidence, prior, *self._cart_half, margin,
                                   2 * self._half_width, depth_offset=self._depth_offset)
        path = self._save(prior, margin, result)
        self._show(prior, margin, result)
        if result is None:
            self._not_found = True
            raise _Abort(f'kar niet gevonden binnen {100 * margin:.0f} cm van de verwachte plek: '
                         f'{why}. Meting bewaard: {path}')
        pose = result['pose']
        e = compose(inverse(prior), pose)
        self._log.info(
            f"Kar gemeten: punten per wiel {result['counts']}, rijbaan "
            f"{100 * result['lane']:.0f} cm; {100 * e[0]:+.1f}/{100 * e[1]:+.1f} cm, "
            f"{math.degrees(e[2]):+.1f} graden van de verwachting. Meting bewaard: {path}")
        return pose

    def _show(self, prior, margin, result):
        """Markers op dock_cart/markers (odom): ROI (geel), midden van de punten per wiel
        (oranje), gemeten kar (groen)."""
        stamp = self._node.get_clock().now().to_msg()
        markers = [Marker(action=Marker.DELETEALL)]

        def marker(kind, rgb, scale, ns):
            m = Marker(type=kind, ns=ns, id=len(markers))
            m.header.frame_id, m.header.stamp = 'odom', stamp
            m.scale.x = m.scale.y = m.scale.z = scale
            m.color.r, m.color.g, m.color.b, m.color.a = (*rgb, 1.0)
            m.pose.orientation.w = 1.0
            markers.append(m)
            return m

        def outline(pose, hx, hy, rgb, ns):
            m = marker(Marker.LINE_STRIP, rgb, 0.01, ns)
            for x, y in ((hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy), (hx, hy)):
                px, py = transform(pose, (x, y))
                m.points.append(Point(x=px, y=py, z=0.10))

        outline(prior, self._cart_half[0] + margin, self._cart_half[1] + margin,
                (1.0, 0.8, 0.0), 'roi')
        if result is not None:
            m = marker(Marker.SPHERE_LIST, (1.0, 0.4, 0.0), 0.05, 'wielen')
            m.points = [Point(x=x, y=y, z=0.10) for x, y in result['groups']]
            outline(result['pose'], *self._cart_half, (0.0, 0.9, 0.0), 'kar')
        self._markers.publish(MarkerArray(markers=markers))

    def _save(self, prior, margin, result):
        """Punten, verwachting en uitkomst als JSON in ~/.ros, om metingen na te kijken."""
        folder = os.environ.get('ROS_HOME', os.path.expanduser('~/.ros'))
        path = os.path.join(folder, time.strftime('dock_cart_%Y%m%d_%H%M%S.json'))
        try:
            os.makedirs(folder, exist_ok=True)
            with open(path, 'w') as f:
                json.dump({'prior': prior, 'margin': margin, 'points': self._evidence,
                           'cart_half': self._cart_half, 'depth_offset': self._depth_offset,
                           'result': result}, f)
        except OSError as e:
            return f'niet gelukt ({e})'
        return path

    def _on_scan(self, scan: LaserScan):
        with self._lock:
            if self._scans is not None:
                self._scans.append(scan)

    # ── Hulpjes ───────────────────────────────────────────────────────────────

    def _base(self):
        try:
            return _pose_2d(self._tf.lookup_transform('odom', 'base_link', Time()))
        except TransformException as e:
            raise _Abort(f'geen odom -> base_link ({e})')

    def _axle(self):
        return compose(self._base(), (self._axle_x, 0.0, 0.0))

    def _rel(self, pose):
        """pose (odom) uitgedrukt in het kar-frame."""
        return compose(inverse(self._cart), pose)

    def _publish(self, v, w):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self._cmd.publish(msg)

    def _stop(self):
        self._publish(0.0, 0.0)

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


class UndockCarTask(WaypointTaskServerBase):
    """Actie undock_cart: zie DockCarTask.undock (zelfde parameters, cmd_vel en tf)."""

    def __init__(self, dock: DockCarTask):
        super().__init__('undock_cart')
        self._dock = dock

    def execute(self, params, feedback, cancelled):
        return self._dock.undock(params, feedback, cancelled)

    def on_retry(self, params, feedback, cancelled, attempt):
        # execute maakt een onderbroken loskoppeling zelf af (zie DockCarTask.undock).
        return TaskResult(True)
