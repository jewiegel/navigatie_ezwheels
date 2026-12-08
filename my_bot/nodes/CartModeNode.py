#!/usr/bin/env python3
"""CartModeNode: laat Nav2 rekening houden met de gekoppelde kar.

Met kar (na dock_cart):
  - de lidarpunten op de kar (de zwenkwielen) worden uit de scan voor Nav2 gehaald, zodat
    AMCL en de costmaps ze niet als obstakel zien;
  - de voetafdruk van de costmaps wordt de rechthoek om robot en kar.
Zonder kar gaat de scan ongewijzigd door en is de voetafdruk de cirkel van robot_radius.

dock_cart kijkt zelf naar de ongefilterde scan: die moet de wielen juist zien.

Interface:
  sub      /laser_1/scan_filtered    (sensor_msgs/LaserScan)  ruwe lidar
  pub      /laser_1/scan_nav         (sensor_msgs/LaserScan)  voor AMCL en de costmaps
  pub      local_costmap/footprint, global_costmap/footprint  (geometry_msgs/Polygon)
  pub      cart/attached             (std_msgs/Bool, transient_local)
  pub      planner_selector          (std_msgs/String, transient_local)  planner_id voor de BT
  pub      controller_selector       (std_msgs/String, transient_local)  controller_id voor de BT
  pub      goal_checker_selector     (std_msgs/String, transient_local)  goal_checker_id voor de BT
  client   <costmap>/clear_around_<costmap>  (nav2_msgs/ClearCostmapAroundRobot)  bij koppelen:
           wielen die tijdens het inrijden als obstakel zijn gemarkeerd wissen; gemaskeerde
           stralen (+inf) ruimen ze zelf niet op
  client   <costmap>/<costmap>/set_parameters  inflation_layer (beide costmaps): met kar cart_inflation
           (planner en MPPI houden meer afstand), zonder kar inflation
                                     (PlannerSelector): CartPlanner met kar, anders GridBased
  service  cart/set_attached         (std_srvs/SetBool)  dock_cart zet True; loskoppelen
           (nog geen actie): ros2 service call /cart/set_attached std_srvs/srv/SetBool "{data: false}"

Parameters (base_link, meter; standaard de kar en robot uit de simulatie):
  cart_length, cart_width  buitenmaat kar                              (0.70, 0.845)
  cart_center_x            kar-midden t.o.v. base_link = -dock_cart.drive_in_extra (0.0)
  margin                   zover steken gedraaide zwenkwielen buiten de kar uit; voor het
                           wegfilteren van de wielen uit de scan                (0.13)
  footprint_margin         marge om de kar in de voetafdruk voor Nav2 (planner, collision
                           monitor); los van margin, zodat het filter ruim blijft  (0.13)
  robot_radius             straal van de footprint in de Nav2-params, zonder kar (0.22)
  attached                 beginstand: True = start met de kar al gekoppeld  (False)
  inflation                [radius, cost_scaling] costmaps zonder kar, als in de Nav2-params
                                                                        ([0.55, 3.0])
  cart_inflation           [radius, cost_scaling] costmaps met kar         ([1.0, 2.5])
"""
import math
from dataclasses import replace

import rclpy
from geometry_msgs.msg import Point32, Polygon
from nav2_msgs.srv import ClearCostmapAroundRobot
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener

from cart_mode import CartGeometry, circle_footprint, mask_scan

COSTMAPS = ('local_costmap', 'global_costmap')
PLANNER = {True: 'CartPlanner', False: 'GridBased'}   # planner_plugins in de Nav2-params
CONTROLLER = {True: 'CartFollowPath', False: 'FollowPath'}   # controller_plugins; met kar ook achteruit
# goal_checker_plugins; met kar ruimer: een kleine zijwaartse correctie kost een heel manoeuvre
GOAL_CHECKER = {True: 'cart_goal_checker', False: 'general_goal_checker'}


class CartModeNode(Node):

    def __init__(self):
        super().__init__('cart_mode')

        def param(name, default):
            return self.declare_parameter(name, default).value

        self._cart = CartGeometry(param('cart_length', 0.70), param('cart_width', 0.845),
                                  param('cart_center_x', 0.0), param('margin', 0.13))
        self._footprint_cart = replace(self._cart, margin=param('footprint_margin', 0.13))
        self._robot_radius = param('robot_radius', 0.22)
        self._inflation = {False: param('inflation', [0.55, 3.0]),
                           True: param('cart_inflation', [1.0, 2.5])}
        self._inflation_clients = [self.create_client(SetParameters, f'{c}/{c}/set_parameters')
                                   for c in COSTMAPS]
        self._clear_clients = [
            self.create_client(ClearCostmapAroundRobot, f'{c}/clear_around_{c}') for c in COSTMAPS]
        self._clear_timer = None
        self._attached = False
        self._sensor = {}   # frame_id -> pose van de lidar in base_link (vast, één keer opzoeken)

        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._scan_pub = self.create_publisher(LaserScan, '/laser_1/scan_nav', 10)
        self.create_subscription(LaserScan, '/laser_1/scan_filtered', self._on_scan,
                                 qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._attached_pub = self.create_publisher(Bool, 'cart/attached', latched)
        self._planner_pub = self.create_publisher(String, 'planner_selector', latched)
        self._controller_pub = self.create_publisher(String, 'controller_selector', latched)
        self._goal_checker_pub = self.create_publisher(String, 'goal_checker_selector', latched)
        # Costmaps abonneren 'volatile': een latched bericht missen ze. Daarom opnieuw sturen
        # zodra er een costmap bij komt (opstarten, herstart); niet steeds, want elke nieuwe
        # voetafdruk laat de costmap helemaal opnieuw opblazen (inflation).
        self._footprint_pubs = {
            pub: 0 for pub in (self.create_publisher(Polygon, f'{c}/footprint', 10)
                               for c in COSTMAPS)}
        self.create_timer(1.0, self._resend_to_new_costmaps)
        self.create_service(SetBool, 'cart/set_attached', self._on_set_attached)
        self._set_attached(param('attached', False))

    def _on_set_attached(self, req, res):
        self._set_attached(req.data)
        res.success, res.message = True, 'kar gekoppeld' if req.data else 'kar losgekoppeld'
        return res

    def _set_attached(self, attached: bool):
        self._attached = attached
        self._attached_pub.publish(Bool(data=attached))
        self._planner_pub.publish(String(data=PLANNER[attached]))
        self._controller_pub.publish(String(data=CONTROLLER[attached]))
        self._goal_checker_pub.publish(String(data=GOAL_CHECKER[attached]))
        for pub in self._footprint_pubs:
            pub.publish(self._footprint())
        self._set_inflation()
        if attached and self._clear_timer is None:
            # Na 0,5 s: dan heeft de costmap alleen nog gemaskeerde scans in zijn buffer.
            self._clear_timer = self.create_timer(0.5, self._clear_cart_marks)
        self.get_logger().info('Met kar: grote voetafdruk, kar-wielen uit de scan' if attached
                               else 'Zonder kar: voetafdruk robot_radius, scan ongefilterd')

    def _clear_cart_marks(self):
        self.destroy_timer(self._clear_timer)
        self._clear_timer = None
        # Vierkant om base_link met zijde reset_distance; ruim om de hele kar plus 10 cm.
        reach = max(max(abs(x), abs(y)) for x, y in self._cart.footprint(self._robot_radius))
        request = ClearCostmapAroundRobot.Request(reset_distance=2 * reach + 0.2)
        for client in self._clear_clients:
            if client.service_is_ready():
                client.call_async(request)
            else:
                self.get_logger().warn(f'{client.srv_name} niet bereikbaar: oude wielmarkeringen'
                                       ' blijven in de costmap')

    def _footprint(self) -> Polygon:
        corners = (self._footprint_cart.footprint(self._robot_radius) if self._attached
                   else circle_footprint(self._robot_radius))
        return Polygon(points=[Point32(x=float(x), y=float(y)) for x, y in corners])

    def _set_inflation(self):
        radius, scaling = self._inflation[self._attached]
        request = SetParameters.Request(parameters=[
            Parameter(name=name, value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=float(value)))
            for name, value in (('inflation_layer.inflation_radius', radius),
                                ('inflation_layer.cost_scaling_factor', scaling))])
        for client in self._inflation_clients:
            # Costmap nog niet op: _resend_to_new_costmaps zet hem zodra hij er is.
            if client.service_is_ready():
                client.call_async(request)

    def _resend_to_new_costmaps(self):
        for pub, seen in self._footprint_pubs.items():
            count = pub.get_subscription_count()
            if count > seen:
                pub.publish(self._footprint())
                self._set_inflation()   # herstarte costmap staat weer op de Nav2-params
            self._footprint_pubs[pub] = count

    def _on_scan(self, scan: LaserScan):
        if self._attached:
            sensor = self._sensor_pose(scan.header.frame_id)
            if sensor is None:
                # Liever de wielen als obstakel (robot staat stil) dan blind rijden.
                self.get_logger().warn('Geen base_link -> lidar: scan niet gefilterd',
                                       throttle_duration_sec=5.0)
            else:
                scan.ranges = mask_scan(scan.ranges, scan.angle_min, scan.angle_increment,
                                        sensor, self._cart)
        self._scan_pub.publish(scan)

    def _sensor_pose(self, frame_id):
        if frame_id not in self._sensor:
            try:
                tf = self._tf.lookup_transform('base_link', frame_id, Time())
            except TransformException:
                return None
            t, q = tf.transform.translation, tf.transform.rotation
            self._sensor[frame_id] = (
                t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
        return self._sensor[frame_id]


def main():
    rclpy.init()
    node = CartModeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
