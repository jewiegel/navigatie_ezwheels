#!/usr/bin/env python3
"""CartModeNode: haalt de gekoppelde kar uit de scan voor Nav2.

Met kar (cart/attached True, van de mode_manager na dock_cart) worden de lidarpunten op de kar
(de zwenkwielen) uit de scan voor Nav2 gehaald, zodat AMCL en de costmaps ze niet als obstakel
zien. Zonder kar gaat de scan ongewijzigd door. Voetafdruk, planner, controller en inflation
met of zonder kar: ModeManagerNode (modes.yaml).

Altijd: de scan voor Nav2 wordt bijgeknipt tot de kijkhoek fov_deg (rond de kijkrichting van de
lidar). De veiligheid van EZ-Way (guard zones) en dock_cart houden de volle hoek.

dock_cart kijkt zelf naar de ongefilterde scan: die moet de wielen juist zien.

Interface:
  sub      /laser_1/scan_filtered    (sensor_msgs/LaserScan)  ruwe lidar
  sub      cart/attached             (std_msgs/Bool, transient_local)  van ModeManagerNode
  sub      cart/center               (geometry_msgs/Point, transient_local)  van dock_cart:
                                     gemeten kar-midden t.o.v. base_link; vervangt cart_center_x/y
  pub      /laser_1/scan_nav         (sensor_msgs/LaserScan)  voor AMCL en de costmaps

Parameters (base_link, meter; standaard de kar uit de simulatie):
  cart_length, cart_width  buitenmaat kar                              (0.70, 0.845)
  cart_center_x            kar-midden t.o.v. base_link = -dock_cart.drive_in_extra (0.0)
  cart_center_y            idem opzij = -dock_cart.dock_offset_y (0.0)
  margin                   zover steken gedraaide zwenkwielen buiten de kar uit  (0.13)
  fov_deg                  kijkhoek van de scan voor Nav2, graden          (360 = niet knippen)
"""
import dataclasses
import math

import rclpy
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from cart_mode import CartGeometry, fov_slice, mask_scan


class CartModeNode(Node):

    def __init__(self):
        super().__init__('cart_mode')

        def param(name, default):
            return self.declare_parameter(name, default).value

        self._cart = CartGeometry(param('cart_length', 0.70), param('cart_width', 0.845),
                                  param('cart_center_x', 0.0), param('margin', 0.13),
                                  center_y=param('cart_center_y', 0.0))
        self._fov = math.radians(param('fov_deg', 360.0))
        self._attached = False
        self._sensor = {}   # frame_id -> pose van de lidar in base_link (vast, één keer opzoeken)

        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._scan_pub = self.create_publisher(LaserScan, '/laser_1/scan_nav', 10)
        self.create_subscription(LaserScan, '/laser_1/scan_filtered', self._on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(
            Bool, 'cart/attached', self._on_attached,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(
            Point, 'cart/center',
            lambda m: setattr(self, '_cart', dataclasses.replace(
                self._cart, center_x=m.x, center_y=m.y)),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _on_attached(self, msg: Bool):
        if msg.data != self._attached:
            self.get_logger().info('Met kar: kar-wielen uit de scan' if msg.data
                                   else 'Zonder kar: scan ongefilterd')
        self._attached = msg.data

    def _on_scan(self, scan: LaserScan):
        i0, i1 = fov_slice(scan.angle_min, scan.angle_increment, len(scan.ranges), self._fov)
        if (i0, i1) != (0, len(scan.ranges)):
            scan.ranges = scan.ranges[i0:i1]
            if len(scan.intensities):
                scan.intensities = scan.intensities[i0:i1]
            scan.angle_min += i0 * scan.angle_increment
            scan.angle_max = scan.angle_min + (i1 - i0 - 1) * scan.angle_increment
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
