#!/usr/bin/env python3
"""WaypointTaskNode: biedt de waypoint-acties aan als action servers.

Elke WaypointTaskServerBase krijgt een action server met zijn task_name
(my_bot_interfaces/action/WaypointTask); de mission_manager roept ze aan na het bereiken
van een waypoint (TaskRegistry, zie register_tasks in MissionManagerNode.py).

Interface:
  action  dock_cart  (my_bot_interfaces/action/WaypointTask)  robot midden onder de kar
          gebruikt: navigate_to_pose (Nav2), /laser_1/scan_filtered, tf, pub cmd_vel (rechtstreeks:
          de collision_monitor zou de kar-wielen als obstakel zien)
          pub docking/active (std_msgs/Bool, transient_local): True tijdens het koppelen
          client coupler/lock (std_srvs/SetBool, CouplerNode): klink vergrendelen na het inrijden
          sub coupler/bolt_detected (std_msgs/Bool): bout zoeken; undock_cart: bout moet loskomen
          pub cart/center (geometry_msgs/Point, transient_local): gemeten kar-midden t.o.v.
              base_link bij het koppelen (mode_manager en cart_mode volgen dit)
          client cart/set_attached (std_srvs/SetBool, ModeManagerNode): True na gelukt docken
          pub dock_cart/markers (visualization_msgs/MarkerArray, odom): ROI, midden van de
              punten per wiel en gemeten kar, voor RViz/Foxglove. Elke meting: ~/.ros/dock_cart_*.json
  action  undock_cart  (idem)  exact op params x, y, yaw (robot-midden, map; 1 cm, 0,5 graden),
          dan (zonder klink: na toestemming van de operator) kar loskoppelen (cart/set_attached False) en recht achteruit eronder uit (standaard 1 m, params
          distance); alleen als cart/attached True is
  service operator/confirm (std_srvs/SetBool), alleen zonder klink: de robot staat stil tot de operator antwoordt,
          na dock_cart (kar zit vast?) en vóór het achteruitrijden bij undock_cart (kar los?):
          true = goed, verder; false = actie mislukt

Parameters (dock_cart.*, standaard de echte kar, die ook in de simulatie staat):
  cart_length, cart_width  buitenmaat van de kar (ROI)                       (0.70, 0.845)
  search_margin       ROI tot zover buiten de kar (AMCL-fout)                 (0.25)
  depth_offset        zoveel ligt het echte kar-midden verder dan het midden van de
                      wielpunten (lidar ziet alleen de voorkant van de wielen) (0.055)
  axle_x              wielas van de robot t.o.v. base_link (draaipunt)        (0.13)
  drive_in_extra      zoveel rijdt base_link voorbij het kar-midden door       (0.0)
  couple_forward      na het koppelen nog zoveel recht vooruit, met de kar mee (0.05)
  robot_half_width    halve breedte van de robot (rijbaan: minstens 2x dit vrij) (0.245)
  retry_view          herhaling na "kar niet gevonden": kijkplek op de as, zover voor het
                      verwachte kar-midden (+0.5 m per volgende herhaling)     (1.5)
  use_coupler         klink vergrendelen/openen via coupler/lock; false = geen klink (True)
  sensor_x            inductieve sensor t.o.v. base_link, + = vooruit: koppelbout zoeken (0.0)
"""
import json

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from actions.docking.DockCarTask import DockCarTask, UndockCarTask
from my_bot_interfaces.action import WaypointTask


class WaypointTaskNode(Node):

    def __init__(self):
        super().__init__('waypoint_tasks')
        # Reentrant: een actie wacht op scans, tf en Nav2 terwijl hij zelf nog loopt.
        cb = ReentrantCallbackGroup()
        dock = DockCarTask(self, cb)
        tasks = [dock, UndockCarTask(dock)]
        self._servers = [
            ActionServer(self, WaypointTask, task.task_name,
                         execute_callback=lambda handle, task=task: self._execute(task, handle),
                         cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
            for task in tasks]
        self.get_logger().info(f'Acties: {", ".join(t.task_name for t in tasks)}')

    def _execute(self, task, handle):
        try:
            params = json.loads(handle.request.params_json or '{}')
        except json.JSONDecodeError as e:
            handle.abort()
            return WaypointTask.Result(success=False, message=f'params geen geldige JSON: {e}')
        attempt = handle.request.attempt
        self.get_logger().info(f'{task.task_name} gestart {params}'
                               + (f' (herhaling {attempt})' if attempt else ''))
        result = task.run(
            params, lambda status: handle.publish_feedback(WaypointTask.Feedback(status=status)),
            lambda: handle.is_cancel_requested, attempt)
        if handle.is_cancel_requested:
            handle.canceled()
        elif result.success:
            handle.succeed()
        else:
            handle.abort()
        return WaypointTask.Result(success=result.success, message=result.message)


def main():
    rclpy.init()
    node = WaypointTaskNode()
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
