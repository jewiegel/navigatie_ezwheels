#!/usr/bin/env python3
"""Nav2Configurator: zet Nav2 in de stand van een ModeProfile.

  pub     hospital/planner_selector, hospital/controller_selector, hospital/goal_checker_selector
          (std_msgs/String, transient_local)  plugin-namen voor de BT (PlannerSelector e.d.).
          Eigen namen: EZ-Way (amr_manager) publiceert op /planner_selector en
          /controller_selector zijn eigen plugins (Waypoint, RPPFollowPath); die bestaan bij
          ons niet.
  pub     local_costmap/footprint, global_costmap/footprint  (geometry_msgs/Polygon)  de
          footprint van de modus (modes.yaml), per costmap; cart: de rechthoek om robot en kar
  client  <costmap>/<costmap>/set_parameters  inflation_layer.inflation_radius en
          cost_scaling_factor per costmap (modes.yaml)
  client  <costmap>/clear_around_<costmap>  (nav2_msgs/ClearCostmapAroundRobot)  na wisselen
          naar de kar-voetafdruk: wielen die tijdens het inrijden als obstakel zijn gemarkeerd
          wissen; gemaskeerde stralen (+inf) ruimen ze zelf niet op
"""
from geometry_msgs.msg import Point32, Polygon
from nav2_msgs.srv import ClearCostmapAroundRobot
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from mode_manager.application import NavConfigurator
from mode_manager.domain import FootprintType, ModeProfile, Result
from mode_manager.infrastructure.ProfileLoader import COSTMAPS


class Nav2Configurator(NavConfigurator):

    def __init__(self, node: Node, cart_footprint: list[tuple[float, float]]):
        """cart_footprint: hoekpunten voor footprint: cart (beide costmaps)."""
        self._node = node
        self._cart_polygon = _polygon(cart_footprint)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._selectors = {topic: node.create_publisher(String, topic, latched)
                           for topic in ('hospital/planner_selector',
                                         'hospital/controller_selector',
                                         'hospital/goal_checker_selector')}
        self._inflation_clients = [node.create_client(SetParameters, f'{c}/{c}/set_parameters')
                                   for c in COSTMAPS]
        self._clear_clients = [node.create_client(ClearCostmapAroundRobot, f'{c}/clear_around_{c}')
                               for c in COSTMAPS]
        self._clear_timer = None
        self._profile: ModeProfile | None = None
        # Costmaps abonneren 'volatile': een latched bericht missen ze. Daarom opnieuw sturen
        # zodra er een costmap bij komt (opstarten, herstart); niet steeds, want elke nieuwe
        # voetafdruk laat de costmap helemaal opnieuw opblazen (inflation).
        self._footprint_pubs = {c: node.create_publisher(Polygon, f'{c}/footprint', 10)
                                for c in COSTMAPS}
        self._subscribers_seen = dict.fromkeys(COSTMAPS, 0)
        node.create_timer(1.0, self._resend_to_new_costmaps)

    def apply(self, profile: ModeProfile) -> Result:
        self._profile = profile
        for topic, plugin in (('hospital/planner_selector', profile.planner),
                              ('hospital/controller_selector', profile.controller),
                              ('hospital/goal_checker_selector', profile.goal_checker)):
            self._selectors[topic].publish(String(data=plugin))
        for costmap, pub in self._footprint_pubs.items():
            pub.publish(self._footprint(costmap))
        waiting = self._set_inflation()
        if profile.footprint == FootprintType.CART and self._clear_timer is None:
            # Na 0,5 s: dan heeft de costmap alleen nog gemaskeerde scans in zijn buffer.
            self._clear_timer = self._node.create_timer(0.5, self._clear_cart_marks)
        return Result.ok(f'inflation volgt zodra {", ".join(waiting)} er is' if waiting else '')

    def set_cart_footprint(self, cart_footprint: list[tuple[float, float]]):
        """Kar zit anders onder de robot (dock_cart: cart/center); in kar-modus meteen sturen."""
        self._cart_polygon = _polygon(cart_footprint)
        if self._profile is not None and self._profile.footprint == FootprintType.CART:
            for costmap, pub in self._footprint_pubs.items():
                pub.publish(self._footprint(costmap))

    def _footprint(self, costmap: str) -> Polygon:
        if self._profile.footprint == FootprintType.CART:
            return self._cart_polygon
        return _polygon(self._profile.polygons[COSTMAPS.index(costmap)])

    def _set_inflation(self) -> list[str]:
        """Inflation naar de costmaps die er zijn; geeft de namen van de rest."""
        waiting = []
        for client, costmap, (radius, scaling) in zip(self._inflation_clients, COSTMAPS,
                                                      self._profile.inflation):
            request = SetParameters.Request(parameters=[
                Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                                          double_value=value))
                for name, value in (('inflation_layer.inflation_radius', radius),
                                    ('inflation_layer.cost_scaling_factor', scaling))])
            # Costmap nog niet op: _resend_to_new_costmaps zet hem zodra hij er is.
            if client.service_is_ready():
                client.call_async(request)
            else:
                waiting.append(costmap)
        return waiting

    def _clear_cart_marks(self):
        self._node.destroy_timer(self._clear_timer)
        self._clear_timer = None
        # Vierkant om base_link met zijde reset_distance; ruim om de hele voetafdruk plus 10 cm.
        corners = self._cart_polygon.points
        reach = max(max(abs(p.x), abs(p.y)) for p in corners)
        request = ClearCostmapAroundRobot.Request(reset_distance=2 * reach + 0.2)
        for client in self._clear_clients:
            if client.service_is_ready():
                client.call_async(request)
            else:
                self._node.get_logger().warn(f'{client.srv_name} niet bereikbaar: oude '
                                             'wielmarkeringen blijven in de costmap')

    def _resend_to_new_costmaps(self):
        if self._profile is None:
            return
        for costmap, pub in self._footprint_pubs.items():
            count = pub.get_subscription_count()
            if count > self._subscribers_seen[costmap]:
                pub.publish(self._footprint(costmap))
                self._set_inflation()   # herstarte costmap staat weer op de Nav2-params
            self._subscribers_seen[costmap] = count


def _polygon(corners) -> Polygon:
    return Polygon(points=[Point32(x=float(x), y=float(y)) for x, y in corners])
