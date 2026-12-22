# Simulatie

De ziekenhuisrobot in Gazebo met Nav2, de eigen behavior tree en de eigen nodes.
Alles draait in de **ROS 2 Iron Docker container**. Voor de echte robot: zie
[startup.md](startup.md).

## 1. Container en bouwen

```bash
~/ros2_docker/start.sh          # start de container, of opent een extra shell erin
cd /ros2_ws && colcon build && source install/setup.bash
```

- `~/ros2_ws` van de host is `/ros2_ws` in de container. Bouw altijd in de container
  (`build/` en `install/` zijn van root).
- Image opnieuw bouwen na een wijziging in `~/ros2_docker/Dockerfile`:
  `docker build -t mijn_ros2_iron ~/ros2_docker`. Losse `apt install`s zijn weg na
  een herstart van de container.
- colcon leest de pakketpaden uit `/ros2_ws/colcon_defaults.yaml`; bouw en test dus
  vanuit `/ros2_ws`.
- Na het verwijderen of hernoemen van bestanden: schoon bouwen
  (`rm -rf build install log && colcon build`). colcon haalt niets weg uit `install/`.

### Met meer mensen op hetzelfde netwerk

De container draait met `--net=host`. Zonder afscheiding zien ROS 2 (standaard
`ROS_DOMAIN_ID` 0) en Gazebo elkaar over het hele netwerk: je collega komt in jouw
simulatie terecht, nodes met dezelfde naam lopen door elkaar en twee `/clock`s geven
`Detected jump back in time`. Zet daarom in `~/ros2_docker/start.sh`, bij `docker run` én
`docker exec`, een eigen domein en Gazebo-partitie:

```bash
ISOLATIE=(-e ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-11} -e IGN_PARTITION=${USER}_$(hostname))
docker exec -it "${ISOLATIE[@]}" ...      # en "${ISOLATIE[@]}" in docker run
```

- Ieder een **ander** nummer (0–101), bv. 11 en 12. Spreek ze af in het team.
- Geldt voor elke nieuwe terminal via `start.sh`; oude terminals eerst sluiten.
- Echte robot: daar juist het domein van de EZ-Way-software, zie [startup.md](startup.md):
  `ROS_DOMAIN_ID=<id> ~/ros2_docker/start.sh`.
- Controleren: `ros2 node list | sort | uniq -d` geeft niets, en `ros2 node list` toont
  alleen je eigen nodes.

| Pakket | Inhoud |
|---|---|
| `my_bot` | robotmodel, wereld, Nav2-config, eigen Python-nodes |
| `my_bot_interfaces` | `Turn`, `StartRoute`, `GetRoute`, `SaveRoute` |
| `hospital_robot_bt_nodes` | BT-plugins in C++ (`GetNextWaypoint`, `PopWaypoint`, `PublishBlocked`, `IsPathBlocked`) |
| `hospital_robot_navigation` | behavior tree-sjablonen |
| `hospital_robot_bringup` | `sim.launch.py`, `robot.launch.py`, `config/timing.yaml` |

## 2. Simulatie starten

```bash
ros2 launch hospital_robot_bringup sim.launch.py
```

Start Gazebo, RViz, foxglove_bridge (`ws://localhost:8765`), AMCL, Nav2 met de
ziekenhuisbomen en de eigen nodes. Klaar als de log
`lifecycle_manager_navigation: Managed nodes are active` toont (± 15 s). De robot
staat op (0, 0); dat is ook de beginpositie van AMCL.

Wisselen van wereld gaat met één argument; kaart en startpose volgen vanzelf:

| Wereld | Commando | Kaart (AMCL) | Start |
|---|---|---|---|
| Kale ziekenhuiswereld (standaard) | `ros2 launch hospital_robot_bringup sim.launch.py` | `maps/ziekenhuis.yaml` | (0, 0) |
| Groot AWS-ziekenhuis | `... sim.launch.py world:=hospital_aws.sdf` | `maps/hospital_aws.yaml` | (−0.01, 12.47) |
| AWS met lopende mensen | `... sim.launch.py world:=hospital_aws_people.sdf` | `maps/hospital_aws.yaml` | (−0.01, 12.47) |

Eigen startplek: `... sim.launch.py x:=3.0 y:=-0.8 yaw:=1.57` (meter, radialen, in
kaartcoördinaten = Gazebo-wereld). Gazebo zet de robot daar neer en AMCL begint op dezelfde
pose; de launch meldt `Robot en AMCL beginnen op [...]`.
Een andere kaart: `map:=/ros2_ws/maps/<naam>.yaml`. De routes (`config/routes.yaml`)
horen bij de kale wereld; in het AWS-ziekenhuis kloppen die coördinaten niet.

| Argument | Standaard |
|---|---|
| `map` | `/ros2_ws/maps/ziekenhuis.yaml` |
| `routes_file` | `/ros2_ws/src/navigatie_ezwheels/config/routes.yaml` (in git, geen build nodig) |
| `timing_file` | `share/hospital_robot_bringup/config/timing.yaml` |
| `foxglove` | `true` |
| `gui` | `true`; `false` = Gazebo zonder venster (scheelt ~70% van een core; meekijken via RViz of Foxglove) |

De lidar zit in de simulatie op wielhoogte (16,5 cm, blikveld ±100°), zoals op de echte
robot. De simulatie gebruikt dezelfde topics als de robot (`/laser_1/scan_filtered`, `/odom`,
`/cmd_vel`). `config/nav2_params.yaml` (simulatie) en `nav2_params_robot.yaml`
verschillen alleen in `inflation_radius` (0,55 / 0,80 m), `base_frame_id` en
`use_sim_time`.

## 3. Rijden

**Route op naam** (MissionManager):

```bash
ros2 service call /start_route my_bot_interfaces/srv/StartRoute "{route_name: gang_b}"
ros2 service call /cancel_mission std_srvs/srv/Trigger
ros2 topic echo /mission_status       # IDLE, DRIVING, EXECUTING_TASKS, ARRIVED, WAITING_OPERATOR (+ route)
```

Na `ARRIVED` kan direct een nieuwe route; na `WAITING_OPERATOR` eerst `cancel_mission`.

**Vanuit RViz:** **2D Goal Pose** (één doel), of het Nav2-paneel → **Waypoint / Nav
Through Poses Mode** → waypoints klikken → **Start Nav Through Poses**. Gebruik niet
**Start Waypoint Following**: dan ziet de turn_detector bochten bij waypoints niet.

**Met de hand:** `ros2 run teleop_twist_keyboard teleop_twist_keyboard`, of een
Xbox-controller (X ingedrukt houden):
`ros2 launch teleop_twist_joy teleop-launch.py joy_config:=xbox`. Niet tegelijk met
een Nav2-doel.

### Wat de behavior tree doet

- Rijdt **waypoint voor waypoint**: plannen naar het volgende waypoint, rijden tot het
  bereikt is (0,25 m en 0,25 rad), naar de yaw van het waypoint draaien, door.
- **Blokkade** (geen pad, of `progress_timeout_s` lang geen 0,5 m voortgang): eerst
  `blockade_grace_s` stilstaan (met kar daarna 0,3 m recht terug, waar hij vandaan kwam:
  MPPI kan een keerpunt niet volgen) en opnieuw proberen (2x); lukt het dan nog niet:
  `navigation/blocked` → `true`, dan steeds costmaps wissen (behalve rond de robot),
  `blockade_wait_s` wachten en opnieuw plannen. Lukt dat: `navigation/blocked` →
  `false` en verder. De robot **geeft nooit op**; alleen `cancel_mission` stopt hem.
- Tijden in `hospital_robot_bringup/config/timing.yaml` (`blockade_grace_s` 3 s, de andere twee 10 s).

## 4. Routes maken

Routes staan in het `routes_file` en worden bij elke aanvraag opnieuw gelezen.

1. **Klikken:** elke pose op `/route_draft/add_pose` (frame `map`) wordt een waypoint:
   klik = plek, slepen = rijrichting. Foxglove: 3D-panel → **Publish → Pose** op
   `/route_draft/add_pose`. RViz: **Tool Properties → 2D Goal Pose → Topic** tijdelijk
   op `/route_draft/add_pose` (daarna terug op `/goal_pose`). De concept-route staat op
   `/route_draft/poses`.
2. **Corrigeren en opslaan:**
   ```bash
   ros2 service call /route_draft/undo  std_srvs/srv/Trigger
   ros2 service call /route_draft/clear std_srvs/srv/Trigger
   ros2 service call /route_draft/save  my_bot_interfaces/srv/SaveRoute "{name: gang_c}"   # overwrite: true om te vervangen
   ```
3. **Bekijken:** `ros2 service call /get_route my_bot_interfaces/srv/GetRoute "{name: gang_c}"`
   (ook als pijlen op `/route_preview`).

- **Acties op een waypoint** (optioneel): na aankomst voert de mission_manager ze na
  elkaar uit (`EXECUTING_TASKS`), daarna rijdt de robot verder. Mislukt een actie (ook na
  `max_retries` extra pogingen, standaard 1), dan stopt de missie in `WAITING_OPERATOR`
  (gevarenlichten, toeter); verder met `cancel_mission` en de route opnieuw starten. Bij een
  herhaling roept een eigen actie eerst `on_retry()` aan (verplicht in elke `WaypointTaskServerBase`):
  `dock_cart` rijdt dan eerst terug naar de uitlijnplek voor de kar (gekoppeld: eerst toestemming
  van de operator en loskoppelen); had hij de kar niet gevonden, dan rijdt hij naar de plek
  waar hij hoort te staan: op de as van de verwachte kar (`params`), `retry_view` (1,5 m) voor
  het kar-midden, neus recht naar de kar; elke volgende herhaling 0,5 m verder terug (tot
  2,5 m). Staat hij meer dan 1 m van die plek, dan mislukt het (klopt het waypoint?). Zie route `acties_demo`:
  ```yaml
  - name: keerpunt
    x: 3.19
    y: 0.21
    yaw: 3.14
    actions:
    - {type: wait, params: {seconds: 3}}
    - {type: spin, params: {angle: 6.283}, max_retries: 0}
  ```
  Beschikbaar: `wait` en `spin` (Nav2 behavior_server), `dock_cart` en `undock_cart` (zie hieronder).
  Nieuwe actie: een klasse op `WaypointTaskServerBase` in `my_bot/actions/`, toevoegen
  aan `tasks` in `my_bot/nodes/WaypointTaskNode.py` en de naam aan de lijst in
  `register_tasks()` in `my_bot/nodes/mission_manager/MissionManagerNode.py`. De route gaat in stukken
  naar Nav2, elk stuk eindigt op een waypoint met acties: daar stopt de robot.
- **`dock_cart`** rijdt de robot nauwkeurig midden onder de kar. `params: {x, y, yaw}` is
  het midden van de kar in `map` (±10 cm en ±5° is genoeg), `yaw` de rijrichting van de
  robot eronder (hij rijdt erin vanaf de andere kant). Het waypoint met `dock_cart` is de
  startplek: recht voor de kar (1-2 m), met de neus ernaartoe; vanaf daar rijdt hij niet eerst
  nog ergens heen. Daar staat hij stil en meet de kar in een ROI (`CartRoi.py`), zonder
  wielherkenning: de buitenmaat van de kar plus `search_margin` (25 cm) rond de opgegeven
  plek; alles daarbuiten (stoelen, banken, muren) telt niet mee. In de ROI zoekt hij de vrije
  rijbaan (minstens de robotbreedte); links en rechts daarvan het voor- en achterwiel (elk
  hooguit 22 cm lang, gemeten vanaf de binnenkant: een muur vlak achter de kar telt zo niet
  mee). Het midden tussen de vier groepjes punten is de middellijn; de diepte krijgt er
  `depth_offset` bij (de lidar ziet alleen de voorkant van de wielen). Daarna nog twee keer
  meten met een krappe ROI rond de uitkomst. Dan lijnt hij uit, 1 m voor de kar, meet opnieuw
  en rijdt recht naar binnen. Daar vergrendelt hij de klink (zie **Klink** hieronder): alleen
  als de sensor de koppelbout ziet, anders mislukt `dock_cart`. Daarna rijdt hij nog
  `couple_forward` (5 cm) recht vooruit, met de kar mee. Gevarenlichten staan aan vanaf het
  meten tot het einde.
  - Nauwkeurigheid in Gazebo (3 proeven, AMCL 6-8 cm ernaast): ~1 cm diepte, ~6 mm opzij,
    < 0,5 graden. Echte opname: herhaalbaar binnen ~6 mm en 0,7 graden.
  - Staan de wielen anders gedraaid (kar verschoven), dan schuift het midden mee: tot ~3 cm
    als alle vier dwars dezelfde kant op staan.
  - Liggen er scanpunten in de rijbaan onder de kar (naar binnen gedraaid wiel, tape, iets
    op de vloer), dan rijdt hij er niet in en meldt hij waar.
  - Niets vlak naast de wielen laten staan (binnen ~15 cm): dat telt mee als wiel. Is een
    wiel nauwelijks zichtbaar, dan meldt hij "geen voor- en achterwiel te onderscheiden".
  - Meekijken: RViz/Foxglove, MarkerArray `/dock_cart/markers` (frame `odom`). Geel: de ROI;
    oranje: midden van de punten per wiel; groen: de gemeten kar. Elke meting staat in
    `~/.ros/dock_cart_<datum>_<tijd>.json` (om na te kijken).
  - Resultaat in de log van `waypoint_tasks`. In de simulatie staat de kar vast op
    (6,0; 6,6), zie route `kar_docken`. Los proberen:
  ```bash
  ros2 action send_goal /dock_cart my_bot_interfaces/action/WaypointTask \
    '{params_json: "{\"x\": 6.0, \"y\": 6.6, \"yaw\": 0.0}"}' --feedback
  ```
  - Echte kar/robot: parameters van `waypoint_tasks` in `robot.launch.py`
    (`dock_cart.cart_length`, `cart_width`, `search_margin`, `depth_offset`, `axle_x`,
    `robot_half_width`, zie `WaypointTaskNode.py`). `depth_offset` één keer inmeten: staat
    de robot na het docken X cm te kort voor het kar-midden, tel X/100 erbij op.
  - Na het docken niet draaien onder de kar: zet (nog) geen waypoint na `dock_cart`.
- **Bevestigen door de operator, alleen zonder klink** (met klink is de koppelbout-sensor de
  controle): na `dock_cart` (kar zit vast?) en bij `undock_cart` vóór het
  achteruitrijden (kar los?) blijft de robot stilstaan (gevarenlichten aan) tot iemand antwoordt:
  ```bash
  ros2 service call /operator/confirm std_srvs/srv/SetBool "{data: true}"    # goed: verder
  ros2 service call /operator/confirm std_srvs/srv/SetBool "{data: false}"   # niet goed: missie stopt
  ```
  Bij `false` stopt de missie in `WAITING_OPERATOR`. Er is geen timeout: hij wacht tot er
  geantwoord wordt (of `cancel_mission`).
- **`undock_cart`** zet de robot eerst exact op `params: {x, y, yaw}` (midden van de robot in
  `map`, waar de kar moet blijven): binnen 1 cm en 0,5°, tot 3 pogingen, anders mislukt.
  Exact ten opzichte van de kaart zoals AMCL hem bij de start schat. Het waypoint moet al
  binnen 0,5 m liggen (Nav2 brengt hem, dit stuk rijdt hij zelf, buiten de collision_monitor).
  Dan opent hij de klink (zonder klink vraagt hij de operator of de kar los is), koppelt hij
  los (`cart/set_attached false`: modus `normaal`) en rijdt recht achteruit eronder uit,
  standaard 1 m: terug naar de plek waar `dock_cart` uitlijnde. Ziet de sensor de koppelbout
  na 10 cm nog, dan rijdt de kar mee (klink niet open): hij stopt en meldt dat. De servo heeft
  geen feedback; dit is de enige controle dat de klink echt open is. Optioneel
  `distance: 1.2` (m, hooguit 2). Weigert als er
  geen kar gekoppeld is, behalve na een onderbroken `undock_cart` (geannuleerd): dan maakt hij
  het achteruitrijden af, zolang de robot nog op die lijn staat. Achteruit kijkt de lidar niet: de plek achter de robot moet vrij zijn.
  Gevarenlichten staan aan tijdens het loskoppelen. Los proberen:
  ```bash
  ros2 action send_goal /undock_cart my_bot_interfaces/action/WaypointTask \
    '{params_json: "{\"x\": 6.0, \"y\": 6.6, \"yaw\": 0.0}"}' --feedback
  ```
- **Klink** (`coupler`, `my_bot/coupler/`): inductieve sensor LJ12A3-4-Z/BX ziet of de
  koppelbout van de kar boven de koppelplaat zit; servo TD-8120MG sluit de klink, zonder
  positiefeedback. Op de robot via micro-ROS op een microcontroller, in de simulatie speelt
  `sim_coupler_hardware` die met dezelfde topics (zie `CouplerNode.py` voor de interface).
  - Vergrendelen: bout 0,2 s stabiel gezien → servo dicht → reistijd wachten (worst case
    0,18 s/60°, x1,5) → bout nog gezien → `vergrendeld`. Bout weg tijdens het sluiten: weer open.
  - Vergrendeld en de bout valt weg: `fout` (kar los geraakt?). De klink blijft dicht.
  - Bij het opstarten is de stand `onbekend` en stuurt hij de servo niet: na een herstart met
    de kar eraan gaat de klink niet vanzelf open.
  - In Gazebo zit de koppelbout midden onder de kar (grijs pinnetje); de sensor ziet hem binnen
    2 cm. De kar gaat pas vast als de klink dichtgaat boven de bout, niet meer op
    `cart/set_attached`.
  ```bash
  ros2 topic echo /coupler/state --qos-durability transient_local   # onbekend/open/sluiten/vergrendeld/openen/fout
  ros2 topic echo /coupler/bolt_detected --qos-reliability best_effort
  ros2 service call /coupler/lock std_srvs/srv/SetBool "{data: true}"    # vergrendelen (false: openen)
  ```
  - **Koppelen los testen, zonder kaart en Nav2:** de robot staat dan meteen voor de kar.
    Het script speelt de mode_manager en de operator en controleert elke stap:
  ```bash
  ros2 launch hospital_robot_bringup koppel_sim.launch.py          # gui:=false: zonder venster
  python3 /ros2_ws/src/navigatie_ezwheels/test/koppel_scenario.py         # tweede shell
  python3 /ros2_ws/src/navigatie_ezwheels/test/koppel_scenario.py fouten  # na een herstart van de launch
  ```
  - **Meekijken in Foxglove** (`ws://localhost:8765`, layout `config/foxglove_layout.json`),
    tabblad **Klink**: tijdlijn van docken → bout → klink → Gazebo → navigatie, de
    servostand (commando en gesimuleerd), de stap van `dock_cart`/`undock_cart`, knoppen
    voor de klink en de operator, en de log van `coupler` en `waypoint_tasks`.
  - **Fouten nabootsen** (tijdens het draaien): `ros2 param set /sim_coupler_hardware fault <fout>`
    met `servo_vast`, `sensor_uit`, `sensor_aan` of `mcu_weg`; `''` = weer normaal.
  - Unittests: `python3 -m unittest discover -s test -p "test_coupler*" -v`.
- **Navigatiemodus** (mode_manager): na `dock_cart` staat hij vanzelf op `kar`. Met de hand:
  ```bash
  ros2 service call /set_mode my_bot_interfaces/srv/SetMode "{mode: normaal}"
  ros2 topic echo /mode --qos-durability transient_local
  ```
  `kar` weigert zonder gekoppelde kar. Een modus toevoegen of aanpassen: `config/modes.yaml`
  (geen build nodig als je `modes_file` naar de source tree laat wijzen, anders `my_bot` bouwen).
- Waypoints minstens ~0,6 m van muren; anders blijft de robot op "geblokkeerd" staan.
- **Laat de pijl naar het volgende waypoint wijzen.** Anders draait de robot op het
  waypoint eerst om zijn as, en knippert hij even naar die kant.
- Met de hand bewerken kan ook:
  ```yaml
  routes:
    gang_a:
      map_id: ziekenhuis
      waypoints:
      - {name: gang_a_1, x: 3.19, y: 0.21, yaw: 0.0}    # m, m, rad in het map-frame
  ```

## 5. Eigen nodes

Alle nodes starten mee met `sim.launch.py`, behalve de hmi_bridge (alleen `robot.launch.py`).

| Node | Doet | Belangrijkste topics |
|---|---|---|
| `route_manager` | routes laden/opslaan, concept-route | `get_route`, `route_draft/*`, `route_preview` |
| `mission_manager` | route naar Nav2, waypoint-acties, missietoestand | `start_route`, `cancel_mission`, `mission_status` |
| `turn_detector` | komende bocht en draaien | `turn`, `turn_markers` (RViz/Foxglove) |
| `signal_manager` | knipperlichten en buzzer | `indicators`, `buzzer_pattern` |
| `waypoint_tasks` | eigen waypoint-acties als action servers (`dock_cart`, `undock_cart`) | `dock_cart`, `undock_cart`, `cmd_vel` |
| `mode_manager` | navigatiemodus (`config/modes.yaml`, robot: `modes_robot.yaml`): planner, controller, goal checker, voetafdruk, inflation en lokalisatie in één keer; kar-modus alleen met gekoppelde kar. `dock_cart` koppelt via `cart/set_attached` | `set_mode`, `cart/set_attached`, `mode`, `cart/attached` |
| `cart_mode` | met kar: de kar-wielen uit de scan voor AMCL en de costmaps | `/laser_1/scan_filtered` → `/laser_1/scan_nav` |
| `coupler` | kar-klink: koppelstappen met de inductieve sensor en de servo (ook op de robot) | `coupler/lock`, `coupler/state`; hardware: `coupler/bolt_detected`, `coupler/servo_angle` |
| `sim_coupler_hardware` | alleen simulatie: speelt de microcontroller (sensor uit Gazebo-posities, servo, klink → kar vast in Gazebo) | `coupler/*`, `/kar/attach`, `/kar/detach` |
| `collision_monitor` (Nav2) | laatste schakel voor de aandrijving: remt af/stopt als de voetafdruk (met kar de kar erbij) binnen 1,2 s iets in de scan raakt, ook achteruit | `cmd_vel_in` → `cmd_vel`, `collision_monitor_state` |
| `hmi_bridge` | MQTT naar de HMI | zie hieronder |

**turn_detector:** kijkt `lookahead_m` (3 m) vooruit in `/plan`; een
richtingsverandering van ≥ 30° is een bocht. Omdat Nav2 per waypoint plant, plakt hij
de resterende waypoints (`/remaining_waypoints`, van de BT) achter het pad, zodat ook
een bocht **bij** een waypoint op tijd gemeld wordt. Logt elke verandering, bv.
`bocht LINKS over 2.8 m (+90°); draait nu: geen`.

**signal_manager** (`my_bot/nodes/signal_manager/`: sources → `RobotFacts` → actuators):

| Uitgang | Waarde | Wanneer |
|---|---|---|
| `/indicators` | `gevaar` | blokkade, koppelen aan de kar (`dock_cart`, vanaf het meten bij het waypoint), `WAITING_OPERATOR`/`ERROR`, of tijdens het rijden een bron die wegvalt |
| | `links` / `rechts` | onderweg: de komende bocht; binnen `at_turn_m` (0,5 m): de echte draairichting. Brandt `hold_s` (1 s) na |
| | `uit` | anders |
| `/buzzer_pattern` | `elke_5s` → `uit` | zolang de route geblokkeerd is |
| | `enkel` | vertrek en aankomst (alleen bij `start_route`) |
| | `dubbel` | `WAITING_OPERATOR` / `ERROR` |

**hmi_bridge** (`my_bot/nodes/hmi_bridge/`) gebruikt dezelfde MQTT-topics als de oude bridge
die op de HMI werkte:

| Richting | MQTT-topic | Payload |
|---|---|---|
| robot → HMI | `robot/outputs/lamp_links`, `lamp_rechts` | `1`/`0`, knipperend met `blink_period_s` (1 s); `gevaar` = beide |
| robot → HMI | `robot/outputs/buzzer` | `1`/`0`, de bridge speelt het patroon af |
| robot → HMI | `robot/patrol_state` | `idle`, `rijdend`, `wachten`, `voltooid`, `fout` |
| HMI → robot | `robot/start` = `1` | `start_route` met `start_route_name` (leeg = niets) |
| HMI → robot | `robot/stop` = `1` | `cancel_mission` |
| HMI → robot | `robot/kar` = `1` | AMCL terug naar `initial_pose`, na 1 s route `kar_route_name` (`kaas`); genegeerd tijdens een missie |
| HMI → robot | `robot/manual`, `robot/service` = `1` | EZ-Way-modus: `operating_mode_cmd` op `amr_manager/request` (antwoord in het log) |

Alles gaat bij een verandering en elke `heartbeat_s` (1 s). `/hmi/mqtt_connected` is
`false` als de broker langer dan 3 s weg is.

## 6. Testen in de simulatie

**Signalen volgen:**

```bash
ros2 topic echo /turn
ros2 topic echo /indicators --field data
ros2 topic echo /buzzer_pattern std_msgs/msg/String --field data
```

**Blokkade:** zet in Gazebo een obstakel dat de gang helemaal afsluit (kan de planner
eromheen, dan is er geen blokkade). Of doe alsof:

```bash
ros2 topic echo navigation/blocked --qos-durability transient_local
ros2 topic pub -t 3 --qos-durability transient_local navigation/blocked std_msgs/msg/Bool "{data: true}"
```

**HMI zonder HMI** (broker op de host, bridge in de container):

```bash
docker run --rm -d --name mqtt_test --network host eclipse-mosquitto:2.0.18 mosquitto -c /mosquitto-no-auth.conf
ros2 run my_bot HMIBridgeNode.py --ros-args -p use_sim_time:=true -p start_route_name:=gang_b
docker exec mqtt_test mosquitto_sub -v -t 'robot/#'              # alles zien
docker exec mqtt_test mosquitto_pub -t robot/start -m 1   # startknop
docker stop mqtt_test
```

**Rolcontainer** (`models/rolcontainer`, nagebouwd naar de echte zorgkar: 0,845 m breed,
0,70 m lang, open kant langs +x, statisch). `sim.launch.py` zet er één vast neer als `kar`
op (6,0; 6,6) (`CART_POSE`). Zwenkwielen van 22 cm, 3 cm dik, draai-assen 0,62 x 0,70 m,
3 cm naloop, met aan beide kanten een ijzeren beugel (boog over het wiel; op lidarhoogte
alleen de uiteinden). Afgeleid uit lidarscans van de echte kar: de gesimuleerde lidar ziet
dezelfde soort streep (wiel + puntjes van de beugel). Verschil: het ijzer en zwarte rubber
weerkaatsen in het echt slecht (gaten, losse punten); Gazebo ziet alles. De bodem staat op
korte poten: 0,33 m vrije hoogte (hoger dan de echte kar, zodat de gesimuleerde robot
eronder past). De gaashekken (1,5 m) zijn niet nagemeten.
Zet er één neer terwijl de simulatie draait (`-Y` = draaiing in rad):

```bash
ros2 run ros_gz_sim create -name kar1 -x 1.5 -y 0.15 -Y 1.57 \
  -file /ros2_ws/install/my_bot/share/my_bot/models/rolcontainer/model.sdf
```

Elke kar een eigen `-name`. De lidar (op 0,165 m) ziet van de kar alleen de zwenkwielen
en de uiteinden van de beugels. De wielen staan elk anders (20°, 160°, -15°, 35°); een
andere stand (let op: een wiel ver naar binnen blokkeert de robot):
`python3 maak_model.py 0 0 0 0 > model.sdf` (graden, kar-frame). Maten of kleuren
aanpassen: in `models/rolcontainer/maak_model.py`, dan `python3 maak_model.py > model.sdf`
en `my_bot` bouwen.

## 7. Kaart maken met SLAM

Alleen voor een nieuwe kaart. Sluit eerst de Xbox-controller aan (de container ziet een
later aangesloten controller niet). Dan, in een shell via `~/ros2_docker/start.sh`:

```bash
ros2 launch hospital_robot_bringup mapping.launch.py world:=hospital_aws.sdf yaw:=0.0
```

Start Gazebo, slam_toolbox (mapping-modus), de controller en RViz; geen Nav2.
`yaw:=0.0`: dan lopen de assen van de kaart gelijk met de wereld (zie opslaan).

- **Rijden:** **X** ingedrukt houden, **linker stick** sturen; loslaten = stoppen.
  Rustig (stick half, ± 0,2–0,3 m/s), RB (turbo) niet gebruiken.
- Rij alle gangen en kamers in en eindig bij het startpunt (lus sluiten).
- In RViz groeit de kaart (display **Kaart**, topic `/map`).
- Controller doet niets? `ros2 topic hz /joy` moet ± 16 Hz geven; zo niet: controller
  aansluiten en de launch opnieuw starten.

Opslaan terwijl SLAM nog draait:

```bash
ros2 run nav2_map_server map_saver_cli -f /ros2_ws/maps/hospital_aws --ros-args -p use_sim_time:=true
```

De kaart begint op de startpose van de robot. Tel in de `.yaml` de start-x en -y op bij
`origin`, dan valt de kaart op de Gazebo-wereld (zoals `ziekenhuis`). Startpose per
wereld: `HOSPITAL_START_POSE` in `launch/launch_sim.launch.py` (AWS: x −0.01, y 12.47);
`ziekenhuis_merged`: 0, 0, dus niets aanpassen.

**AWS-ziekenhuis** (`hospital_aws.sdf`) heeft de modellen van Amazon nodig, buiten git:
`git clone -b ros2 https://github.com/aws-robotics/aws-robomaker-hospital-world
/ros2_ws/src/aws-robomaker-hospital-world`, en de map `/ros2_ws/fuel_cache` moet
bestaan (`mkdir -p`), anders blijft Gazebo hangen.

## 8. Behavior tree aanpassen

- Bomen: `hospital_robot_navigation/behavior_trees/hospital_navigate.xml.in` (route)
  en `hospital_navigate_to_pose.xml.in` (één doel). Houd de blokkadeprocedure gelijk.
  `${naam}` wordt bij het starten ingevuld uit `timing.yaml` (sectie `navigation`).
- Nieuwe C++ BT-node: in `hospital_robot_bt_nodes` (één bibliotheek per node), en de
  naam toevoegen aan `HOSPITAL_BT_PLUGINS` in `hospital_robot_bringup/launch/navigation.launch.py`
  én `hospital_robot_bringup/test/test_bt_template.py`.
- Nav2 laadt bomen en plugins alleen bij het starten: bouwen en launch herstarten.
- Debuggen: log van `bt_navigator`, `ros2 topic echo /behavior_tree_log`.

## 9. Tests

```bash
cd /ros2_ws
colcon test --packages-select hospital_robot_bt_nodes hospital_robot_navigation hospital_robot_bringup
colcon test-result --verbose

cd /ros2_ws/src/navigatie_ezwheels
for t in mission route turn signal hmi docking; do python3 -m unittest discover -s test -p "test_${t}*"; done
```

`colcon test` op `my_bot` meldt stijlfouten (copyright-koppen, docstrings); die zeggen
niets over de werking.

## Problemen oplossen

| Probleem | Oplossing |
|---|---|
| `ros2 ...` hangt of `RuntimeError: !rclpy.ok()` | `ros2 daemon stop` (container én host), of `--no-daemon` |
| `Duplicate package names` / pakket niet gevonden bij bouwen of testen | Vanuit `/ros2_ws` draaien (`colcon_defaults.yaml`) |
| `Package '...' not found` bij starten | `source /ros2_ws/install/setup.bash` in die terminal |
| Tijd springt terug, TF-fouten | Twee simulaties tegelijk (twee `/clock`); stop er één |
| Verwijderd bestand doet nog mee | Oude kopie in `install/`: schoon bouwen |
| `start_route`: `Onbekende route` / `WAITING_OPERATOR` | Naam staat niet in het `routes_file` / eerst `cancel_mission` |
| Geklikte pose komt niet in de concept-route | Frame niet `map`, of verkeerd topic |
| `navigation/blocked = true` zonder obstakel | Waypoint te dicht bij een muur, of `progress_timeout_s` lang geen voortgang (log `controller_server`) |
| bt_navigator: `Could not load library` / `Node not recognized` | Plugin niet gebouwd, of ontbreekt in `HOSPITAL_BT_PLUGINS` |
| Knipperlicht ziet bocht bij waypoint pas bij het draaien | Route via **Waypoint Following** gestart, of `hospital_robot_bt_nodes` niet opnieuw gebouwd |


## 11 Exploratie Starten
| Voor je start |
| Je moet in de docker zitten in 2 terminals door '~/ros2_docker/start.sh' |
| dan binnen de ros2_ws/src moet je in terminal 1: ros2 launch hospital_robot_bringup explore.launch.py |
| Dan om te starten in de sim in terminal 2: ros2 run frontier_exploration_ros2 frontier_exploration_ctl start |
| Om de exploratie te stoppen gebruik je natuurlijk stop |
| Ctrl + C om hele sim af te sluiten |

| Gemaakte kaart opslaan door: "ros2 run nav2_map_server map_saver_cli -f /ros2_ws/maps/ziekenhuis_explored" |

Eerst eenmalig: `frontier-exploration-ros2` klonen en bouwen met `install_exploration.sh`
(staat in `colcon_defaults.yaml`, dus daarna bouwt `colcon build` hem gewoon mee).

De launch zet de mode_manager in modus **exploratie** (`config/modes.yaml`):
GridBased + **ExplorationFollowPath** (MPPI, mag kort achteruit), de exacte robotvorm
(lokaal de echte vorm, globaal de rechthoek eromheen) en inflation 0.8/1.5. Nav2 rijdt met de
ziekenhuis-BT en `explore_timing.yaml`: na `blockade_attempts` pogingen volgt ABORTED en
kiest frontier_explorer een andere frontier. Controleren:
`ros2 topic echo /hospital/controller_selector` → `ExplorationFollowPath`.
Wisselen naar `normaal` of `kar` wordt geweigerd zolang slam_toolbox de lokalisatie doet
(dat is geen lifecycle-node); voor normaal rijden de sim opnieuw starten met `sim.launch.py`.

