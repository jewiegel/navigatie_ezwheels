# Echte robot (EZ-Wheel SWD)

Ziekenhuisnavigatie starten op de robot. Wat de nodes doen en hoe je routes maakt,
staat in [StartenSImulatie.md](StartenSImulatie.md); dit bestand gaat over wat op de
robot anders is.

> **Veiligheid:** begin met korte routes in een vrije ruimte, met iemand bij de
> noodstop. Bij een blokkade geeft de robot nooit op; alleen `cancel_mission` stopt hem.

## In het kort

```bash
docker exec -it -u ezway ez-way-v2-ros2-iron-amr bash
export CYCLONEDDS_URI=file:///home/ezway/.config/ez-way/ez_way_bringup/cyclonedds_config.xml
export ROS_LOG_DIR=/tmp
cd <workspace> && source install/setup.bash

ros2 launch hospital_robot_bringup explore_robot.launch.py \
  map:=maps/Improvia_zolder.yaml routes_file:=maps/routes/zolder_routes.yaml
```

Daarna: beginpositie zetten → route maken of kiezen → `start_route`.

**Automatisch starten:** de robot start dit zelf bij het opstarten, via supervisor in de
container (`~/.config/ez-way/supervisor/hospital-robot.conf`, log in
`~/.local/ez-way/log/hospital-robot.log`). Handmatig starten zoals hierboven? Eerst
`supervisorctl stop hospital-robot`, anders draait alles dubbel. Weer aan:
`supervisorctl start hospital-robot`.

## 1. Voorwaarden

| Onderdeel | Door | |
|---|---|---|
| Wieldriver, `/odom`, TF `odom → base_footprint → base_link` | EZ-Way-software | **moet draaien** |
| Lidar op `/laser_1/scan_filtered` | EZ-Way-software | **moet draaien** |
| EZ-Way-navigatie ("automatic mode") | EZ-Way-software | **moet uit** (zelfde Nav2-nodenamen) |
| MQTT-broker van de HMI | robot | draait al |

Gebruik in **elke** terminal dezelfde `CYCLONEDDS_URI` (en `ROS_DOMAIN_ID`) als de
EZ-Way-software. Controleren:

```bash
ros2 topic hz /laser_1/scan_filtered
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_link
```

## 2. Bouwen (na elke code-update)

```bash
cd <workspace>
colcon build --packages-select my_bot_interfaces hospital_robot_bt_nodes \
  hospital_robot_navigation hospital_robot_bringup my_bot
source install/setup.bash
```

- Neem `colcon_defaults.yaml` mee naar de workspace, of geef `--base-paths` op: de
  `hospital_robot_*`-pakketten en `my_bot_interfaces` staan in de map van `my_bot`.
- Bestanden verwijderd of hernoemd: schoon bouwen (`rm -rf build install log`).
- Foxglove vraagt `ros-iron-foxglove-bridge`; zonder: `foxglove:=false`.

## 3. Kaart en routes per locatie

Routes horen bij één kaart. Bewaar ze samen, met **absolute paden** en **buiten
`install/`**, op een map die een herstart van de container overleeft:

```
/maps/<locatie>/map.yaml   map.pgm   routes.yaml
```

- `image: map.pgm` in `map.yaml` (alleen de bestandsnaam).
- `routes.yaml` mag ontbreken: hij wordt aangemaakt bij de eerste `route_draft/save`.
- Een relatief pad hangt af van de map waar je start, en dan lees en schrijf je
  steeds een ander bestand. Het gebruikte pad staat in de log: `Routes uit /maps/...`.
- Nieuwe kaart: met SLAM, zie [StartenSImulatie.md](StartenSImulatie.md) stap 7 (zonder
  Gazebo en `use_sim_time`), en opslaan met
  `ros2 run nav2_map_server map_saver_cli -f /maps/<locatie>/map`. Een bestaande
  EZ-Way-kaart kan ook.

## 4. Starten

| Argument | Standaard | |
|---|---|---|
| `map` | — | **verplicht**, kaart van de locatie |
| `routes_file` | — | **verplicht**, absoluut pad |
| `timing_file` | `share/hospital_robot_bringup/config/timing.yaml` | blokkadetijden |
| `foxglove` | `true` | foxglove_bridge op poort 8765 |
| `hmi` | `true` | HMI-bridge (MQTT); `false` als supervisor `hmi-bridge` al draait |
| `coupler` | `true` | kar-klink via micro-ROS, zie stap 9; `false` = `dock_cart` zonder klink (operator bevestigt) |
| `hmi_broker` | `localhost` | MQTT-broker; anders bv. `10.1.0.2` |
| `hmi_start_route` | leeg | route voor de startknop op de HMI; leeg = knop doet niets |

Start AMCL, Nav2 met de ziekenhuisbomen (`config/nav2_params_robot.yaml`),
route_manager, mission_manager, turn_detector, signal_manager, hmi_bridge en
foxglove_bridge. Geen drivers, lidar of robot_state_publisher. Klaar bij
`lifecycle_manager_navigation: Managed nodes are active`; de hmi_bridge meldt
`MQTT verbonden met ...`.

### Beginpositie (altijd na het starten)

AMCL begint op de **laatst opgeslagen positie**: `pose_saver` schrijft elke seconde de
AMCL-pose naar `<kaart>_last_pose.yaml` naast de kaart (bv. `maps/Improvia_zolder_last_pose.yaml`),
zodat de robot na uitval of een herstart weer ongeveer goed staat. De launch meldt
`AMCL-startpose [...] uit ...`. Is dat bestand er niet (eerste keer op deze kaart), dan de
startpositie van de kaart: een regel `initial_pose: [x, y, yaw]` in de map-yaml. Zonder die
regel: `initial_pose` uit `config/nav2_params_robot.yaml`.
Is de robot uitgeschakeld verplaatst? Dan klopt de opgeslagen positie niet: zet hem met
Pose estimate (hieronder) goed, of verwijder `<kaart>_last_pose.yaml` vóór het starten.
Staat de robot ergens anders: Foxglove 3D-panel →
**Publish → Pose estimate** (`/initialpose`): klik waar hij staat en sleep in de
kijkrichting. Controleer dat de scan op de muren van de kaart valt.

## 5. Foxglove

Verbinden: **Foxglove WebSocket → `ws://<ip-van-de-robot>:8765`**. Kant-en-klare layout:
`config/foxglove_layout.json` (Layouts → **Import from file**), met tabbladen Rijden,
Routes, Kar, Klink en Log. In het 3D-panel van **Rijden** gaat Publish Pose naar `/goal_pose`, in
dat van **Routes** naar `/route_draft/add_pose`. De panels per stuk:

| Panel | Instelling |
|---|---|
| **3D** | frame `map`; `/map`, `/laser_1/scan_filtered`, `/global_costmap/costmap`, `/plan`, `/route_draft/poses`, `/route_preview`, `/turn_markers`. Publish **Pose** op `/route_draft/add_pose` |
| **Service Call** | `/route_draft/save` `{"name": "gang_a"}`, `/route_draft/undo` `{}`, `/start_route` `{"route_name": "gang_a"}`, `/cancel_mission` `{}` |
| **Raw Messages** | `/mission_status`, `/indicators` |
| **Indicator** | `/navigation/blocked` (`.data`) |

## 6. Rijden

```bash
ros2 service call /start_route my_bot_interfaces/srv/StartRoute "{route_name: gang_a}"
ros2 service call /cancel_mission std_srvs/srv/Trigger
```

| `/mission_status` | Volgende stap |
|---|---|
| `IDLE` | `start_route` |
| `DRIVING <route>` | — |
| `ARRIVED <route>` | direct een nieuwe `start_route` |
| `WAITING_OPERATOR <route>` | Nav2 brak het doel af: kijken, dan `cancel_mission` |

- Bij een blokkade blijft `/mission_status` op `DRIVING` (de MissionManager luistert
  naar `bt_state`, dat niemand publiceert). Volg blokkades via
  `ros2 topic echo navigation/blocked --qos-durability transient_local`.
- Losse doelen: Foxglove **Publish → Pose** op `/goal_pose` (ander topic dan voor routes).
- Stoppen: **Ctrl+C**. Een `KeyboardInterrupt`-traceback bij het afsluiten is onschuldig.

## 7. Knipperlichten, buzzer en HMI

De signal_manager en hmi_bridge sturen de lampen en buzzer van de HMI via MQTT
(protocol: [StartenSImulatie.md](StartenSImulatie.md) stap 5). De bridge laat de
lampen zelf knipperen en speelt de buzzerpatronen af. Meekijken op de robot:

```bash
mosquitto_sub -v -t 'robot/#'
ros2 topic echo /hmi/mqtt_connected --qos-durability transient_local
```

## 8. Instellingen

- `hospital_robot_bringup/config/timing.yaml`: `progress_timeout_s` (10 s zonder 0,5 m
  voortgang), `blockade_grace_s` (3 s stilstaan en opnieuw proberen, 2x, voordat hij
  'geblokkeerd' meldt; om de beurt met kar 0,3 m terug, of de costmaps 3 x 3 m rond de robot
  leegmaken en 3 s opnieuw scannen) en `blockade_wait_s` (10 s tussen twee checks).
- `config/nav2_params_robot.yaml`: o.a. `max_vel_x` (0,5 m/s), `xy_goal_tolerance` /
  `yaw_goal_tolerance` (0,25), `inflation_radius` (0,80 m), detectieafstand
  (`obstacle_max_range`, grootte local costmap).
- Na een wijziging: bouwen en de launch herstarten.

## 9. Kar-klink (micro-ROS)

Inductieve sensor LJ12A3-4-Z/BX (koppelbout boven de koppelplaat) en servo TD-8120MG (sluit
de klink, geen positiefeedback) op een microcontroller met micro-ROS. De koppelstappen zitten
in `CouplerNode` (`my_bot/coupler/`), dezelfde als in de simulatie. Staat standaard **aan**
(ook via supervisor): zonder microcontroller en agent mislukt `dock_cart` dan. Zonder klink
rijden: `coupler:=false`.

### Starten met klink

1. **Firmware (alleen na een wijziging)**, op de host, buiten de container:
   ```bash
   cd ~/esp-micro-ros/ez-wheels-micro-ros && ./flash.sh
   ```
   `flash.sh` stopt de agent (die houdt dezelfde poort vast). Na het flashen gaat de klink open.
2. **micro-ROS agent**, op de host, in een eigen terminal (blijft draaien, Ctrl+C stopt):
   ```bash
   cd ~/esp-micro-ros/ez-wheels-micro-ros && ./start_agent.sh
   ```
   Zoekt de ESP op de "USB"-aansluiting (niet `/dev/ttyUSB0`: dat is de batterijmonitor),
   stopt een oude agent en zet `ROS_LOCALHOST_ONLY=1` voor CycloneDDS. Wacht op
   `session established`.
3. **ESP controleren**, in de container (omgeving zoals in "In het kort"):
   ```bash
   ros2 topic echo /esp32_counter std_msgs/msg/Int32            # telt op
   ros2 topic echo /coupler/bolt_detected std_msgs/msg/Bool \
     --qos-reliability best_effort                              # true bij metaal
   ```
   `ros2 topic list`/`info` geven bij micro-ROS-topics `Failed to parse type hash` en zijn
   onbetrouwbaar; `echo` met het type erbij werkt wel.
4. **Navigatie**: supervisor start hem al met klink. Handmatig starten kan ook:
   ```bash
   supervisorctl stop hospital-robot
   ros2 launch hospital_robot_bringup robot.launch.py hmi:=false \
     map:=/maps/<locatie>/map.yaml routes_file:=/maps/<locatie>/routes.yaml
   ```
   `hmi:=false` omdat supervisor de HMI-bridge al apart draait (`hmi-bridge`); twee bridges
   met dezelfde MQTT-client-id gooien elkaar steeds van de broker.
5. **Klink controleren**:
   ```bash
   ros2 param get /waypoint_tasks dock_cart.use_coupler          # True
   ros2 topic echo /coupler/state --qos-durability transient_local
   ```
   `onbekend` tot het eerste commando: `coupler` stuurt bij zijn eigen start niets.

Volgorde agent/launch maakt niet uit. Wat er dan gebeurt:

- `dock_cart`: begint altijd met de klink open. Na het onderrijden zoekt hij de koppelbout,
  en stopt zodra de sensor hem ziet: overal waar de sensor onder de kar kan komen, van de
  rand van de kar (`dock_cart.sensor_x`: waar de sensor op de robot zit, `SENSOR_X` in
  `robot.launch.py`, NAMETEN) tot de inrijdiepte. Nooit verder: daar tikt de robot het
  koppelstuk al aan. Per baan veegt hij vooruit met 5 cm/s en stopt bij het eerste signaal;
  schoot hij erover, dan kruipt hij terug. Eerst zijn eigen baan, dan in stapjes van 1 cm
  opzij (eerst de kant naar de as van de kar toe): achteruit tot de rand van de kar, intussen
  naar de nieuwe baan sturen, en weer vooruit vegen. Alleen banen waar de robot volgens de
  lidar met 2 cm ruimte tussen de wielen past (hooguit 8 cm opzij). Bij het koppelen meldt hij waar de kar
  echt zit (`cart/center`): voetafdruk en wielfilter volgen dat. Met klink bepaalt de bout de plek (geen
  check op x/y, wel op de hoek). Dan `coupler/lock true` (sluit pas als de bout
  0,2 s stabiel is). Bout kwijt na het rechtdraaien: kruipend tot 3 cm terug. Geweigerd omdat de
  bout niet stabiel in beeld is: tot 3 keer, 0,5 s ertussen. Bout niet gevonden of microcontroller weg: de stap mislukt en
  `max_retries` probeert opnieuw; pas daarna `WAITING_OPERATOR`. Geen operatorvraag: de sensor
  is de controle.
- Gekoppeld en de bout 5 s weg (`bolt_lost_s`): `coupler` gaat naar `fout` en meldt de kar los
  (`cart/set_attached false`): de robot rijdt weer in modus `normaal`.
- `undock_cart`: de robot zet zich op het punt, opent de klink en rijdt meteen achteruit, zonder
  operatorvraag. Ziet de sensor de bout na 10 cm nog, dan rijdt de kar mee: hij stopt.

Firmware: `CouplerComponent` in ez-wheels-micro-ros (alleen `std_msgs`, geen eigen berichten):

| Richting | Topic | Type | Wat |
|---|---|---|---|
| publiceren | `coupler/bolt_detected` | `std_msgs/Bool` (best effort) | sensor, ~20 Hz, ook als hartslag (0,5 s stil = microcontroller weg) |
| abonneren | `coupler/servo_angle` | `std_msgs/Float32` | graden 0-180; begrenzen en als PWM naar de servo |
| publiceren | `coupler/servo_deg` | `std_msgs/Float32` (best effort) | laatst ingestelde servohoek, ~20 Hz (commando, geen meting) |

- Bij het opstarten van de ESP gaat de klink open (`openDeg` in `main.cpp`, gelijk aan
  `open_deg`). Let op: een herstart van de ESP met de kar vast (stroom, USB) opent de klink.
- Verder geen timeout in de firmware die de klink opent: met de kar eraan moet hij dicht
  blijven. `coupler` herhaalt het commando elke 0,2 s, ook na een herstart van de microcontroller.
- `open_deg` / `closed_deg` (nu 90 en 0) inmeten op de klink: parameters van `coupler` in
  `robot.launch.py`.
- Sensor: de LJ12A3-4-Z/BX is NPN, maakt contact naar 0 V bij metaal, op 6-36 V. Niet
  rechtstreeks op een 3,3 V-ingang: via een optocoupler of spanningsdeler, en in de firmware
  omkeren (metaal = `true`).
- Servo: eigen voeding 5-6 V die de blokkeerstroom aankan (enkele ampères), massa gedeeld met
  de microcontroller. Niet uit de 5 V van de microcontroller voeden.
- Positie: gedockt staat `base_link` `DRIVE_IN_EXTRA` (0,35 m) voorbij het kar-midden en
  `DOCK_OFFSET_Y` (nu 0; -0,05 = 5 cm rechts) naast de kar-as, als de bout uit het midden zit. Beide
  in `robot.launch.py`; de kar-modus (wielfilter, voetafdruk Nav2) rekent met dezelfde waarden.
  Let op: tussen robot en kar-wielen zit maar een paar cm; staat een wiel in de verschoven
  rijbaan, dan weigert `dock_cart` in te rijden ("iets in de rijbaan").
- Testen zonder kar: `ros2 topic echo /coupler/state --qos-durability transient_local`, metaal
  voor de sensor houden en `ros2 service call /coupler/lock std_srvs/srv/SetBool "{data: true}"`.

## Problemen oplossen

| Probleem | Oorzaak / oplossing |
|---|---|
| Log herhaalt `Timed out waiting for transform from base_link to odom` | Driver draait niet, of andere `CYCLONEDDS_URI`/`ROS_DOMAIN_ID` |
| Costmap leeg, robot rijdt tegen dingen | Geen `/laser_1/scan_filtered`, of `cart_mode` draait niet (Nav2 leest `/laser_1/scan_nav`) |
| Na docken: kar-wielen als obstakel, robot komt niet weg | `cart/attached` staat niet op `true`: `ros2 service call /cart/set_attached std_srvs/srv/SetBool "{data: true}"` |
| Dubbele nodes / vreemde Nav2-fouten | EZ-Way automatic mode draait nog |
| `missing required argument 'map'` of `'routes_file'` | Argument vergeten |
| Scan valt naast de muren | Beginpositie opnieuw zetten |
| `start_route`: `Onbekende route` | Naam staat niet in het `routes_file` van deze locatie |
| Opgeslagen routes weg na een build of herstart | Relatief `routes_file`, of bestand niet op een blijvende map; kijk in de log welk pad hij gebruikt |
| Robot blijft "geblokkeerd" bij één waypoint | Waypoint te dicht bij een muur: `cancel_mission`, waypoint verplaatsen |
| HMI-lampen reageren niet | `MQTT verbonden` niet in de log van de hmi_bridge: andere `hmi_broker` opgeven |
| Costmap toont iets dat er niet meer is | Kijk eerst of het achter en naast de robot echt vrij is (wat de lidar niet ziet, vergeet hij), dan `ros2 service call /local_costmap/clear_around_local_costmap nav2_msgs/srv/ClearCostmapAroundRobot "{reset_distance: 3.0}"` en hetzelfde met `global` |
| Foxglove verbindt niet | `foxglove:=false`, bridge niet geïnstalleerd, of verkeerd IP |
| HMI-bridge meldt steeds opnieuw `MQTT verbonden` | Twee bridges (supervisor `hmi-bridge` + launch): starten met `hmi:=false` |
| `dock_cart` klinkt niet / `use_coupler` is `False` | Gestart met `coupler:=false` |
| `klink vergrendelen: coupler niet bereikbaar` | `coupler` draait niet: gestart met `coupler:=false`? |
| Klink: microcontroller niet bereikbaar | Agent draait niet, of ESP niet aangesloten: `./start_agent.sh`, `/esp32_counter` moet tellen |
