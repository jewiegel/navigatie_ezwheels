"""Genereert model.sdf: driezijdige rolcontainer uit basisvormen.

Gebruik (na het aanpassen van maten of kleuren):  python3 maak_model.py > model.sdf
Andere stand van de zwenkwielen (graden, kar-frame):  python3 maak_model.py 0 0 0 0 > ...
Bredere testkar (sim.launch.py breed_kar:=true, meer zoeken naar de koppelbout):
  python3 maak_model.py --breed > model_breed.sdf
Meerijdende kar (sim.launch.py with_cart:=true; alleen visuals, vast aan de robot):
  python3 maak_model.py --xacro > ../../description/meerijdende_kar.xacro
"""
import math
import re
import sys

# Maten van de echte kar: 84,5 cm breed, 70 cm lang, zwenkwielen 22 cm, 233 mm hoog. De
# draaipunten, de naloop en de beugel zijn afgeleid uit lidarscans van de echte kar. De
# bodem staat op poten hoger dan bij de echte kar, zodat de gesimuleerde robot eronder past.
W, D = 0.845, 0.70                # breedte (y), lengte (x); de robot rijdt erin langs x
CASTOR_TOP = 0.233                # bovenkant draaiplaat van het zwenkwiel
PLATE_Z0, PLATE_Z1 = 0.33, 0.36   # bodem: onderkant = vrije hoogte voor de robot
LEG_R = 0.02                      # poot van draaiplaat naar bodem
H = PLATE_Z1 + 1.50               # totale hoogte; gaashekken: aanname, niet gemeten
WHEEL_R, WHEEL_W = 0.11, 0.03     # wiel: diameter 22 cm, 3 cm dik
CASTOR_X, CASTOR_Y = 0.31, 0.35   # draai-assen: halve afstand in de lengte en dwars
if '--breed' in sys.argv:   # testkar, sim.launch breed_kar:=true: breder, wielen mee naar buiten
    W, CASTOR_Y = 0.95, CASTOR_Y + (0.95 - W) / 2
TRAIL = 0.03                      # naloop: wielmidden zoveel achter de draai-as
# Ijzeren beugel aan beide kanten van het wiel: een boog over het wiel heen. Op lidarhoogte
# (~16,5 cm) zitten alleen de uiteinden. Het ijzer weerkaatst slecht: in de echte scans geeft
# het hooguit een paar losse punten (haakjes) naast de uiteinden van de wielstreep, die
# daardoor tot ~25 cm lang wordt. Gazebo kent geen slecht weerkaatsend ijzer: daarom zijn
# de uiteinden hier smalle strips.
BRACKET_GAP, BRACKET_T = 0.008, 0.004   # afstand tot de zijkant van het wiel, dikte
BRACKET_END = 0.12                # uiteinden lopen tot zover voor en achter het wielmidden
BRACKET_LEG = 0.025               # lengte van elk uiteinde (langs het wiel)
BRACKET_TOP = 0.20                # daarboven loopt de boog over het hele wiel
# Stand van elk zwenkwiel (graden, kar-frame): verschillend, zoals na wat duwen.
ARGS = [a for a in sys.argv[1:] if not a.startswith('--')]
CASTOR_YAW = [float(a) for a in ARGS[:4]] if len(ARGS) > 3 else [20, 160, -15, 35]
TUBE_R, WIRE_R = 0.0125, 0.003    # frame-buis, gaasdraad
BOTTOM, TOP = PLATE_Z1 + 0.03, H - 0.03
BLUE = '<material><ambient>0.05 0.2 0.75 1</ambient><diffuse>0.05 0.25 0.85 1</diffuse><specular>0.3 0.3 0.3 1</specular></material>'
PLASTIC = '<material><ambient>0.05 0.18 0.6 1</ambient><diffuse>0.08 0.25 0.75 1</diffuse><specular>0.1 0.1 0.1 1</specular></material>'
WHITE = '<material><ambient>0.85 0.85 0.85 1</ambient><diffuse>0.95 0.95 0.95 1</diffuse></material>'
GREY = '<material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.5 0.5 0.5 1</diffuse></material>'
# Na dock_cart neemt de robot de kar mee met een starre koppeling (DetachableJoint,
# gazebo_control.xacro). Gazebo laat de zwenkwielen niet draaien: daarom zonder wrijving.
FRICTIONLESS = '<surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface>'
SLOT = '<material><ambient>0.02 0.06 0.25 1</ambient><diffuse>0.02 0.08 0.3 1</diffuse></material>'
out = []
n = 0


def visual(geom, pose, mat, collide=False, surface=''):
    global n
    n += 1
    out.append(f'      <visual name="v{n}"><pose>{pose}</pose><geometry>{geom}</geometry>{mat}</visual>')
    if collide:
        out.append(f'      <collision name="c{n}"><pose>{pose}</pose><geometry>{geom}</geometry>{surface}</collision>')


def urdf_visual(line):
    """Een SDF-visual zoals visual() hem schrijft, in URDF-vorm."""
    def tag(name):
        return re.search(f'<{name}>(.*?)</{name}>', line).group(1).split()
    pose = tag('pose')
    xyz, rpy = ' '.join(pose[:3]), ' '.join(pose[3:])
    if '<box>' in line:
        geom = '<box size="%s"/>' % ' '.join(tag('size'))
    else:
        geom = '<cylinder radius="%s" length="%s"/>' % (tag('radius')[0], tag('length')[0])
    rgba = ' '.join(tag('diffuse'))
    return (f'    <visual><origin xyz="{xyz}" rpy="{rpy}"/><geometry>{geom}</geometry>'
            f'<material name="kar_{rgba}"><color rgba="{rgba}"/></material></visual>')


def box(sx, sy, sz, x, y, z, mat, collide=False, yaw=0.0):
    visual(f'<box><size>{sx} {sy} {sz}</size></box>', f'{x} {y} {z} 0 0 {yaw}', mat, collide)


def rod(r, length, x, y, z, axis, mat, collide=False, yaw=0.0, surface=''):
    rpy = {'z': '0 0 0', 'x': '0 1.5708 0', 'y': f'1.5708 0 {yaw}'}[axis]
    visual(f'<cylinder><radius>{r}</radius><length>{length}</length></cylinder>', f'{x} {y} {z} {rpy}', mat, collide, surface)


def gate(fixed, a0, a1, along, n_vertical, rows):
    """Gaashek in het vlak fixed (x of y vast), van a0 tot a1 langs 'along'."""
    def at(a, z):
        return (fixed, a, z) if along == 'y' else (a, fixed, z)
    mid, span = (a0 + a1) / 2, a1 - a0
    # Frame: twee staanders, boven- en onderregel
    for a in (a0, a1):
        rod(TUBE_R, TOP - BOTTOM, *at(a, (TOP + BOTTOM) / 2), 'z', BLUE, True)
    for z in (BOTTOM, TOP):
        rod(TUBE_R, span, *at(mid, z), along, BLUE, True)
    # Gaas: verticale en horizontale draden
    for i in range(1, n_vertical + 1):
        rod(WIRE_R, TOP - BOTTOM, *at(a0 + span * i / (n_vertical + 1), (TOP + BOTTOM) / 2), 'z', BLUE)
    for z in rows:
        rod(WIRE_R, span, *at(mid, z), along, BLUE)


# Bodem met opstaande rand en roostervakken
box(D, W, PLATE_Z1 - PLATE_Z0, 0, 0, (PLATE_Z0 + PLATE_Z1) / 2, PLASTIC, True)
for i in range(1, 9):   # donkere sleuven: het rooster
    box(0.012, W - 0.08, 0.002, -D / 2 + D * i / 9, 0, PLATE_Z1 + 0.001, SLOT)
for i in range(1, 8):
    box(D - 0.08, 0.012, 0.002, 0, -W / 2 + W * i / 8, PLATE_Z1 + 0.001, SLOT)
# Zwenkwielen (zelfde volgorde als cart_castors in docking): wiel en beugel draaien om de
# draai-as; het wielmidden ligt TRAIL achter de as. Dan vorkkop, draaiplaat en poot.
for (sx, sy), yaw_deg in zip(((1, 1), (1, -1), (-1, 1), (-1, -1)), CASTOR_YAW):
    x, y = sx * CASTOR_X, sy * CASTOR_Y
    a = math.radians(yaw_deg)
    c, s = math.cos(a), math.sin(a)
    wx, wy = x - TRAIL * c, y - TRAIL * s

    def along(u, v):
        """Punt u langs het wiel, v opzij (wiel-frame) naar kar-frame."""
        return wx + u * c - v * s, wy + u * s + v * c

    rod(WHEEL_R, WHEEL_W, wx, wy, WHEEL_R, 'y', WHITE, True, a, FRICTIONLESS)
    rod(0.04, WHEEL_W, wx, wy, WHEEL_R, 'y', GREY, False, a)               # naaf
    for side in (-1, 1):                                                    # beugel
        v = side * (WHEEL_W / 2 + BRACKET_GAP + BRACKET_T / 2)
        for end in (-1, 1):   # uiteinden: van de as omhoog tot de boog
            u = end * (BRACKET_END - BRACKET_LEG / 2)
            box(BRACKET_LEG, BRACKET_T, BRACKET_TOP - WHEEL_R, *along(u, v),
                (WHEEL_R + BRACKET_TOP) / 2, GREY, True, a)
        box(2 * BRACKET_END, BRACKET_T, CASTOR_TOP - 0.02 - BRACKET_TOP, *along(0, v),
            (BRACKET_TOP + CASTOR_TOP - 0.02) / 2, GREY, True, a)        # boog
    box(TRAIL + 0.05, WHEEL_W + 2 * (BRACKET_GAP + BRACKET_T), 0.01, (x + wx) / 2,
        (y + wy) / 2, CASTOR_TOP - 0.025, GREY, False, a)                   # vorkkop
    box(0.10, 0.08, 0.02, x, y, CASTOR_TOP - 0.01, GREY, True)             # draaiplaat
    rod(LEG_R, PLATE_Z0 - CASTOR_TOP, x, y, (PLATE_Z0 + CASTOR_TOP) / 2, 'z', BLUE, True)

rows = [BOTTOM + (TOP - BOTTOM) * k / 4 for k in (1, 2, 3)]
x0, x1 = -D / 2 + 0.02, D / 2 - 0.02
y0, y1 = -W / 2 + 0.02, W / 2 - 0.02
gate(x0, y0 + 0.03, y1 - 0.03, 'y', 6, rows)   # achterkant (-x); voorkant (+x) is open
for y in (y0, y1):                              # zijkanten
    gate(y, x0 + 0.03, x1, 'x', 7, rows)
    for z in (0.5, 1.45):                       # witte scharnierclips
        box(0.04, 0.035, 0.05, x0 + 0.01, y, z, WHITE)

# Koppelbout: achterin onder de bodem, naast het koppelstuk (x = kant waar de robot heen rijdt).
# De robot vergrendelt hem met de klink na dock_cart; een inductieve sensor op de robot ziet hem
# (simulatie: SimCouplerHardwareNode, plek: sim.launch.py bolt_x/bolt_y, standaard deze). Visual.
BOLT_R, BOLT_L = 0.012, 0.04
BOLT_X, BOLT_Y = 0.30, 0.08
rod(BOLT_R, BOLT_L, BOLT_X, BOLT_Y, PLATE_Z0 - BOLT_L / 2, 'z', GREY)

mass, ixx = 35.0, 35.0 * (W ** 2 + H ** 2) / 12
body = '\n'.join(out)
SIM_CART_CENTER_X = -0.30   # = -DRIVE_IN_EXTRA in robot.launch.py
if '--xacro' in sys.argv:
    # Alleen de visuals, met kar-midden SIM_CART_CENTER_X achter base_footprint: de robot steekt
    # voor de kar uit, als in het echt (= sim.launch.py SIM_CART_CENTER_X). Geen
    # collisions: de kar vliegt mee zonder natuurkunde. Een starre koppeling met de wielen op
    # de vloer liet de aandrijfwielen doordraaien.
    visuals = '\n'.join(urdf_visual(line) for line in out if '<visual' in line)
    sys.stdout.write(f'''<?xml version="1.0"?>
<!-- Gegenereerd door models/rolcontainer/maak_model.py (optie xacro): de kar als meerijdende
     visuals van de robot (de lidar in Gazebo ziet ze). Niet met de hand aanpassen. -->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <link name="meerijdende_kar">
{visuals}
    <inertial><mass value="0.01"/><inertia ixx="1e-5" iyy="1e-5" izz="1e-5" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>
  <joint name="meerijdende_kar_joint" type="fixed">
    <parent link="base_footprint"/>
    <child link="meerijdende_kar"/>
    <origin xyz="{SIM_CART_CENTER_X} 0 0"/>
  </joint>
</robot>
''')
    sys.exit()
sys.stdout.write(f'''<?xml version="1.0"?>
<!-- Driezijdige rolcontainer naar de echte kar: 0.845 m breed (y), 0.70 m lang (x), wielen
     0.22 m met ijzeren beugel, draai-assen 0.62 x 0.70 m; bodem op poten met 0.33 m vrije
     hoogte, zodat de robot eronder past.
     Open voorkant langs +x. Wielen zonder wrijving: de robot neemt de kar mee na dock_cart.
     Koppelbout achterin onder de bodem, naast het koppelstuk.
     Gegenereerd uit basisvormen; oorsprong midden op de vloer. -->
<sdf version="1.9">
  <model name="rolcontainer">
    <static>false</static>
    <link name="body">
      <inertial>
        <pose>0 0 0.6 0 0 0</pose>
        <mass>{mass}</mass>
        <inertia><ixx>{ixx:.3f}</ixx><iyy>{35.0 * (D ** 2 + H ** 2) / 12:.3f}</iyy><izz>{35.0 * (W ** 2 + D ** 2) / 12:.3f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
{body}
    </link>
    <!-- Echte wereldpositie van de kar voor de gesimuleerde koppelsensor
         (SimCouplerHardwareNode); het topic gaat uit van de modelnaam 'kar' (sim.launch.py). -->
    <plugin filename="ignition-gazebo-odometry-publisher-system"
            name="ignition::gazebo::systems::OdometryPublisher">
      <odom_frame>world</odom_frame>
      <robot_base_frame>kar</robot_base_frame>
      <odom_topic>/model/kar/odometry</odom_topic>
      <odom_publish_frequency>50</odom_publish_frequency>
      <dimensions>2</dimensions>
    </plugin>
  </model>
</sdf>
''')
