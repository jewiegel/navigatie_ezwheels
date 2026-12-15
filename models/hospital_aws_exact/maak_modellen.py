"""Genereert de *_exact-modellen voor worlds/hospital_aws.sdf: collision = visual-mesh.

De gpu_lidar ziet de visual, de physics de collision. In de originele AWS- en Fuel-modellen
is de collision vaak een grovere vorm (doos, convex omhulsel, verschoven), zodat de robot
ergens tegenaan rijdt dat de lidar niet ziet. Hier krijgt elke visual een collision met
precies dezelfde geometrie (mesh, pose en scale).

Daarnaast twee mesh-aanpassingen (texturen: relatieve symlinks naar de AWS-clone):
- muren: het deel van de trappenhuizen onder de vloer (z < 0) is weg;
- gordijnen: dubbelzijdig, want de lidar ziet een enkelzijdige mesh maar van één kant.

Gebruik:  python3 maak_modellen.py
Leest de <include>-uri's model://<naam>_exact uit ../../worlds/hospital_aws.sdf en zoekt
<naam> in de AWS-clone (~/ros2_ws/src/aws-robomaker-hospital-world) of de Fuel-cache
(~/ros2_ws/fuel_cache).
"""
import copy
import glob
import os
import re
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WORLD = os.path.join(HERE, '..', '..', 'worlds', 'hospital_aws.sdf')
AWS = os.path.join(HERE, '..', '..', '..', 'aws-robomaker-hospital-world', 'models')
FUEL = os.path.join(HERE, '..', '..', '..', '..', 'fuel_cache', 'fuel.gazebosim.org',
                    'openrobotics', 'models')
SUFFIX = '_exact'
WALLS = 'aws_robomaker_hospital_floor_01_walls'
CURTAINS = ('aws_robomaker_hospital_curtain_closed_01', 'aws_robomaker_hospital_curtain_half_open_01',
            'aws_robomaker_hospital_curtain_open_01')
BELOW_FLOOR = -0.01               # m; vlakken die helemaal lager liggen gaan weg

C = 'http://www.collada.org/2005/11/COLLADASchema'
ET.register_namespace('', C)      # anders schrijft ElementTree ns0:-tags, die gz-common niet leest


def q(tag):
    return f'{{{C}}}{tag}'


def source_dir(name):
    aws = os.path.join(AWS, name)
    if os.path.isdir(aws):
        return aws
    versions = glob.glob(os.path.join(FUEL, name.lower(), '*'))
    if not versions:
        raise FileNotFoundError(f'{name}: niet in de AWS-clone of de Fuel-cache')
    return max(versions, key=lambda p: int(os.path.basename(p)))


def node_matrices(root):
    """geometry-id -> 4x4 matrix van de node die hem plaatst (inclusief oudernodes)."""
    out = {}

    def transform(el):
        v = np.array(el.text.split(), float)
        t = np.eye(4)
        if el.tag == q('matrix'):
            t = v.reshape(4, 4)
        elif el.tag == q('translate'):
            t[:3, 3] = v
        elif el.tag == q('scale'):
            t[:3, :3] = np.diag(v)
        elif el.tag == q('rotate'):          # as (x y z) en hoek in graden
            axis, a = v[:3] / np.linalg.norm(v[:3]), np.radians(v[3])
            k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
            t[:3, :3] = np.eye(3) + np.sin(a) * k + (1 - np.cos(a)) * k @ k
        return t

    def walk(node, parent):
        m = parent
        for el in node:              # COLLADA: transformaties in documentvolgorde
            if el.tag in (q('matrix'), q('translate'), q('rotate'), q('scale')):
                m = m @ transform(el)
        for inst in node.findall(q('instance_geometry')):
            gid = inst.get('url')[1:]
            assert gid not in out, f'geometrie {gid} wordt vaker gebruikt'
            out[gid] = m
        for child in node.findall(q('node')):
            walk(child, m)

    for scene in root.iter(q('visual_scene')):
        for node in scene.findall(q('node')):
            walk(node, np.eye(4))
    return out


def edit_polygons(dae_in, dae_out, keep=None, double_sided=False):
    """Schrijf dae_in naar dae_out met alleen de polygonen waarvoor keep(world_xyz) waar is,
    en bij double_sided ook elk polygoon nog eens in omgekeerde volgorde (achterkant)."""
    tree = ET.parse(dae_in)
    root = tree.getroot()
    unit = float(root.find(f'{q("asset")}/{q("unit")}').get('meter'))
    matrices = node_matrices(root)
    for geom in root.iter(q('geometry')):
        mesh = geom.find(q('mesh'))
        sources = {s.get('id'): s for s in mesh.findall(q('source'))}
        verts = mesh.find(q('vertices'))
        pos_id = verts.find(f'{q("input")}[@semantic="POSITION"]').get('source')[1:]
        pos = np.array(sources[pos_id].find(q('float_array')).text.split(), float).reshape(-1, 3)
        m = matrices[geom.get('id')]
        world = (m @ np.c_[pos, np.ones(len(pos))].T).T[:, :3] * unit
        if keep:                     # vlakken die door de vloer steken: afkappen op z = 0
            low = world[:, 2] < 0
            flat = world.copy()
            flat[low, 2] = 0
            back = (np.linalg.inv(m) @ np.c_[flat / unit, np.ones(len(pos))].T).T[:, :3]
            pos[low] = back[low]
            sources[pos_id].find(q('float_array')).text = ' '.join(f'{x:.6g}' for x in pos.ravel())
        for prim in list(mesh):
            if prim.tag not in (q('polylist'), q('triangles')):
                continue
            inputs = prim.findall(q('input'))
            stride = max(int(i.get('offset')) for i in inputs) + 1
            vpos = next(int(i.get('offset')) for i in inputs if i.get('semantic') == 'VERTEX')
            idx = np.array(prim.find(q('p')).text.split(), int).reshape(-1, stride)
            vc_el = prim.find(q('vcount'))
            counts = (np.array(vc_el.text.split(), int) if vc_el is not None
                      else np.full(int(prim.get('count')), 3))
            polys = np.split(idx, np.cumsum(counts)[:-1])
            if keep:
                polys = [p for p in polys if keep(world[p[:, vpos]])]
            if double_sided:
                polys = polys + [p[::-1] for p in polys]
            prim.set('count', str(len(polys)))
            prim.find(q('p')).text = ' '.join(map(str, np.concatenate(polys).ravel())) if polys else ''
            if vc_el is not None:
                vc_el.text = ' '.join(str(len(p)) for p in polys)
    tree.write(dae_out, xml_declaration=True, encoding='utf-8')


def link_textures(dae_src, out_meshes):
    """Relatieve symlinks naar de texturen naast de originele DAE."""
    for img in re.findall(r'<init_from>([^<#]+\.(?:png|jpg))</init_from>', open(dae_src).read(), re.I):
        link = os.path.join(out_meshes, img)
        if not os.path.lexists(link):
            os.symlink(os.path.relpath(os.path.join(os.path.dirname(dae_src), img), out_meshes), link)


def make_model(name):
    src = source_dir(name)
    out = os.path.join(HERE, name + SUFFIX)
    os.makedirs(out, exist_ok=True)
    root = ET.parse(os.path.join(src, 'model.sdf')).getroot()
    model = root.find('model')
    model.set('name', name + SUFFIX)
    for link in model.findall('link'):
        old = link.findall('collision')
        surface = next((c.find('surface') for c in old if c.find('surface') is not None), None)
        for c in old:
            link.remove(c)
        for vis in link.findall('visual'):
            uri = vis.find('geometry/mesh/uri')
            if uri is not None and name in (WALLS,) + CURTAINS:
                dae = os.path.join(AWS, uri.text[len('model://'):])
                meshes = os.path.join(out, 'meshes')
                os.makedirs(meshes, exist_ok=True)
                if name == WALLS:
                    edit_polygons(dae, os.path.join(meshes, os.path.basename(dae)),
                                  keep=lambda xyz: xyz[:, 2].max() >= BELOW_FLOOR)
                else:
                    edit_polygons(dae, os.path.join(meshes, os.path.basename(dae)), double_sided=True)
                link_textures(dae, meshes)
                uri.text = f'model://{name}{SUFFIX}/meshes/{os.path.basename(dae)}'
            col = ET.SubElement(link, 'collision', name='collision_' + vis.get('name'))
            for tag in ('pose', 'geometry'):
                if vis.find(tag) is not None:
                    col.append(copy.deepcopy(vis.find(tag)))
            if surface is not None:
                col.append(copy.deepcopy(surface))
    for el in root.iter():        # oude witruimte weg, anders botst die met indent()
        el.text = el.text.strip() if el.text and el.text.strip() else None
        el.tail = None
    ET.indent(root, '  ')
    ET.ElementTree(root).write(os.path.join(out, 'model.sdf'), xml_declaration=True, encoding='utf-8')
    with open(os.path.join(out, 'model.config'), 'w') as f:
        f.write(f'<?xml version="1.0"?>\n<model>\n  <name>{name}{SUFFIX}</name>\n'
                f'  <version>1.0</version>\n  <sdf version="1.6">model.sdf</sdf>\n'
                f'  <description>{name} met collision = visual (maak_modellen.py)</description>\n'
                f'</model>\n')


if __name__ == '__main__':
    names = sorted(set(re.findall(rf'<uri>model://(\w+){SUFFIX}</uri>', open(WORLD).read())))
    for n in names:
        make_model(n)
        print(n + SUFFIX)
