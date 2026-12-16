# Copyright 2026 Improvia
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Startpose voor AMCL: de laatst opgeslagen pose (PoseSaverNode), anders die van de kaart."""

import os

import yaml


def last_pose_file(map_file):
    """Return <map dir>/<map name>_last_pose.yaml: hoort bij precies deze kaart."""
    name = os.path.splitext(os.path.basename(map_file))[0]
    return os.path.join(os.path.dirname(map_file), f'{name}_last_pose.yaml')


def _read_pose(path):
    with open(path) as f:
        pose = (yaml.safe_load(f) or {}).get('initial_pose')
    if pose is None:
        return None
    if len(pose) != 3:
        raise ValueError(f'initial_pose in {path} moet [x, y, yaw] zijn, niet {pose}')
    return [float(v) for v in pose]


def start_pose(map_file):
    """
    Return ([x, y, yaw] or None, source).

    Eerst de opgeslagen pose; is die er niet of onleesbaar, dan 'initial_pose' uit de
    map-yaml; None: de initial_pose uit de Nav2-params.
    """
    saved = last_pose_file(map_file)
    if os.path.exists(saved):
        try:
            pose = _read_pose(saved)
            if pose is not None:
                return pose, saved
        except (OSError, ValueError, TypeError, yaml.YAMLError):
            pass   # kapot bestand: liever de startpose van de kaart dan niet starten
    return _read_pose(map_file), map_file
