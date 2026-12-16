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

"""Startpose voor AMCL: opgeslagen pose eerst, dan die van de kaart."""

from hospital_robot_bringup.start_pose import last_pose_file, start_pose
import pytest


@pytest.fixture
def map_file(tmp_path):
    path = tmp_path / 'gebouw.yaml'
    path.write_text('image: gebouw.pgm\ninitial_pose: [1.0, 2.0, 0.5]\n')
    return str(path)


def test_last_pose_file_next_to_map():
    assert last_pose_file('/maps/a/gebouw.yaml') == '/maps/a/gebouw_last_pose.yaml'


def test_map_pose_without_saved_pose(map_file):
    assert start_pose(map_file) == ([1.0, 2.0, 0.5], map_file)


def test_saved_pose_wins(map_file):
    with open(last_pose_file(map_file), 'w') as f:
        f.write('initial_pose: [3.0, -4.0, 1.5]\n')
    assert start_pose(map_file) == ([3.0, -4.0, 1.5], last_pose_file(map_file))


@pytest.mark.parametrize('content', ['initial_pose: [3.0, 4.0]\n', 'initial_pose: [3, {', ''])
def test_broken_saved_pose_falls_back_to_map(map_file, content):
    with open(last_pose_file(map_file), 'w') as f:
        f.write(content)
    assert start_pose(map_file) == ([1.0, 2.0, 0.5], map_file)


def test_no_pose_anywhere(tmp_path):
    path = tmp_path / 'kaal.yaml'
    path.write_text('image: kaal.pgm\n')
    assert start_pose(str(path)) == (None, str(path))
