import math
import os
import xml.etree.ElementTree as ET

import pytest

from turtlebot3_reactive_sim.corridor_map import FREE, OCCUPIED, UNKNOWN, make_grid, write_map
from turtlebot3_reactive_sim.obstacle_spawner import cross_heading, obstacle_sdf

PKG_DIR = os.path.join(os.path.dirname(__file__), '..')


def cell(grid, origin, res, x, y):
    rows = grid[::-1]                      # back to row 0 = min y
    return rows[int((y - origin[1]) / res)][int((x - origin[0]) / res)]


def test_corridor_grid_geometry():
    grid, origin, res = make_grid(length=10.0, width=2.0, wall=0.1, res=0.05)
    assert sum(v == FREE for row in grid for v in row) == 200 * 40     # 10 m x 2 m interior
    assert cell(grid, origin, res, 5.0, 0.0) == FREE
    assert cell(grid, origin, res, 0.3, 0.0) == FREE                   # robot start
    for x, y in [(5.0, -1.05), (5.0, 1.05), (-0.05, 0.0), (10.05, 0.0)]:
        assert cell(grid, origin, res, x, y) == OCCUPIED
    assert cell(grid, origin, res, 5.0, 1.4) == UNKNOWN


def test_shipped_map_matches_generator(tmp_path):
    write_map(str(tmp_path / 'corridor'))
    for ext in ('.pgm', '.yaml'):
        generated = (tmp_path / f'corridor{ext}').read_bytes()
        shipped = open(os.path.join(PKG_DIR, 'maps', f'corridor{ext}'), 'rb').read()
        assert generated == shipped, f'maps/corridor{ext} is stale; regenerate it'


@pytest.mark.parametrize('y,expected', [(0.5, -math.pi / 2), (-0.5, math.pi / 2), (0.0, math.pi / 2)])
def test_cross_heading(y, expected):
    assert cross_heading(y) == pytest.approx(expected)


@pytest.mark.parametrize('shape,tag', [('cylinder', 'cylinder'), ('box', 'box')])
def test_obstacle_sdf_is_valid(shape, tag):
    root = ET.fromstring(obstacle_sdf('obs_1', shape, 0.12, 0.25, 0.3, 0.5, 0.3))
    model = root.find('model')
    assert model.get('name') == 'obs_1'
    assert model.find('link/gravity').text == 'false'
    assert model.find(f'link/collision/geometry/{tag}') is not None
    plugin = model.find('plugin')
    assert 'VelocityControl' in plugin.get('name')
    assert plugin.find('initial_linear').text == '0.3 0 0'


def test_world_walls_match_map():
    """Wall boxes in corridor.sdf enclose exactly the 2 x 10 m map interior."""
    root = ET.parse(os.path.join(PKG_DIR, 'worlds', 'corridor.sdf')).getroot()
    walls = root.find(".//model[@name='corridor_walls']/link")
    inner = {}
    for col in walls.findall('collision'):
        x, y = (float(v) for v in col.find('pose').text.split()[:2])
        sx, sy = (float(v) for v in col.find('geometry/box/size').text.split()[:2])
        inner[col.get('name')] = (x, y, sx, sy)
    assert inner['south'][1] + inner['south'][3] / 2 == pytest.approx(-1.0)
    assert inner['north'][1] - inner['north'][3] / 2 == pytest.approx(1.0)
    assert inner['west'][0] + inner['west'][2] / 2 == pytest.approx(0.0)
    assert inner['east'][0] - inner['east'][2] / 2 == pytest.approx(10.0)
