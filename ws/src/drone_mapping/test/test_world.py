"""Rute harus bebas dari semua kotak dan silinder collision di world-nya."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from drone_mapping.drone import BODY_HALF_HEIGHT, BODY_HALF_WIDTH
from drone_mapping.world import load_world

ROOT = Path(__file__).parents[4]
CONFIG = Path(__file__).parents[1] / 'config'
NAMES = [path.stem.removeprefix('world_') for path in CONFIG.glob('world_*.yaml')]
CLEARANCE = 0.8     # meter dari ujung baling-baling; menampung drift VIO


def obstacles(name):
    """[(nama, pusat, rotasi, setengah ukuran), ...]; silinder dianggap kotak."""
    for collision in ET.parse(ROOT / f'sim/models/{name}/model.sdf').iter('collision'):
        x, y, z, roll, pitch, yaw = map(float, collision.findtext('pose').split())
        (cr, cp, cy), (sr, sp, sy) = np.cos([roll, pitch, yaw]), np.sin([roll, pitch, yaw])
        rotation = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]] \
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        if (size := collision.findtext('geometry/box/size')) is not None:
            half = np.array(size.split(), float) / 2
        else:
            r, length = (float(collision.findtext(f'geometry/cylinder/{k}')) for k in ('radius', 'length'))
            half = np.array([r, r, length / 2])
        yield collision.get('name'), np.array([x, y, z]), rotation, half


def distance(points, center, rotation, half):
    return np.linalg.norm(np.maximum(np.abs((points - center) @ rotation) - half, 0), axis=1)


@pytest.mark.parametrize('name', NAMES)
def test_route_keeps_clear_of_every_obstacle(name):
    route = load_world(CONFIG / f'world_{name}.yaml').route
    points = np.concatenate([np.linspace(a, b, 200) for a, b in zip(route, route[1:])])
    needed = CLEARANCE + max(BODY_HALF_WIDTH, BODY_HALF_HEIGHT)
    close = {n: round(d, 2) for n, *box in obstacles(name) if (d := distance(points, *box).min()) < needed}
    assert not close


@pytest.mark.parametrize('name', NAMES)
def test_takeoff_goes_straight_up_from_the_start(name):
    world = load_world(CONFIG / f'world_{name}.yaml')
    assert np.allclose(world.local_route[0][:2], 0)
    column = np.column_stack([np.tile(world.start, (50, 1)), np.linspace(0.2, world.route[0][2], 50)])
    assert min(distance(column, *box).min() for n, *box in obstacles(name) if n != 'lantai') > CLEARANCE
