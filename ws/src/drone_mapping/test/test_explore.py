"""Jelajah di ruangan tiruan 10 x 6 x 4 m dengan sekat di x = 5 yang berlubang di y > 1, tanpa Gazebo."""
import math

import numpy as np
import pytest

from drone_mapping.drone import BODY_HALF_WIDTH
from drone_mapping.explore import Planner, path_blocked
from drone_mapping.voxel_map import MAX_RANGE, SIZE, VoxelMap

LOW, HIGH = np.array([-1.0, -3.0, -0.2]), np.array([9.0, 3.0, 3.8])


def solid(p):
    wall = (abs(p[..., 0] - 5) < 0.15) & (p[..., 1] < 1)
    return ((p < LOW) | (p > HIGH)).any(axis=-1) | wall


def look(voxels, position, yaw):
    """Satu gambar depth: 73 x 58 derajat."""
    y, z = (a.ravel() for a in np.meshgrid(np.linspace(-0.74, 0.74, 60), np.linspace(-0.55, 0.55, 45)))
    c, s = math.cos(yaw), math.sin(yaw)
    rays = np.column_stack([c - s * y, s + c * y, z])
    t = np.arange(0.05, MAX_RANGE + 1, 0.05)
    hit = solid(position + rays[:, None] * t[:, None])
    voxels.integrate(position, rays, np.where(hit.any(axis=1), t[hit.argmax(axis=1)], np.inf))


@pytest.fixture
def start():
    voxels, position = VoxelMap(), np.array([1.0, 0.0, 1.6])
    voxels.mark_free(position, 1.2, 0.0, 2.4)
    for yaw in np.arange(0, 2 * math.pi, 0.5):
        look(voxels, position, yaw)
    return voxels, position


def state(voxels, point):
    cell = tuple(voxels.cells(np.array(point)))
    return 'terisi' if voxels.occupied[cell] else 'kosong' if voxels.known[cell] else 'belum'


def test_map_separates_free_occupied_and_unknown(start):
    voxels, _ = start
    assert state(voxels, [3.0, 0.0, 1.6]) == 'kosong'
    assert state(voxels, [4.9, 0.0, 1.6]) == 'terisi'
    assert state(voxels, [7.0, -2.0, 1.6]) == 'belum'     # di balik sekat


def test_an_obstacle_that_moved_away_disappears():
    voxels, ray = VoxelMap(), np.array([[1.0, 0, 0]])
    for _ in range(5):
        voxels.integrate(np.zeros(3), ray, np.array([3.0]))
    assert state(voxels, [3.0, 0, 0]) == 'terisi'
    for _ in range(5):
        voxels.integrate(np.zeros(3), ray, np.array([5.0]))
    assert state(voxels, [3.0, 0, 0]) == 'kosong'


def test_explores_behind_the_wall_without_touching_it_and_then_stops(start):
    voxels, position = start
    yaw = 0.0
    for goal in range(40):
        planner = Planner(voxels, position, (0.8, 3.0), seed=goal)
        view = planner.best_view(yaw)
        if view is None:
            break
        for a, b in zip(view.path, view.path[1:]):
            points = np.linspace(a, b, 40)
            around = BODY_HALF_WIDTH * np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 0.5], [0, 0, -0.5]])
            assert not solid(points[:, None] + around).any()
            for p in points[::8]:
                look(voxels, p, math.atan2(*(b - a)[[1, 0]]))
        position, yaw = view.path[-1], view.yaw
        look(voxels, position, yaw)
    assert view is None
    assert state(voxels, [7.0, -2.0, 1.6]) == 'kosong'
    home = Planner(voxels, position, (0.8, 3.0)).path_near(np.array([1.0, 0, 1.6]))
    assert np.linalg.norm(home[-1] - [1.0, 0, 1.6]) < 3 * SIZE


def test_no_path_when_nothing_is_known():
    voxels = VoxelMap()
    voxels.integrate(np.zeros(3), np.array([[1.0, 0, 0]]), np.array([3.0]))
    planner = Planner(voxels, np.zeros(3), (0.0, 3.0))
    assert planner.best_view(0.0) is None and planner.path_near(np.zeros(3)) is None


def test_an_obstacle_on_the_path_is_noticed_but_leaving_it_is_allowed():
    voxels = VoxelMap()
    voxels.integrate(np.zeros(3), np.array([[1.0, 0, 0]]), np.array([3.0]))
    path = np.linspace([0.0, 0, 0], [5.0, 0, 0], 30)
    assert path_blocked(voxels, path, np.zeros(3))
    assert not path_blocked(voxels, path + [0, 1.0, 0], np.array([0, 1.0, 0]))      # lewat di sampingnya
    close = np.array([2.6, 0, 0])
    assert path_blocked(voxels, np.linspace(close, [5.0, 0, 0], 20), close)
    assert not path_blocked(voxels, np.linspace(close, [0.0, 0, 0], 20), close)


def test_path_to_the_cell_of_the_drone_is_not_empty(start):
    """Tujuan di tempat yang sama dengan arah hadap lain: pernah menjatuhkan explorer di tengah penerbangan."""
    voxels, position = start
    planner = Planner(voxels, position, (1.0, 3.0))
    path = planner.path_to(planner.start)
    assert len(path) == 2
    assert np.linalg.norm(path[-1] - position) < SIZE * 2
