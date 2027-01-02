"""Peta penjelajah yang disusun ulang memakai koreksi RTAB-Map, tanpa ROS."""
import numpy as np

from drone_mapping.geometry import yaw_matrix
from drone_mapping.memory import Correction, Frame, Memory, rebuild
from drone_mapping.voxel_map import VoxelMap

FORWARD = np.array([[0.0, 0, 1], [-1, 0, 0], [0, -1, 0]])      # optik -> FLU, kamera menghadap +x
RAY = np.array([[0.0, 0, 1]])
TURN, SHIFT = yaw_matrix(np.radians(6)), np.array([0.5, 1.0, 0])      # drift VIO di tengah penerbangan


def graph():
    """Drone terbang lurus 10 m ke +y, tetapi VIO bergeser dan berputar di tengah jalan."""
    odometry, optimized = {}, {}
    for i in range(11):
        true = np.array([0.0, i, 1.5]), np.eye(3)
        R, t = (TURN, SHIFT) if i > 5 else (np.eye(3), np.zeros(3))
        optimized[i] = true
        odometry[i] = float(i), R @ true[0] + t, R @ true[1]
    return optimized, odometry, (-TURN.T @ SHIFT, TURN.T)      # map_to_odom = kebalikan drift sekarang


def test_recent_places_stay_and_old_places_move_to_where_they_are_from_here():
    optimized, odometry, map_to_odom = graph()
    correction = Correction.from_graph(optimized, odometry, map_to_odom)
    now = odometry[10][1]
    assert np.allclose(correction.apply(10.0, now), now)
    assert np.allclose(correction.apply(99.0, now), now)        # lebih baru dari graf
    old = correction.apply(0.0, odometry[0][1])
    assert np.isclose(np.linalg.norm(old - now), 10.0)          # jarak sebenarnya; menurut VIO bukan 10 m
    assert not np.isclose(np.linalg.norm(odometry[0][1] - now), 10.0, atol=0.5)


def test_rebuilt_map_has_the_obstacle_at_its_true_distance():
    optimized, odometry, map_to_odom = graph()
    memory = Memory()
    for i in (0, 10):       # dinding 3 m di depan, dilihat di awal dan di akhir
        _, position, rotation = odometry[i]
        memory.add(Frame(float(i), position, rotation @ FORWARD, np.array([3.0])))
    correction = Correction.from_graph(optimized, odometry, map_to_odom)
    assert memory.shift(correction) > 0.5
    voxels = rebuild(RAY, memory.frames, correction)
    for y in (0.0, 10.0):
        assert voxels.occupied[tuple(voxels.cells(TURN @ [3.0, y, 1.5] + SHIFT))]
    assert voxels.occupied.sum() == 2
    memory.correction = correction
    assert memory.shift(correction) == 0


def test_without_a_graph_nothing_moves():
    memory = Memory()
    memory.add(Frame(0.0, np.zeros(3), FORWARD, np.array([3.0])))
    empty = Correction.from_graph({}, {}, (np.zeros(3), np.eye(3)))
    assert memory.shift(empty) == 0
    direct = VoxelMap()
    direct.integrate(np.zeros(3), RAY @ FORWARD.T, np.array([3.0]))
    assert (rebuild(RAY, memory.frames, empty).evidence == direct.evidence).all()


def test_only_images_of_a_new_view_are_kept():
    memory = Memory()
    frame = lambda x, yaw: Frame(0.0, np.array([x, 0, 0]), yaw_matrix(yaw) @ FORWARD, np.array([3.0]))
    assert memory.add(frame(0, 0))
    assert not memory.add(frame(0.1, 0.05))
    assert memory.add(frame(0.7, 0.05)) and memory.add(frame(0.7, 0.5))
    assert len(memory.frames) == 3
