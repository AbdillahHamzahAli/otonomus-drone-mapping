"""Ingatan penjelajah: gambar depth yang mewakili tiap tempat, untuk menyusun ulang peta setelah RTAB-Map mengoreksi drift.

Semua tetap di frame odom, yang dipakai terbang. Yang digeser adalah tempat lama: posisinya dihitung ulang terhadap posisi
drone sekarang. Tempat yang baru dilihat tidak bergeser, jadi jalur yang sedang diterbangi tetap berlaku.
"""
from dataclasses import dataclass

import numpy as np

from .voxel_map import VoxelMap

MOVED, TURNED = 0.6, np.radians(20)     # gambar disimpan setelah kamera pindah (meter) atau berputar sejauh ini
REACH = 3.0                             # meter di depan kamera; di sini pergeseran akibat koreksi diukur


@dataclass
class Frame:
    stamp: float            # detik
    origin: np.ndarray      # posisi kamera di odom saat itu
    rotation: np.ndarray    # optik -> odom saat itu
    depth: np.ndarray       # (n,), satu per sinar


class Correction:
    """Transformasi odom lama -> odom sekarang untuk tiap saat, dari graf RTAB-Map."""

    def __init__(self, stamps=(), rotations=None, offsets=None):
        self.stamps = np.asarray(stamps, float)
        self.rotations, self.offsets = rotations, offsets

    @classmethod
    def from_graph(cls, optimized, odometry, map_to_odom):
        """optimized: {id: (posisi, rotasi) di map}; odometry: {id: (stamp, posisi, rotasi) di odom}; map_to_odom: (posisi, rotasi)."""
        ids = sorted(optimized.keys() & odometry.keys(), key=lambda i: odometry[i][0])
        if not ids:
            return cls()
        p_map, R_map = (np.array([optimized[i][k] for i in ids]) for k in (0, 1))
        p_odom, R_odom = (np.array([odometry[i][k] for i in ids]) for k in (1, 2))
        position, rotation = map_to_odom
        R = rotation.T @ R_map @ R_odom.transpose(0, 2, 1)
        return cls([odometry[i][0] for i in ids], R, (p_map - position) @ rotation - np.einsum('nij,nj->ni', R, p_odom))

    def at(self, stamps):
        """(rotasi, geseran) untuk tiap saat, dari titik graf yang paling dekat waktunya."""
        stamps = np.atleast_1d(stamps)
        if not len(self.stamps):
            return np.tile(np.eye(3), (len(stamps), 1, 1)), np.zeros((len(stamps), 3))
        right = np.searchsorted(self.stamps, stamps).clip(1, max(len(self.stamps) - 1, 1))
        left = right - 1
        right = np.minimum(right, len(self.stamps) - 1)
        near = np.where(stamps - self.stamps[left] < self.stamps[right] - stamps, left, right)
        return self.rotations[near], self.offsets[near]

    def apply(self, stamp, point):
        R, t = self.at(stamp)
        return R[0] @ point + t[0]


def rebuild(rays, frames, correction, cleared=None):
    """Peta baru dari `frames`. cleared: argumen mark_free untuk ruang di titik lepas landas."""
    voxels = VoxelMap()
    if cleared is not None:
        voxels.mark_free(*cleared)
    add_frames(voxels, rays, frames, correction)
    return voxels


def add_frames(voxels, rays, frames, correction):
    for frame in frames:
        R, t = correction.at(frame.stamp)
        voxels.integrate(R[0] @ frame.origin + t[0], rays @ (R[0] @ frame.rotation).T, frame.depth)


class Memory:
    def __init__(self):
        self.frames = []
        self.correction = Correction()      # yang sudah dipakai di peta sekarang

    def add(self, frame):
        """Simpan kalau kamera sudah cukup jauh berpindah atau berputar sejak gambar terakhir yang disimpan."""
        if self.frames:
            last = self.frames[-1]
            angle = np.arccos(np.clip((np.trace(last.rotation.T @ frame.rotation) - 1) / 2, -1, 1))
            if np.linalg.norm(frame.origin - last.origin) < MOVED and angle < TURNED:
                return False
        self.frames.append(frame)
        return True

    def shift(self, correction):
        """Meter: geseran terbesar isi peta kalau `correction` dipakai menggantikan koreksi sekarang."""
        if not self.frames:
            return 0.0
        stamps = np.array([f.stamp for f in self.frames])
        ahead = np.array([f.origin + REACH * f.rotation[:, 2] for f in self.frames])
        moved = [np.einsum('nij,nj->ni', R, ahead) + t for R, t in (correction.at(stamps), self.correction.at(stamps))]
        return float(np.linalg.norm(moved[0] - moved[1], axis=1).max())
