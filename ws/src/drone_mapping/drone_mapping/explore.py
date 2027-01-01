"""Memilih tujuan jelajah: pandangan yang membuka paling banyak ruang baru, dikurangi waktu tempuhnya.

Semua posisi di frame odom (titik awal drone = nol).
"""
from dataclasses import dataclass
import math

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

from .drone import BASE_HEIGHT, BODY_HALF_WIDTH
from .geometry import wrap
from .voxel_map import SIZE

# Benda yang dipetakan beberapa menit lalu tercatat sedikit bergeser, karena VIO bergeser sekitar 0,6 m dalam 10 menit
OBSTACLE_CLEARANCE = BODY_HALF_WIDTH + 0.55   # meter dari titik tengah drone ke kotak terisi
UNKNOWN_CLEARANCE = BODY_HALF_WIDTH + 0.2     # ke kotak yang belum pernah terlihat
COLLISION_RADIUS = BODY_HALF_WIDTH + 0.3      # saat terbang; lebih kecil, supaya jalur yang baru dibuat lolos
LOOK_AHEAD = 4.0                              # meter jalur di depan drone yang terus dicek
STRIDE = 2                                    # jalur dicari tiap 2 kotak (0,4 m)
VIEW_RANGE = 5.0                              # sedikit di bawah jangkauan peta, supaya yang dihitung pasti terlihat
AZIMUTHS = np.radians(np.arange(0, 360, 10))
ELEVATIONS = np.radians([-25, -15, -5, 5, 15, 25])
VIEW_BINS = 3                                 # kiri-kanan arah hadap: 7 x 10 derajat, kamera 73 derajat
CANDIDATES = 400
MIN_GAIN = 12.0                               # m3; di bawah ini gudang dianggap selesai
TIME_PENALTY = 0.25                           # per detik
SPEED, YAW_RATE = 1.0, 0.9                    # perkiraan rata-rata termasuk mengerem di tiap belokan


@dataclass
class View:
    path: np.ndarray    # (n, 3), mulai dari posisi drone
    yaw: float
    gain: float         # m3 ruang baru


def path_blocked(voxels, path, position):
    """True kalau jalur (titik rapat) di depan drone mendekati kotak terisi.

    Kotak di depan drone baru saja dilihat dengan posisi VIO yang sama, jadi pengecekan ini tidak terpengaruh pergeseran
    VIO, berbeda dengan jalur yang dibuat dari peta lama. Menjauh dari benda yang sudah terlalu dekat tetap boleh.
    """
    path = path[np.linalg.norm(path - position, axis=1).argmin():]
    ahead = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])
    points = path[ahead < LOOK_AHEAD]
    reach = np.arange(-math.ceil(COLLISION_RADIUS / SIZE), math.ceil(COLLISION_RADIUS / SIZE) + 1)
    around = np.stack(np.meshgrid(reach, reach, reach, indexing='ij'), -1).reshape(-1, 3)
    cells = voxels.cells(points)[:, None] + around
    solid = voxels.inside(cells)
    solid[solid] = voxels.evidence[tuple(cells[solid].T)] > 0
    centers = voxels.centers(cells)
    gap = np.linalg.norm(centers - points[:, None], axis=-1)
    gap_now = np.linalg.norm(centers - position, axis=-1)
    return bool((solid & (gap < COLLISION_RADIUS) & (gap < gap_now - 0.05)).any())


class Planner:
    """Potret peta pada satu saat: ruang yang aman dan jalur terpendek dari posisi drone."""

    def __init__(self, voxels, position, heights, seed=0):
        """heights = (terendah, tertinggi) dari lantai titik awal."""
        self.voxels, self.position = voxels, np.asarray(position, float)
        known = np.nonzero(voxels.known)
        pad = math.ceil(OBSTACLE_CLEARANCE / SIZE) + 1
        self.low = np.maximum([a.min() - pad for a in known], 0)
        high = np.minimum([a.max() + pad + 1 for a in known], voxels.shape)
        box = tuple(slice(a, b) for a, b in zip(self.low, high))
        self.known, self.occupied = voxels.known[box], voxels.occupied[box]
        safe = (distance_transform_edt(~self.occupied) * SIZE >= OBSTACLE_CLEARANCE) \
            & (distance_transform_edt(self.known) * SIZE >= UNKNOWN_CLEARANCE)
        z = voxels.centers(np.column_stack([np.zeros((safe.shape[2], 2)), np.arange(safe.shape[2]) + self.low[2]]))[:, 2]
        self.safe = safe & (z + BASE_HEIGHT >= heights[0]) & (z + BASE_HEIGHT <= heights[1])
        self.rng = np.random.default_rng(seed)
        self._search()

    def _cell(self, points):
        return self.voxels.cells(np.asarray(points)) - self.low

    def _points(self, cells):
        return self.voxels.centers(cells + self.low)

    def _search(self):
        """Dijkstra ke semua kotak aman, 26 arah."""
        grid = self.safe[::STRIDE, ::STRIDE, ::STRIDE]
        self.nodes = np.argwhere(grid)
        self.distance = np.full(len(self.nodes), np.inf)
        if not len(self.nodes):
            return
        number = np.full(np.add(grid.shape, 2), -1)
        number[tuple((self.nodes + 1).T)] = np.arange(len(self.nodes))
        rows, cols, weights = [], [], []
        for step in np.ndindex(3, 3, 3):
            step = np.array(step) - 1
            if tuple(step) <= (0, 0, 0):
                continue
            other = number[tuple((self.nodes + 1 + step).T)]
            linked = np.nonzero(other >= 0)[0]
            rows.append(linked)
            cols.append(other[linked])
            weights.append(np.full(len(linked), np.linalg.norm(step) * STRIDE * SIZE))
        graph = coo_matrix((np.concatenate(weights), (np.concatenate(rows), np.concatenate(cols))),
                           shape=(len(self.nodes),) * 2).tocsr()
        gap = np.linalg.norm(self._points(self.nodes * STRIDE) - self.position, axis=1)
        self.start = int(gap.argmin())
        if gap[self.start] > 1.0:     # drone di luar ruang aman; jangan menebak jalan keluar yang jauh
            return
        self.distance, self.previous = dijkstra(graph, directed=False, indices=self.start, return_predecessors=True)

    # --- Jalur ---

    def clear(self, a, b):
        """Garis lurus a-b seluruhnya di ruang aman."""
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(int(np.linalg.norm(b - a) / (SIZE / 2)), 1) + 1
        cells = self._cell(np.linspace(a, b, n))
        inside = ((cells >= 0) & (cells < self.safe.shape)).all(axis=1)
        return bool(inside.all() and self.safe[tuple(cells.T)].all())

    def path_to(self, node):
        chain = [node]
        while chain[-1] != self.start:
            chain.append(self.previous[chain[-1]])
        points = self._points(self.nodes[chain[::-1]] * STRIDE)
        # Buang titik yang bisa dilewati lurus
        path, i = [points[0]], 0
        while i < len(points) - 1:
            j = next(j for j in range(len(points) - 1, i, -1) if j == i + 1 or self.clear(points[i], points[j]))
            path.append(points[j])
            i = j
        # Kotak drone sendiri tetap dikirim: tujuannya bisa di tempat yang sama, hanya dengan arah hadap lain
        if len(path) > 1 and self.clear(self.position, path[1]):
            path = path[1:]
        return np.array([self.position, *path])

    def path_near(self, target):
        """Jalur ke kotak terjangkau yang paling dekat dengan `target`."""
        reachable = np.nonzero(np.isfinite(self.distance))[0]
        if not len(reachable):
            return None
        gap = np.linalg.norm(self._points(self.nodes[reachable] * STRIDE) - target, axis=1)
        return self.path_to(reachable[gap.argmin()])

    # --- Pandangan ---

    def gains(self, points):
        """(n, azimuth) ruang belum diketahui yang terlihat dari tiap titik, m3."""
        step = SIZE
        radii = np.arange(0.6, VIEW_RANGE, step)
        az, el = np.meshgrid(AZIMUTHS, ELEVATIONS, indexing='ij')
        rays = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1)      # (az, el, 3)
        cells = self._cell(points[:, None, None, None] + rays[None, :, :, None] * radii[:, None])
        inside = ((cells >= 0) & (cells < self.safe.shape)).all(axis=-1)
        cells = tuple(np.moveaxis(np.where(inside[..., None], cells, 0), -1, 0))
        blocked = np.logical_or.accumulate(self.occupied[cells] & inside, axis=-1)
        unknown = ~(self.known[cells] & inside) & ~blocked
        solid_angle = np.cos(ELEVATIONS) * np.radians(10) ** 2
        return np.einsum('naer,e,r->na', unknown, solid_angle, radii ** 2 * step)

    def best_view(self, yaw):
        """Pandangan terbaik, atau None kalau tidak ada lagi yang layak didatangi."""
        reachable = np.nonzero(np.isfinite(self.distance))[0]
        if not len(reachable):
            return None
        if len(reachable) > CANDIDATES:
            reachable = self.rng.choice(reachable, CANDIDATES, replace=False)
        gains = self.gains(self._points(self.nodes[reachable] * STRIDE))
        window = sum(np.roll(gains, k, axis=1) for k in range(-VIEW_BINS, VIEW_BINS + 1))
        turn = np.abs(wrap(AZIMUTHS - yaw))
        time = np.where(self.distance[reachable, None] > 1.0, self.distance[reachable, None] / SPEED, turn / YAW_RATE)
        score = np.where(window >= MIN_GAIN, window * np.exp(-TIME_PENALTY * time), 0)
        i, k = np.unravel_index(score.argmax(), score.shape)
        if score[i, k] <= 0:
            return None
        return View(self.path_to(reachable[i]), float(wrap(AZIMUTHS[k])), float(window[i, k]))
