"""Peta kotak untuk terbang: tiap kotak belum diketahui, kosong, atau terisi. Dibuat dari depth dan posisi VIO.

Terpisah dari peta RTAB-Map karena harus sefrekuensi dengan posisi yang dipakai terbang dan tidak boleh meloncat.
"""
import numpy as np

SIZE = 0.2                              # meter per kotak
EXTENT = np.array([60.0, 60.0, 9.0])    # meter; titik awal drone di tengah
ORIGIN = np.array([-30.0, -30.0, -1.0])
MAX_RANGE = 6.0                         # meter; depth OAK-D asli makin kasar di atas ini
HIT, MISS, LIMITS = 3, 1, (-3, 4)       # bobot terisi/kosong; batasnya kecil supaya peta cepat berubah


class VoxelMap:
    def __init__(self):
        self.shape = tuple(np.round(EXTENT / SIZE).astype(int))
        self.evidence = np.zeros(self.shape, np.int8)
        self.known = np.zeros(self.shape, bool)
        self._slot = np.zeros(self.evidence.size, np.int32)     # bantuan untuk _unique

    @property
    def occupied(self):
        return self.evidence > 0

    def cells(self, points):
        return np.floor((points - ORIGIN) / SIZE).astype(np.int32)

    def centers(self, cells):
        return (np.asarray(cells) + 0.5) * SIZE + ORIGIN

    def inside(self, cells):
        return ((cells >= 0) & (cells < self.shape)).all(axis=-1)

    def _unique(self, index):
        """Seperti np.unique tetapi tanpa mengurutkan: dari nomor yang sama, yang ditulis terakhir yang dipakai."""
        number = np.arange(len(index), dtype=np.int32)
        self._slot[index] = number
        return index[self._slot[index] == number]

    def mark_free(self, center, radius, bottom, top):
        """Tabung yang dianggap kosong, untuk ruang di sekitar titik lepas landas yang tidak terlihat kamera."""
        lo, hi = self.cells(np.array([[*(center[:2] - radius), bottom], [*(center[:2] + radius), top]]))
        grid = np.stack(np.meshgrid(*(np.arange(a, b + 1) for a, b in zip(lo, hi)), indexing='ij'), -1).reshape(-1, 3)
        near = np.linalg.norm(self.centers(grid)[:, :2] - center[:2], axis=1) <= radius
        grid = tuple(grid[near & self.inside(grid)].T)
        self.known[grid] = True
        self.evidence[grid] = np.minimum(self.evidence[grid], 0)

    def integrate(self, origin, directions, depth):
        """directions: (n, 3) di dunia untuk kedalaman 1 m sepanjang sumbu kamera; depth: (n,), inf = tidak ada pantulan."""
        length = np.linalg.norm(directions, axis=1)
        distance = np.where(np.isnan(depth), 0, depth) * length
        hit = (distance > 0) & (distance <= MAX_RANGE)
        steps = np.arange(SIZE / 4, MAX_RANGE, SIZE / 2)
        ray, step = np.nonzero(steps[None, :] < np.minimum(distance, MAX_RANGE)[:, None] - SIZE / 2)
        # Dalam satuan kotak dan presisi tunggal: sekitar 270 ribu titik per gambar
        start = ((origin - ORIGIN) / SIZE).astype(np.float32)
        unit = (directions / (length[:, None] * SIZE)).astype(np.float32)
        solid = self._index(start, unit[hit], distance[hit].astype(np.float32))
        free = self._index(start, unit[ray], steps.astype(np.float32)[step])
        self._slot[free] = 0
        self._slot[solid] = 1
        free = free[self._slot[free] == 0]
        flat_evidence, flat_known = self.evidence.reshape(-1), self.known.reshape(-1)
        flat_evidence[free] = np.maximum(flat_evidence[free] - MISS, LIMITS[0])
        flat_evidence[solid] = np.minimum(flat_evidence[solid] + HIT, LIMITS[1])
        flat_known[free] = flat_known[solid] = True

    def _index(self, start, unit, distance):
        """Nomor kotak (tanpa yang berulang) di titik start + unit * distance, dalam satuan kotak."""
        index, inside = 0, True
        for axis, size in enumerate(self.shape):
            along = unit[:, axis] * distance + start[axis]
            inside = inside & (along >= 0) & (along < size)
            index = index * size + along.astype(np.int32)
        return self._unique(index[inside])
