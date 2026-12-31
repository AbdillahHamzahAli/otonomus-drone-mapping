#!/usr/bin/env python3
"""Ketelitian peta: jarak tiap titik peta (.ply) ke permukaan asli model 3D world.

Pemakaian: ./dronectl python3 /project/scripts/map_error.py PETA.ply [...] [--world gudang]
Peta dianggap mulai di titik awal drone, tanpa disejajarkan lagi, jadi galat VIO ikut terhitung.
"""
import argparse
import json
import os
from pathlib import Path
import struct

import numpy as np
from scipy.spatial import cKDTree

from drone_mapping.drone import BASE_HEIGHT
from drone_mapping.world import load_world

ROOT = Path(__file__).parents[1]
SPACING = 0.04      # meter antartitik contoh di permukaan asli
SEEN = 0.10         # permukaan dianggap terpetakan kalau ada titik peta sedekat ini
TYPES = {'float': '<f4', 'float32': '<f4', 'double': '<f8', 'uchar': 'u1', 'uint8': 'u1', 'int': '<i4', 'uint': '<u4'}


def read_ply(path):
    data = Path(path).read_bytes()
    end = data.index(b'end_header\n') + len(b'end_header\n')
    lines = [line.split() for line in data[:end].decode().splitlines()]
    assert ['format', 'binary_little_endian', '1.0'] in lines, 'hanya PLY biner'
    count = next(int(w[2]) for w in lines if w[:2] == ['element', 'vertex'])
    first = next(i for i, w in enumerate(lines) if w[:2] == ['element', 'vertex'])
    fields = []
    for words in lines[first + 1:]:
        if words[0] != 'property':
            break
        fields.append((words[2], TYPES[words[1]]))
    points = np.frombuffer(data, np.dtype(fields), count, end)
    points = np.column_stack([points[k] for k in 'xyz']).astype(float)
    return points[np.isfinite(points).all(axis=1)]


def node_matrix(node):
    if 'matrix' in node:
        return np.reshape(node['matrix'], (4, 4)).T
    x, y, z, w = node.get('rotation', [0, 0, 0, 1])
    M = np.eye(4)
    M[:3, :3] = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                          [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                          [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]) \
        * node.get('scale', [1, 1, 1])
    M[:3, 3] = node.get('translation', [0, 0, 0])
    return M


def read_triangles(path):
    """(n, 3, 3) dari file GLB, pada koordinat world."""
    data = Path(path).read_bytes()
    length = struct.unpack('<I', data[12:16])[0]
    doc, binary = json.loads(data[20:20 + length]), data[28 + length:]

    def accessor(index, dtype, width):
        a = doc['accessors'][index]
        view = doc['bufferViews'][a['bufferView']]
        return np.frombuffer(binary, dtype, a['count'] * width, view.get('byteOffset', 0) + a.get('byteOffset', 0))

    out = []

    def visit(index, parent):
        node = doc['nodes'][index]
        M = parent @ node_matrix(node)
        if 'mesh' in node:
            for primitive in doc['meshes'][node['mesh']]['primitives']:
                vertices = accessor(primitive['attributes']['POSITION'], '<f4', 3).reshape(-1, 3)
                kind = {5121: 'u1', 5123: '<u2', 5125: '<u4'}[doc['accessors'][primitive['indices']]['componentType']]
                faces = accessor(primitive['indices'], kind, 1).reshape(-1, 3)
                out.append((vertices @ M[:3, :3].T + M[:3, 3])[faces])
        for child in node.get('children', []):
            visit(child, M)

    for root in doc['scenes'][doc.get('scene', 0)]['nodes']:
        visit(root, np.eye(4))
    return np.concatenate(out)


def sample_surface(triangles, spacing, rng):
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1) / 2
    pick = np.repeat(np.arange(len(area)), rng.poisson(area / spacing ** 2 * 2))
    u, v = np.sqrt(rng.random(len(pick))), rng.random(len(pick))
    return (1 - u)[:, None] * a[pick] + (u * (1 - v))[:, None] * b[pick] + (u * v)[:, None] * c[pick]


def compare(cloud, surface):
    error = cKDTree(surface).query(cloud, workers=4)[0]
    seen = np.isfinite(cKDTree(cloud).query(surface, distance_upper_bound=SEEN, workers=4)[0])
    return {'titik': len(cloud), 'median_cm': 100 * np.median(error), 'p90_cm': 100 * np.percentile(error, 90),
            'di_bawah_10cm_%': 100 * (error < 0.1).mean(), 'permukaan_terpetakan_%': 100 * seen.mean()}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('clouds', nargs='+')
    parser.add_argument('--world', default='gudang')
    args = parser.parse_args()
    start = load_world(ROOT / f'ws/src/drone_mapping/config/world_{args.world}.yaml').start
    model = ROOT / f'sim/models/{args.world}/{args.world}.glb'
    surface = sample_surface(read_triangles(model), SPACING, np.random.default_rng(0))
    for path in args.clouds:
        result = compare(read_ply(path) + [*start, BASE_HEIGHT], surface)
        print(os.path.basename(path), ' '.join(f'{k}={v:.3g}' if isinstance(v, float) else f'{k}={v}' for k, v in result.items()))
