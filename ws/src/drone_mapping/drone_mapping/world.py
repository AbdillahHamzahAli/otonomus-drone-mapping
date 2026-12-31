"""Titik awal dan rute terbang di sebuah world, dari config/world_<nama>.yaml."""
from dataclasses import dataclass

import numpy as np
import yaml


@dataclass(frozen=True)
class World:
    start: np.ndarray    # x, y di Gazebo; drone selalu mulai menghadap +x
    route: np.ndarray    # (n, 3), koordinat Gazebo

    @property
    def local_route(self):
        """Rute terhadap titik awal. VIO tidak tahu posisi Gazebo: petanya selalu mulai dari nol."""
        return self.route - [*self.start, 0.0]


def load_world(path):
    with open(path) as f:
        data = yaml.safe_load(f)
    return World(np.array(data['start'], float), np.array(data['route'], float).reshape(-1, 3))
