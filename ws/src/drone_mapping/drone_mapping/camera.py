"""Model kamera pinhole dari config/camera.yaml."""
from dataclasses import dataclass
import math

import numpy as np
import yaml


@dataclass(frozen=True)
class Camera:
    width: int
    height: int
    focal: float
    offset: np.ndarray      # posisi di base_link
    body_from_optical: np.ndarray

    @classmethod
    def from_params(cls, width, height, hfov, position, pitch_up, **_):
        c, s = math.cos(pitch_up), math.sin(pitch_up)
        body_from_camera = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])   # FLU, mendongak
        camera_from_optical = np.array([[0.0, 0, 1], [-1, 0, 0], [0, -1, 0]])
        return cls(width, height, width / 2 / math.tan(hfov / 2), np.array(position, dtype=float),
                   body_from_camera @ camera_from_optical)

    @property
    def center(self):
        """Titik tengah gambar. Piksel 0 berpusat di 0, jadi tengahnya 319,5 dan bukan 320 untuk lebar 640."""
        return (self.width - 1) / 2, (self.height - 1) / 2

    def pose_in_world(self, position, rotation):
        """Posisi kamera dan rotasi optik->dunia dari pose base_link."""
        return position + rotation @ self.offset, rotation @ self.body_from_optical

    def project(self, points, cam_pos, cam_rot):
        """Titik dunia -> piksel. Titik di belakang kamera menjadi NaN."""
        p = (np.asarray(points) - cam_pos) @ cam_rot
        z = np.where(p[:, 2] > 0.05, p[:, 2], np.nan)
        return np.stack([self.focal * p[:, 0] / z + self.center[0],
                         self.focal * p[:, 1] / z + self.center[1]], axis=1)

    def inside(self, pixels, margin=0.0):
        with np.errstate(invalid='ignore'):
            return ((pixels[:, 0] >= margin) & (pixels[:, 0] < self.width - margin) &
                    (pixels[:, 1] >= margin) & (pixels[:, 1] < self.height - margin))


def load_camera(path):
    with open(path) as f:
        return Camera.from_params(**yaml.safe_load(f))
