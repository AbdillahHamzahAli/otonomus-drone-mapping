"""Lintasan minimum-jerk: polinomial derajat 5 per segmen dengan percepatan kontinu."""
from dataclasses import dataclass

import numpy as np


def _boundary_matrix(T):
    """Koefisien c (c0..c5) dari [p0 v0 a0 p1 v1 a1]."""
    A = np.zeros((6, 6))
    A[0, 0] = A[1, 1] = 1.0
    A[2, 2] = 2.0
    A[3] = [T ** i for i in range(6)]
    A[4] = [i * T ** (i - 1) if i > 0 else 0.0 for i in range(6)]
    A[5] = [i * (i - 1) * T ** (i - 2) if i > 1 else 0.0 for i in range(6)]
    return np.linalg.inv(A)


def _jerk_cost(T):
    Q = np.zeros((6, 6))
    for i in range(3, 6):
        for j in range(3, 6):
            ki, kj = i * (i - 1) * (i - 2), j * (j - 1) * (j - 2)
            Q[i, j] = ki * kj * T ** (i + j - 5) / (i + j - 5)
    return Q


@dataclass
class Trajectory:
    times: np.ndarray    # batas segmen, mulai dari 0
    coeffs: np.ndarray   # (segmen, 6, 3)

    @property
    def duration(self):
        return float(self.times[-1])

    def sample(self, t):
        """Posisi, kecepatan, percepatan pada waktu t (dijepit ke rentang lintasan)."""
        t = min(max(t, 0.0), self.duration)
        k = min(int(np.searchsorted(self.times, t, side='right')) - 1, len(self.coeffs) - 1)
        s = t - self.times[k]
        c = self.coeffs[k]
        pos = sum(c[i] * s ** i for i in range(6))
        vel = sum(i * c[i] * s ** (i - 1) for i in range(1, 6))
        acc = sum(i * (i - 1) * c[i] * s ** (i - 2) for i in range(2, 6))
        return pos, vel, acc

    def max_acceleration(self, step=0.05):
        return max(np.linalg.norm(self.sample(t)[2]) for t in np.arange(0.0, self.duration + step, step))


def min_jerk(points, velocities, durations, start_acc, end_acc=None):
    """points, velocities: (n, 3) di tiap titik; durations: n-1 segmen."""
    points, velocities = np.asarray(points, float), np.asarray(velocities, float)
    n = len(points)
    end_acc = np.zeros(3) if end_acc is None else np.asarray(end_acc, float)
    acc = np.zeros((n, 3))
    acc[0], acc[-1] = start_acc, end_acc

    maps = [_boundary_matrix(T) for T in durations]
    costs = [M.T @ _jerk_cost(T) @ M for M, T in zip(maps, durations)]
    if n > 2:
        H, g = np.zeros((n, n)), np.zeros((n, 3))
        for k, C in enumerate(costs):
            known = np.array([points[k], velocities[k], points[k + 1], velocities[k + 1]])
            for row, i in ((2, k), (5, k + 1)):
                for col, j in ((2, k), (5, k + 1)):
                    H[i, j] += C[row, col]
                g[i] += C[row, [0, 1, 3, 4]] @ known
        free = slice(1, n - 1)
        rhs = -(g[free] + np.outer(H[free, 0], acc[0]) + np.outer(H[free, -1], acc[-1]))
        acc[free] = np.linalg.solve(H[free, free], rhs)

    coeffs = np.array([M @ np.array([points[k], velocities[k], acc[k],
                                     points[k + 1], velocities[k + 1], acc[k + 1]])
                       for k, M in enumerate(maps)])
    return Trajectory(np.concatenate([[0.0], np.cumsum(durations)]), coeffs)


def plan_to_point(pos, vel, acc, target, speed):
    target = np.asarray(target, float)
    duration = max(1.9 * np.linalg.norm(target - pos) / speed, 1.0)
    return min_jerk([pos, target], [vel, np.zeros(3)], [duration], acc)
