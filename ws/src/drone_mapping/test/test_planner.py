import numpy as np
import pytest

from drone_mapping.planner import plan_to_point


@pytest.mark.parametrize('distance', [0.3, 5.0, 20.0])
def test_leg_starts_and_ends_at_rest_within_the_speed_limit(distance):
    target = np.array([distance, 0, 1.8])
    traj = plan_to_point(np.array([0, 0, 1.8]), np.zeros(3), np.zeros(3), target, speed=1.0)
    start, end = traj.sample(0), traj.sample(traj.duration)
    assert np.allclose(start[0], [0, 0, 1.8]) and np.allclose(end[0], target)
    assert np.allclose([start[1], end[1]], 0, atol=1e-9)
    assert max(np.linalg.norm(traj.sample(t)[1]) for t in np.linspace(0, traj.duration, 500)) <= 1.0
