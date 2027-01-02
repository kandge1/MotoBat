"""The laser line on shapes whose distances can be worked out by hand."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import scan_light as S  # noqa: E402


def looking_down(x=0.0, y=0.0, z=0.0, yaw=0.0):
    """A scanner at (x, y, z) with its beam straight down and its line along x (yaw 0)."""
    c, s = np.cos(yaw), np.sin(yaw)
    T = np.eye(4)
    T[:3, :3] = np.column_stack([(c, s, 0), (s, -c, 0), (0, 0, -1)])
    T[:3, 3] = x, y, z
    return T


def test_flat_top():
    """A plate 275 mm under the laser: every ray ends at 275 mm, and the line is 71 mm wide there."""
    u, z = S.profile(S.box((0.4, 0.2, 0.02), (0, 0, -0.01)), looking_down(z=0.275))
    assert np.allclose(z, 0.275) and S.in_range(z).all()
    p = S.points(u, z)
    assert np.ptp(p[:, 0]) == pytest.approx(0.080 * 0.275 / 0.309) and np.allclose(p[:, 1], 0)


def test_step_and_shadow():
    """A 10 mm block on the plate, 20 mm wide: the light stops on its top, and past its edges on the plate."""
    tris = np.vstack([S.box((0.4, 0.2, 0.02), (0, 0, -0.01)), S.box((0.020, 0.05, 0.010), (0, 0, 0.005))])
    u, z = S.profile(tris, looking_down(z=0.275))
    top = np.abs(u) < 0.010 / 0.265 - 1e-9                       # rays that meet the block's top edge, 265 mm down
    assert np.allclose(z[top], 0.265) and np.allclose(z[~top][[0, -1]], 0.275)
    assert z.min() == pytest.approx(0.265)                       # the light never goes through the block


def test_beside_the_part_and_out_of_range():
    tris = S.box((0.02, 0.02, 0.02), (0, 0, -0.01))
    assert np.isinf(S.profile(tris, looking_down(y=0.05, z=0.275))[1]).all()
    u, z = S.profile(tris, looking_down(z=0.5))
    assert np.isfinite(z).any() and not S.in_range(z).any()


def test_any_pose_matches_a_ray_by_ray_check():
    """Against a plain ray-triangle test, for random poses round a random heap of triangles."""
    g = np.random.default_rng(1)
    tris = g.uniform(-0.03, 0.03, (40, 1, 3)) + g.uniform(-0.02, 0.02, (40, 3, 3))
    hits = 0
    for _ in range(20):
        z_ax = g.normal(size=3); z_ax /= np.linalg.norm(z_ax)
        x_ax = np.cross(z_ax, g.normal(size=3)); x_ax /= np.linalg.norm(x_ax)
        T = np.eye(4)
        T[:3, :3] = np.column_stack([x_ax, np.cross(z_ax, x_ax), z_ax])
        T[:3, 3] = -0.2 * z_ax + g.uniform(-0.01, 0.01, 3)
        u, z = S.profile(tris, T, rays=41)
        for ui, zi in zip(u, z):
            d = T[:3, :3] @ (ui, 0, 1)
            best = np.inf
            for a, b, c in tris:
                M = np.column_stack([b - a, c - a, -d])
                if abs(np.linalg.det(M)) > 1e-15:
                    p, q, s = np.linalg.solve(M, T[:3, 3] - a)
                    if p >= 0 and q >= 0 and p + q <= 1 and s > 1e-4:
                        best = min(best, s)
            assert zi == pytest.approx(best, abs=1e-9) or (np.isinf(zi) and np.isinf(best))
            hits += np.isfinite(best)
    assert hits > 100


def test_colour_is_the_height():
    c = S.colour([0.0, 0.094, 0.100, 0.106, 0.2])
    assert np.allclose(c[0], c[1]) and np.allclose(c[3], c[4])   # the walls are one blue; nothing runs past red
    assert c[1].argmax() == 2 and c[2].argmax() == 1 and c[3].argmax() == 0


def test_samples_follow_the_trajectory():
    pts = [([0.0, 1.0], 0.0), ([1.0, 1.0], 1.0), ([1.0, 3.0], 2.0)]
    assert np.allclose(S.samples(pts, 0.5, 1.5, 0.25), [[0.5, 1], [0.75, 1], [1, 1], [1, 1.5], [1, 2]])
    assert np.allclose(S.samples(pts, 0.5, 0.6, 0.25), [[0.5, 1]])
