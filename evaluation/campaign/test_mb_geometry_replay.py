import math
from types import SimpleNamespace

import numpy as np
import pytest

from mb_budget import headroom
from mb_geometry_replay import basis, error, mounted
from mb_run import pose


def test_ned_axes_mount():
    np.testing.assert_allclose(
        basis(0, 0), [[0, 0, 1], [1, 0, 0], [0, 1, 0]], atol=1e-10
    )
    body = {"yaw": 40, "pitch": 5, "roll": 0}
    np.testing.assert_allclose(mounted(body, -45), basis(40, -40), atol=1e-10)
    rot = mounted({"yaw": -164, "pitch": 6, "roll": 12}, -45)
    np.testing.assert_allclose(rot @ rot.T, np.eye(3), atol=1e-10)
    assert np.linalg.det(rot) == pytest.approx(1)


def test_pose_log_preserves_original_tuple_and_query_count():
    calls = []

    def get():
        calls.append(True)
        return SimpleNamespace(
            position=SimpleNamespace(x_val=1, y_val=2, z_val=-3),
            orientation=SimpleNamespace(
                x_val=0,
                y_val=math.sin(math.pi / 12),
                z_val=0,
                w_val=math.cos(math.pi / 12),
            ),
        )

    c = SimpleNamespace(simGetVehiclePose=get)
    record = {}
    assert pose(c, attitude=record) == (1, 2, -3, 0)
    assert len(calls) == 1
    assert record == pytest.approx({"yaw": 0, "pitch": 30, "roll": 0})
    assert pose(c) == (1, 2, -3, 0)


def test_rendered_points_reproject_with_body_rotation():
    a = basis(0, -45)
    b = mounted({"yaw": 2, "pitch": 5, "roll": -3}, -45)
    offset = np.array([3, 0, 0])
    points = np.array([[16.0, -4, 11], [22.0, 6, 25], [19.0, -1, 13], [12.0, 4, 12]])

    def project(v, rot):
        q = v @ rot
        return 480 * q[:, :2] / q[:, 2, None] + np.array([480, 270])

    start, end = project(points, a), project(points - offset, b)
    assert np.max(error(start, end, a, b, offset, 960, 540, 90)) < 1e-8
    assert np.median(error(start, end, a, a, offset, 960, 540, 90)) > 5
    with pytest.raises(ValueError):
        error(start, end, a, b, np.zeros(3), 960, 540, 90)


def test_budget_reserves_small_view_and_separates_vertical_capacity():
    assert headroom(45, 50, 2, 54, 54) == 0
    assert headroom(45, 50, 2, 54, 54, 1) == -1
    assert headroom(45, 50, 2, 54, 27, 1) == -2
    assert headroom(45, 0, 1, 54, 27, 1) == -1
    with pytest.raises(ValueError):
        headroom(45, 0, -1, 54, 27, 1)
