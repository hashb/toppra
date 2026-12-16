import numpy as np
import pytest
import toppra
import toppra.cpp as tac

pytestmark = pytest.mark.skipif(not tac.bindings_loaded(), reason="c++ bindings not built")


@pytest.fixture
def path():
    return tac.PiecewisePolyPath.CubicSpline(
        [[0, 1], [1, 0], [2, 2]],
        [0, 0.4, 1],
        [tac.BoundaryCond("natural"), tac.BoundaryCond(1, [1, -1])],
    )


@pytest.mark.parametrize("name", ["ParametrizeConstAccel", "ParametrizeSpline"])
def test_trajectory_from_solver(path, name):
    velocity = tac.LinearJointVelocity([-2, -2], [2, 2])
    acceleration = tac.LinearJointAcceleration([-3, -3], [3, 3])
    solver = tac.TOPPRA([velocity, acceleration], path)
    solver.setN(32)
    assert solver.computePathParametrization() == tac.ReturnCode.OK
    data = solver.parametrizationData
    traj = getattr(tac, name)(path, data.gridpoints, data.parametrization)

    ref_path = toppra.SplineInterpolator([0, 0.4, 1], [[0, 1], [1, 0], [2, 2]], bc_type=("natural", (1, [1, -1])))
    ref = getattr(toppra, name)(ref_path, data.gridpoints, np.sqrt(data.parametrization))
    grid = data.gridpoints.copy()
    del solver, data, path

    assert isinstance(traj, tac.Parametrizer)
    assert traj.validate()
    assert traj.dof == 2
    assert traj.duration == pytest.approx(ref.duration)
    np.testing.assert_allclose(traj.path_interval, ref.path_interval)
    np.testing.assert_allclose(traj(traj.getTimes()), ref_path(grid), atol=1e-10)
    times = np.linspace(0.01, 0.99, 47) * traj.duration
    for order in (0, 1, 2):
        np.testing.assert_allclose(traj(times, order), ref(times, order), atol=1e-9)
        np.testing.assert_allclose(traj(float(times[1]), order), ref(times[1], order), atol=1e-9)
        assert traj([], order).shape == (0, 2)
    with pytest.raises(ValueError):
        traj(0.0, 3)


@pytest.mark.parametrize(
    "grid, speeds",
    [
        ([], []),
        ([0, 1], [1]),
        ([0, 0, 1], [0, 1, 0]),
        ([0, 0.9], [1, 1]),
        ([0, 1], [1, -1]),
        ([0, 1], [np.nan, 1]),
    ],
)
def test_invalid_profile(path, grid, speeds):
    with pytest.raises(ValueError):
        tac.ParametrizeSpline(path, grid, speeds)


def test_zero_speed_interval_is_invalid(path):
    assert not tac.ParametrizeConstAccel(path, [0, 1], [0, 0]).validate()
