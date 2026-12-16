import pytest
import numpy as np
import toppra
import toppra.cpp as tac

pytestmark = pytest.mark.skipif(
    not tac.bindings_loaded(), reason="c++ bindings not built"
)

@pytest.fixture
def path():
    c = np.array([
        [-0.500000, -0.500000, 1.500000, 0.500000, 0.000000, 3.000000, 0.000000, 0.000000],
        [-0.500000, -0.500000, 0.000000, -1.000000, 1.500000, 2.500000, 1.000000, 3.000000],
        [-0.500000, -0.500000, -1.500000, -2.500000, 0.000000, -1.000000, 2.000000, 4.000000]
    ])
    c = c.reshape((3, 4, 2))
    p = tac.PiecewisePolyPath(c, [0, 1, 2, 3])
    yield p


def test_solve_toppra(path):
    cv = tac.LinearJointVelocity([-1, -1], [1, 1])
    ca = tac.LinearJointAcceleration([-0.2, -0.2], [0.2, 0.2])
    prob = tac.TOPPRA([cv, ca], path)
    prob.setN(50)
    ret = prob.computePathParametrization()
    assert ret == tac.ReturnCode.OK
    data = prob.parametrizationData

    reference = toppra.algorithm.TOPPRA(
        [
            toppra.constraint.JointVelocityConstraint([1, 1]),
            toppra.constraint.JointAccelerationConstraint(
                [0.2, 0.2], discretization_scheme=toppra.constraint.DiscretizationType.Interpolation
            ),
        ],
        path,
        gridpoints=data.gridpoints,
        solver_wrapper="seidel",
    )
    _, speeds, _ = reference.compute_parameterization(0, 0)
    np.testing.assert_allclose(data.parametrization, speeds**2, atol=1e-6)
