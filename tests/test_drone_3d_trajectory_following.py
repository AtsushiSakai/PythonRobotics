import math
import numpy as np
import conftest
from AerialNavigation.drone_3d_trajectory_following \
    import drone_3d_trajectory_following as m
from AerialNavigation.drone_3d_trajectory_following.Quadrotor import Quadrotor


def test1():
    m.show_animation = False
    m.main()


def test_rotation_matrix_is_proper_zyx_rotation():
    r_yaw = m.rotation_matrix([0.0], [0.0], math.pi / 2)
    assert np.allclose(r_yaw @ np.array([0.0, 0.0, 1.0]), np.array([0.0, 0.0, 1.0]))
    assert np.isclose(np.linalg.det(r_yaw), 1.0)

    roll, pitch, yaw = 0.4, 0.2, 0.7
    r_gen = m.rotation_matrix([roll], [pitch], yaw)
    assert np.allclose(r_gen.T @ r_gen, np.eye(3))
    assert np.isclose(np.linalg.det(r_gen), 1.0)

    quad = Quadrotor(roll=roll, pitch=pitch, yaw=yaw, show_animation=False)
    assert np.allclose(r_gen, quad.transformation_matrix()[:3, :3])


if __name__ == '__main__':
    conftest.run_this_test(__file__)
