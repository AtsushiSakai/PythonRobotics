import conftest  # Add root path to sys.path
from utils import angle
from numpy.testing import assert_allclose
import numpy as np


def test_rot_mat_2d():
    assert_allclose(angle.rot_mat_2d(0.0),
                    np.array([[1., 0.],
                              [0., 1.]]))


def test_angle_mod():
    assert_allclose(angle.angle_mod(-4.0), 2.28318531)
    assert(isinstance(angle.angle_mod(-4.0), float))
    assert_allclose(angle.angle_mod([-4.0]), [2.28318531])
    assert(isinstance(angle.angle_mod([-4.0]), np.ndarray))

    assert_allclose(angle.angle_mod([-150.0, 190.0, 350], degree=True),
                    [-150., -170., -10.])

    assert_allclose(angle.angle_mod(-60.0, zero_2_2pi=True, degree=True),
                    [300.])


def test_plot_arrow_array_preserves_style():
    import matplotlib.pyplot as plt
    from utils.plot import plot_arrow

    fig, ax = plt.subplots()
    try:
        plot_arrow([0.0, 1.0], [1.0, 2.0], [0.0, 0.5],
                   arrow_length=2.5, origin_point_plot_style=None)
        array_vertices = [patch.get_path().vertices.copy()
                          for patch in ax.patches]
        assert len(array_vertices) == 2
        assert len(ax.lines) == 0
        ax.clear()
        for x, y, yaw in [(0.0, 1.0, 0.0), (1.0, 2.0, 0.5)]:
            plot_arrow(x, y, yaw, arrow_length=2.5,
                       origin_point_plot_style=None)
        assert len(ax.patches) == 2
        for vertices, patch in zip(array_vertices, ax.patches):
            assert_allclose(vertices, patch.get_path().vertices)
        ax.clear()
        plot_arrow([0.0, 1.0], [1.0, 2.0], [0.0, 0.5],
                   origin_point_plot_style="ob")
        assert len(ax.lines) == 2
        assert all(line.get_marker() == "o" and line.get_color() == "b"
                   for line in ax.lines)
    finally:
        plt.close(fig)


if __name__ == '__main__':
    conftest.run_this_test(__file__)
