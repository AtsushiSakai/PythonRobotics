import numpy as np

import conftest  # Add root path to sys.path
from Mapping.point_cloud_sampling import point_cloud_sampling as m


def test_1(capsys):
    m.do_plot = False
    m.main()
    captured = capsys.readouterr()
    assert "voxel_sampling_points.shape=(27, 3)" in captured.out
    assert "farthest_sampling_points.shape=(20, 3)" in captured.out
    assert "poisson_disk_points.shape=(20, 3)" in captured.out


def test_poisson_disk_unsigned_distance():
    points = np.array([[0, 0], [1, 0], [10, 0]], dtype=np.uint8)

    sampled = m.poisson_disk_sampling(points, 2, min_distance=2.0, seed=35)

    assert sampled.shape == (2, 2)
    assert sampled.dtype == points.dtype
    distance = np.linalg.norm(sampled[0].astype(float) - sampled[1].astype(float))
    assert distance >= 2.0


def test_poisson_disk_large_unsigned_coordinates():
    points = np.array([[2**63], [2**63 + 4]], dtype=np.uint64)

    sampled = m.poisson_disk_sampling(points, 2, min_distance=4.0, seed=35)

    assert sampled.shape == (2, 1)
    assert sampled.dtype == points.dtype
    assert abs(int(sampled[0, 0]) - int(sampled[1, 0])) == 4


if __name__ == '__main__':
    conftest.run_this_test(__file__)
