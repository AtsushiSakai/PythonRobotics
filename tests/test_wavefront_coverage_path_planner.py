import conftest  # Add root path to sys.path
import os
import matplotlib.pyplot as plt
import numpy as np
from PathPlanning.WavefrontCPP import wavefront_coverage_path_planner

wavefront_coverage_path_planner.do_animation = False


def wavefront_cpp(img, start, goal):
    num_free = 0
    for i in range(img.shape[0]):
        for j in range(img.shape[1]):
            num_free += 1 - img[i][j]

    DT = wavefront_coverage_path_planner.transform(
        img, goal, transform_type='distance')
    DT_path = wavefront_coverage_path_planner.wavefront(DT, start, goal)
    assert len(DT_path) == num_free  # assert complete coverage

    PT = wavefront_coverage_path_planner.transform(
        img, goal, transform_type='path', alpha=0.01)
    PT_path = wavefront_coverage_path_planner.wavefront(PT, start, goal)
    assert len(PT_path) == num_free  # assert complete coverage


def test_wavefront_CPP_1():
    img_dir = os.path.dirname(
        os.path.abspath(__file__)) + "/../PathPlanning/WavefrontCPP"
    img = plt.imread(os.path.join(img_dir, 'map', 'test.png'))
    img = 1 - img

    start = (43, 0)
    goal = (0, 0)

    wavefront_cpp(img, start, goal)


def test_wavefront_CPP_2():
    img_dir = os.path.dirname(
        os.path.abspath(__file__)) + "/../PathPlanning/WavefrontCPP"
    img = plt.imread(os.path.join(img_dir, 'map', 'test_2.png'))
    img = 1 - img

    start = (10, 0)
    goal = (10, 40)

    wavefront_cpp(img, start, goal)


def test_wavefront_CPP_3():
    img_dir = os.path.dirname(
        os.path.abspath(__file__)) + "/../PathPlanning/WavefrontCPP"
    img = plt.imread(os.path.join(img_dir, 'map', 'test_3.png'))
    img = 1 - img

    start = (0, 0)
    goal = (30, 30)

    wavefront_cpp(img, start, goal)


def test_euclidean_distance_finds_cheaper_detour():
    grid = np.zeros((5, 5), dtype=int)
    grid[2, 1] = grid[3, 1] = grid[3, 2] = 1
    distance = wavefront_coverage_path_planner.transform(
        grid, (0, 0), distance_type="euclidean", transform_type="distance")

    # Five moves around the left cost less than four diagonal moves.
    assert np.isclose(distance[4, 2], 4 + np.sqrt(2))
    assert np.isinf(distance[3, 2])
    legacy = wavefront_coverage_path_planner.transform(
        grid, (0, 0), distance_type="eculidean", transform_type="distance")
    np.testing.assert_allclose(legacy, distance)


def test_euclidean_path_uses_obstacle_distance():
    grid = np.array([[0, 0, 0], [0, 1, 0], [0, 0, 0]])
    costs = wavefront_coverage_path_planner.transform(
        grid, (0, 0), distance_type="euclidean", alpha=0.5)

    assert costs[0, 0] == 0
    assert np.isclose(costs[0, 1], 1 + 0.5 * np.sqrt(2))
    assert np.isclose(costs[1, 2], costs[0, 1] + np.sqrt(2) + 0.5)
    assert np.isinf(costs[1, 1])


def test_unreachable_cells_and_empty_obstacle_set():
    grid = np.zeros((3, 3), dtype=int)
    costs = wavefront_coverage_path_planner.transform(grid, (0, 0))
    assert costs[2, 2] == 2
    grid[1, :] = 1
    costs = wavefront_coverage_path_planner.transform(
        grid, (0, 0), distance_type="euclidean")
    assert np.all(np.isinf(costs[1:, :]))


def test_blocked_source_and_negative_path_weight():
    grid = np.array([[1, 0], [0, 0]])
    costs = wavefront_coverage_path_planner.transform(grid, (0, 0))
    assert np.all(np.isinf(costs))
    with np.testing.assert_raises(ValueError):
        wavefront_coverage_path_planner.transform(grid, (0, 1), alpha=-1)


if __name__ == '__main__':
    conftest.run_this_test(__file__)
