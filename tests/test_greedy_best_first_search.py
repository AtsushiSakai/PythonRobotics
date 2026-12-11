import conftest
from PathPlanning.GreedyBestFirstSearch import greedy_best_first_search as m


def _square_with_wall():
    # 0..10 boundary with an inner wall at x = 5 separating left and right
    ox, oy = [], []
    for i in range(11):
        ox += [0.0, 10.0, float(i), float(i), 5.0]
        oy += [float(i), float(i), 0.0, 10.0, float(i)]
    return ox, oy


def test_1():
    m.show_animation = False
    m.main()


def test_unreachable_returns_empty_path():
    m.show_animation = False
    ox, oy = _square_with_wall()
    planner = m.BestFirstSearchPlanner(ox, oy, 1.0, 0.5)
    rx, ry = planner.planning(2.0, 5.0, 8.0, 5.0)
    assert rx == []
    assert ry == []


def test_goal_on_obstacle_returns_empty_path():
    # goal sits on a single obstacle cell the start could otherwise reach
    m.show_animation = False
    ox, oy = _square_with_wall()
    ox.append(3.0)
    oy.append(5.0)
    planner = m.BestFirstSearchPlanner(ox, oy, 1.0, 0.5)
    rx, ry = planner.planning(2.0, 5.0, 3.0, 5.0)
    assert rx == []
    assert ry == []


def test_reachable_returns_path():
    m.show_animation = False
    ox, oy = _square_with_wall()
    planner = m.BestFirstSearchPlanner(ox, oy, 1.0, 0.5)
    rx, ry = planner.planning(1.0, 5.0, 4.0, 5.0)
    assert len(rx) >= 2
    assert len(ry) >= 2


if __name__ == '__main__':
    conftest.run_this_test(__file__)
