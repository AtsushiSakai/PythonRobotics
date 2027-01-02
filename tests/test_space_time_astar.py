from PathPlanning.TimeBasedPathPlanning.GridWithDynamicObstacles import (
    Grid,
    Interval,
    ObstacleArrangement,
    Position,
)
from PathPlanning.TimeBasedPathPlanning import SpaceTimeAStar as m
import numpy as np
import pytest
import conftest


def test_position_hash_uses_coordinates():
    position = Position(1, 2)
    assert hash(position) == hash((1, 2))
    assert Position(1, 2) in {position}
    assert Position(2, 1) != position

    position.x = 3
    assert position == Position(3, 2)
    assert hash(position) == hash((3, 2))


def test_1():
    start = Position(1, 11)
    goal = Position(19, 19)
    grid_side_length = 21
    grid = Grid(
        np.array([grid_side_length, grid_side_length]),
        obstacle_arrangement=ObstacleArrangement.ARRANGEMENT1,
    )

    m.show_animation = False
    path = m.SpaceTimeAStar.plan(grid, start, goal)

    # path should have 28 entries
    assert len(path.path) == 31

    # path should end at the goal
    assert path.path[-1].position == goal

    assert path.expanded_node_count < 1000


@pytest.mark.parametrize("reserved_time", [0, 1])
def test_reject_reserved_start(reserved_time):
    start, goal = Position(0, 0), Position(1, 0)
    grid = Grid(np.array([2, 1]), num_obstacles=0)
    grid.reserve_position(start, 1, Interval(reserved_time, reserved_time))

    with pytest.raises(Exception, match="^No path found$"):
        m.SpaceTimeAStar.plan(grid, start, goal)


def test_start_reserved_after_departure():
    start, goal = Position(0, 0), Position(1, 0)
    grid = Grid(np.array([2, 1]), num_obstacles=0)
    grid.reserve_position(start, 1, Interval(2, 2))

    path = m.SpaceTimeAStar.plan(grid, start, goal)

    assert path.goal_reached_time() == 1
    grid.reserve_path(path, agent_index=2)


def test_start_at_goal_with_only_one_time_step():
    start = Position(0, 0)
    grid = Grid(np.array([1, 1]), num_obstacles=0, time_limit=1)

    with pytest.raises(Exception, match="^No path found$"):
        m.SpaceTimeAStar.plan(grid, start, start)


if __name__ == "__main__":
    conftest.run_this_test(__file__)
