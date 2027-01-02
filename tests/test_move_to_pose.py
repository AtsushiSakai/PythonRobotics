import itertools
import numpy as np
import conftest  # Add root path to sys.path
from PathTracking.move_to_pose import move_to_pose as m


def test_random():
    m.show_animation = False
    m.main()


def test_stability():
    """
    This unit test tests the move_to_pose.py program for stability
    """
    m.show_animation = False
    x_start = 5
    y_start = 5
    theta_start = 0
    x_goal = 1
    y_goal = 4
    theta_goal = 0
    _, _, v_traj, w_traj = m.move_to_pose(
        x_start, y_start, theta_start, x_goal, y_goal, theta_goal
    )

    def v_is_change(current, previous):
        return abs(current - previous) > m.MAX_LINEAR_SPEED

    def w_is_change(current, previous):
        return abs(current - previous) > m.MAX_ANGULAR_SPEED

    # Check if the speed is changing too much
    window_size = 10
    count_threshold = 4
    v_change = [v_is_change(v_traj[i], v_traj[i - 1]) for i in range(1, len(v_traj))]
    w_change = [w_is_change(w_traj[i], w_traj[i - 1]) for i in range(1, len(w_traj))]
    for i in range(len(v_change) - window_size + 1):
        v_window = v_change[i : i + window_size]
        w_window = w_change[i : i + window_size]

        v_unstable = sum(v_window) > count_threshold
        w_unstable = sum(w_window) > count_threshold

        assert not v_unstable, (
            f"v_unstable in window [{i}, {i + window_size}], unstable count: {sum(v_window)}"
        )
        assert not w_unstable, (
            f"w_unstable in window [{i}, {i + window_size}], unstable count: {sum(w_window)}"
        )


def test_reach_goal():
    """
    This unit test tests the move_to_pose.py program for reaching the goal
    """
    m.show_animation = False
    x_start = 5
    y_start = 5
    theta_start_list = [0, np.pi / 2, np.pi, 3 * np.pi / 2]
    x_goal_list = [0, 5, 10]
    y_goal_list = [0, 5, 10]
    theta_goal = 0
    for theta_start, x_goal, y_goal in itertools.product(
        theta_start_list, x_goal_list, y_goal_list
    ):
        x_traj, y_traj, _, _ = m.move_to_pose(
            x_start, y_start, theta_start, x_goal, y_goal, theta_goal
        )
        x_diff = x_goal - x_traj[-1]
        y_diff = y_goal - y_traj[-1]
        rho = np.hypot(x_diff, y_diff)
        assert rho < 0.001, (
            f"start:[{x_start}, {y_start}, {theta_start}], goal:[{x_goal}, {y_goal}, {theta_goal}], rho: {rho} is too large"
        )


def test_speed_limits_preserve_command_curvature(monkeypatch):
    monkeypatch.setattr(m, "show_animation", False)
    monkeypatch.setattr(m, "MAX_LINEAR_SPEED", 15)
    monkeypatch.setattr(m, "MAX_ANGULAR_SPEED", 7)
    pose = (0.0, 0.0, 1.9, 1.2, 0.06, -1.3)
    _, raw_v, raw_w = m.controller.calc_control_command(
        pose[3] - pose[0], pose[4] - pose[1], pose[2], pose[5]
    )
    assert abs(raw_w) > m.MAX_ANGULAR_SPEED

    _, _, v_traj, w_traj = m.move_to_pose(*pose)
    assert np.isclose(w_traj[1] * raw_v, v_traj[1] * raw_w)
    assert max(np.abs(v_traj)) <= m.MAX_LINEAR_SPEED + 1e-12
    assert max(np.abs(w_traj)) <= m.MAX_ANGULAR_SPEED + 1e-12


def test_sharp_turns_reach_goal_without_direction_chatter(monkeypatch):
    monkeypatch.setattr(m, "show_animation", False)
    monkeypatch.setattr(m, "MAX_LINEAR_SPEED", 15)
    monkeypatch.setattr(m, "MAX_ANGULAR_SPEED", 7)
    for pose in (
        (0.0, 0.0, 1.9, 1.2, 0.06, -1.3),
        (0.0, 0.0, -0.4, 1.9, 1.6, 2.2),
        (0.0, 0.0, 0.35, -0.9, 1.5, -2.7),
    ):
        x, y, v, _ = m.move_to_pose(*pose)
        assert np.hypot(x[-1] - pose[3], y[-1] - pose[4]) < 0.001
        signs = np.sign(v[1:])
        assert np.all(signs == signs[0])


def test_max_speed():
    """
    This unit test tests the move_to_pose.py program for a MAX_LINEAR_SPEED and
    MAX_ANGULAR_SPEED
    """
    m.show_animation = False
    m.MAX_LINEAR_SPEED = 11
    m.MAX_ANGULAR_SPEED = 5
    m.main()


if __name__ == "__main__":
    conftest.run_this_test(__file__)
