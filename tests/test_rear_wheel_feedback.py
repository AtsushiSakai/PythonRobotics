import math

import pytest

import conftest  # Add root path to sys.path
from PathTracking.rear_wheel_feedback_control import rear_wheel_feedback_control as m


def test1():
    m.show_animation = False
    m.main()


@pytest.mark.parametrize("e, k", [(0.4, 0.0), (0.0, 0.1), (-0.2, 0.1)])
def test_aligned_heading(e, k):
    expected = math.atan(m.L * (k / (1.0 - k * e) - m.KE * e))
    for yaw in (-1e-8, 0.0, 1e-8):
        state = m.State(yaw=yaw, v=2.0)
        delta = m.rear_wheel_feedback_control(state, e, k, yaw_ref=0.0)
        assert delta == pytest.approx(expected, abs=1e-7)


def test_aligned_heading_at_rest():
    state = m.State(v=0.0)
    assert m.rear_wheel_feedback_control(state, 0.4, 0.1, 0.0) == 0.0


if __name__ == '__main__':
    conftest.run_this_test(__file__)
