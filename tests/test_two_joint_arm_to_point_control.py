import math

import numpy as np
import pytest

import conftest  # Add root path to sys.path
from ArmNavigation.two_joint_arm_to_point_control \
    import two_joint_arm_to_point_control as m


def test1():
    m.show_animation = False
    m.animation()


@pytest.mark.parametrize("l1, l2, x, y, elbow", [
    (1.0, 1.0, math.sqrt(2), math.sqrt(2), 0.0),
    (1.5, 0.3, 1.2, 0.0, math.pi),
    (1.0, 1.0, 1.0, 1.0, math.pi / 2),
])
def test_elbow_angle(monkeypatch, l1, l2, x, y, elbow):
    monkeypatch.setattr(m, "show_animation", False)
    monkeypatch.setattr(m, "l1", l1)
    monkeypatch.setattr(m, "l2", l2)
    monkeypatch.setattr(m, "x", x)
    monkeypatch.setattr(m, "y", y)

    # Fail immediately if an invalid angle would keep the control loop running.
    with np.errstate(invalid="raise"):
        shoulder_angle, elbow_angle = m.two_joint_arm(GOAL_TH=1e-6)

    assert abs(elbow_angle) == pytest.approx(elbow, abs=1e-5)
    wrist = m.plot_arm(shoulder_angle, elbow_angle, x, y)
    np.testing.assert_allclose(wrist, [x, y], atol=1e-6, rtol=0)


if __name__ == '__main__':
    conftest.run_this_test(__file__)
