import conftest  # Add root path to sys.path
import math
import numpy as np
from ArmNavigation.two_joint_arm_to_point_control \
    import two_joint_arm_to_point_control as m


def test1():
    m.show_animation = False
    m.animation()


def test_full_extension(monkeypatch):
    monkeypatch.setattr(m, "show_animation", False)
    monkeypatch.setattr(m, "l1", 1)
    monkeypatch.setattr(m, "l2", 1)
    monkeypatch.setattr(m, "x", math.sqrt(2))
    monkeypatch.setattr(m, "y", math.sqrt(2))

    with np.errstate(invalid="raise"):
        theta1, theta2 = m.two_joint_arm(GOAL_TH=1e-6)

    assert np.isclose(theta1, math.pi / 4, atol=1e-6)
    assert np.isclose(theta2, 0, atol=1e-6)


def test_full_folding(monkeypatch):
    monkeypatch.setattr(m, "show_animation", False)
    monkeypatch.setattr(m, "l1", 1.5)
    monkeypatch.setattr(m, "l2", 0.3)
    monkeypatch.setattr(m, "x", 1.2)
    monkeypatch.setattr(m, "y", 0.0)

    with np.errstate(invalid="raise"):
        theta1, theta2 = m.two_joint_arm(GOAL_TH=1e-6)

    assert np.isclose(theta1, 0, atol=1e-6)
    assert np.isclose(abs(theta2), math.pi, atol=1e-5, rtol=0)
    wrist = m.plot_arm(theta1, theta2, m.x, m.y)
    assert np.linalg.norm(wrist - np.array([m.x, m.y])) < 1e-6


if __name__ == '__main__':
    conftest.run_this_test(__file__)
