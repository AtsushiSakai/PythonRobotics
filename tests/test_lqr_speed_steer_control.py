import conftest  # Add root path to sys.path
from PathTracking.lqr_speed_steer_control import lqr_speed_steer_control as m


def test_1():
    m.show_animation = False
    m.main()


def test_slowdown_only_changes_the_last_40_points():
    target_speed = 5.0
    profile = m.calc_speed_profile([0.0] * 60, target_speed)

    assert profile[:20] == [target_speed] * 20
    assert profile[20] < target_speed
    assert profile[20:] == sorted(profile[20:], reverse=True)
    assert profile[-1] == 1.0 / 3.6


def test_short_course_uses_the_end_of_the_slowdown_profile():
    target_speed = 15.0
    short = m.calc_speed_profile([0.0] * 10, target_speed)
    long = m.calc_speed_profile([0.0] * 60, target_speed)

    assert short == long[-10:]


if __name__ == '__main__':
    conftest.run_this_test(__file__)
