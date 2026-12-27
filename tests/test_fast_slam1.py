import conftest
from SLAM.FastSLAM1 import fast_slam1 as m


def test1():
    m.show_animation = False
    m.SIM_TIME = 3.0
    m.main()


def test_final_heading_near_pi():
    particles = [m.Particle(0) for _ in range(m.N_PARTICLE)]
    for i, particle in enumerate(particles):
        particle.yaw = 3.1 if i % 2 == 0 else -3.1
    x_est = m.calc_final_state(particles)
    assert abs(abs(x_est[2, 0]) - m.math.pi) < 1e-6


if __name__ == '__main__':
    conftest.run_this_test(__file__)
