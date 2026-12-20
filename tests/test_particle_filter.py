import conftest  # Add root path to sys.path
import numpy as np

from Localization.particle_filter import particle_filter as m


def test_1():
    m.show_animation = False
    m.main()


def test_large_range_residuals_preserve_relative_weights(monkeypatch):
    monkeypatch.setattr(m, "R", np.zeros_like(m.R))
    particles = np.zeros((4, m.NP))
    particles[0, ::2] = 0.001
    weights = np.full((1, m.NP), 1.0 / m.NP)
    ranges = np.array([[10.0, 0.0, 0.0]])

    estimate, covariance, _, posterior = m.pf_localization(
        particles, weights, ranges, np.zeros((2, 1)))

    ratio = np.exp((10.0 ** 2 - 9.999 ** 2) / (2.0 * m.Q[0, 0]))
    np.testing.assert_allclose(posterior.sum(), 1.0)
    np.testing.assert_allclose(estimate[0, 0], 0.001 * ratio / (1.0 + ratio))
    assert np.isfinite(covariance).all()


def test_one_surviving_particle_has_zero_spread(monkeypatch):
    monkeypatch.setattr(m, "R", np.zeros_like(m.R))
    particles = np.zeros((4, m.NP))
    particles[0, 0] = 10.0
    weights = np.full((1, m.NP), 1.0 / m.NP)
    ranges = np.array([[10.0, 0.0, 0.0]])

    estimate, covariance, _, _ = m.pf_localization(
        particles, weights, ranges, np.zeros((2, 1)))

    np.testing.assert_allclose(estimate[0, 0], 10.0)
    np.testing.assert_array_equal(covariance, np.zeros((4, 4)))


if __name__ == '__main__':
    conftest.run_this_test(__file__)
