import pytest

from Mapping.lidar_to_grid_map import lidar_to_grid_map as m


@pytest.mark.parametrize("breshen", [True, False])
@pytest.mark.parametrize("ox, oy, resolution", [
    ([5, 7], [-1, 1], 0.1),
    ([-5, -7], [-1, 1], 0.1),
    ([-1, 1], [5, 7], 0.1),
    ([-1, 1], [-5, -7], 0.1),
    ([-3, 1], [-3, 1], 1.0),  # Last hit needs an extra row and column.
])
def test_sensor_and_hits_fit_grid(ox, oy, resolution, breshen):
    grid, xmin, _, ymin, _, _ = m.generate_ray_casting_grid_map(
        ox, oy, resolution, breshen=breshen)
    cx, cy = round(-xmin / resolution), round(-ymin / resolution)
    width, height = grid.shape
    assert 0 <= cx < width and 0 <= cy < height
    assert grid[cx, cy] == 0.0

    for x, y in zip(ox, oy):
        ix = round((x - xmin) / resolution)
        iy = round((y - ymin) / resolution)
        assert 0 <= ix < width - 1 and 0 <= iy < height - 1
        assert (grid[ix:ix + 2, iy:iy + 2] == 1.0).all()


def test_one_sided_beams_do_not_wrap():
    grid, xmin, _, ymin, _, r = m.generate_ray_casting_grid_map(
        [5, 7], [-1, 1], 0.1)
    assert grid[round((7 - xmin) / r), round((-0.6 - ymin) / r)] == 0.5
    assert grid[round((2.5 - xmin) / r), round((-0.5 - ymin) / r)] == 0.0


def test_only_flood_fill_needs_space_west_of_sensor():
    ox, oy = [0.25, 1.25], [-1, 1]
    _, xmin, *_ = m.generate_ray_casting_grid_map(ox, oy, 0.1)
    assert xmin == 0
    _, xmin, _, _, _, r = m.generate_ray_casting_grid_map(
        ox, oy, 0.1, breshen=False)
    assert round(-xmin / r) >= 1
