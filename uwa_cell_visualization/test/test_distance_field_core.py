import numpy as np
import pytest

from uwa_cell_visualization.distance_field_core import FREE, OCCUPIED, UNKNOWN, VoxelGrid, supported_clusters


def axial_grid():
    return VoxelGrid(((-0.5, 0.5), (-0.5, 0.5), (0.0, 5.0)), voxel_size=1.0)


def depth(mm):
    return np.array([[mm]], dtype=np.uint16)


def test_observed_ray_unsigned_distance_and_occlusion():
    grid = axial_grid()
    camera = grid.camera(np.eye(3), np.eye(4), (1, 1))
    field = grid.compute([(camera, depth(3500))])
    np.testing.assert_array_equal(field.state[0, 0], [FREE, FREE, FREE, OCCUPIED, UNKNOWN])
    np.testing.assert_allclose(field.distance_m[0, 0], [3.0, 2.0, 1.0, 0.0, np.nan])

    empty = grid.compute([(camera, depth(0))])
    assert (empty.state == UNKNOWN).all()
    assert np.isnan(empty.distance_m).all()

    outside = grid.compute([(camera, depth(7000))])
    assert (outside.state == FREE).all()
    assert np.isnan(outside.distance_m).all()


def test_hit_takes_priority_from_either_camera_and_removal_has_no_history():
    grid = axial_grid()
    first = grid.camera(np.eye(3), np.eye(4), (1, 1))
    opposite = np.diag([-1.0, 1.0, -1.0, 1.0])
    opposite[2, 3] = 5.0
    second = grid.camera(np.eye(3), opposite, (1, 1))

    observations = [(first, depth(3500)), (second, depth(4500))]
    expected = [OCCUPIED, FREE, FREE, OCCUPIED, FREE]
    np.testing.assert_array_equal(grid.compute(observations).state[0, 0], expected)
    np.testing.assert_array_equal(grid.compute(reversed(observations)).state[0, 0], expected)
    updated = grid.compute([(first, depth(4500)), (second, depth(4500))])
    assert updated.state[0, 0, 3] == FREE
    assert updated.distance_m[0, 0, 3] == pytest.approx(1.0)


def test_view_index_and_transform_reach_different_columns():
    grid = VoxelGrid(((-1.0, 1.0), (-0.5, 0.5), (0.0, 4.0)), voxel_size=1.0)
    k = np.diag([100.0, 100.0, 1.0])
    left_pose, right_pose = np.eye(4), np.eye(4)
    left_pose[0, 3], right_pose[0, 3] = -0.5, 0.5
    left = grid.camera(k, left_pose, (1, 1))
    right = grid.camera(k, right_pose, (1, 1))
    one = grid.compute([(left, depth(2500))])
    assert (one.state[1, 0] == UNKNOWN).all()
    both = grid.compute([(left, depth(2500)), (right, depth(2500))])
    np.testing.assert_array_equal(both.state[:, 0], [[FREE, FREE, OCCUPIED, UNKNOWN]] * 2)


def test_point_cloud_uses_pixel_rays_metres_and_rigid_transform():
    k = np.array([[2.0, 0.5, 1.0], [0.0, 2.0, 1.0], [0.0, 0.0, 1.0]])
    pose = np.array([[0.0, -1.0, 0.0, 1.0], [1.0, 0.0, 0.0, 2.0],
                     [0.0, 0.0, 1.0, 3.0], [0.0, 0.0, 0.0, 1.0]])
    camera = VoxelGrid().camera(k, pose, (2, 3))
    image = np.zeros((2, 3), dtype=np.uint16)
    image[:, 2] = 2000
    np.testing.assert_allclose(camera.points(image), [[2.0, 3.25, 5.0], [1.0, 3.0, 5.0]])
    np.testing.assert_allclose(camera.points(image, stride=2), [[2.0, 3.25, 5.0]])


def test_clearance_uses_euclidean_metres_in_three_dimensions():
    grid = VoxelGrid(((-0.3, 0.3), (-0.3, 0.3), (0.0, 0.6)), voxel_size=0.2)
    preview = grid.camera(np.eye(3), np.eye(4), (1, 1))
    obstruction = np.eye(4)
    obstruction[:2, 3] = [0.2, 0.2]
    second = grid.camera(np.diag([100.0, 100.0, 1.0]), obstruction, (1, 1))
    field = grid.compute([(preview, depth(1000)), (second, depth(500))])
    assert field.state[1, 1, 0] == FREE
    assert field.state[2, 2, 2] == OCCUPIED
    assert field.distance_m[1, 1, 0] == pytest.approx(0.2 * np.sqrt(6))


def test_slice_uses_world_centers_and_valid_height():
    grid = VoxelGrid()
    field = grid.compute([])
    section = grid.slice(field, 1.06)
    assert grid.shape == (62, 60, 40)
    assert section.height_m == pytest.approx(1.06)
    assert section.centers[0, 0] == pytest.approx([-1.22, -1.18, 1.06])
    assert section.state.shape == grid.shape[:2]
    assert np.isnan(section.distance_m).all()
    with pytest.raises(ValueError, match='Slice height'):
        grid.slice(field, 4.0)


def test_rejects_invalid_projection_and_mismatched_frame():
    grid = axial_grid()
    reflected = np.diag([-1.0, 1.0, 1.0, 1.0])
    with pytest.raises(ValueError, match='rotation'):
        grid.camera(np.eye(3), reflected, (1, 1))
    camera = grid.camera(np.eye(3), np.eye(4), (1, 1))
    with pytest.raises(ValueError, match='uint16'):
        grid.compute([(camera, np.array([[0.5]]))])
    with pytest.raises(ValueError, match='different voxel grid'):
        axial_grid().compute([(camera, depth(1000))])


@pytest.mark.parametrize('range_m', [1.0, 1.7, 2.4])
def test_cluster_filter_keeps_5_cm_sphere_and_invalidates_isolated_returns(range_m):
    grid = VoxelGrid()
    k = np.array([[400., 0., 40.], [0., 400., 30.], [0., 0., 1.]])
    camera = grid.camera(k, np.eye(4), (60, 80))
    v, u = np.indices(camera.image_shape)
    rays = np.stack(((u - 40) / 400, (v - 30) / 400, np.ones_like(u)), axis=-1)
    center = np.array([0.003, -0.007, range_m])
    squared_norm = (rays ** 2).sum(axis=-1)
    projected_center = rays @ center
    discriminant = projected_center ** 2 - squared_norm * (center @ center - .025 ** 2)
    sphere = discriminant >= 0
    image = np.zeros(camera.image_shape, dtype=np.uint16)
    image[sphere] = np.rint((projected_center[sphere] - np.sqrt(discriminant[sphere]))
                            / squared_norm[sphere] * 1000).astype(np.uint16)
    image[:2, :2] = 1500
    image[55, 76] = 2000

    filtered = camera.filter_outliers(image)

    assert np.count_nonzero(filtered) == np.count_nonzero(sphere)
    np.testing.assert_array_equal(filtered[sphere], image[sphere])
    assert np.count_nonzero(image) == np.count_nonzero(sphere) + 5


def test_rejected_cluster_contributes_neither_obstacle_nor_free_space():
    grid = axial_grid()
    camera = grid.camera(np.eye(3), np.eye(4), (1, 1))
    filtered = camera.filter_outliers(depth(3500))
    assert filtered[0, 0] == 0
    assert np.all(grid.compute([(camera, filtered)]).state == UNKNOWN)


def test_line_filter_rejects_diagonal_streak_but_keeps_an_elongated_surface():
    axis = np.array([1., 1., .5])
    axis /= np.linalg.norm(axis)
    across = np.array([1., -1., 0.]) / np.sqrt(2.)
    length = np.linspace(0., .30, 91)[:, None] * axis
    line = (length[:, None, :] + np.linspace(-.004, .004, 5)[None, :, None] * across).reshape(-1, 3)
    surface = (length[:, None, :] + np.linspace(-.025, .025, 11)[None, :, None] * across).reshape(-1, 3)
    points = np.concatenate((line, surface + [0., 0., .30]))

    assert supported_clusters(points).all()
    kept = supported_clusters(points, reject_lines=True)
    assert not kept[:len(line)].any()
    assert kept[len(line):].all()


def test_line_filter_keeps_the_visible_surface_of_a_5_cm_round_arm():
    angle = np.linspace(-np.pi / 2., np.pi / 2., 25)
    length, theta = np.meshgrid(np.linspace(0., .30, 81), angle)
    cylinder = np.stack((length, .025 * np.sin(theta), .025 * np.cos(theta)), axis=-1).reshape(-1, 3)
    assert supported_clusters(cylinder, reject_lines=True).all()
