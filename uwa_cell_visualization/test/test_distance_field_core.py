import numpy as np
import pytest

from uwa_cell_visualization.distance_field_core import FREE, OCCUPIED, UNKNOWN, VoxelGrid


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
