"""Project live stereo depth into a bounded world grid and measure distances."""

from dataclasses import dataclass

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree


UNKNOWN = 0
FREE = 1
OCCUPIED = 2
CELL_BOUNDS = ((-1.24, 1.24), (-1.20, 1.20), (0.72, 2.32))
CLUSTER_CELL_M = 0.02
MIN_CLUSTER_SPAN_M = 0.025
MIN_CLUSTER_RETURNS = 8
MIN_LINE_LENGTH_M = 0.12
MAX_LINE_WIDTH_M = 0.024


def thin_clusters(points, point_labels, occupied_xyz, labels, candidates):
    """Find long components narrow in both directions perpendicular to their main axis."""
    thin = np.zeros(len(candidates), dtype=bool)
    for index in np.flatnonzero(candidates):
        cells = occupied_xyz[labels == index]
        centered_cells = cells - cells.mean(axis=0)
        variances = np.linalg.eigvalsh(centered_cells.T @ centered_cells)
        # Most candidates are broad surfaces. Check the exact measured points only
        # for components whose occupied cells could plausibly form a single line.
        if variances[1] > variances[2] / 9:
            continue
        cluster = points[point_labels == index]
        centered = cluster - cluster.mean(axis=0)
        _, axes = np.linalg.eigh(centered.T @ centered)
        widths = np.ptp(centered @ axes, axis=0)
        thin[index] = widths[2] >= MIN_LINE_LENGTH_M and np.max(widths[:2]) <= MAX_LINE_WIDTH_M
    return thin


def supported_clusters(points, *, reject_lines=False):
    """Keep spatially connected returns with enough samples and physical extent."""
    if len(points) < MIN_CLUSTER_RETURNS:
        return np.zeros(len(points), dtype=bool)

    cells = np.floor(points / CLUSTER_CELL_M).astype(np.intp)
    cells -= cells.min(axis=0)
    shape = tuple(cells.max(axis=0) + 1)
    packed = np.ravel_multi_index(cells.T, shape)
    occupied, cell_for_point, cell_returns = np.unique(packed, return_inverse=True, return_counts=True)
    occupied_xyz = np.column_stack(np.unravel_index(occupied, shape))
    neighbours = cKDTree(occupied_xyz).query_pairs(1, p=np.inf, output_type='ndarray')
    first, second = neighbours.T
    support = (cell_returns + np.bincount(first, weights=cell_returns[second], minlength=len(occupied))
               + np.bincount(second, weights=cell_returns[first], minlength=len(occupied)))
    dense = support >= MIN_CLUSTER_RETURNS
    links = neighbours[dense[first] & dense[second]].T
    graph = coo_matrix((np.ones(links.shape[1], dtype=bool), links),
                       shape=(len(occupied), len(occupied))).tocsr()
    count, labels = connected_components(graph, directed=False)

    lo_cell = np.full((count, 3), np.max(shape), dtype=np.intp)
    hi_cell = np.zeros((count, 3), dtype=np.intp)
    np.minimum.at(lo_cell, labels, occupied_xyz)
    np.maximum.at(hi_cell, labels, occupied_xyz)
    cell_span = (hi_cell - lo_cell).max(axis=1)
    has_extent = (cell_span - 1) * CLUSTER_CELL_M >= MIN_CLUSTER_SPAN_M
    enough_returns = np.bincount(labels, weights=cell_returns, minlength=count) >= MIN_CLUSTER_RETURNS

    # Most returns belong to clearly large surfaces. Only measure exact endpoints
    # when the occupied cells alone leave the physical extent ambiguous.
    borderline = enough_returns & ~has_extent & ((cell_span + 1) * CLUSTER_CELL_M >= MIN_CLUSTER_SPAN_M)
    point_labels = labels[cell_for_point]
    ambiguous = borderline[point_labels]
    lower = np.full((count, 3), np.inf)
    upper = np.full((count, 3), -np.inf)
    np.minimum.at(lower, point_labels[ambiguous], points[ambiguous])
    np.maximum.at(upper, point_labels[ambiguous], points[ambiguous])
    has_extent[borderline] = (upper[borderline] - lower[borderline]).max(axis=1) >= MIN_CLUSTER_SPAN_M
    supported = has_extent & enough_returns
    if reject_lines:
        possible_lines = supported & ((cell_span + 1) * CLUSTER_CELL_M * np.sqrt(3) >= MIN_LINE_LENGTH_M)
        supported &= ~thin_clusters(points, point_labels, occupied_xyz, labels, possible_lines)
    return dense[cell_for_point] & supported[point_labels]


@dataclass(frozen=True)
class DistanceField:
    state: np.ndarray
    distance_m: np.ndarray


@dataclass(frozen=True)
class FieldSlice:
    height_m: float
    centers: np.ndarray
    state: np.ndarray
    distance_m: np.ndarray


class VoxelGrid:
    """An axis-aligned grid whose arrays use world X, Y and Z in that order."""

    def __init__(self, bounds=CELL_BOUNDS, voxel_size=0.04):
        self.voxel_size = float(voxel_size)
        self.bounds = np.array(bounds, dtype=float)
        if self.bounds.shape != (3, 2) or not np.isfinite(self.bounds).all():
            raise ValueError('Expected finite lower and upper bounds for three axes')
        if not np.isfinite(self.voxel_size) or self.voxel_size <= 0:
            raise ValueError('Voxel size must be positive and finite')
        self._lower, self._upper = self.bounds.T
        cells = (self._upper - self._lower) / self.voxel_size
        rounded = np.rint(cells)
        if np.any(rounded < 1) or not np.allclose(cells, rounded, rtol=0, atol=1e-9):
            raise ValueError('Each grid interval must span whole voxels')
        self.bounds.setflags(write=False)
        self.shape = tuple(rounded.astype(np.intp))
        axes = [lower + self.voxel_size * (np.arange(count) + 0.5)
                for lower, count in zip(self._lower, self.shape)]
        self._centers = np.stack(np.meshgrid(*axes, indexing='ij'), axis=-1)
        self._centers.setflags(write=False)

    def camera(self, k, world_from_depth, image_shape):
        """Cache the projections for one fixed rectified optical camera."""
        return CameraProjection(self, k, world_from_depth, image_shape)

    def compute(self, frames):
        """Fuse current (projection, depth_mm) pairs without a stored surface map."""
        state = np.zeros(self.shape, dtype=np.uint8)
        flat_state = state.reshape(-1)
        for projection, depth_mm in frames:
            if projection.grid is not self:
                raise ValueError('Camera projection belongs to a different voxel grid')
            projection._observe(depth_mm, flat_state)

        hits = state == OCCUPIED
        if hits.any():
            distance_m = distance_transform_edt(~hits, sampling=self.voxel_size)
            distance_m[state == UNKNOWN] = np.nan
        else:
            distance_m = np.full(self.shape, np.nan)
        return DistanceField(state=state, distance_m=distance_m)

    def slice(self, field, z_m):
        """Return the horizontal voxel layer closest to the requested height."""
        if field.state.shape != self.shape or field.distance_m.shape != self.shape:
            raise ValueError('Field dimensions do not match the voxel grid')
        if not self._lower[2] <= z_m <= self._upper[2]:
            raise ValueError(f'Slice height must be in [{self._lower[2]}, {self._upper[2]}] m')
        layer = min(int((z_m - self._lower[2]) / self.voxel_size), self.shape[2] - 1)
        centers = self._centers[:, :, layer]
        return FieldSlice(float(centers[0, 0, 2]), centers, field.state[:, :, layer],
                          field.distance_m[:, :, layer])


class CameraProjection:
    """Projection from stereo pixels and world voxels, cached for the fixed geometry."""

    def __init__(self, grid, k, world_from_depth, image_shape):
        self.grid = grid
        self.image_shape = tuple(image_shape)
        if len(self.image_shape) != 2 or any(
            not isinstance(n, (int, np.integer)) or n <= 0 for n in self.image_shape
        ):
            raise ValueError('Expected positive height and width for the depth image')
        height, width = self.image_shape
        k = np.asarray(k, dtype=float)
        pose = np.asarray(world_from_depth, dtype=float)
        if (k.shape != (3, 3) or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0
                or not np.allclose(k[2], [0, 0, 1]) or k[1, 0] != 0):
            raise ValueError('Expected a valid rectified pinhole matrix')
        if (pose.shape != (4, 4) or not np.isfinite(pose).all()
                or not np.allclose(pose[3], [0, 0, 0, 1])):
            raise ValueError('Expected a homogeneous world-from-depth transform')
        rotation = pose[:3, :3]
        if (not np.allclose(rotation.T @ rotation, np.eye(3), rtol=0, atol=1e-5)
                or not np.isclose(np.linalg.det(rotation), 1.0, rtol=0, atol=1e-5)):
            raise ValueError('World-from-depth rotation must be orthonormal and right handed')
        self._origin = pose[:3, 3].copy()

        v, u = np.indices(self.image_shape, dtype=float)
        pixels = np.stack((u, v, np.ones(self.image_shape)), axis=-1)
        self._world_rays = pixels @ (rotation @ np.linalg.inv(k)).T

        centers = grid._centers.reshape(-1, 3)
        optical_centers = (centers - self._origin) @ rotation
        front = np.flatnonzero(optical_centers[:, 2] > 0)
        projected = optical_centers[front] @ k.T
        u, v = (projected[:, :2] / projected[:, 2, None]).T
        in_image = (u >= -0.5) & (u < width - 0.5) & (v >= -0.5) & (v < height - 0.5)
        self._visible_cells = front[in_image]
        cols = np.minimum(np.floor(u[in_image] + 0.5).astype(np.intp), width - 1)
        rows = np.minimum(np.floor(v[in_image] + 0.5).astype(np.intp), height - 1)
        self._observing_pixels = rows * width + cols
        half_diagonal = 0.5 * np.sqrt(3) * grid.voxel_size
        self._free_threshold_mm = 1000.0 * (optical_centers[self._visible_cells, 2] + half_diagonal)

    def _validate_depth(self, depth_mm):
        depth_mm = np.asarray(depth_mm)
        if depth_mm.shape != self.image_shape or depth_mm.dtype.kind != 'u' or depth_mm.dtype.itemsize != 2:
            raise ValueError('Depth image must match the projection and contain uint16 millimetres')
        return depth_mm

    def _points(self, depth_mm, stride):
        samples = depth_mm[::stride, ::stride]
        valid = samples != 0
        depth_m = samples[valid] * 0.001
        return self._world_rays[::stride, ::stride][valid] * depth_m[:, None] + self._origin

    def points(self, depth_mm, stride=1):
        """Backproject real returns into world XYZ, independent of the grid bounds."""
        if not isinstance(stride, (int, np.integer)) or stride < 1:
            raise ValueError('Point cloud stride must be a positive integer')
        return self._points(self._validate_depth(depth_mm), stride).astype(np.float32)

    def filter_outliers(self, depth_mm, *, reject_lines=False):
        """Invalidate unsupported rays before displaying points or marking free space."""
        depth_mm = self._validate_depth(depth_mm)
        points = self._points(depth_mm, 1)
        unsupported = ~supported_clusters(points, reject_lines=reject_lines)
        if not unsupported.any():
            return depth_mm
        filtered = depth_mm.copy()
        filtered.flat[np.flatnonzero(depth_mm)[unsupported]] = 0
        return filtered

    def grid_returns(self, depth_mm):
        """Map each valid return in the field to its image index and field voxel."""
        depth_mm = self._validate_depth(depth_mm)
        points = self._points(depth_mm, 1)
        inside = ((points >= self.grid._lower) & (points < self.grid._upper)).all(axis=1)
        cells = np.floor((points[inside] - self.grid._lower) / self.grid.voxel_size).astype(np.intp)
        # An endpoint infinitesimally below the upper bound can round up during division.
        cells = np.minimum(cells, np.asarray(self.grid.shape) - 1)
        return np.flatnonzero(depth_mm)[inside], np.ravel_multi_index(cells.T, self.grid.shape)

    def _observe(self, depth_mm, flat_state):
        depth_mm = self._validate_depth(depth_mm)
        returns_mm = depth_mm.reshape(-1)[self._observing_pixels]
        # Zero is invalid. All geometric thresholds for cells in front are positive.
        free = self._visible_cells[returns_mm >= self._free_threshold_mm]
        flat_state[free] = np.maximum(flat_state[free], FREE)
        # Use every return for occupancy, independent of the RViz cloud stride.
        _, indices = self.grid_returns(depth_mm)
        flat_state[indices] = OCCUPIED
