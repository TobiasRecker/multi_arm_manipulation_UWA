"""Workpiece geometry and held-grip data shared by the offline carton programs."""

from dataclasses import dataclass
import hashlib
from itertools import product
import json
from pathlib import Path
import re
import struct

import numpy as np
from scipy.spatial import ConvexHull

from carton_geometry import physical_carton
from match_cooperative_handling.rigid_object import rigid
from uwa_cell_tasks.workpiece_paths import SurfaceFrame, vector


ASSETS = Path(__file__).resolve().parents[1] / 'uwa_cell_description/assets'
AVOCADO_CARTON = 'carton_avocado_v1'
THREE_COMPARTMENT_CARTON = 'carton_three_compartment_v1'
HOLDERS = ('right_front', 'right_rear')
FACES = {'x_min': (0, 0), 'x_max': (0, 1), 'y_min': (1, 0), 'y_max': (1, 1), 'z_min': (2, 0)}


@dataclass(frozen=True)
class CartonWorkpiece:
    asset_id: str
    version: int
    dimensions_m: tuple[float, float, float]
    collision_dimensions_m: tuple[float, float, float]
    wall_thickness_m: float
    divider_x_m: tuple[float, ...]
    provenance: dict
    directory: Path

    @property
    def nominal_dimensions_m(self):
        return self.dimensions_m

    def feature(self, name):
        """Get an outside face in the centre frame used by the held planner."""
        axis, side = FACES[name]
        normal = np.eye(3)[axis] * (2 * side - 1)
        return SurfaceFrame(normal * self.dimensions_m[axis] / 2, normal, np.eye(3)[int(axis == 0)])

    def to_record(self):
        return dict(asset_id=self.asset_id, asset_version=self.version,
                    dimensions_m=list(self.dimensions_m), collision_dimensions_m=list(self.collision_dimensions_m),
                    wall_thickness_m=self.wall_thickness_m, divider_x_m=list(self.divider_x_m),
                    provenance=dict(self.provenance))

    def shapes(self, output):
        """Build the offline collision parts in the bottom-corner frame."""
        if self.asset_id == AVOCADO_CARTON:
            from uwa_cell_tasks.scene import carton_shapes

            manifest = json.loads((self.directory / 'asset.json').read_bytes())
            offset_y = (self.dimensions_m[1] - self.collision_dimensions_m[1]) / 2
            return carton_shapes(
                dict(mesh_file=self.directory / manifest['visual_mesh'], manifest=manifest),
                output, self.wall_thickness_m,
                dimensions_m=self.collision_dimensions_m, origin_offset_m=(0., offset_y, 0.),
            )

        output = Path(output).resolve()
        output.mkdir(parents=True, exist_ok=True)
        length, width, height = self.collision_dimensions_m
        t = self.wall_thickness_m
        boxes = {
            'z_min': ((0., 0., 0.), (length, width, t)),
            'x_min': ((0., 0., t), (t, width, height)),
            'x_max': ((length - t, 0., t), (length, width, height)),
            'y_min': ((t, 0., t), (length - t, t, height)),
            'y_max': ((t, width - t, t), (length - t, width, height)),
        }
        boxes.update({f'divider_{index}': ((x - t / 2, t, t), (x + t / 2, width - t, height))
                      for index, x in enumerate(self.divider_x_m, 1)})
        return [_box_shape(output, feature, lo, hi) for feature, (lo, hi) in boxes.items()]


def _box_shape(directory, feature, lo, hi):
    axis, side = FACES.get(feature, (None, None))
    vertices = np.array(list(product(*zip(lo, hi, strict=True))))
    if axis is not None:
        exterior = np.equal(vertices[:, axis], (lo, hi)[side][axis])
        vertices = np.concatenate((vertices[exterior], vertices[~exterior]))
    hull = ConvexHull(vertices)
    faces = hull.simplices.copy()
    data = bytearray(b'UWA rectangular carton collision part'.ljust(80, b'\0'))
    data.extend(struct.pack('<I', len(faces)))
    for face, plane in zip(faces, hull.equations, strict=True):
        normal = plane[:3]
        a, b, c = vertices[face]
        if np.dot(np.cross(b - a, c - a), normal) < 0:
            face[:] = face[::-1]
        data.extend(struct.pack('<12fH', *normal, *vertices[face].ravel(), 0))
    path = directory / f'{feature}.stl'
    path.write_bytes(data)
    return dict(feature=feature, vertices=vertices.tolist(), triangles=faces.tolist(),
                uri=path.as_uri(), sha256=hashlib.sha256(data).hexdigest(), axis=axis, side=side,
                outline_vertices=4, analytic_box=True, wall_base_top_m=hi[2] if axis in (0, 1) else None)


def load_carton_workpiece(asset_id=AVOCADO_CARTON):
    if not isinstance(asset_id, str) or re.fullmatch(r'carton_[a-z0-9_]+', asset_id) is None:
        raise ValueError('Expected a named carton asset')
    directory = ASSETS / asset_id
    if asset_id == AVOCADO_CARTON:
        manifest = json.loads((directory / 'asset.json').read_bytes())
        geometry = physical_carton()
        profile = dict(asset_id=manifest['asset_id'], version=manifest['version'],
                       dimensions_m=geometry['dimensions_m'],
                       wall_thickness_m=manifest['quality']['wall_thickness_m'], divider_x_m=[],
                       provenance=dict(dimension_source='operator_measurement',
                                       wall_thickness_measured=manifest['quality']['wall_thickness_measured']))
        collision_dims = tuple(geometry['collision_dimensions_m'])
    else:
        path = directory / 'manifest.json'
        if not path.is_file():
            raise ValueError(f'Unknown offline carton workpiece {asset_id}')
        profile = json.loads(path.read_bytes())
        collision_dims = tuple(profile['dimensions_m'])

    dims = tuple(vector(profile['dimensions_m'], 3, 'Carton dimensions'))
    thickness = float(profile['wall_thickness_m'])
    dividers = tuple(map(float, profile['divider_x_m']))
    version = profile['version']
    if (profile['asset_id'] != asset_id or type(version) is not int or version < 1
            or not 0 < 2 * thickness < min(dims)
            or any(not 1.5 * thickness <= x <= dims[0] - 1.5 * thickness for x in dividers)
            or any(b - a < thickness for a, b in zip(dividers, dividers[1:]))):
        raise ValueError(f'Invalid carton shell profile {asset_id}')
    return CartonWorkpiece(asset_id, version, dims, collision_dims, thickness, dividers,
                           profile['provenance'], directory)


@dataclass(frozen=True)
class CartonGripBinding:
    """Two fixed object-centre to tool0 transforms for this workpiece revision."""

    workpiece: CartonWorkpiece
    _transforms: tuple

    @classmethod
    def create(cls, workpiece, offsets):
        if set(offsets) != set(HOLDERS):
            raise ValueError('Supply a fixed grip frame for each right holder')
        transforms = tuple(tuple(map(tuple, rigid(offsets[arm]))) for arm in HOLDERS)
        return cls(workpiece, transforms)

    @property
    def offsets(self):
        return {arm: np.array(value) for arm, value in zip(HOLDERS, self._transforms, strict=True)}

    def to_record(self):
        carton = self.workpiece
        return dict(asset_id=carton.asset_id, asset_version=carton.version,
                    dimensions_m=list(carton.dimensions_m),
                    grasp_offsets={arm: value.tolist() for arm, value in self.offsets.items()})


def load_grip_binding(record, workpiece):
    if (record.get('asset_id') != workpiece.asset_id or record.get('asset_version') != workpiece.version
            or not np.array_equal(record.get('dimensions_m'), workpiece.dimensions_m)):
        raise ValueError('Held grips refer to a different workpiece revision or dimensions')
    return CartonGripBinding.create(workpiece, record['grasp_offsets'])
