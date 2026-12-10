"""Exclude the modeled cell from empty-scene capture using measured robot TF."""

from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
import re
from urllib.parse import unquote, urlparse
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
from rclpy.time import Time
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation


def vector(text):
    return np.fromstring(text, sep=' ', dtype=float)


@lru_cache(maxsize=64)
def load_hull(filename, scale):
    url = urlparse(filename)
    if url.scheme == 'package':
        path = Path(get_package_share_directory(url.netloc)) / url.path.lstrip('/')
    elif url.scheme == 'file':
        path = Path(unquote(url.path))
    else:
        path = Path(filename)
    data = path.read_bytes()
    count = int.from_bytes(data[80:84], 'little')
    if len(data) == 84 + 50 * count:
        record = np.dtype([('normal', '<f4', 3), ('points', '<f4', (3, 3)), ('attribute', '<u2')])
        vertices = np.frombuffer(data, dtype=record, offset=84)['points'].reshape(-1, 3)
    else:
        vertices = np.asarray([vector(match.decode()) for match in re.findall(rb'\bvertex\s+([^\r\n]+)', data)])
    vertices = vertices * scale
    hull = ConvexHull(vertices)
    planes = np.unique(np.round(hull.equations, 6), axis=0)
    return vertices.min(axis=0), vertices.max(axis=0), planes


@dataclass
class CollisionShape:
    frame: str
    kind: str
    origin: np.ndarray
    orientation: np.ndarray
    lower: np.ndarray
    upper: np.ndarray
    planes: np.ndarray | None = None

    @classmethod
    def from_urdf(cls, frame, element):
        geometry = element.find('geometry')[0]
        origin = element.find('origin')
        xyz = vector(origin.get('xyz', '0 0 0')) if origin is not None else np.zeros(3)
        rpy = vector(origin.get('rpy', '0 0 0')) if origin is not None else np.zeros(3)
        orientation = Rotation.from_euler('xyz', rpy).as_matrix()
        planes = None
        if geometry.tag == 'mesh':
            scale = tuple(vector(geometry.get('scale', '1 1 1')))
            lower, upper, planes = load_hull(geometry.get('filename'), scale)
        elif geometry.tag == 'box':
            upper = vector(geometry.get('size')) / 2
            lower = -upper
        elif geometry.tag == 'cylinder':
            radius = float(geometry.get('radius'))
            upper = np.array([radius, radius, float(geometry.get('length')) / 2])
            lower = -upper
        elif geometry.tag == 'sphere':
            upper = np.full(3, float(geometry.get('radius')))
            lower = -upper
        else:
            raise ValueError(f'Unsupported cell collision geometry {geometry.tag}')
        return cls(frame, geometry.tag, xyz, orientation, lower, upper, planes)

    def contains(self, points, world_rotation, world_position, margin):
        rotation = world_rotation @ self.orientation
        position = world_position + world_rotation @ self.origin
        center = position + rotation @ ((self.upper + self.lower) * .5)
        radius = np.abs(rotation) @ ((self.upper - self.lower) * .5 + margin)
        near = np.flatnonzero((np.abs(points - center) <= radius).all(axis=1))
        if near.size == 0:
            return near
        local = (points[near] - position) @ rotation
        inside = ((local >= self.lower - margin) & (local <= self.upper + margin)).all(axis=1)
        if self.kind == 'mesh':
            i = np.flatnonzero(inside)
            planes = self.planes
            # Only compare points already inside the link's oriented bounding box.
            inside[i] = (np.einsum('ij,kj->ik', local[i], planes[:, :3]) + planes[:, 3] <= margin).all(axis=1)
        elif self.kind == 'cylinder':
            inside &= np.linalg.norm(local[:, :2], axis=1) <= self.upper[0] + margin
        elif self.kind == 'sphere':
            inside &= np.linalg.norm(local, axis=1) <= self.upper[0] + margin
        return near[inside]


class KnownCellGeometry:
    def __init__(self, description, voxel_size):
        root = ET.fromstring(description)
        self.shapes = [CollisionShape.from_urdf(link.get('name'), collision)
                       for link in root.findall('link') for collision in link.findall('collision')]
        self.margin = np.sqrt(3) * voxel_size / 2 + .015

    def known_indices(self, points, tf):
        """Yield candidates belonging to modeled objects at the latest measured pose."""
        for shape in self.shapes:
            stamp = tf.lookup_transform('world', shape.frame, Time()).transform
            q, t = stamp.rotation, stamp.translation
            rotation = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            position = np.array([t.x, t.y, t.z])
            matched = shape.contains(points, rotation, position, self.margin)
            if matched.size:
                yield matched
