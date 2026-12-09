"""Publish a read-only preview of live OAK depth in the calibrated cell."""

from collections import deque
from contextlib import ExitStack
import json
from math import isfinite
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import ColorRGBA, Header, String
from visualization_msgs.msg import Marker, MarkerArray

from .distance_field_core import FREE, OCCUPIED, UNKNOWN, VoxelGrid
from .live_distance_inputs import FRAME_LIFETIME_S, make_camera_inputs


CAMERA_LABELS = {'oak4': 'OAK4 Ethernet', 'oak_usb': 'OAK-D Pro USB'}
FIELD_PERIOD_S = 0.2
INITIAL_SLICE_Z_M = 1.06
MARKER_LIFETIME = Duration(seconds=1.0).to_msg()
UNAVAILABLE = {'BUSY', 'DISCONNECTED', 'ERROR', 'OFFLINE'}
DISTANCE_EDGES_M = np.array([0.10, 0.20, 0.30, 0.40, 0.50])
OCCUPIED_STYLE = 0
UNKNOWN_STYLE = len(DISTANCE_EDGES_M) + 2
NO_DISTANCE_STYLE = UNKNOWN_STYLE + 1
DISTANCE_STYLES = (
    ('0:Occupied', (0.99, 0.20, 0.33, 0.90)),
    ('<0.10', (1.0, 0.47, 0.19, 0.82)),
    ('0.10-0.20', (1.0, 0.73, 0.25, 0.76)),
    ('0.20-0.30', (0.76, 0.82, 0.38, 0.70)),
    ('0.30-0.40', (0.42, 0.78, 0.55, 0.68)),
    ('0.40-0.50', (0.30, 0.72, 0.75, 0.66)),
    ('>=0.50', (0.35, 0.65, 0.94, 0.65)),
    ('Unknown', (0.48, 0.50, 0.55, 0.52)),
    ('Observed:no-distance', (0.76, 0.59, 0.80, 0.60)),
)


def marker(header, namespace, marker_id, kind):
    msg = Marker(header=header, ns=namespace, id=marker_id, type=kind,
                 action=Marker.ADD, lifetime=MARKER_LIFETIME)
    msg.pose.orientation.w = 1.0
    return msg


def make_slice_markers(header, section, points, voxel_size):
    distances = section.distance_m.ravel()
    states = section.state.ravel()
    buckets = np.digitize(distances, DISTANCE_EDGES_M) + 1
    buckets[states == OCCUPIED] = OCCUPIED_STYLE
    buckets[states == UNKNOWN] = UNKNOWN_STYLE
    buckets[(states == FREE) & ~np.isfinite(distances)] = NO_DISTANCE_STYLE

    markers = []
    for style, (_, color) in enumerate(DISTANCE_STYLES):
        msg = marker(header, 'Distance slice', style, Marker.CUBE_LIST)
        selected = np.flatnonzero(buckets == style)
        if selected.size:
            msg.scale.x = msg.scale.y = voxel_size * 0.92
            msg.scale.z = 0.005
            msg.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=color[3])
            msg.points = [points[index] for index in selected]
        else:
            msg.action = Marker.DELETE
        markers.append(msg)
    return MarkerArray(markers=markers)


def text_marker(header, namespace, marker_id, text, xyz, size, rgb):
    msg = marker(header, namespace, marker_id, Marker.TEXT_VIEW_FACING)
    msg.pose.position = Point(x=xyz[0], y=xyz[1], z=xyz[2])
    msg.scale.z = size
    msg.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0)
    msg.text = text
    return msg


def camera_timing(snapshot, now):
    """Use local receipt time for display freshness, including the SSH stream."""
    frame = snapshot.frame
    state = snapshot.state.upper()
    age = None if frame is None else now - frame.received_monotonic_s
    if state not in UNAVAILABLE and age is not None:
        state = 'LIVE' if 0.0 <= age <= FRAME_LIFETIME_S else 'STALE'
    return state, age


class LiveDistanceField(Node):
    def __init__(self):
        super().__init__('field')
        self.grid = VoxelGrid()
        self.declare_parameter('slice_z', INITIAL_SLICE_Z_M)
        worker_path = self.declare_parameter('worker_path', '').value
        local_python = self.declare_parameter('local_python', '').value
        ssh_config = self.declare_parameter('ssh_config', '').value
        layout_path = self.declare_parameter('layout_path', '').value
        startup = ParameterDescriptor(read_only=True)
        ir_oak4 = self.declare_parameter('ir_oak4', 0.35, startup).value
        ir_usb = self.declare_parameter('ir_usb', 0.35, startup).value
        self.temporal_frames = self.declare_parameter('temporal_frames', 3, startup).value
        initial_slice = self.get_parameter('slice_z').value
        if not self.valid_slice(initial_slice):
            raise ValueError(self.slice_error())
        self.add_on_set_parameters_callback(self.check_parameters)
        self.cameras = make_camera_inputs(worker_path, local_python, ssh_config, layout_path,
                                          ir_oak4=ir_oak4, ir_usb=ir_usb,
                                          temporal_frames=self.temporal_frames)

        cloud_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.clouds = {
            name: self.create_publisher(PointCloud2, f'{name}_points', cloud_qos)
            for name in CAMERA_LABELS
        }
        self.slice_pub = self.create_publisher(MarkerArray, 'slice', 1)
        self.status_pub = self.create_publisher(MarkerArray, 'status', 1)
        self.metrics_pub = self.create_publisher(String, 'metrics', 1)
        self.arm_status_sub = self.create_subscription(String, 'arm_status', self.receive_arm_status, 1)
        self.arm_status = ''
        self.arm_status_time = 0.0

        self.projections = {}
        self.drawn_frames = {}
        self.input_signature = None
        self.field = self.grid.compute([])
        self.slice_height = None
        self.slice_points = []
        self.field_times = deque()
        self.iterations = 0
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(FIELD_PERIOD_S, self.update, clock=self.steady_clock)

    def valid_slice(self, value):
        lo, hi = self.grid.bounds[2]
        return isinstance(value, float) and isfinite(value) and lo <= value <= hi

    def slice_error(self):
        lo, hi = self.grid.bounds[2]
        return f'slice_z must lie between {lo:.2f} and {hi:.2f} m in world coordinates'

    def check_parameters(self, parameters):
        for parameter in parameters:
            if parameter.name == 'slice_z' and not self.valid_slice(parameter.value):
                return SetParametersResult(successful=False, reason=self.slice_error())
        return SetParametersResult(successful=True)

    def receive_arm_status(self, msg):
        self.arm_status = msg.data
        self.arm_status_time = time.monotonic()

    def camera_projection(self, name, frame):
        k = np.asarray(frame.k)
        transform = np.asarray(frame.world_from_depth)
        key = (frame.depth_mm.shape, k.tobytes(), transform.tobytes())
        cached = self.projections.get(name)
        if cached is None or cached[0] != key:
            cached = (key, self.grid.camera(k, transform, frame.depth_mm.shape))
            self.projections[name] = cached
        return cached[1]

    def camera_observations(self):
        active = {}
        camera_metrics = {}
        for name, capture in self.cameras.items():
            snapshot = capture.snapshot()
            frame = snapshot.frame
            state, age = camera_timing(snapshot, time.monotonic())
            detail = snapshot.detail
            valid_fraction = None
            if state == 'LIVE':
                try:
                    active[name] = (self.camera_projection(name, frame), frame)
                    valid_fraction = np.count_nonzero(frame.depth_mm) / frame.depth_mm.size
                except ValueError as error:
                    state = 'ERROR'
                    detail = str(error)
            camera_metrics[name] = {
                'state': state,
                'fps': snapshot.fps,
                'age_s': age,
                'sequence': None if frame is None else frame.sequence,
                'valid_fraction': valid_fraction,
                'ir_intensity': snapshot.ir_intensity,
                'ir_detail': snapshot.ir_detail,
                'detail': detail,
            }
        return active, camera_metrics

    def publish_clouds(self, header, active):
        for name, publisher in self.clouds.items():
            if name not in active:
                if name in self.drawn_frames:
                    self.drawn_frames.pop(name)
                    publisher.publish(create_cloud_xyz32(header, np.empty((0, 3), dtype=np.float32)))
                continue
            projection, frame = active[name]
            key = (frame.sequence, frame.received_monotonic_s)
            if self.drawn_frames.get(name) != key:
                publisher.publish(create_cloud_xyz32(header, projection.points(frame.depth_mm, stride=2)))
                self.drawn_frames[name] = key

    def publish_status(self, header, section, camera_count, camera_metrics, field_hz, now):
        bright = (0.91, 0.94, 1.0)
        markers = [text_marker(header, 'Inputs', 0, f'Cameras:{camera_count}/2\nField:{field_hz:.1f}Hz',
                               (-1.35, 0.0, 2.55), 0.090, bright)]
        for index, (name, label) in enumerate(CAMERA_LABELS.items(), start=1):
            row = camera_metrics[name]
            caption = f'{label.replace(" ", "-")}:{row["state"]}'
            if row['state'] == 'LIVE':
                caption += (f'\n{row["fps"]:.1f}fps/{row["age_s"] * 1000:.0f}ms'
                            f'/{row["valid_fraction"]:.0%}-valid')
                if row['ir_detail']:
                    caption += '\nIR:unavailable'
                elif row['ir_intensity'] is not None:
                    caption += f'\nIR:{row["ir_intensity"]:.0%}'
            color = bright if row['state'] == 'LIVE' else (1.0, 0.72, 0.40)
            markers.append(text_marker(header, 'Inputs', index, caption,
                                       (-1.35, 0.0, 2.32 - 0.23 * (index - 1)), 0.073, color))
        arm_text = 'Arms:waiting'
        if now - self.arm_status_time <= 1.0 and self.arm_status:
            arm_text = self.arm_status.splitlines()[0].replace('Arm state: ', 'Arms:').replace(' ', '-')
        markers.append(text_marker(header, 'Inputs', 3, arm_text, (-1.35, 0.0, 1.86), 0.073, bright))

        markers.append(text_marker(header, 'Distance legend', 0, f'Distance[m]\nZ={section.height_m:.2f}m',
                                   (1.34, 0.0, 2.58), 0.083, bright))
        for index, (label, color) in enumerate(DISTANCE_STYLES, start=1):
            markers.append(text_marker(header, 'Distance legend', index, label,
                                       (1.34, 0.0, 2.42 - 0.092 * index), 0.074, color[:3]))
        self.status_pub.publish(MarkerArray(markers=markers))

    def update(self):
        now = time.monotonic()
        header = Header(frame_id='world', stamp=self.get_clock().now().to_msg())
        active, camera_metrics = self.camera_observations()
        signature = tuple((name, frame.sequence, frame.received_monotonic_s)
                          for name, (_, frame) in active.items())
        if signature != self.input_signature:
            self.field = self.grid.compute([(projection, frame.depth_mm)
                                           for projection, frame in active.values()])
            self.input_signature = signature
            if active:
                self.iterations += 1
                self.field_times.append(now)
            else:
                self.field_times.clear()
        while self.field_times and now - self.field_times[0] > 5.0:
            self.field_times.popleft()
        field_hz = 0.0
        if len(self.field_times) > 1:
            field_hz = (len(self.field_times) - 1) / (self.field_times[-1] - self.field_times[0])

        section = self.grid.slice(self.field, self.get_parameter('slice_z').value)
        if section.height_m != self.slice_height:
            self.slice_points = [Point(x=float(x), y=float(y), z=float(z))
                                 for x, y, z in section.centers.reshape(-1, 3)]
            self.slice_height = section.height_m
        self.slice_pub.publish(make_slice_markers(header, section, self.slice_points, self.grid.voxel_size))
        self.publish_clouds(header, active)
        mode = ('No depth', 'Single camera', 'Two cameras')[len(active)]
        metrics = {
            'mode': mode,
            'iterations': self.iterations,
            'field_hz': field_hz,
            'temporal_frames': self.temporal_frames,
            'cameras': camera_metrics,
            'slice_z_m': section.height_m,
            'slice_observed_cells': int(np.count_nonzero(section.state != UNKNOWN)),
            'slice_occupied_cells': int(np.count_nonzero(section.state == OCCUPIED)),
        }
        self.metrics_pub.publish(String(data=json.dumps(metrics, allow_nan=False)))
        self.publish_status(header, section, len(active), camera_metrics, field_hz, now)


def main(args=None):
    rclpy.init(args=args)
    with ExitStack() as cleanup:
        cleanup.callback(rclpy.try_shutdown)
        node = LiveDistanceField()
        cleanup.callback(node.destroy_node)
        try:
            for camera in node.cameras.values():
                cleanup.callback(camera.close)
                camera.start()
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
