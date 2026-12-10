"""Publish a read-only preview of live OAK depth in the calibrated cell."""

from collections import deque
from contextlib import ExitStack
from dataclasses import replace
import json
from math import cos, isfinite, tau
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import ColorRGBA, Header, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .artifact_mask import ArtifactMask
from .distance_field_core import FREE, OCCUPIED, UNKNOWN, VoxelGrid
from .known_cell_geometry import KnownCellGeometry
from .live_distance_inputs import FRAME_LIFETIME_S, make_camera_inputs


CAMERA_LABELS = {'oak4': 'OAK4 Ethernet', 'oak_usb': 'OAK-D Pro USB'}
CLOUD_STRIDES = {'oak4': 2, 'oak_usb': 3}
FIELD_PERIOD_S = 0.2
SLICE_DISPLAY_PERIOD_S = 0.05
INITIAL_SLICE_Z_M = 1.06
SLICE_SWEEP_HEIGHT_M = 1.2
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


def sweep_height(lower, upper, seconds, period):
    """Start at the lower end and ease through one round trip per period."""
    phase = (seconds % period) / period
    return lower + (upper - lower) * (1.0 - cos(tau * phase)) * .5


class LiveDistanceField(Node):
    def __init__(self):
        super().__init__('field')
        self.grid = VoxelGrid()
        self.declare_parameter('slice_z', INITIAL_SLICE_Z_M)
        period = self.declare_parameter('slice_period_s', 0.0).value
        self.declare_parameter('outlier_filter', True)
        self.declare_parameter('line_filter', True)
        self.declare_parameter('mask_enabled', False)
        worker_path = self.declare_parameter('worker_path', '').value
        local_python = self.declare_parameter('local_python', '').value
        ssh_config = self.declare_parameter('ssh_config', '').value
        layout_path = self.declare_parameter('layout_path', '').value
        startup = ParameterDescriptor(read_only=True)
        table_z = self.declare_parameter('slice_table_z', 0.9, startup).value
        grid_lower, grid_upper = self.grid.bounds[2]
        self.sweep_lower = float(np.clip(table_z, grid_lower, grid_upper))
        self.sweep_upper = float(np.clip(table_z + SLICE_SWEEP_HEIGHT_M, grid_lower, grid_upper))
        self.sweep_started = time.monotonic()
        ir_oak4 = self.declare_parameter('ir_oak4', 0.35, startup).value
        ir_usb = self.declare_parameter('ir_usb', 0.35, startup).value
        self.usb_backend = self.declare_parameter('usb_backend', 'device').value
        usb_profile = self.declare_parameter('usb_profile', '', startup).value
        mask_dir = self.declare_parameter('mask_dir', '', startup).value
        cell_description = self.declare_parameter('mask_robot_description', '', startup).value
        self.temporal_frames = self.declare_parameter('temporal_frames', 3, startup).value
        initial_slice = self.get_parameter('slice_z').value
        if not self.valid_slice(initial_slice):
            raise ValueError(self.slice_error())
        if not isfinite(period) or period < 0:
            raise ValueError('slice_period_s must be finite and non-negative')
        self.camera_arguments = (worker_path, local_python, ssh_config, layout_path)
        self.camera_options = dict(ir_oak4=ir_oak4, ir_usb=ir_usb, temporal_frames=self.temporal_frames,
                                   usb_profile=usb_profile)
        self.cameras = self.make_cameras(self.usb_backend)
        self.artifact_mask = ArtifactMask(self.grid, mask_dir, layout_path)
        self.artifact_mask.select_backend(self.usb_backend)
        self.known_geometry = None
        if cell_description:
            try:
                self.known_geometry = KnownCellGeometry(cell_description, self.grid.voxel_size)
            except (OSError, RuntimeError, ValueError) as error:
                self.get_logger().error(f'Cannot prepare known objects for mask capture: {error}')
        self.mask_tf = Buffer()
        self.mask_tf_listener = TransformListener(self.mask_tf, self)
        self.record_service = self.create_service(SetBool, '~/record_artifact_mask', self.start_recording)
        self.cancel_service = self.create_service(Trigger, '~/cancel_artifact_mask', self.cancel_recording)
        self.add_on_set_parameters_callback(self.check_parameters)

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
        self.drawn_field = None
        self.drawn_layer = None
        self.slice_markers = None
        self.slice_drawn_at = 0.0
        first_layer = self.grid.slice(self.field, INITIAL_SLICE_Z_M)
        # Publish the plane height as a marker translation, not as discrete point elevations.
        self.slice_points = [Point(x=float(x), y=float(y)) for x, y, _ in first_layer.centers.reshape(-1, 3)]
        self.field_times = deque()
        self.iterations = 0
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(FIELD_PERIOD_S, self.update, clock=self.steady_clock)
        self.slice_callbacks = MutuallyExclusiveCallbackGroup()
        self.slice_timer = self.create_timer(SLICE_DISPLAY_PERIOD_S, self.draw_slice, clock=self.steady_clock,
                                             callback_group=self.slice_callbacks)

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
            if parameter.name == 'slice_period_s' and not (isfinite(parameter.value) and parameter.value >= 0):
                return SetParametersResult(successful=False, reason='slice_period_s must be finite and non-negative')
            if parameter.name == 'usb_backend' and parameter.value not in ('opencv', 'mesh', 'device'):
                return SetParametersResult(successful=False, reason='Unknown USB depth mode')
            if parameter.name == 'usb_backend' and self.artifact_mask.recording:
                return SetParametersResult(successful=False, reason='Finish or cancel the mask recording first')
            if parameter.name == 'mask_enabled' and parameter.value and self.artifact_mask.saved is None:
                return SetParametersResult(successful=False, reason='Record a mask for this depth mode first')
        return SetParametersResult(successful=True)

    def make_cameras(self, backend):
        return make_camera_inputs(*self.camera_arguments, usb_backend=backend, **self.camera_options)

    def update_usb_backend(self):
        requested = self.get_parameter('usb_backend').value
        if requested == self.usb_backend:
            return
        try:
            usb = self.make_cameras(requested)['oak_usb']
        except (OSError, ValueError, KeyError) as error:
            self.artifact_mask.message = f'Could not open depth mode: {error}'
            self.set_parameters([Parameter('usb_backend', value=self.usb_backend)])
            return
        self.cameras['oak_usb'].close()
        self.cameras['oak_usb'] = usb
        self.usb_backend = requested
        self.artifact_mask.select_backend(requested)
        self.set_parameters([Parameter('mask_enabled', value=False)])
        usb.start()

    def start_recording(self, request, response):
        if self.artifact_mask.recording:
            response.message = 'A mask capture is already running'
        elif self.known_geometry is None:
            response.message = 'No cell geometry is available'
        elif self.get_parameter('usb_backend').value != self.usb_backend:
            response.message = 'USB depth mode is switching'
        else:
            self.artifact_mask.start(time.monotonic(), use_oak4=request.data)
            response.success = True
            response.message = 'Recording empty cell'
        return response

    def cancel_recording(self, request, response):
        self.artifact_mask.cancel()
        response.success = True
        response.message = self.artifact_mask.message
        return response

    def record_artifacts(self, snapshots, now):
        mask = self.artifact_mask
        if not mask.recording:
            return
        if now >= mask.deadline:
            if mask.finish():
                self.set_parameters([Parameter('mask_enabled', value=False)])
            return
        if mask.use_oak4 and camera_timing(snapshots['oak4'], now)[0] == 'LIVE':
            frame = snapshots['oak4'].frame
            if frame.sequence != mask.last_oak4 and frame.received_monotonic_s >= mask.started_at:
                projection = self.camera_projection('oak4', frame)
                _, voxels = projection.grid_returns(frame.depth_mm)
                mask.observe_reference(voxels, frame.sequence)

        usb = snapshots['oak_usb']
        if camera_timing(usb, now)[0] != 'LIVE':
            mask.message = 'Waiting for live USB depth'
            return
        if now - self.arm_status_time > 1.0 or not self.arm_status.startswith('Arm state: 4/4 live'):
            mask.message = 'Waiting for measured poses of all four arms'
            return
        frame = usb.frame
        if frame.sequence == mask.last_usb or frame.received_monotonic_s < mask.started_at:
            return
        projection = self.camera_projection('oak_usb', frame)
        _, voxels = projection.grid_returns(frame.depth_mm)
        voxels = np.unique(voxels)
        centers = self.grid._centers.reshape(-1, 3)[voxels]
        unknown = np.ones(len(voxels), dtype=bool)
        try:
            for indices in self.known_geometry.known_indices(centers, self.mask_tf):
                unknown[indices] = False
        except TransformException:
            mask.message = 'Waiting for cell geometry transforms'
            return
        mask.observe_usb(voxels[unknown], frame.sequence)

    def slice_position(self, now):
        period = self.get_parameter('slice_period_s').value
        if period > 0:
            return sweep_height(self.sweep_lower, self.sweep_upper, now - self.sweep_started, period), period
        return self.get_parameter('slice_z').value, period

    def draw_slice(self):
        now = time.monotonic()
        height, period = self.slice_position(now)
        field = self.field
        layer = self.grid.slice(field, height)
        changed = field is not self.drawn_field or layer.height_m != self.drawn_layer
        if not period and not changed and now - self.slice_drawn_at < FIELD_PERIOD_S:
            return
        header = Header(frame_id='world', stamp=self.get_clock().now().to_msg())
        if changed:
            self.slice_markers = make_slice_markers(header, layer, self.slice_points, self.grid.voxel_size)
            self.drawn_field, self.drawn_layer = field, layer.height_m
        display_z = height if period else layer.height_m
        for msg in self.slice_markers.markers:
            msg.header = header
            msg.pose.position.z = display_z
        self.slice_pub.publish(self.slice_markers)
        self.slice_drawn_at = now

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

    def camera_observations(self, snapshots, outlier_filter, line_filter, mask_enabled):
        active = {}
        camera_metrics = {}
        for name, snapshot in snapshots.items():
            frame = snapshot.frame
            state, age = camera_timing(snapshot, time.monotonic())
            detail = snapshot.detail
            valid_fraction = None
            rejected_points = None
            filter_ms = None
            if state == 'LIVE':
                try:
                    projection = self.camera_projection(name, frame)
                    raw_returns = int(np.count_nonzero(frame.depth_mm))
                    if outlier_filter:
                        begin = time.perf_counter()
                        depth = projection.filter_outliers(frame.depth_mm, reject_lines=line_filter and name == 'oak_usb')
                        filter_ms = (time.perf_counter() - begin) * 1000.
                        frame = replace(frame, depth_mm=depth)
                    if mask_enabled and name == 'oak_usb':
                        frame = replace(frame, depth_mm=self.artifact_mask.apply(projection, frame.depth_mm))
                    retained = int(np.count_nonzero(frame.depth_mm))
                    rejected_points = raw_returns - retained
                    valid_fraction = retained / frame.depth_mm.size
                    active[name] = (projection, frame)
                except ValueError as error:
                    state = 'ERROR'
                    detail = str(error)
            camera_metrics[name] = {
                'state': state,
                'fps': snapshot.fps,
                'age_s': age,
                'sequence': None if frame is None else frame.sequence,
                'valid_fraction': valid_fraction,
                'rejected_points': rejected_points,
                'filter_ms': filter_ms,
                'ir_intensity': snapshot.ir_intensity,
                'ir_detail': snapshot.ir_detail,
                'detail': detail,
            }
        return active, camera_metrics

    def publish_clouds(self, header, active, filters):
        for name, publisher in self.clouds.items():
            if name not in active:
                if name in self.drawn_frames:
                    self.drawn_frames.pop(name)
                    publisher.publish(create_cloud_xyz32(header, np.empty((0, 3), dtype=np.float32)))
                continue
            projection, frame = active[name]
            key = (frame.sequence, frame.received_monotonic_s, filters)
            if self.drawn_frames.get(name) != key:
                # The field still uses all depth pixels. Smaller display messages
                # keep the denser USB stream within the local DDS transport budget.
                publisher.publish(create_cloud_xyz32(header, projection.points(frame.depth_mm, stride=CLOUD_STRIDES[name])))
                self.drawn_frames[name] = key

    def publish_status(self, header, display_z, camera_count, camera_metrics, field_hz, now, outlier_filter):
        bright = (0.91, 0.94, 1.0)
        filter_state = 'on' if outlier_filter else 'off'
        status = f'Cameras:{camera_count}/2\nField:{field_hz:.1f}Hz  Filter:{filter_state}'
        markers = [text_marker(header, 'Inputs', 0, status,
                               (-1.35, 0.0, 2.55), 0.090, bright)]
        for index, (name, label) in enumerate(CAMERA_LABELS.items(), start=1):
            row = camera_metrics[name]
            if name == 'oak_usb':
                label = {'opencv': 'OAK-D Pro OpenCV', 'mesh': 'OAK-D Pro mesh', 'device': label}[self.usb_backend]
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

        markers.append(text_marker(header, 'Distance legend', 0, f'Distance[m]\nZ={display_z:.2f}m',
                                   (1.34, 0.0, 2.58), 0.083, bright))
        for index, (label, color) in enumerate(DISTANCE_STYLES, start=1):
            markers.append(text_marker(header, 'Distance legend', index, label,
                                       (1.34, 0.0, 2.42 - 0.092 * index), 0.074, color[:3]))
        self.status_pub.publish(MarkerArray(markers=markers))

    def update(self):
        now = time.monotonic()
        header = Header(frame_id='world', stamp=self.get_clock().now().to_msg())
        self.update_usb_backend()
        snapshots = {name: camera.snapshot() for name, camera in self.cameras.items()}
        self.record_artifacts(snapshots, time.monotonic())
        outlier_filter = self.get_parameter('outlier_filter').value
        line_filter = outlier_filter and self.get_parameter('line_filter').value
        mask_status = self.artifact_mask.status(time.monotonic(), self.get_parameter('mask_enabled').value)
        filters = (outlier_filter, line_filter, mask_status['enabled'])
        active, camera_metrics = self.camera_observations(snapshots, *filters)
        signature = (filters, tuple((name, frame.sequence, frame.received_monotonic_s)
                                    for name, (_, frame) in active.items()))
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

        height, period = self.slice_position(time.monotonic())
        section = self.grid.slice(self.field, height)
        display_z = height if period else section.height_m
        self.publish_clouds(header, active, filters)
        mode = ('No depth', 'Single camera', 'Two cameras')[len(active)]
        metrics = {
            'mode': mode,
            'iterations': self.iterations,
            'field_hz': field_hz,
            'temporal_frames': self.temporal_frames,
            'usb_backend': self.usb_backend,
            'outlier_filter': outlier_filter,
            'line_filter': line_filter,
            'artifact_mask': mask_status,
            'cameras': camera_metrics,
            'slice_z_m': display_z,
            'slice_period_s': period,
            'slice_observed_cells': int(np.count_nonzero(section.state != UNKNOWN)),
            'slice_occupied_cells': int(np.count_nonzero(section.state == OCCUPIED)),
        }
        self.metrics_pub.publish(String(data=json.dumps(metrics, allow_nan=False)))
        self.publish_status(header, display_z, len(active), camera_metrics, field_hz, now, outlier_filter)


def main(args=None):
    rclpy.init(args=args)
    with ExitStack() as cleanup:
        cleanup.callback(rclpy.try_shutdown)
        node = LiveDistanceField()
        cleanup.callback(node.destroy_node)
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        try:
            for camera in node.cameras.values():
                camera.start()
            executor.spin()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            executor.shutdown()
            for camera in node.cameras.values():
                camera.close()
