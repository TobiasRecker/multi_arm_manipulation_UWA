"""Expose measured N100 joints to the RViz session over a read-only SSH stream."""
import json
from math import isfinite
import shlex
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from uwa_cell_description.configuration import ROBOT_IDS, joint_names
from .live_distance_inputs import StreamProcess, n100_command


REMOTE_READER = '''
import json
import sys
import threading
import time
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

stop = threading.Event()
def watch_stdin():
    sys.stdin.buffer.read(1)
    stop.set()

latest = {}
def receive(message):
    global latest
    data = json.loads(message.data)
    if data.get('mode') == 'hardware':
        latest = data.get('records', {})

def publish_snapshot():
    now = time.monotonic()
    records = {arm: {'age_s': now - row['source_monotonic_s'], 'q': row['q']}
               for arm, row in latest.items()}
    print(json.dumps(records, allow_nan=False), flush=True)

threading.Thread(target=watch_stdin, daemon=True).start()
rclpy.init(args=[])
node = rclpy.create_node('uwa_rviz_arm_state_reader')
node.create_subscription(String, '/uwa_cell/protection/state', receive,
                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
node.create_timer(0.1, publish_snapshot)
try:
    while rclpy.ok() and not stop.is_set():
        rclpy.spin_once(node, timeout_sec=0.1)
except (BrokenPipeError, KeyboardInterrupt):
    pass
finally:
    node.destroy_node()
    rclpy.try_shutdown()
'''

ARM_LIFETIME_S = 1.0


def measured_joints(records, transport_age):
    names, positions, unavailable = [], [], []
    for arm in ROBOT_IDS:
        row = records.get(arm, {})
        age = row.get('age_s')
        values = row.get('q', [])
        if (type(age) not in (float, int) or not 0 <= age <= ARM_LIFETIME_S - transport_age
                or not isinstance(values, list) or len(values) != 6
                or not all(type(value) in (float, int) and isfinite(value) for value in values)):
            unavailable.append(arm)
            continue
        names.extend(joint_names(arm))
        positions.extend(values)
    return names, positions, unavailable


class LiveArmState(Node):
    def __init__(self):
        super().__init__('live_arm_state')
        ssh_config = self.declare_parameter('ssh_config', '').value
        command = ('source /opt/ros/lyrical/setup.bash && '
                   'exec env ROS_DOMAIN_ID=66 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST '
                   '/usr/bin/python3 -u -c ' + shlex.quote(REMOTE_READER))
        self._lock = threading.Lock()
        self._records = {}
        self._received = 0.0
        self._published_sample = 0.0
        self._problem = 'Waiting for N100'
        self._joints = self.create_publisher(JointState, 'joint_states', 1)
        self._status = self.create_publisher(String, 'arm_status', 1)
        self._stream = StreamProcess(n100_command(ssh_config, command), self._read, self._on_error)
        self.create_timer(0.1, self._publish)
        self._stream.start()

    def _read(self, stream):
        for line in stream:
            records = json.loads(line)
            with self._lock:
                self._records = records
                self._received = time.monotonic()
                self._problem = ''

    def _on_error(self, detail):
        with self._lock:
            self._problem = detail
        self.get_logger().warning(detail)

    def _publish(self):
        with self._lock:
            records, received, problem = self._records, self._received, self._problem
        names, positions, unavailable = measured_joints(records, time.monotonic() - received)
        if names and received != self._published_sample:
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = names
            message.position = positions
            self._joints.publish(message)
            self._published_sample = received
        status = f'Arm state: {len(ROBOT_IDS) - len(unavailable)}/{len(ROBOT_IDS)} live'
        if unavailable:
            status += '\nStale or missing: ' + ', '.join(arm.replace('_', ' ') for arm in unavailable)
        if problem:
            status += '\n' + problem[:110]
        self._status.publish(String(data=status))

    def close(self):
        self._stream.close()


def main(args=None):
    rclpy.init(args=args)
    node = LiveArmState()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
