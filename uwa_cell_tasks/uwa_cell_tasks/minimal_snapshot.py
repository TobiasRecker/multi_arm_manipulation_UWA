"""Read the shared native-state snapshot, without stationary or gripper probes."""
import json
import math
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from uwa_cell_motion.common import ROBOT_IDS
from uwa_cell_motion.hardware_state import require_domain


def observe(mode='hardware', timeout=15., *, arm=None, arms=None, received_after=0.):
    if arm is not None and arms is not None:
        raise ValueError('Specify at most one of arm or arms')
    if arm is not None:
        arms = [arm]
    if arms is not None:
        unknown = [name for name in arms if name not in ROBOT_IDS]
        if unknown:
            raise ValueError(f'Unknown arm(s): {unknown}')
        required = set(arms)
    else:
        required = set(ROBOT_IDS)
    require_domain(mode)
    owns = not rclpy.ok()
    if owns:
        rclpy.init(args=[])
    node = rclpy.create_node('minimal_planning_snapshot')
    latest = {}
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    def receive(msg):
        try:
            value = json.loads(msg.data)
            if isinstance(value, dict):
                latest.clear()
                latest.update(value)
        except (ValueError, TypeError):
            pass
    node.create_subscription(String, '/uwa_cell/protection/state', receive, qos)
    deadline = time.monotonic()+timeout
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=.05)
            records = latest.get('records', {})
            if arms is not None:
                records = {name: records[name] for name in arms if name in records}
            now = time.monotonic()
            def usable(row):
                if not isinstance(row,dict):
                    return False
                stamp = row.get('received_monotonic_s',row.get('received',0.))
                q = row.get('q',())
                return (type(stamp) in (int,float) and stamp >= received_after and 0 <= now-stamp <= 2. and
                        isinstance(q,list) and len(q)==6 and
                        all(type(v) in (int,float) and math.isfinite(v) for v in q))
            if set(records) == required and all(usable(row) for row in records.values()):
                break
            if now >= deadline:
                raise TimeoutError('Current native positions unavailable for planning snapshot')
        arms = {}
        for arm, row in records.items():
            sample = dict(actual_q=row['q'], actual_qd=row.get('v', [0.]*6),
                          device_timestamp_s=row.get('device_timestamp', row.get('device_timestamp_s')),
                          received_monotonic_s=row.get('received_monotonic_s', row.get('received')))
            arms[arm] = dict(observed=True, samples=[sample],
                             source='Shared C++ RTDE source; no stationarity test')
        return dict(protection_backend='minimal', model_signature=latest.get('model_signature'),
                    arms=arms, grippers={}, commands_sent=[])
    finally:
        node.destroy_node()
        if owns and rclpy.ok():
            rclpy.shutdown()
