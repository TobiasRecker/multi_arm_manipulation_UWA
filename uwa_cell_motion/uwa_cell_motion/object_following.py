"""Object-relative grasp targets and timestamped pose extrapolation."""

import numpy as np
from scipy.spatial.transform import Rotation


def mean_pose(poses):
    matrices = np.asarray(poses)
    result = np.eye(4)
    result[:3, 3] = matrices[:, :3, 3].mean(axis=0)
    result[:3, :3] = Rotation.from_matrix(matrices[:, :3, :3]).mean().as_matrix()
    return result


def pose_twist(previous, current, elapsed):
    """World-frame linear and angular velocity at the moving pose origin."""
    position = (current[:3, 3] - previous[:3, 3]) / elapsed
    rotation = Rotation.from_matrix(current[:3, :3] @ previous[:3, :3].T)
    return np.r_[position, rotation.as_rotvec() / elapsed]


def predict_pose(pose, twist, elapsed):
    result = pose.copy()
    result[:3, 3] += twist[:3] * elapsed
    result[:3, :3] = Rotation.from_rotvec(twist[3:] * elapsed).as_matrix() @ pose[:3, :3]
    return result


def grasp_target(world_object, object_grasp, axis_tcp, gap, gap_rate, object_twist):
    """Positive gap sits opposite the tool's incoming approach direction."""
    target = world_object @ object_grasp
    axis_world = target[:3, :3] @ axis_tcp
    target[:3, 3] -= axis_world * gap
    lever = target[:3, 3] - world_object[:3, 3]
    velocity = object_twist[:3] + np.cross(object_twist[3:], lever) - axis_world * gap_rate
    return target, np.r_[velocity, object_twist[3:]]
