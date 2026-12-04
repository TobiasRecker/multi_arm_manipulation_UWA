"""Bind held-carton pen recipes to the common tool operation profiles."""

import numpy as np
from scipy.spatial.transform import Rotation

from tool_operations_catalog import resolve_operation
from uwa_cell_motion.operation_goals import goal_alternatives


def resolve_pen_operation(operation):
    # The established Cartesian paths fix the direction of the pen. In this
    # task the one selected freedom is axial roll; tilt is outside the recipe.
    resolved = resolve_operation('pen_grasp_v1', operation, freedoms={'roll': None})
    if resolved['status'] != 'resolved':
        questions = ' '.join(question['prompt'] for question in resolved['questions'])
        raise ValueError(f'Cannot resolve the pen operation {operation}: {questions}')
    return resolved


def pen_orientation_variants(nominal_rotation, resolved, *, samples=8):
    """Sample rotations about the calibrated tip axis, at any point on the path."""
    feature_pose = np.eye(4)
    feature_pose[:3, :3] = nominal_rotation
    goals = goal_alternatives(
        world_from_task=np.eye(4), task_from_feature=feature_pose, link_from_feature=np.eye(4),
        target_link=resolved['feature'], freedoms=resolved['freedoms'],
        values_per_axis=samples, max_samples=samples,
    )
    for goal, sample in zip(goals['alternatives'], goals['samples'], strict=True):
        yield Rotation.from_quat(goal['pose']['orientation_xyzw']).as_matrix(), sample['values']['roll']
