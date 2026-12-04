from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).parents[1]))
from uwa_cell_motion.object_following import grasp_target, mean_pose, pose_twist, predict_pose


def test_rotating_approach_twist_matches_pose_derivative():
    obj = np.eye(4)
    obj[:3, :3] = Rotation.from_euler('xyz', [.2, .3, -.4]).as_matrix()
    obj[:3, 3] = [.4, .8, .5]
    grasp = np.eye(4)
    grasp[:3, :3] = Rotation.from_euler('y', .75).as_matrix()
    grasp[:3, 3] = [.1, -.05, .12]
    twist = np.array([.01, .02, -.03, .02, .03, -.04])
    axis, gap, rate = np.array([0., 0., 1.]), .04, -.003
    nominal, velocity = grasp_target(obj, grasp, axis, gap, rate, twist)
    dt = 1e-5
    before, _ = grasp_target(predict_pose(obj, twist, -dt), grasp, axis, gap - dt * rate, rate, twist)
    after, _ = grasp_target(predict_pose(obj, twist, dt), grasp, axis, gap + dt * rate, rate, twist)
    np.testing.assert_allclose(velocity, pose_twist(before, after, 2 * dt), atol=1e-9)
    np.testing.assert_allclose(nominal[:3, 3], (obj @ grasp)[:3, 3] - gap * nominal[:3, 2])


def test_prediction_reconstructs_constant_twist_after_delayed_measurement():
    current = np.eye(4)
    current[:3, 3] = [.2, .4, .6]
    twist = np.array([.01, .02, -.03, .02, .03, -.04])
    earlier = predict_pose(current, twist, -.07)
    recovered = pose_twist(earlier, current, .07)
    np.testing.assert_allclose(recovered, twist, atol=1e-12)
    np.testing.assert_allclose(mean_pose([current, current]), current, atol=1e-12)
