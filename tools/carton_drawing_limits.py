"""Task-specific command limits shared by the drawing planner and executor."""

try:
    from air_review_store import DRAWING_TASK, START_PERCENT, caps
except ModuleNotFoundError:
    from uwa_cell_tasks.motion_review import DRAWING_TASK, START_PERCENT, caps

ACCELERATION_RAD_S2 = .2
JERK_RAD_S3 = 2.


def drawing_limits(speed_percent):
    joint, tcp = caps(speed_percent)
    return dict(joint_rad_s=joint, tcp_m_s=tcp, acceleration_rad_s2=ACCELERATION_RAD_S2)


def drawing_envelope(problem, arms, speed_percent):
    from uwa_cell_motion.motion_envelope import MotionEnvelope

    limits = drawing_limits(speed_percent)
    frames = {
        arm: [
            dict(frame=arm + '_tool0', offset_m=[0., 0., 0.]),
            dict(frame=arm + '_robotiq_85_base_link', offset_m=[0., 0., .145]),
        ]
        for arm in arms
    }
    # These are task command bounds. Keep the base model and its identity intact.
    return MotionEnvelope(problem.original_description, frames, limits['joint_rad_s'], limits['tcp_m_s'])
