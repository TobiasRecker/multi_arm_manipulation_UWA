import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest


REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))

from carton_library_reuse import record_completed
from carton_trajectory_catalog import TrajectoryCatalog, source_file
import run_carton_program as worker


PROGRAM = "carton-supported-weigh-v1"
STAMP = "2026-11-30T01:02:03+00:00"


def write(root, name, data):
    path = root / name
    path.parent.mkdir(exist_ok=True, parents=True)
    path.write_text(json.dumps(data))
    return source_file(path)["sha256"]


def recorded_run(root):
    stages = {"high": "high-plan/evidence.json", "entry": "entry-plan/result.json"}
    groups = [dict(arms=["right_front"], start={"j": 0.}, duration_s=1., trajectories={"right_front": {
        "joint_names": ["j"], "points": [dict(time=t, positions=[q], velocities=[0.], accelerations=[0.])
                                        for t, q in ((0., 0.), (1., .1))]}},
        proof=dict(min_clearance_m=.15, model_margin_m=.04, pairs=[]))]
    pose = [[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]]
    write(root, "plan/workflow.json", dict(success=True, execute=False, phase="OFFLINE_APPROACH_PREPARED",
                                          program={"id": PROGRAM}))
    staged = {}
    events = []
    for phase, evidence in stages.items():
        name = f"review-{phase}.json"
        bundle = dict(phase=phase, source_sha256=write(root, "plan/" + evidence, {}), groups=groups,
                      checker={"sha256": "checker"}, model_signature="model", carton={"world_pose": pose},
                      joint_limit_rad_s=.1, tcp_limit_m_s=.08)
        write(root, "plan/" + name, bundle)
        staged[name] = write(root, "handoff/prepared/" + name, bundle)
        events.append(dict(phase=phase, returncode=0, command=["--reviewed-sha256", staged[name],
                                                              "--review-id", "motion-id", "--execute"]))
    receipt = write(root, "handoff/prepared/stage-receipt.json", {"files": staged})
    motion = dict(phase="WAITING_VISUAL_REVIEW", execute=True, scene_session="scene", motion_review="motion-id",
                  program={"id": PROGRAM}, staged_approach={"receipt_sha256": receipt}, events=events)
    write(root, "n100-motion-workflow.json", motion)
    write(root, "n100-contact-workflow.json", dict(motion, phase="CARTON_LIFTED_AND_WEIGHED",
                                                  success=True, contact_review="contact-id"))
    return motion


def test_real_admission_binds_completed_motion_and_current_local_payload(tmp_path):
    root, path = tmp_path / "run", tmp_path / "catalog"
    recorded_run(root)
    assert record_completed(path, root, status="real_executed", completed_at=STAMP) == {"high": True, "entry": True}
    reference, = TrajectoryCatalog(path).candidates(PROGRAM, "high")
    assert reference["status"] == "real_executed"
    assert reference["context"]["evidence"] == source_file(root / "plan/high-plan/evidence.json")


@pytest.mark.parametrize('same_high', [True, False])
def test_resumed_entry_binds_both_reviews_to_the_same_checked_run(tmp_path, same_high):
    root, catalog = tmp_path / 'run', tmp_path / 'catalog'
    motion = recorded_run(root)
    high, entry = motion['events']
    initial = dict(motion, phase='STOPPED_NO_AUTOMATIC_RECOVERY', events=[high,
                   dict(phase='prepare_grippers', returncode=1)])
    write(root, 'n100-initial-motion-workflow.json', initial)
    if not same_high:
        high['command'][1] = 'different-staged-high'
    entry['command'][3] = 'entry-only-review'
    motion.update(previous_motion_review=motion['motion_review'], motion_review='entry-only-review')
    write(root, 'n100-motion-workflow.json', motion)
    write(root, 'n100-contact-workflow.json', dict(motion, phase='CARTON_LIFTED_AND_WEIGHED',
                                                  success=True, contact_review='contact-id'))
    if same_high:
        assert record_completed(catalog, root, status='real_executed', completed_at=STAMP) == {
            'high': True, 'entry': True}
    else:
        with pytest.raises(ValueError, match='original executed high approach'):
            record_completed(catalog, root, status='real_executed', completed_at=STAMP)
        assert not TrajectoryCatalog(catalog).candidates(PROGRAM, 'high')


@pytest.mark.parametrize("corruption", ["failed_entry", "wrong_review", "local_payload"])
def test_incomplete_or_different_real_motion_does_not_enter_catalog(tmp_path, corruption):
    root, path = tmp_path / "run", tmp_path / "catalog"
    motion = recorded_run(root)
    if corruption == "local_payload":
        name = "plan/review-entry.json"
        bundle = json.loads((root / name).read_text())
        bundle["groups"][0]["trajectories"]["right_front"]["points"][-1]["positions"] = [.2]
        write(root, name, bundle)
    else:
        event = motion["events"][-1]
        if corruption == "wrong_review":
            event["command"][3] = "another-motion-id"
        else:
            event["returncode"] = 1
        write(root, "n100-motion-workflow.json", motion)
    with pytest.raises(ValueError, match="completed controller groups differ"):
        record_completed(path, root, status="real_executed", completed_at=STAMP)
    assert TrajectoryCatalog(path).candidates(PROGRAM, "high") == []


def test_drawing_plan_can_fall_back_only_after_complete_sequence_rejected(tmp_path, monkeypatch):
    inputs = [tmp_path / name for name in ("observations.json", "pose.json")]
    for path in inputs:
        path.write_text("{}")
    args = SimpleNamespace(observations=inputs[0], object_pose=inputs[1],
                           trajectory_catalog=tmp_path / "catalog", local_replay=True)
    calls = []

    def command(args, log, timeout):
        tool, *options = args
        out = Path(options[options.index("--output") + 1])
        calls.append((tool, out.parent.name))
        if tool == "prepare_carton_air_followup.py":
            if out.parent.name == "carton-supported-simulation-v1":
                raise ValueError("Cannot connect to the known working posture")
            write(out, "qualified.json", dict(success=True, executable=False, phases=62))

    monkeypatch.setattr(worker, "offline_tool", lambda *args: args)
    monkeypatch.setattr(worker, "logged_command", command)
    result = worker.run_drawing_plan(worker.Progress(tmp_path), args)
    assert result["grasp"] == PROGRAM
    assert [tool for tool, _ in calls] == ["run_carton_reuse_plan.py", "prepare_carton_air_followup.py"] * 2
    assert result["rejected_grasps"] == [dict(grasp="carton-supported-simulation-v1",
                                             reason="Cannot connect to the known working posture")]
