from concurrent.futures import ThreadPoolExecutor
import importlib.util
from io import BytesIO
import json
from pathlib import Path
import sqlite3
import sys
import time

import pytest
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from uwa_cell_tasks.motion_review import ReviewStore, START_PERCENT, SYNC_TASK, TASK, caps
from uwa_cell_tasks.carton_review import entry_photo, motion_timing


@pytest.fixture
def cycle_runner():
    script = Path(__file__).resolve().parents[2] / "tools/run_carton_cycle.py"
    spec = importlib.util.spec_from_file_location("review_cycle_test", script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def packet(stage="motion", risk="low"):
    return dict(task=TASK, stage=stage, components=["high", "entry"] if stage=="motion" else ["close"],
                risk=risk, reason="Checked open entry", speed_percent=START_PERCENT, explicit_regular_start=False)


def test_decision_is_bound_once_and_reconnect_is_read_only(tmp_path):
    store = ReviewStore(tmp_path)
    meta = packet()
    identifier = store.submit("run/motion", meta, {})
    assert not store.claim(identifier)
    sha = store.export(identifier)["sha256"]
    with pytest.raises(ValueError):
        store.decide(identifier, sha, "approve")
    store.area("new", True)
    with pytest.raises(ValueError):
        store.decide(identifier, "earlier revision", "approve")
    def approve(_):
        try:
            ReviewStore(tmp_path).decide(identifier, sha, "approve")
            return True
        except ValueError:
            return False
    with ThreadPoolExecutor(2) as pool:
        assert sum(pool.map(approve, range(2))) == 1
    assert store.claim(identifier)
    with pytest.raises(ValueError):
        store.begin_component(identifier, "entry")
    store.begin_component(identifier, "high")
    with pytest.raises(ValueError):
        store.begin_component(identifier, "high")
    with pytest.raises(ValueError):
        store.check_startup(identifier, "motion")
    assert ReviewStore(tmp_path).status()["pending"][0]["status"] == "running"
    store.begin_component(identifier, "entry")
    assert store.finish(identifier, True) == "done"
    with pytest.raises(ValueError):
        store.claim(identifier)


def test_area_or_speed_change_invalidates_a_review(tmp_path):
    store = ReviewStore(tmp_path)
    store.area("new", True)
    store.settings(trust=50)
    review = store.submit("1", packet(), {})
    assert store.claim(review)
    session = store.status()["session_id"]
    store.area(session, False)
    store.area("new", True)
    with pytest.raises(ValueError):
        store.check_active(review, "high")
    assert store.finish(review, True) == "failed"
    pending = store.submit("2", packet(), {})
    store.settings(speed=25)
    with pytest.raises(ValueError):
        store.claim(pending)
    assert caps(START_PERCENT) == pytest.approx((.1, .25/3))


def test_carton_sync_pilot_uses_task_trust_and_bound_photo(tmp_path):
    store = ReviewStore(tmp_path)
    store.settings(task=TASK, trust=100)
    photo = 'f' * 64
    meta = dict(packet(risk='medium'), task=SYNC_TASK, components=['exact-path-and-photo'], capture_sha256=photo)
    image = dict(image=dict(original_sha256=photo))
    with pytest.raises(ValueError, match='photograph'):
        store.submit('pilot/wrong-image', meta, dict(image=dict(original_sha256='0' * 64)))
    identifier = store.submit('pilot', meta, image)
    assert not store.claim(identifier)
    store.decide(identifier, store.export(identifier)['sha256'], 'approve')
    assert store.claim(identifier)
    store.begin_component(identifier, 'exact-path-and-photo')
    assert store.finish(identifier, True) == 'done'
    store.settings(task=SYNC_TASK, trust=100)
    repeat = store.submit('pilot/repeat', meta, image)
    assert store.claim(repeat)
    assert store.status(SYNC_TASK)['pending'][0]['decided_by'] == 'agent'
    assert store.finish(repeat, True) == 'done'


def test_calibration_motion_needs_its_own_explicit_decision(tmp_path):
    store = ReviewStore(tmp_path)
    store.area("new", True)
    store.settings(task=TASK, trust=100)
    meta = dict(packet(), task="camera_calibration", explicit_regular_start=True)
    identifier = store.submit("calibration/first-view", meta, {})
    assert not store.claim(identifier)  # Carton trust does not cover calibration.
    store.settings(task="camera_calibration", trust=100)
    assert not store.claim(identifier)  # This first approach requires a decision.
    store.decide(identifier, store.export(identifier)["sha256"], "approve")
    assert store.claim(identifier)
    store.begin_component(identifier, "high")
    store.begin_component(identifier, "entry")
    assert store.finish(identifier, True) == "done"


def test_contact_and_task_trust(tmp_path):
    store = ReviewStore(tmp_path)
    store.area("new", True)
    store.settings(trust=50)
    with pytest.raises(ValueError):
        store.submit("contact", packet("contact","low"), {"image":{}})
    identifier = store.submit("real/close", packet("contact","medium"), {"image":{"original_sha256":"photo"}})
    assert not store.claim(identifier)
    store.settings(trust=100)
    assert store.claim(identifier)
    store.check_active(identifier, "close", "contact")
    assert store.status()["pending"][0]["decided_by"] == "agent"
    store.finish(identifier, True)
    high = store.submit("unknown case", packet("contact","high"), {"image":{"original_sha256":"photo"}})
    assert not store.claim(high)
    store.decide(high, store.export(high)["sha256"], "replan")
    with pytest.raises(ValueError):
        store.claim(high)


def test_series_only_decreases_and_never_restores_speed(tmp_path):
    store=ReviewStore(tmp_path)
    store.area("new", True)
    store.settings(series_name="first carton placement", series_min=20)
    store.settings(speed=25, agent_series="first carton placement")
    for new, name in [(26,"first carton placement"),(19,"first carton placement"),(21,"other")]:
        with pytest.raises(ValueError):
            store.settings(speed=new, agent_series=name)
    store.settings(end_series=True)
    assert store.status()["settings"]["speed_percent"] == 25
    with pytest.raises(ValueError):
        store.settings(speed=20, agent_series="first carton placement")
    store.settings(speed=START_PERCENT)
    assert store.status()["settings"]["speed_percent"] == START_PERCENT


def test_another_task_begins_unsure_and_has_its_own_setting(tmp_path):
    store = ReviewStore(tmp_path)
    store.settings(trust=100)
    assert store.status("other_task")["settings"]["trust"] == 0
    store.settings(task="other_task", trust=50)
    assert ReviewStore(tmp_path).status("other_task")["settings"]["trust"] == 50
    assert store.status()["settings"]["trust"] == 100
    store.record_blocker("run", "Object pose unavailable. Acquire a new image.")
    assert store.status()["history"][0]["reason"].startswith("Object pose unavailable")
    assert store.status()["pending"] == []


def test_optional_program_start_needs_an_explicit_operator_decision(tmp_path):
    store = ReviewStore(tmp_path)
    store.area("new", True)
    store.settings(trust=100)
    identifier = store.submit("start and approach", dict(packet(), explicit_regular_start=True), {})
    assert not store.claim(identifier)
    store.decide(identifier, store.export(identifier)["sha256"], "approve")
    assert store.claim(identifier)
    store.check_startup(identifier, "motion")


def test_owner_restart_and_boot_invalidate_dispatch(tmp_path):
    store=ReviewStore(tmp_path)
    store.area("new", True)
    store.settings(trust=100)
    identifier=store.submit("test",packet(),{})
    assert store.claim(identifier)
    with sqlite3.connect(store.path) as db:
        db.execute("UPDATE tickets SET owner_start='expired'")
    with pytest.raises(ValueError):
        store.check_active(identifier,"high")
    new=ReviewStore(tmp_path)
    assert new.status()["history"][0]["status"]=="interrupted"
    active=new.submit("test2",packet(),{})
    assert new.claim(active)
    with sqlite3.connect(store.path) as db:
        state=json.loads(db.execute("SELECT data FROM control").fetchone()[0])
        state["boot"]="old"
        db.execute("UPDATE control SET data=?",(json.dumps(state),))
    assert not ReviewStore(tmp_path).status()["area_released"]


def test_photo_belongs_to_this_entry_and_source(tmp_path):
    path=tmp_path/"standard.png"
    Image.new("RGB",(32,32)).save(path)
    meta=dict(success=True,device_id="oak",camera_ip="192.168.8.238",standard=dict(path=path.name,width=32,height=32),
              started_at="2024-01-01T00:00:00+00:00",finished_at="2024-01-01T00:00:01+00:00")
    metadata=tmp_path/"metadata.json"
    metadata.write_text(json.dumps(meta))
    photo=entry_photo(path,metadata,1704067199,1704067202)
    assert photo["mime_type"]=="image/jpeg"
    with pytest.raises(ValueError):
        entry_photo(path,metadata,1704067201,1704067202)
    with pytest.raises(ValueError):
        entry_photo(tmp_path/"other.png",metadata,0,1704067202)


def test_prepared_entry_display_is_bound_to_current_evidence(tmp_path):
    import hashlib

    source = tmp_path / "standard.png"
    Image.new("RGB", (32, 32), "red").save(source)
    metadata = tmp_path / "metadata.json"
    metadata.write_text(json.dumps(dict(success=True, device_id="oak", camera_ip="192.168.8.238",
        standard=dict(path=source.name, width=32, height=32),
        started_at="2024-01-01T00:00:00+00:00", finished_at="2024-01-01T00:00:01+00:00")))
    display = tmp_path / "entry-display.jpg"
    Image.new("RGB", (48, 32), "blue").save(display)
    manifest = tmp_path / "entry-display.json"
    expected = dict(schema_version=1, entry_state_sha256="this entry",
        original_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        metadata_sha256=hashlib.sha256(metadata.read_bytes()).hexdigest(),
        display_sha256=hashlib.sha256(display.read_bytes()).hexdigest())
    args = (source, metadata, 1704067199, 1704067202)
    original = entry_photo(*args)
    assert original["display_sha256"] != expected["display_sha256"]
    manifest.write_text(json.dumps(expected))
    prepared = entry_photo(*args, entry_state_sha256="this entry")
    assert prepared == dict(original, data_base64=prepared["data_base64"],
                            display_sha256=expected["display_sha256"])
    for field in ("original_sha256", "metadata_sha256", "entry_state_sha256", "display_sha256"):
        manifest.write_text(json.dumps(dict(expected, **{field: "other"})))
        assert entry_photo(*args, entry_state_sha256="this entry") == original
    manifest.write_text(json.dumps(expected))
    with pytest.raises(ValueError):
        entry_photo(source, metadata, 1704067201, 1704067202, entry_state_sha256="this entry")


def test_motion_timing_skips_sample_gaps_and_counts_shared_intervals(tmp_path):
    for arm,times in (("right_front",[1.,1.1,1.2,3.]),("right_rear",[1.05,1.15,1.25])):
        rows=[dict(received=t,v=[.01]*6) for t in times]
        (tmp_path/(arm+"-native.json")).write_text(json.dumps(dict(records=rows)))
    summary=motion_timing(tmp_path,0,4)
    assert summary["observed_overlap_s"]==pytest.approx(.15)
    assert summary["observed_motion_s"]==pytest.approx(dict(right_front=.2,right_rear=.2))


@pytest.mark.parametrize("program", [None, "carton-supported-v1"])
@pytest.mark.parametrize("grippers_ready", [True, False])
def test_complete_workflow_with_mock_devices_uses_same_revisions(tmp_path, monkeypatch, cycle_runner, program, grippers_ready):
    from types import SimpleNamespace
    from datetime import datetime, timezone
    import hashlib
    import time
    module=cycle_runner
    store=ReviewStore(tmp_path/"store")
    store.area("new",True)
    store.settings(trust=100)
    history=[]
    run=tmp_path/"run"
    run.mkdir()
    def dump(path,data):
        path.parent.mkdir(exist_ok=True, parents=True)
        path.write_text(json.dumps(data))
    def photo(where):
        where.mkdir()
        image=where/"standard.png"
        Image.new("RGB",(20,20)).save(image)
        stamp=datetime.now(timezone.utc).isoformat()
        meta=where/"metadata.json"
        dump(meta, dict(success=True,device_id="oak",camera_ip="192.168.8.238",started_at=stamp,
                        finished_at=stamp,standard=dict(path=image.name,width=20,height=20)))
        return image,meta
    xml=tmp_path/"robot.urdf"
    xml.write_text('<robot name="fixture"/>')
    arms=["right_front","right_rear"]
    joints={a:[f"{a}_joint_{i}" for i in range(6)] for a in arms}
    def state(q):
        return {key:q for names in joints.values() for key in names}
    def phase(self,name,tool,*args):
        args=list(args)
        history.append(name)
        if name=="prepare_recipe":
            assert tool=="prepare_carton_recipe.py"
            assert args[args.index("--program")+1]==program
            dump(run/"recipe/program.json",dict(program_id=program,pregrasp_m=.15))
        if name=="registration":
            recipe=run/"recipe" if program else tmp_path
            assert Path(args[args.index("--description")+1])==recipe/"hardware.urdf"
        if name=="plan_high":
            assert float(args[args.index("--pregrasp-m")+1])==pytest.approx(.15)
            dump(run/"high-plan/evidence.json",dict(saved_start=state(0),
                 path=dict(joint_names=list(state(0)),waypoints=[list(state(.02).values())])))
        if name in {"prepare_high","prepare_entry"}:
            kind=name.split("_")[-1]
            a,b=(0,.02) if kind=="high" else (.02,.04)
            trajectories={arm:dict(joint_names=joints[arm],duration_s=1,points=[
                dict(time=t,positions=[q]*6,velocities=[0]*6,accelerations=[0]*6) for t,q in [(0,a),(1,b)]])
                for arm in arms}
            dump(run/f"review-{kind}.json",dict(phase=kind,groups=[dict(arms=arms,trajectories=trajectories)],
                 start=state(a),carton=dict(world_pose=[[1]],shell_boxes=[]),preview_urdf=str(xml),
                 preview_urdf_sha256=hashlib.sha256(xml.read_bytes()).hexdigest(),
                 joint_limit_rad_s=.1,tcp_limit_m_s=.25/3))
        if name == "prepare_grippers":
            assert history[-2] == "high"
            assert tool == "carton_gripper_phase.py"
            assert args[0] == "prepare" and "--execute" in args
            assert Path(args[args.index("--state")+1]) == run/"high/result.json"
            dump(run/"prepare-grippers/result.json", dict(success=grippers_ready,
                 phase="ACTIVE_OPEN_HELD" if grippers_ready else "HELD_OPEN_UNCONFIRMED"))
        if name in {"high","entry","close"}:
            identifier=args[args.index("--review-id")+1]
            if name=="close":
                sha=module.contact_component(hashlib.sha256((run/"entry/result.json").read_bytes()).hexdigest(),
                    args[args.index("--review-image-sha256")+1],False)
                store.begin_component(identifier,sha,"contact")
                dump(run/"grasp/result.json",dict(success=True,static_contact_hold_verified=True))
            else:
                sha=args[args.index("--reviewed-sha256")+1]
                store.begin_component(identifier,sha)
                assert sha==hashlib.sha256((run/f"review-{name}.json").read_bytes()).hexdigest()
                dump(run/name/"result.json",dict(segments=[dict(final_positions=state(.04))], review_id=identifier))
    monkeypatch.setattr(module.Workflow,"phase",phase)
    flow=module.Workflow(run,dict(events=[],started_monotonic_s=time.monotonic()))
    image,metadata=photo(tmp_path/"before")
    args=SimpleNamespace(image=image,metadata=metadata,intrinsics=tmp_path/"intrinsics",program=program,
        recipe=None if program else tmp_path,
        risk="low",reason="Review fixture",config=tmp_path/"config",camera_reference_pose=None,roi=None,
        face_roi=None,start_ros_programs=False)
    if not grippers_ready:
        with pytest.raises(ValueError, match="Active open grippers unconfirmed"):
            module.approach(flow,args,store)
        assert history[-2:] == ["high", "prepare_grippers"]
        assert "entry" not in history and "close" not in history
        return
    module.approach(flow,args,store)
    assert flow.report["phase"]=="WAITING_VISUAL_REVIEW"
    assert history.count("prepare_recipe")==int(bool(program))
    args.entry_image,args.entry_metadata=photo(tmp_path/"after")
    args.visual_confirmed=True
    module.close_after_entry(flow,args,store)
    assert flow.report["success"] and history[-4:]==["high","prepare_grippers","entry","close"]
    assert [row["status"] for row in store.status()["history"]]==["done","done"]


@pytest.mark.parametrize("extra", [["--execute"], ["--close-after-review"], ["--recipe", "legacy"]])
def test_offline_program_rejects_conflicting_arguments(tmp_path, monkeypatch, cycle_runner, extra):
    monkeypatch.setattr(sys, "argv", ["run_carton_cycle.py", "--output", str(tmp_path / "run"),
                        "--plan-only", "--program", "carton-supported-v1",
                        "--observations", "snapshot.json", "--object-pose", "pose.json", *extra])
    with pytest.raises(SystemExit) as result:
        cycle_runner.main()
    assert result.value.code == 2
    assert not (tmp_path / "run").exists()


def test_legacy_carton_dry_run_only_prints_stages(tmp_path, monkeypatch, capsys, cycle_runner):
    output = tmp_path / "run"
    monkeypatch.setattr(sys, "argv", ["run_carton_cycle.py", "--output", str(output),
                        "--recipe", "legacy", "--image", "picture", "--metadata", "metadata",
                        "--intrinsics", "intrinsics"])
    assert cycle_runner.main() == 0
    report = json.loads(capsys.readouterr().out)
    assert report["executed"] is False and "contact_review" in report["phases"]
    assert not output.exists()


def test_named_offline_program_replans_for_each_pose_without_live_review(tmp_path, monkeypatch, cycle_runner):
    observations = tmp_path / "observations.json"
    observations.write_text('{"fixture": "same start"}')
    calls = []

    def fail_live_operation(*args, **kwargs):
        pytest.fail("Offline planning touched the live review store")

    def phase(flow, name, tool, *args):
        calls.append((name, tool, args))
        assert not {"--execute", "--observe", "--review-id", "--reset-unloaded"}.intersection(args)

        if name == "prepare_recipe":
            assert tool == "prepare_carton_recipe.py"
            assert args[args.index("--program") + 1] == "carton-supported-v1"
            recipe = Path(args[args.index("--output") + 1])
            recipe.mkdir()
            cycle_runner.atomic_json(recipe / "program.json", {
                "program_id": "carton-supported-v1", "pregrasp_m": .15,
            })
        elif name == "plan_high":
            assert tool == "prepare_carton_pregrasp.py"
            assert Path(args[args.index("--observations") + 1]) == observations
            assert Path(args[args.index("--object-pose") + 1]).read_bytes() == pose.read_bytes()
            assert Path(args[args.index("--contact-design") + 1]) == flow.out / "recipe/contacts.json"
            assert float(args[args.index("--pregrasp-m") + 1]) == pytest.approx(.15)
            high = Path(args[args.index("--output") + 1])
            high.mkdir()
            cycle_runner.atomic_json(high / "evidence.json", {
                "saved_start": {"joint": 0.0},
                "path": {"joint_names": ["joint"], "waypoints": [[0.0], [0.25]]},
            })
        elif name == "plan_entry":
            assert tool == "prepare_carton_open_entry.py"
            planned_high = Path(args[args.index("--approach") + 1])
            assert json.loads(planned_high.read_text()) == {
                "planned_only": True, "segments": [{"final_positions": {"joint": .25}}],
            }
        elif name in {"prepare_high", "prepare_entry"}:
            assert tool == {"prepare_high": "run_carton_pregrasp.py", "prepare_entry": "run_carton_open_entry.py"}[name]
            assert float(args[args.index("--command-velocity") + 1]) == pytest.approx(.1)
            assert float(args[args.index("--tcp-speed-m-s") + 1]) == pytest.approx(.25 / 3)
            bundle = Path(args[args.index("--prepare-reviewed") + 1])
            cycle_runner.atomic_json(bundle, {"fixture": name})
        else:
            pytest.fail(f"Unexpected offline phase {name}")

    monkeypatch.setattr(cycle_runner, "ReviewStore", fail_live_operation)
    monkeypatch.setattr(cycle_runner.Workflow, "phase", phase)
    expected_phases = ["prepare_recipe", "plan_high", "plan_entry", "prepare_high", "prepare_entry"]
    for offset in (0.0, 0.05):
        calls.clear()
        pose = tmp_path / f"pose-{offset}.json"
        pose.write_text(json.dumps({"fixture_offset_m": offset}))
        output = tmp_path / f"run-{offset}"
        monkeypatch.setattr(sys, "argv", ["run_carton_cycle.py", "--output", str(output),
                            "--plan-only", "--program", "carton-supported-v1",
                            "--observations", str(observations), "--object-pose", str(pose)])
        assert cycle_runner.main() == 0
        assert [name for name, _, _ in calls] == expected_phases
        workflow = json.loads((output / "workflow.json").read_text())
        assert workflow["phase"] == "OFFLINE_APPROACH_PREPARED"
        assert workflow["success"] is True and workflow["execute"] is False
        assert (output / "review-high.json").is_file() and (output / "review-entry.json").is_file()


@pytest.mark.parametrize("step,expected", [("ready", []), ("play", ["right_front"]), ("wait_ros", None)])
def test_program_review_uses_current_status(tmp_path, cycle_runner, monkeypatch, step, expected):
    arms = {arm: {"code": "ready"} for arm in ("left_front","left_rear","right_front","right_rear")}
    if step != "ready":
        arms["right_front"] = {"code": "needs_preparation", "next_step": step}
    def status(command, **kwargs):
        assert command[-2:] == ["--status", "--json"]
        return cycle_runner.subprocess.CompletedProcess(command, int(step != "ready"),
                    json.dumps({"mode": "status", "arms": arms}), "")
    monkeypatch.setattr(cycle_runner.subprocess, "run", status)
    flow = cycle_runner.Workflow(tmp_path, {"started_monotonic_s": time.monotonic()})
    if expected is None:
        with pytest.raises(ValueError, match="right_front"):
            cycle_runner.requested_program_starts(flow, True, "motion")
    else:
        assert cycle_runner.requested_program_starts(flow, True, "motion") == expected


def test_program_start_cannot_expand_to_newly_stopped_arm(tmp_path):
    store = ReviewStore(tmp_path)
    store.area("new", True)
    store.settings(trust=100)
    identifier = store.submit("motion", dict(packet(), explicit_regular_start=True,
                                             program_start_arms=["right_front"]), {})
    assert not store.claim(identifier)
    store.decide(identifier, store.export(identifier)["sha256"], "approve")
    assert store.claim(identifier)
    store.check_startup(identifier, "motion", "right_front")
    with pytest.raises(ValueError, match="not included"):
        store.check_startup(identifier, "motion", "right_rear")


def test_drawing_speed_and_trust_are_independent_and_bound_to_its_review(tmp_path):
    from uwa_cell_tasks.motion_review import DRAWING_TASK

    store = ReviewStore(tmp_path)
    store.area("new", True)
    old = store.submit("supported-grasp", packet(), {})
    assert store.status(DRAWING_TASK)["settings"]["speed_percent"] == START_PERCENT
    store.settings(task=DRAWING_TASK, speed=50., trust=100)
    assert store.status(TASK)["settings"]["speed_percent"] == START_PERCENT
    assert store.status(TASK)["settings"]["trust"] == 0
    assert any(item["id"] == old for item in store.status()["pending"])
    settings = store.status(DRAWING_TASK)["settings"]
    assert settings["speed_percent"] == 50. and settings["trust"] == 100
    drawing = dict(packet(risk="high"), task=DRAWING_TASK, speed_percent=50., explicit_regular_start=True)
    with pytest.raises(ValueError, match="Speed changed"):
        store.submit("stale-drawing", dict(drawing, speed_percent=START_PERCENT), {})
    initial = store.submit("initial-drawing", drawing, {})
    store.settings(task=DRAWING_TASK, speed=60.)
    with pytest.raises(ValueError, match="Review already revoked"):
        store.claim(initial)
    ticket = store.submit("current-drawing", dict(drawing, speed_percent=60.), {})
    store.settings(task=TASK, speed=40.)
    assert [item["id"] for item in store.status()["pending"]] == [ticket]
    assert not store.claim(ticket)
    store.decide(ticket, store.export(ticket)["sha256"], "approve")
    assert store.claim(ticket)
    with pytest.raises(ValueError, match="Finish the drawing run"):
        store.settings(task=DRAWING_TASK, speed=65.)
    assert store.finish(ticket, True) == "done"


def test_corner_requires_explicit_contact_review_at_its_own_speed(tmp_path):
    from uwa_cell_tasks.motion_review import CORNER_TASK, DRAWING_TASK

    store = ReviewStore(tmp_path)
    store.area("new", True)
    store.settings(task=CORNER_TASK, trust=100, speed=50.)
    assert store.status(CORNER_TASK)["settings"] == dict(task=CORNER_TASK, trust=100, speed_percent=50.,
                                                           speed_scope="task", series=None)
    assert store.status(TASK)["settings"]["speed_percent"] == START_PERCENT
    assert store.status(DRAWING_TASK)["settings"]["speed_percent"] == START_PERCENT
    with pytest.raises(ValueError, match="set by the operator"):
        store.settings(task=CORNER_TASK, speed=40., agent_series="field trial")

    contact = dict(packet("contact", risk="high"), task=CORNER_TASK, speed_percent=50., capture_sha256="0" * 64)
    photo = {"image": {"original_sha256": "0" * 64}}
    with pytest.raises(ValueError, match="explicit high-risk contact review"):
        store.submit("corner-motion", dict(contact, stage="motion"), photo)
    with pytest.raises(ValueError, match="explicit high-risk contact review"):
        store.submit("corner-medium", dict(contact, risk="medium"), photo)
    with pytest.raises(ValueError, match="current visual evidence"):
        store.submit("corner-without-photo", contact, {})
    with pytest.raises(ValueError, match="does not match the requested capture"):
        store.submit("corner-with-old-photo", dict(contact, capture_sha256="1" * 64), photo)

    revoked = store.submit("corner-before-speed-change", contact, photo)
    store.settings(task=CORNER_TASK, speed=45.)
    with pytest.raises(ValueError, match="Review already revoked"):
        store.claim(revoked)
    with pytest.raises(ValueError, match="Speed changed"):
        store.submit("stale-corner-speed", contact, photo)

    ticket = store.submit("corner", dict(contact, speed_percent=45.), photo)
    store.settings(task=TASK, speed=55.)
    store.settings(task=DRAWING_TASK, speed=30.)
    assert not store.claim(ticket)
    store.decide(ticket, store.export(ticket)["sha256"], "approve")
    assert store.claim(ticket)
    store.begin_component(ticket, "close", "contact")
    with pytest.raises(ValueError, match="Finish the corner contact run"):
        store.settings(task=CORNER_TASK, speed=40.)
    assert store.finish(ticket, True) == "done"
