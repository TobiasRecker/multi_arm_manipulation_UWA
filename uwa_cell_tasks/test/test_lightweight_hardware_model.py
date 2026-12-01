"""Parity and cache-invalidation tests for tools/lightweight_hardware_model.py."""

import json
from pathlib import Path
import sys

REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO / name) for name in ("tools", "uwa_cell_motion", "uwa_cell_tasks")]

import lightweight_hardware_model as lhm
from return_home_model import model_identity
from uwa_cell_motion.common import config
from uwa_cell_motion.hardware_model import HardwareProblem


def test_lightweight_matches_hardware_problem_cold_and_warm_cache(tmp_path, monkeypatch):
    cfg = config(REPO / "uwa_cell_motion/config/hardware_carton_supported_trend.yaml")
    inv = REPO / "config/hardware_inventory.yaml"
    cache_dir = tmp_path / "cache"

    full = HardwareProblem(tmp_path / "full", cfg, inv)
    cold = lhm.lightweight_hardware_problem(tmp_path / "cold", cfg, inv, cache_dir=cache_dir)

    assert cold.signature == full.signature
    assert cold.binding == full.binding
    assert cold.names == full.names
    assert cold.spheres.geometry.assets == full.spheres.geometry.assets
    assert cold.original_description.replace(str(tmp_path / "cold"), "<DIR>") == full.original_description.replace(
        str(tmp_path / "full"), "<DIR>"
    )
    assert cold.description.replace(str(tmp_path / "cold"), "<DIR>") == full.description.replace(
        str(tmp_path / "full"), "<DIR>"
    )
    assert model_identity(cold) == model_identity(full)
    assert (tmp_path / "cold/moveit/robot.srdf").read_text() == (tmp_path / "full/moveit/robot.srdf").read_text()
    assert (tmp_path / "cold/moveit/robot.urdf").read_text().replace(str(tmp_path / "cold"), "<DIR>") == (
        tmp_path / "full/moveit/robot.urdf"
    ).read_text().replace(str(tmp_path / "full"), "<DIR>")

    for forbidden in ("render_description", "opening_envelope", "semantic_description", "collision_signature"):
        monkeypatch.setattr(lhm, forbidden, lambda *_a, **_k: (_ for _ in ()).throw(AssertionError(forbidden)))

    # Remove cold tempdir before warm lookup to verify no temp visual files break cross-run cache hits.
    import shutil
    shutil.rmtree(tmp_path / "cold")

    warm = lhm.lightweight_hardware_problem(tmp_path / "warm", cfg, inv, cache_dir=cache_dir)
    assert warm.signature == full.signature
    assert warm.binding == full.binding
    assert warm.spheres.geometry.assets == full.spheres.geometry.assets
    assert model_identity(warm) == model_identity(full)
    assert (tmp_path / "warm/moveit/robot.srdf").read_text() == (tmp_path / "full/moveit/robot.srdf").read_text()


def test_lightweight_cache_invalidates_on_any_tracked_input_change(tmp_path):
    watched = tmp_path / "watched.yaml"
    watched.write_text("alpha: 1\n")
    cache_file = tmp_path / "entry.json"
    tree = [str(watched)]
    payload = dict(
        version=1,
        self_sha256=lhm._self_sha256(),
        tree_files=tree,
        inputs={str(watched): lhm._file_sha256(watched)},
    )
    lhm._write_cache(cache_file, payload)
    assert lhm._read_cache(cache_file, tree) is not None

    # Adding/changing tree_files list invalidates cache.
    assert lhm._read_cache(cache_file, [str(watched), str(tmp_path / "extra.yaml")]) is None

    # Mutating a single tracked byte invalidates cache.
    watched.write_text("alpha: 2\n")
    assert lhm._read_cache(cache_file, tree) is None

    # Corrupting self_sha256 invalidates cache.
    watched.write_text("alpha: 1\n")
    bad = json.loads(cache_file.read_text())
    bad["self_sha256"] = "0" * 64
    cache_file.write_text(json.dumps(bad))
    assert lhm._read_cache(cache_file, tree) is None
