"""Content binding of the Return to Home cell model across ROSmini and N100."""

import hashlib
import json
from pathlib import Path
from urllib.parse import unquote, urlsplit
import xml.etree.ElementTree as ET

from uwa_cell_control.parallel_scan import collision_signature


# The December 07 geometric-only profile removed these legacy watcher settings.
# They remain part of older carton receipts' digests, although the active
# geometric-only protection and stored grip geometry do not depend on them.
_RETIRED_CARTON_WATCHER = dict(
    heartbeat_timeout_s=0.25,
    hold_config_max_age_s=1.0,
    measured_joint_speed_tolerance_ratio=0.15,
    reset_hysteresis_m=0.01,
    standstill_velocity_rad_s=0.001,
    standstill_window_s=0.5,
    standstill_velocity_measure="position_trend",
)


def carton_profile_configurations(cfg):
    """Allow the exact retired metadata on either side of a carton reference."""
    if cfg.get("stopping_reserve_policy") != "geometric_only":
        return (cfg,)
    recorded = {key: cfg[key] for key in _RETIRED_CARTON_WATCHER if key in cfg}
    if not recorded:
        return cfg, {**cfg, **_RETIRED_CARTON_WATCHER}
    if recorded == _RETIRED_CARTON_WATCHER:
        return cfg, {key: value for key, value in cfg.items() if key not in recorded}
    return (cfg,)


def _model_identities(description, srdf_path, configurations):
    tree = ET.fromstring(description)
    meshes = {}
    for mesh in tree.findall("./link/collision/geometry/mesh"):
        uri = mesh.get("filename")
        if uri not in meshes:
            url = urlsplit(uri)
            if url.scheme != "file" or url.netloc:
                raise ValueError("Model identity requires a local resolved mesh.")
            meshes[uri] = hashlib.sha256(Path(unquote(url.path)).read_bytes()).hexdigest()
        mesh.set("filename", "sha256:" + meshes[uri])
    collision = collision_signature(ET.tostring(tree, encoding="unicode"))
    srdf = ET.parse(srdf_path)
    exemptions = sorted(tuple(sorted((pair.get("link1"), pair.get("link2"))))
                        for pair in srdf.findall("disable_collisions"))
    return tuple(hashlib.sha256(json.dumps(dict(collision=collision, exemptions=exemptions,
        config=cfg), sort_keys=True, allow_nan=False).encode()).hexdigest() for cfg in configurations)


def model_identity(problem):
    return _model_identities(problem.description, problem.directory / "moveit/robot.srdf", (problem.cfg,))[0]


def carton_model_identities(problem):
    """Check stored carton references against the base URDF, before task obstacles."""
    model = problem.directory / "moveit"
    return _model_identities((model / "robot.urdf").read_text(), model / "robot.srdf",
                             carton_profile_configurations(problem.cfg))
