"""Lightweight hardware model context without loading MoveIt or SphereModel."""

from copy import deepcopy
import hashlib
import importlib
from itertools import combinations
import json
from pathlib import Path
from types import SimpleNamespace
from urllib.parse import unquote, urlsplit
import xml.etree.ElementTree as ET

import yaml

from match_ur_hardware.profiles import load_profiles
from uwa_cell_calibration.model import semantic_description
from uwa_cell_control.parallel_scan import collision_signature
from uwa_cell_gazebo.configuration import render_description
from uwa_cell_motion.common import all_names, default_layout_path, load_layout, sha
from uwa_cell_motion.hardware_model import opening_envelope


def _file_sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        while chunk := handle.read(1 << 20):
            digest.update(chunk)
    return digest.hexdigest()


def _mesh_paths(description, exclude_dir=None):
    paths = []
    seen = set()
    excluded = Path(exclude_dir).resolve() if exclude_dir is not None else None
    root = ET.fromstring(description)
    for element in root.iter("mesh"):
        uri = element.get("filename")
        if not uri:
            continue
        url = urlsplit(uri)
        if url.scheme == "file" and not url.netloc:
            resolved_path = Path(unquote(url.path)).resolve()
        elif not url.scheme:
            resolved_path = Path(uri).resolve()
        else:
            continue
        if excluded is not None and resolved_path.is_relative_to(excluded):
            continue
        resolved = str(resolved_path)
        if resolved not in seen:
            seen.add(resolved)
            paths.append(resolved)
    return paths


def _sphere_mesh_assets(description, names):
    root = ET.fromstring(description)
    assets = {}
    for link in root.findall("link"):
        link_name = link.get("name") or ""
        stripped = link_name.removeprefix("calibrated/")
        if not any(stripped.startswith(rid + "_") for rid in names):
            continue
        for collision in link.findall("collision"):
            geometry = collision.find("geometry")
            if geometry is None or not len(geometry):
                continue
            shape = geometry[0]
            if shape.tag != "mesh":
                continue
            asset = Path(shape.get("filename").removeprefix("file://")).resolve()
            key = str(asset)
            if key not in assets:
                assets[key] = _file_sha256(asset)
    return assets


def _collect_tree_files(inventory_path, resolved_layout, profiles):
    tracked = {str(inventory_path), str(resolved_layout)}
    raw_layout = yaml.safe_load(resolved_layout.read_text())
    if isinstance(raw_layout, dict):
        for key in ("base_layout", "calibration_profile", "physical_geometry"):
            ref = raw_layout.get(key)
            if isinstance(ref, str) and ref:
                candidate = (resolved_layout.parent / ref).resolve()
                if candidate.is_file():
                    tracked.add(str(candidate))
    for profile in profiles.values():
        kinematics = profile.get("kinematics_file")
        if kinematics:
            candidate = Path(kinematics).expanduser().resolve()
            if candidate.is_file():
                tracked.add(str(candidate))

    package_roots = set()
    if len(resolved_layout.parents) > 1:
        package_roots.add(resolved_layout.parents[1])
    try:
        from ament_index_python.packages import get_package_share_directory
        package_roots.add(Path(get_package_share_directory("uwa_cell_description")).resolve())
    except Exception:
        pass
    for root_dir in package_roots:
        for sub in ("urdf", "config"):
            base = root_dir / sub
            if base.is_dir():
                for child in base.rglob("*"):
                    if child.is_file():
                        tracked.add(str(child.resolve()))

    for mod_name in (
        "uwa_cell_motion.hardware_model",
        "uwa_cell_calibration.model",
        "uwa_cell_gazebo.charuco",
        "uwa_cell_gazebo.configuration",
        "uwa_cell_control.scan_separation",
        "uwa_cell_control.parallel_scan",
        "uwa_cell_description.configuration",
        "uwa_cell_description.calibration_profile",
        "uwa_cell_description.physical_geometry",
    ):
        try:
            origin = importlib.import_module(mod_name).__file__
        except Exception:
            origin = None
        if origin and Path(origin).is_file():
            tracked.add(str(Path(origin).resolve()))

    return sorted(tracked)


def _strip_sim_tags(description):
    root = ET.fromstring(description)
    for element in list(root):
        if element.tag in ("gazebo", "ros2_control"):
            root.remove(element)
    return ET.tostring(root, encoding="unicode")


def _build_srdf(description, profiles):
    srdf = ET.fromstring(semantic_description(description))
    links = [link.get("name") for link in ET.fromstring(description).findall("link")]
    for rid in profiles:
        for a, b in combinations([n for n in links if n.startswith(rid + "_robotiq_85_")], 2):
            ET.SubElement(srdf, "disable_collisions", link1=a, link2=b, reason="CoupledToolOpeningEnvelope")
    return ET.tostring(srdf, encoding="unicode")


def _read_cache(cache_file, tree_files):
    try:
        payload = json.loads(cache_file.read_text())
    except (OSError, ValueError, TypeError):
        return None
    if not isinstance(payload, dict) or payload.get("version") != 1:
        return None
    if payload.get("tree_files") != tree_files:
        return None
    inputs = payload.get("inputs")
    if not isinstance(inputs, dict) or not set(tree_files).issubset(inputs):
        return None
    for path_str, expected_sha in inputs.items():
        path = Path(path_str)
        if not path.is_file():
            return None
        try:
            if _file_sha256(path) != expected_sha:
                return None
        except OSError:
            return None
    if "self_sha256" in payload and payload.get("self_sha256") != _self_sha256():
        return None
    if not payload.get("self_sha256") and _self_sha256():
        return None
    return payload


def _self_sha256():
    override = globals().get("__self_sha256__")
    if isinstance(override, str) and override:
        return override
    path_str = globals().get("__file__")
    if path_str and Path(path_str).is_file():
        return _file_sha256(path_str)
    return ""


def _write_cache(cache_file, payload):
    try:
        cache_file.parent.mkdir(parents=True, exist_ok=True)
        tmp = cache_file.with_suffix(".tmp")
        tmp.write_text(json.dumps(payload, allow_nan=False))
        tmp.replace(cache_file)
    except OSError:
        pass


def lightweight_hardware_problem(directory, cfg, inventory, layout_path=None, *, cache_dir=None):
    """Build hardware model metadata without MoveIt CollisionModel or SphereModel."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    inventory_path = Path(inventory).resolve()
    resolved_layout = Path(layout_path or default_layout_path()).expanduser().resolve()
    layout = load_layout(resolved_layout)
    profiles = load_profiles(inventory_path)
    if set(profiles) != set(layout["robots"]):
        raise ValueError("Inventory must contain exactly the four cell arms")
    for rid, profile in profiles.items():
        robot = layout["robots"][rid]
        if robot["type"] != profile["ur_type"]:
            raise ValueError(rid + ": inventory and cell UR types differ")
        if not profile["kinematics_file"]:
            raise ValueError(rid + ": factory kinematics required")
        robot["kinematics_file"] = profile["kinematics_file"]

    names = all_names(layout)
    resolved_cache_dir = (
        None
        if cache_dir is False
        else (Path(cache_dir) if cache_dir is not None else Path.home() / ".cache/uwa_cell/lightweight_hardware_model")
    )

    tree_files = None
    cache_file = None
    cached = None
    if resolved_cache_dir is not None:
        tree_files = _collect_tree_files(inventory_path, resolved_layout, profiles)
        cache_key = sha(json.dumps(
            dict(inventory=str(inventory_path), layout=str(resolved_layout), cfg=cfg),
            sort_keys=True,
        ))
        cache_file = resolved_cache_dir / f"{cache_key}.json"
        cached = _read_cache(cache_file, tree_files)

    if cached is not None:
        original = cached["original_description"]
        description = cached["description"]
        robot_urdf = cached["robot_urdf"]
        srdf_text = cached["srdf_text"]
        signature = cached["signature"]
        binding = cached["binding"]
        mesh_assets = cached["mesh_assets"]
    else:
        original, _ = render_description(layout, directory)
        description, _ = opening_envelope(original, names)
        robot_urdf = _strip_sim_tags(description)
        srdf_text = _build_srdf(robot_urdf, profiles)
        signature = collision_signature(description)
        binding = sha(json.dumps(
            dict(inventory=load_profiles(inventory_path), model=signature, config=cfg,
                 policy="all-tool-openings-v1"),
            sort_keys=True,
        ))
        mesh_assets = _sphere_mesh_assets(description, names)
        if cache_file is not None:
            tracked_paths = list(tree_files)
            seen = set(tracked_paths)
            for mesh_path in _mesh_paths(original, directory) + _mesh_paths(description, directory):
                if mesh_path not in seen:
                    seen.add(mesh_path)
                    tracked_paths.append(mesh_path)
            inputs = {p: _file_sha256(p) for p in tracked_paths if Path(p).is_file()}
            _write_cache(cache_file, dict(
                version=1,
                self_sha256=_self_sha256(),
                tree_files=tree_files,
                inputs=inputs,
                original_description=original,
                description=description,
                robot_urdf=robot_urdf,
                srdf_text=srdf_text,
                signature=signature,
                binding=binding,
                mesh_assets=mesh_assets,
            ))

    moveit_dir = directory / "moveit"
    moveit_dir.mkdir(parents=True, exist_ok=True)
    (moveit_dir / "robot.urdf").write_text(robot_urdf)
    (moveit_dir / "robot.srdf").write_text(srdf_text)

    return SimpleNamespace(
        directory=directory,
        cfg=deepcopy(cfg),
        layout_path=layout_path,
        inventory=str(inventory_path),
        layout=layout,
        profiles=profiles,
        original_description=original,
        description=description,
        names=names,
        signature=signature,
        binding=binding,
        spheres=SimpleNamespace(geometry=SimpleNamespace(assets=mesh_assets)),
    )
