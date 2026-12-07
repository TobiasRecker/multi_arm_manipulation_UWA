"""Path-independent collision geometry fingerprint for the read-only registry."""

import hashlib
import json
from pathlib import Path
from urllib.parse import unquote, urlsplit
import xml.etree.ElementTree as ET


def _element(node):
    return [node.tag, sorted(node.attrib.items()), [_element(child) for child in node]]


def collision_fingerprint(urdf, srdf):
    root = ET.fromstring(urdf)
    meshes = {}
    for mesh in root.findall("./link/collision/geometry/mesh"):
        uri = mesh.attrib["filename"]
        parsed = urlsplit(uri)
        path = Path(unquote(parsed.path))
        if parsed.scheme not in ("", "file") or parsed.netloc or not path.is_absolute():
            raise ValueError(f"Unresolved collision mesh: {uri}")
        if uri not in meshes:
            with path.open("rb") as source:
                meshes[uri] = hashlib.file_digest(source, "sha256").hexdigest()
        mesh.set("filename", meshes[uri])
    model = {
        "joints": {node.attrib["name"]: _element(node) for node in root.findall("joint")},
        "links": {
            node.attrib["name"]: [_element(part) for part in node.findall("collision")]
            for node in root.findall("link") if node.findall("collision")
        },
        "excluded_pairs": sorted({
            tuple(sorted((node.attrib["link1"], node.attrib["link2"])))
            for node in ET.fromstring(srdf).findall("disable_collisions")
        }),
    }
    if not model["joints"] or not model["links"]:
        raise ValueError("Empty collision model")
    return hashlib.sha256(json.dumps(model, sort_keys=True).encode()).hexdigest()


if __name__ == "__main__":
    # Executed via the registry's SSH connection. Bind the installed files to
    # the signature reported by the running service before comparing them.
    import sys

    config = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
    if config["model_signature"] != sys.argv[2] or config["mode"] != "hardware":
        raise ValueError("N100 model configuration differs from live protection status")
    print(collision_fingerprint(Path(config["urdf_path"]).read_text(encoding="utf-8"),
                                Path(config["srdf_path"]).read_text(encoding="utf-8")))
