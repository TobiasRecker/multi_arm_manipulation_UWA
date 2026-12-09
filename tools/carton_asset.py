"""Canonical properties and Asset Library entry for the Avocado carton."""

import json
from pathlib import Path

from tactile_probing import validate_tactile_probing


ROOT = Path(__file__).resolve().parents[1]
ASSET_ID = "carton_avocado_v1"
ASSET_DIR = ROOT / "uwa_cell_description" / "assets" / ASSET_ID
PROPERTIES_PATH = ASSET_DIR / "properties.json"
FILE_URL = f"/api/assets/{ASSET_ID}/files/"
FILES = {
    "preview.png": (ROOT / "output/images/carton_in_virtual_cell.png", "image/png"),
    "carton.glb": (ASSET_DIR / "carton.glb", "model/gltf-binary"),
    "carton.step": (ASSET_DIR / "carton.step", "application/step"),
    "properties.json": (PROPERTIES_PATH, "application/json"),
}


def load_properties(raw):
    properties = json.loads(raw)
    if (not isinstance(properties, dict) or properties.get("schema") != 1
            or properties.get("asset_id") != ASSET_ID):
        raise ValueError("Invalid Avocado carton asset properties.")
    if "tactile_probing" in properties:
        properties["tactile_probing"] = validate_tactile_probing(properties["tactile_probing"])
    return properties


def catalog_entry():
    properties = load_properties(PROPERTIES_PATH.read_bytes())
    dimensions = json.loads((ASSET_DIR / "physical_dimensions.json").read_bytes())
    return dict(
        id=ASSET_ID, name="Avocado carton", status="registered",
        description="Open cardboard carton used in the supported-grasp and Return to Home programs.",
        preview=FILE_URL + "preview.png",
        physical_dimensions=dimensions,
        properties={key: properties[key] for key in ("mass", "placement", "relative_compliance", "tactile_probing")
                    if key in properties},
        files=[dict(label=label, url=FILE_URL + name) for name, label in [
            ("carton.glb", "3D model (GLB)"), ("carton.step", "CAD (STEP)"),
            ("properties.json", "Asset properties (JSON)"),
        ]],
    )
