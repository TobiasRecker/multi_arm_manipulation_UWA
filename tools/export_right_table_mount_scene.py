#!/usr/bin/env python3
"""Export the right table assembly for the calibrated virtual cell."""
import argparse
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image
import trimesh
from trimesh.visual.texture import TextureVisuals
from trimesh.visual.material import PBRMaterial

from package_carton_asset import write_dae

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / 'hardware/oak_4d_right'))
from make_mount import (BOARD_BACK_X, BOARD_BOTTOM, Dimensions, assembly_for, export,
                        parts_for)

PRINTED = (42, 108, 126, 255)
STAINLESS = (183, 190, 199, 255)
MATERIALS = {
    'oberteil': PRINTED, 'unterbacke': PRINTED,
    'board_schelle_innen': PRINTED, 'board_schelle_aussen': PRINTED,
    'board_schieber': (23, 72, 87, 255),
    'stahlrohr': STAINLESS, 'stahl_gegenplatte': STAINLESS,
    'm8_zugschraube_1': STAINLESS, 'm8_zugschraube_2': STAINLESS,
    'stahlprofil_referenz': (66, 72, 77, 255),
    'charuco_referenz': (235, 235, 228, 255),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('board_image', type=Path, help='Full 450 × 360 mm ChArUco print raster')
    parser.add_argument('--output', type=Path,
                        default=REPO / 'uwa_cell_description/assets/right_table_mount')
    args = parser.parse_args()
    with Image.open(args.board_image) as raster:
        if abs(raster.width / raster.height - 450 / 360) > .001:
            raise ValueError('Expected the complete 450 × 360 mm ChArUco print')
        print_face = raster.convert('RGB').resize((1800, 1440), Image.Resampling.LANCZOS)
    dims = Dimensions(table=35, setback=35, rail=32, bore=19.4, board=3,
                      board_height=360, rod_length=1200, tilt=60)
    assembly = assembly_for(dims, parts_for(dims))
    scene = trimesh.Scene()
    with TemporaryDirectory() as tmp:
        for name, color in MATERIALS.items():
            path = Path(tmp) / f'{name}.stl'
            export(assembly[name], path, step=False)
            mesh = trimesh.load_mesh(path)
            if name == 'charuco_referenz':
                # From inside the table, CAD +Y is image right and +Z is up.
                front = np.isclose(mesh.vertices[mesh.faces, 0],
                                   BOARD_BACK_X + dims.board).all(axis=1)
                face = mesh.submesh([np.flatnonzero(front)], append=True)
                y, z = face.vertices[:, 1:].T
                uv = np.column_stack(((y + 225) / 450, (z - BOARD_BOTTOM) / dims.board_height))
                face.visual = TextureVisuals(uv=uv, material=PBRMaterial(baseColorTexture=print_face))
                scene.add_geometry(face.apply_scale(.001), geom_name='charuco_print')
                mesh.update_faces(~front)
                mesh.remove_unreferenced_vertices()
            mesh.visual.vertex_colors = color
            scene.add_geometry(mesh.apply_scale(.001), geom_name=name)
    _, triangles = write_dae(scene, args.output, 'assembly', date='2026-12-01')
    print(f'{triangles} triangles in {args.output}')


if __name__ == '__main__':
    main()
