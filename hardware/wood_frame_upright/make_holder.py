#!/usr/bin/env python3
"""Export one floorless timber-upright holder. All design dimensions are in mm."""

import argparse
from math import isfinite
from pathlib import Path

import cadquery as cq


BASE_HEIGHT = 7
HEIGHT = 48
WALL = 5


def rectangle_at(width, depth, z):
    return cq.Workplane("XY", origin=(0, 0, z)).rect(width, depth).val()


def gusset(points, extrusion):
    outline = cq.Wire.makePolygon([cq.Vector(*point) for point in points], close=True)
    return cq.Solid.extrudeLinear(outline, [], cq.Vector(*extrusion))


def holder(width, depth, clearance):
    """Use the opening centre at the mounting plane as the part origin."""
    opening_x = width / 2 + clearance
    opening_y = depth / 2 + clearance
    outside_x = opening_x + WALL
    outside_y = opening_y + WALL
    base_x = opening_x + 20.5
    base_y = opening_y + 27

    part = (cq.Workplane("XY").box(2 * base_x, 2 * base_y, BASE_HEIGHT,
                                   centered=(True, True, False))
            .edges("|Z").fillet(6))
    collar = (cq.Workplane("XY", origin=(0, 0, BASE_HEIGHT - 1))
              .box(2 * outside_x, 2 * outside_y, HEIGHT - BASE_HEIGHT + 1,
                   centered=(True, True, False))
              .edges("|Z").fillet(3))
    part = part.union(collar)

    for sign in (-1, 1):
        root = sign * (outside_x - 1)
        tip = sign * (base_x - 2)
        part = part.union(gusset([(root, -4, BASE_HEIGHT - 1),
                                  (tip, -4, BASE_HEIGHT - 1),
                                  (root, -4, 39)], (0, 8, 0)))
        for x in (-0.56 * outside_x, 0.56 * outside_x):
            root = sign * (outside_y - 1)
            tip = sign * (base_y - 2)
            part = part.union(gusset([(x - 4, root, BASE_HEIGHT - 1),
                                      (x - 4, tip, BASE_HEIGHT - 1),
                                      (x - 4, root, 41)], (8, 0, 0)))

    opening = cq.Workplane("XY", origin=(0, 0, -1)).rect(
        2 * opening_x, 2 * opening_y).extrude(HEIGHT + 2)
    part = part.cut(opening)
    # Relieve sharp timber corners and flare the mouth for vertical insertion.
    corners = [(sx * (opening_x - 0.8), sy * (opening_y - 0.8))
               for sx in (-1, 1) for sy in (-1, 1)]
    reliefs = (cq.Workplane("XY", origin=(0, 0, -1)).pushPoints(corners)
               .circle(1.5).extrude(HEIGHT + 2))
    entry = cq.Solid.makeLoft([
        rectangle_at(2 * opening_x, 2 * opening_y, HEIGHT - 1.5),
        rectangle_at(2 * opening_x + 4, 2 * opening_y + 4, HEIGHT + 0.5),
    ], ruled=True)
    part = part.cut(reliefs).cut(entry)

    holes = [(sx * (opening_x + 11.5), sy * (opening_y + 15))
             for sx in (-1, 1) for sy in (-1, 1)]
    bolts = (cq.Workplane("XY", origin=(0, 0, -1)).pushPoints(holes)
             .circle(2.75).extrude(BASE_HEIGHT + 2))
    part = part.cut(bolts)
    shape = part.val()
    if not shape.isValid() or len(shape.Solids()) != 1:
        raise ValueError("The holder must be one valid solid")
    return shape


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--width", type=float, default=70, help="Wider timber side in mm")
    parser.add_argument("--depth", type=float, default=35, help="Narrower timber side in mm")
    parser.add_argument("--clearance", type=float, default=0.5, help="Clearance per side in mm")
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parent)
    args = parser.parse_args()
    if not (all(isfinite(value) for value in (args.width, args.depth, args.clearance))
            and args.width >= args.depth >= 20 and 0.2 <= args.clearance <= 2):
        parser.error("Use width >= depth >= 20 mm and 0.2–2 mm clearance per side.")

    shape = holder(args.width, args.depth, args.clearance)
    args.output.mkdir(parents=True, exist_ok=True)
    name = f"pfostenhalter-{args.width:g}x{args.depth:g}"
    cq.exporters.export(shape, str(args.output / f"{name}.step"))
    if not shape.exportStl(str(args.output / f"{name}.stl"), 0.025, 0.12, relative=False):
        raise RuntimeError("STL export failed")
    # CadQuery's GLB exporter rotates to Y-up and preserves the numeric scale.
    assembly = cq.Assembly(shape.scale(0.001), name="Timber upright holder",
                           color=cq.Color(0.14, 0.48, 0.53))
    assembly.export(str(args.output / f"{name}.glb"), exportType="GLTF",
                    tolerance=0.000025, angularTolerance=0.12)


if __name__ == "__main__":
    main()
