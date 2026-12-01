# Measured cell layout for simulation and offline planning

`cell_layout_calibrated.yaml` is the default simulation and ROSmini planning
layout. It uses the four adopted base-to-board transforms and the relation
between the fixed boards from the USB OAK bridge image. The former explicit
`cell_layout_pro_offline.yaml` is an alias for the same layout.
The right-front base fixes the world reference. The right base-to-base
distance is 1.400215 m. Both planning and simulation render the same robot
bases, table planes, fixed boards and camera references from this layout.

The table edges are estimated from the native images. Use the local tabletop
as the bottom of the carton task workspace. The model keeps the physical gap
and both separate table surfaces. The existing camera mount geometry supplies
the axes of the fixed support cylinders, which end below the cameras and
add 40 mm to the post radii. Table thickness, legs and floor are approximate.
The bridge measurement used the mobile board as a removable reference.

## Use the measured layout

Start from the workspace root. The Gazebo launch uses the existing cell
simulation partition. Run it when that partition is free.

```bash
source src/multi_arm_manipulation_UWA/scripts/env.bash
ros2 launch uwa_cell_gazebo cell.launch.py rviz:=true hardware_overlay:=false
```

## Right table edge mount

The measured layout shows the planned assembly at the midpoint of the right
table's outer edge. The 19 × 1,200 mm rod is 30 mm inboard. The bottom guides
and upper sliding clamp hold the 450 × 360 × 3 mm mobile ChArUco board upright,
with its print facing the cell. The visual uses the 35 mm tabletop thickness and
a short 32 mm steel rail section with a 35 mm setback to show the jaw contact.

Gazebo, RViz and new URDF-based reviews receive the same mesh on the existing
right tabletop. The shaft and board fixture are visual geometry, with no
independent calibration frame. The commissioned camera and collision model use
their existing references. Archived trajectories and their saved viewers keep
their recorded scene.

The asset is exported from the [mount CAD](../hardware/oak_4d_right/README.md)
using the full-size mobile print raster and the
[scene exporter](../tools/export_right_table_mount_scene.py).

## Prepare an offline review

To prepare an offline review from saved inputs, supply an arm snapshot and a
carton pose registered to the measured layout. The command starts a separate
catalog namespace because the geometry has a new model signature.

```bash
source src/multi_arm_manipulation_UWA/scripts/env.bash
python3 src/multi_arm_manipulation_UWA/tools/prepare_carton_pro_offline.py \
  --observations /path/to/observations.json \
  --object-pose /path/to/registered-object-pose.json \
  --output /path/to/new-run-directory --weigh
```

The archived carton passed the simultaneous two-arm approach, open entry
and the 20 mm weighing lift. Grasp contacts come from the measured carton
pose. The lift check evaluates the carton where its vertical projection
overlaps each finite table or thin marker plate, permits the initial
separating contact and checks for collision after clearance. A tilted or
height-offset second surface is checked independently. A 1 mm allowance for
model pose residual applies to the initial table contact; the shell and
the physical skin release independently. Use the published model signature
when building or validating a new trajectory catalog.

The active N100 collision protection uses its commissioned model. A real
motion review requires the task proof and the execution model to agree.

[Bridge measurement](../../../setup/tasks/physical-cell-model-20261130/table-bridge-usb-measurement.json) · [Default model comparison](../../../setup/tasks/measured-layout-and-tilted-support-20261130/verification.json) · [Archived lift proof](../../../setup/tasks/measured-layout-and-tilted-support-20261130/archived-carton-final/weigh-plan/proof.json)
