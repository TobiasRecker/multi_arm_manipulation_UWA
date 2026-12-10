# RViz: simulated and measured arms together

## Live distance field of the real cell

From `~/UWA_ws` on ROSmini, load the Lyrical environment and open the dedicated view.

```bash
source setup/lyrical_env.bash
ros2 launch uwa_cell_visualization distance_field.launch.py
```

The view uses the active calibrated `world` frame, the four measured arm poses,
and stereo depth from Ethernet OAK4 and the N100 USB OAK-D Pro. The arm
display shows the available measured joints. The gripper bodies are drawn with
fixed geometry. The point clouds include the observed fingers and other surfaces
where stereo returns are available.

By default, the USB OAK-D Pro sends synchronized
1280 × 800 mono pairs to ROSmini. OpenCV rectifies the images and computes
right-aligned depth using the USB stereo profile. The viewer samples that depth
at 640 × 400. Use `usb_backend:=mesh` to load the same rectification as a mesh
into the camera pipeline and compute depth on the device. `usb_backend:=device`
selects the original device settings. The RViz status shows the active backend.

**Distance field** shows a horizontal slice of a 4 cm voxel grid. Its colours
give unsigned distances to the nearest measured surface within the grid. Grey
means **Unknown**, including occlusions and holes in stereo depth. **Observed,
no distance** means a valid ray traversed the voxel but the grid has no surface
return. Toggle either camera cloud in RViz to compare their coverage and
alignment. The two cameras acquire independently. The displayed frame age is
measured since receipt on ROSmini.

The IR dot projectors default to 35% on both cameras. The viewer displays the
level accepted by each camera. The projector switches off when the camera
session closes. A three-frame median reduces small depth fluctuations in each
camera stream before generating the point clouds and field. Invalid pixels in
the current frame stay unknown, and depth changes greater than 80 mm pass
through immediately. Both the filter and projector levels are chosen at launch.
For a passive reference without temporal filtering, use the following command.

```bash
ros2 launch uwa_cell_visualization distance_field.launch.py \
  ir_oak4:=0.0 ir_usb:=0.0 temporal_frames:=1
```

The preview also rejects small, isolated 3D clusters independently in each
camera stream. It groups nearby returns on a 2 cm lattice and keeps clusters
with at least eight nearby depth returns and at least 2.5 cm of measured span
along one axis. This leaves room for partial observations of objects around 5 cm across.
On the USB stream, an additional shape test rejects isolated components at
least 12 cm long when both crosswise dimensions measure at most 2.4 cm. Use
`line_filter:=false` to compare with clustering alone.
Rejected rays become unknown in the distance field. For a comparison, set
`outlier_filter:=false` at launch or switch the running preview with:

```bash
ROS_DOMAIN_ID=65 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  ros2 param set /uwa_cell/live_distance_field/field outlier_filter false
```

The slice sweeps from the calibrated tabletop height to 1.20 m above it and
back in eight seconds. Its position moves smoothly as the displayed field values
change between 4 cm voxel layers. Use `slice_period_s:=12.0` for a slower sweep
or `slice_z:=1.14` at launch for a fixed slice. For a fixed height during a
running session, stop the sweep and then set the height. A fixed slice snaps
to the closest grid layer.

```bash
ROS_DOMAIN_ID=65 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  ros2 param set /uwa_cell/live_distance_field/field slice_period_s 0.0
ROS_DOMAIN_ID=65 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  ros2 param set /uwa_cell/live_distance_field/field slice_z 1.14
```

The two cameras are leased for this RViz session. **Busy** identifies a camera
already in use. The view continues with the other camera. Close RViz to release
both leases or reopen it to retry. For logging without a GUI, use `rviz:=false`
and stop the session with Ctrl+C. The read-only `metrics` topic in
`/uwa_cell/live_distance_field` reports update rates, camera state and valid depth
coverage. Visualization runs in the local camera domain 65. The N100 provides
the USB camera stream and an SSH subscription to its existing arm state in domain 66.
The USB display cloud samples every third pixel of the 640 × 400 image to keep
its messages smaller. The distance field still uses all retained depth samples.

### Empty-cell artifact mask

The **UWA Distance Field Controls** window opens with RViz. Select **Record
mask · 30 s** and confirm the cell is clear of people and temporary objects.
The capture excludes the modeled tables, fixed fixtures and robot geometry at
the measured arm poses. **Keep surfaces confirmed by OAK4** removes voxels
corroborated by the Ethernet camera from the USB mask. The result is saved per
USB depth mode in `setup/calibration/live-distance-field/masks/`.

Use **Apply mask** to hide subsequent USB returns in those voxels. Those USB
rays become unknown, and the OAK4 stream can still contribute measurements in
the same space. **Remove mask from preview** disables the mask and preserves
the recorded file. Capture and application apply to the visualization. The
depth-mode buttons switch only the USB camera and show its live state.
Use `controls:=false` to launch RViz by itself.

For a fresh build in the configured workspace, install the three packages below
and then source `setup/lyrical_env.bash` again. The capture workers use the existing
DepthAI Python environments on ROSmini and N100.

```bash
colcon --log-base log_lyrical build --base-paths src --build-base build_lyrical \
  --install-base install_lyrical --symlink-install --packages-select \
  uwa_cell_description oak_camera_calibration uwa_cell_visualization
```

## Simulated cell with measured overlays

Since2026-11-11, simulation, measured overlay and MoveIt use the
[shared measured profile](applied_calibrations.md). The rear measured arm also
has `real_right_rear_wrist_camera_optical_frame` and
`real_right_rear_measured_board_frame`. Their world location still depends on
the provisional base mount; the optical/board relation itself is measured.
An already running overlay retains its model until its own service is restarted.

The normal **UWA Cell Simulation** app now starts the existing simulated cell
and adds two measured UR overlays to its RViz configuration:

| Display | Appearance | Source |
| --- | --- | --- |
| SIMULATION - UWA cell | Original UR colours, partly transparent | Gazebo, domain64 |
| MEASURED - right front | Solid gold | 192.168.8.103 driver, domain66 |
| MEASURED - right rear | Solid cyan | 192.168.8.170 driver, domain66 |

The scene has four simulated arms plus two measured arms. Each display can be
enabled independently in RViz. If the scan makes comparison difficult, untick
the scan display temporarily; its publisher remains available. Move Camera,
Orbit and zoom retain their normal controls.

Both stationary RGB cameras share the measured `right_charuco` reference in
the calibrated cell. The blue frustum belongs to the Ethernet OAK4, the orange
one to the USB OAK-D Pro. Toggle **External OAK cameras and viewing frustums**
in RViz to show or hide the pair. [Frames and simulated RGB views](oak_overview.md).

The calibrated **SIMULATION - UWA cell** model also shows the right table's
edge clamp, stainless rod and upright mobile ChArUco board.
[Mount geometry and placement](physical_cell_offline.md#right-table-edge-mount).

## Open it

Click **UWA Cell Simulation**, or from `~/UWA_ws`:

```bash
bash src/multi_arm_manipulation_UWA/scripts/desktop_cell.sh start
```

With the simulation already running:

```bash
bash src/multi_arm_manipulation_UWA/scripts/cell.sh rviz
```

That reuses/starts the separate read-only `uwa-cell-hardware-overlay` service.
It does not start hardware drivers, prepare robots, release brakes, play a
program or transmit a motion goal. Use **UWA Arms** for hardware preparation.
To start only the overlay: `bash src/multi_arm_manipulation_UWA/scripts/cell.sh twin`.

The direct launch also works:

```bash
source src/multi_arm_manipulation_UWA/scripts/env.bash
ros2 launch uwa_cell_visualization hardware_overlay.launch.py
```

Direct `ros2 launch uwa_cell_gazebo cell.launch.py rviz:=true` includes the
overlay by default; `hardware_overlay:=false` disables that inclusion. A
per-domain lock reuses an existing overlay rather than duplicating TF publishers.
Changing overlay settings requires stopping its existing service first.
Stopping the cell app also stops its visualization service, preserving the
separate hardware driver processes.

## State and timing

Only `/uwa_hardware/right_front/joint_states` and
`/uwa_hardware/right_rear/joint_states` cross from domain66 to64. The source node
has no robot command publisher, service client or action. Domain separation for
control remains intact. Simulation topics and joint values are not modified.

The twelve displayed hardware joints/frames use unique prefixes
`real_right_front_` and `real_right_rear_`. Their target topics are under
`/uwa_cell/real/<arm>/`. The six values of each complete, finite input message
drive an independent, display-only robot_state_publisher. Original hardware
messages/timestamps remain unchanged. Display copies use domain64's simulation
clock, avoiding TF mismatches between Unix timestamps and Gazebo seconds.

Each marker says **LIVE**, **WAITING** or **STALE**. Before the first complete
message, no measured robot geometry is shown. After two seconds without valid
input, that arm's geometry is hidden and the warning remains. Each arm recovers
independently. Timeout handling uses wall elapsed time, including while Gazebo
is paused. LIVE means recent ROS messages, **not** independent verification of
fresh RTDE sensor packets inside the upstream driver.

Inspect current status:

```bash
source src/multi_arm_manipulation_UWA/scripts/env.bash
ros2 topic echo /uwa_cell/real/status --once --qos-durability transient_local --full-length
journalctl --user -u uwa-cell-hardware-overlay -n 40 --no-pager
```

## Geometry and accuracy

Mounts follow the same `uwa_cell_description/config/cell_layout.yaml` table
poses, heights and base_link mounting poses as the virtual cell. Both real
overlays follow changes to their right-table pose after restarting the overlay.
These mounts remain estimates; **this is not a calibrated registration**.
Hardware model type and optional factory kinematics come from
`config/hardware_inventory.yaml`, independently from simulated kinematics.
Without a factory file, nominal official UR kinematics are used.

The official UR collision-shell STL meshes provide solid recolourable display
geometry; this does not add collision checking or controller plugins. The
measured overlay currently contains the six UR arm joints, without inventing
unmeasured gripper opening or wrist-camera geometry/state.

Default is superimposed comparison. For a side-by-side display, start an overlay
with a purely visual offset, for example `offset_x:=2.2`. This moves the measured
display only; it is not a physical table movement or calibration. Return offsets
to zero for the shared nominal mounting position. RViz camera placement may need
adjustment to fit the extra width. Launch also accepts `layout`, `inventory`,
`arms`, `use_sim_time`, `stale_after`, `source_domain` and `target_domain`.
The domain arguments mainly support isolated tests; production defaults are66/64.
For a custom cell layout with separate services, pass the same `layout:=...`
to `cell.sh twin`; the direct combined launch forwards its layout automatically.

## Validation, 2026-11-10

- Four offline tests: twelve unique model joints, expected nominal mount points,
  table/offset consistency, malformed/partial/nonfinite message rejection and
  hiding stale data even with a paused simulated clock.
- Combined visualization/Gazebo regression suite:61 tests passed.
- Independent domains174/175: two streams/models/world TF chains, actual input
  values, retimestamping, changing TF with a paused clock, stale hiding and
  independent recovery. Source node publishes only ROS parameter metadata;
  no robot command or simulated joint-state publisher. Report:
  `setup/logs/uwa-twin-cross-domain.json`.
- Both real streams reached LIVE. Front driver's controller list was empty;
  **only its joint_state_broadcaster** was loaded and activated to obtain angles.
  No motion controller, robot program or brake operation was started by this work.
- Running Gazebo, RViz, scan and overlay services inspected; rendered gold/cyan
  measured models alongside the simulated cell visually checked.
- Logs: `setup/logs/uwa-twin-{build,unit}.log`,
  `uwa-twin-cross-domain-{check,launch}.log`, `uwa-twin-front-broadcaster.log`,
  `uwa-twin-live-status.json`, `uwa-twin-real-acceptance.json` and `uwa-twin-rviz.png`.

This is joint-state observation and visualization. It does not synchronize
commands, execute trajectories, plan collision-free motion or establish
calibrated physical accuracy.
